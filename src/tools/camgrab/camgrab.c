/* camgrab — grab frames from the Nokia 2780 camera through cameraserver (NDK camera2).
 * Build: tools/camgrab/build.sh (NDK r21e, armv7a android29). Runs as root on the phone.
 * Output: raw I420 frames (W*H*3/2 bytes each, full-range BT.601 as the camera gives them), optionally rotated
 * (-r 0|90|180|270, clockwise).
 *   camgrab [-c id] [-s WxH] [-r deg] [-n frames] [-k skip] [-o file] [-H] [-S WxH]   (no -o: frames to stdout, pipe)
 * -H: every frame is preceded by a 16-byte header { 'C','G','F','1', u32 w, u32 h, u32 kind } (w/h after rotation,
 *     kind 0 = preview stream, 1 = still).  -S WxH (needs -H): a second, still stream of that size; SIGUSR1 = take one
 *     still (TEMPLATE_STILL_CAPTURE, the preview keeps running), sent as a kind-1 frame.
 * -J Q (needs -S): every still also gets a full-size JPEG (a JPEG stream of the -S size, encoded by the camera HAL,
 *     quality Q 1..100, ACAMERA_JPEG_ORIENTATION = -r: the Nokia HAL rotates the pixels), sent as a kind-2 frame:
 *     header { 'C','G','F','1', w, h, 2 } (w/h = the -S size, not rotated) + u32 length + the JPEG.  The JPEG is its
 *     own capture request, sent when the YUV still has been sent (~0.1-0.3 s = 2-5 sensor frames after the shot), so
 *     the still the EL71 waits for is never held up: in the same request the HAL delivered the YUV still only after
 *     the JPEG encode (+0.1..2.8 s), queued right behind it +0..0.5 s inside EL71 (measured 2026-12-11).  The JPEG
 *     arrives ~0.6-1 s after the YUV still.  Env CAMGRAB_JPEG_MODE=next (queued) / same (one request): A/B tests.
 *     If the HAL refuses preview + YUV still + JPEG in one session, the JPEG stream is dropped (log line).
 * Diagnostics on stderr ("camgrab: ..."). Exits when stdout pipe closes or after -n frames. */
#include <camera/NdkCameraManager.h>
#include <camera/NdkCameraDevice.h>
#include <camera/NdkCameraCaptureSession.h>
#include <camera/NdkCameraMetadata.h>
#include <media/NdkImageReader.h>
#include <stdio.h>
#include <stdbool.h>
/* from libbinder_ndk (platform header android/binder_process.h is not in NDK r21e) */
#include <dlfcn.h>
#include <uchar.h>
#include <android/binder_ibinder.h>
#include <android/binder_parcel.h>
#include <android/binder_status.h>
/* KaiOS: the "permission" service (android.os.IPermissionController) lives in b2g.  With b2g stopped cameraserver
 * blocks in checkPermission(android.permission.CAMERA) until it reappears -> register a stand-in that grants
 * checkPermission (transaction 1) when no such service exists.  It disappears with camgrab. */
static void *perm_create(void *a) { return a; }
static void perm_destroy(void *u) { (void)u; }
static binder_status_t perm_tx(AIBinder *b, transaction_code_t code, const AParcel *in, AParcel *out)
{
    (void)b; (void)in;
    if (code != 1) return STATUS_UNKNOWN_TRANSACTION;
    AStatus *ok = AStatus_newOk();
    AParcel_writeStatusHeader(out, ok);
    AStatus_delete(ok);
    AParcel_writeBool(out, true);
    return STATUS_OK;
}
static void ensure_permission_service(void)
{
    void *h = dlopen("libbinder_ndk.so", RTLD_NOW);
    AIBinder *(*check)(const char *) = h ? (AIBinder * (*)(const char *))dlsym(h, "AServiceManager_checkService") : NULL;
    binder_status_t (*add)(AIBinder *, const char *) = h ? (binder_status_t (*)(AIBinder *, const char *))dlsym(h, "AServiceManager_addService") : NULL;
    if (!check || !add) { fprintf(stderr, "camgrab: no AServiceManager_* in libbinder_ndk\n"); return; }
    AIBinder *cur = check("permission");
    if (cur) { AIBinder_decStrong(cur); return; }
    AIBinder_Class *cls = AIBinder_Class_define("android.os.IPermissionController", perm_create, perm_destroy, perm_tx);
    AIBinder *bn = AIBinder_new(cls, NULL);
    binder_status_t st = add(bn, "permission");
    fprintf(stderr, "camgrab: no permission service (b2g stopped): registered stand-in, status %d\n", st);
}

static void start_binder_pool(void)
{
    void *h = dlopen("libbinder_ndk.so", RTLD_NOW);
    bool (*setmax)(uint32_t) = h ? (bool (*)(uint32_t))dlsym(h, "ABinderProcess_setThreadPoolMaxThreadCount") : NULL;
    void (*start)(void) = h ? (void (*)(void))dlsym(h, "ABinderProcess_startThreadPool") : NULL;
    if (setmax) setmax(4);
    if (start) start(); else fprintf(stderr, "camgrab: no binder thread pool (%s)\n", dlerror());
}
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>
#include <pthread.h>
#include <errno.h>
#include <time.h>

static int W = 640, H = 480, ROT = 0, NFR = 0, SKIP = 0, HDR = 0, SW = 0, SH = 0, JQ = 0;
static const char *OUT = NULL, *CAMID = NULL;
static FILE *fo;
static volatile int done, nout, nseen, nstill, njpeg;
static volatile sig_atomic_t still_req, jpeg_req;
static int jmode;   /* JPEG request: 0 = after the YUV still is sent, 1 = queued behind it, 2 = same request */
static unsigned char *buf, *rbuf, *sbuf, *srbuf;
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t wmu = PTHREAD_MUTEX_INITIALIZER;   /* one writer at a time on the output */
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;

static unsigned ms_now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (unsigned)(t.tv_sec * 1000 + t.tv_nsec / 1000000); }
#define LOG(...) do { fprintf(stderr, "camgrab: [%u] ", ms_now() % 1000000); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } while (0)

static void rot_plane(const unsigned char *s, int w, int h, unsigned char *d, int r)
{
    int x, y;
    if (r == 0) { memcpy(d, s, (size_t)w * h); return; }
    for (y = 0; y < h; y++)
        for (x = 0; x < w; x++) {
            unsigned char v = s[y * w + x];
            if (r == 90) d[x * h + (h - 1 - y)] = v;          /* out w'=h h'=w */
            else if (r == 180) d[(h - 1 - y) * w + (w - 1 - x)] = v;
            else d[(w - 1 - x) * h + y] = v;                   /* 270 */
        }
}

/* copy an AImage (YUV_420_888) to I420 w x h in b, rotate into rb if needed; returns the frame to send */
static unsigned char *img_i420(AImage *img, int w, int h, unsigned char *b, unsigned char *rb)
{
    unsigned char *y = b, *u = b + w * h, *v = u + w * h / 4;
    for (int p = 0; p < 3; p++) {
        uint8_t *d = NULL; int len = 0, rs = 0, ps = 1;
        AImage_getPlaneData(img, p, &d, &len);
        AImage_getPlaneRowStride(img, p, &rs);
        AImage_getPlanePixelStride(img, p, &ps);
        int pw = p ? w / 2 : w, ph = p ? h / 2 : h;
        unsigned char *o = p == 0 ? y : p == 1 ? u : v;
        for (int r = 0; r < ph; r++) {
            const uint8_t *s = d + (size_t)r * rs;
            if (ps == 1) memcpy(o + r * pw, s, pw);
            else for (int c = 0; c < pw; c++) o[r * pw + c] = s[c * ps];
        }
    }
    if (!ROT) return b;
    rot_plane(b, w, h, rb, ROT);
    rot_plane(b + w * h, w / 2, h / 2, rb + w * h, ROT);
    rot_plane(b + w * h * 5 / 4, w / 2, h / 2, rb + w * h * 5 / 4, ROT);
    return rb;
}

static int send_frame(const unsigned char *f, int w, int h, int kind)
{
    size_t n = (size_t)w * h * 3 / 2;
    int ok = 1;
    pthread_mutex_lock(&wmu);
    if (HDR) {
        uint32_t hd[4] = { 0x31464743u /* "CGF1" */, (uint32_t)(ROT == 90 || ROT == 270 ? h : w),
                           (uint32_t)(ROT == 90 || ROT == 270 ? w : h), (uint32_t)kind };
        if (fwrite(hd, 1, sizeof hd, fo) != sizeof hd) ok = 0;
    }
    if (ok && (fwrite(f, 1, n, fo) != n || fflush(fo))) ok = 0;
    pthread_mutex_unlock(&wmu);
    return ok;
}

static void on_image(void *ctx, AImageReader *rd)
{
    AImage *img = NULL;
    (void)ctx;
    if (AImageReader_acquireLatestImage(rd, &img) != AMEDIA_OK || !img) return;
    nseen++;
    if (done || nseen <= SKIP) { AImage_delete(img); return; }
    unsigned char *outp = img_i420(img, W, H, buf, rbuf);
    AImage_delete(img);
    if (!send_frame(outp, W, H, 0)) { LOG("output closed"); done = 1; }
    else if (++nout == NFR && NFR) done = 1;
    if (done) { pthread_mutex_lock(&mu); pthread_cond_signal(&cv); pthread_mutex_unlock(&mu); }
}

static void on_still(void *ctx, AImageReader *rd)
{
    AImage *img = NULL;
    (void)ctx;
    if (AImageReader_acquireLatestImage(rd, &img) != AMEDIA_OK || !img) return;
    if (done) { AImage_delete(img); return; }
    unsigned char *outp = img_i420(img, SW, SH, sbuf, srbuf);
    AImage_delete(img);
    nstill++;
    if (!send_frame(outp, SW, SH, 1)) { LOG("output closed"); done = 1; }
    LOG("still %dx%d sent", SW, SH);
    if (JQ && jmode == 0) {   /* the full-size JPEG now: its encode must not hold up this still */
        jpeg_req = 1;
        pthread_mutex_lock(&mu); pthread_cond_signal(&cv); pthread_mutex_unlock(&mu);
    }
}
/* full-size JPEG of the still (-J): the HAL's BLOB buffer = JPEG + a camera3_jpeg_blob trailer at its end */
static void on_jpeg(void *ctx, AImageReader *rd)
{
    AImage *img = NULL;
    uint8_t *d = NULL; int len = 0;
    (void)ctx;
    if (AImageReader_acquireLatestImage(rd, &img) != AMEDIA_OK || !img) return;
    if (done || AImage_getPlaneData(img, 0, &d, &len) != AMEDIA_OK || !d || len < 4) { AImage_delete(img); return; }
    uint32_t n = (uint32_t)len;
    if (len >= 8) {                       /* struct camera3_jpeg_blob { u16 id = 0x00FF; u32 size; } (8 bytes) */
        const uint8_t *t = d + len - 8;
        uint32_t bs = t[4] | t[5] << 8 | t[6] << 16 | (uint32_t)t[7] << 24;
        if (t[0] == 0xFF && t[1] == 0 && bs >= 4 && bs <= (uint32_t)len - 8) n = bs;
    }
    while (n >= 4 && !(d[n - 2] == 0xFF && d[n - 1] == 0xD9)) n--;   /* end at EOI */
    if (n < 4 || d[0] != 0xFF || d[1] != 0xD8) { LOG("jpeg: no JPEG in the %d-byte buffer", len); AImage_delete(img); return; }
    int ok = 1;
    pthread_mutex_lock(&wmu);
    uint32_t hd[5] = { 0x31464743u, (uint32_t)SW, (uint32_t)SH, 2, n };
    if (fwrite(hd, 1, sizeof hd, fo) != sizeof hd || fwrite(d, 1, n, fo) != n || fflush(fo)) ok = 0;
    pthread_mutex_unlock(&wmu);
    AImage_delete(img);
    njpeg++;
    LOG("jpeg %dx%d %u bytes sent", SW, SH, n);
    if (!ok) { LOG("output closed"); done = 1; }
}
static void on_usr1(int sig) { (void)sig; still_req = 1; }

static void dev_disc(void *c, ACameraDevice *d) { (void)c; (void)d; LOG("device disconnected"); done = 2; }
static void dev_err(void *c, ACameraDevice *d, int e) { (void)c; (void)d; LOG("device error %d", e); done = 2; }

int main(int argc, char **argv)
{
    int opt;
    while ((opt = getopt(argc, argv, "c:s:r:n:k:o:HS:J:")) != -1) {
        switch (opt) {
        case 'c': CAMID = optarg; break;
        case 's': sscanf(optarg, "%dx%d", &W, &H); break;
        case 'r': ROT = atoi(optarg); break;
        case 'n': NFR = atoi(optarg); break;
        case 'k': SKIP = atoi(optarg); break;
        case 'o': OUT = optarg; break;
        case 'H': HDR = 1; break;
        case 'S': sscanf(optarg, "%dx%d", &SW, &SH); break;
        case 'J': JQ = atoi(optarg); break;
        default: fprintf(stderr, "usage: camgrab [-c id] [-s WxH] [-r 0|90|180|270] [-n N] [-k skip] [-o file] [-H] [-S WxH] [-J quality]\n"); return 2;
        }
    }
    signal(SIGPIPE, SIG_IGN);
    if (!HDR || SW < 16 || SH < 16) SW = SH = 0;
    if (!SW || JQ < 1) JQ = 0;
    if (JQ > 100) JQ = 100;
    struct sigaction sa = { .sa_handler = on_usr1 };
    sigaction(SIGUSR1, &sa, NULL);
    start_binder_pool();
    ensure_permission_service();
    fo = OUT ? fopen(OUT, "wb") : stdout;
    if (!fo) { LOG("open %s: %s", OUT, strerror(errno)); return 1; }
    buf = malloc((size_t)W * H * 3 / 2); rbuf = malloc((size_t)W * H * 3 / 2);
    if (SW) { sbuf = malloc((size_t)SW * SH * 3 / 2); srbuf = malloc((size_t)SW * SH * 3 / 2); }
    if (SW && (!sbuf || !srbuf)) { LOG("no memory for %dx%d stills", SW, SH); SW = SH = 0; }

    ACameraManager *mgr = ACameraManager_create();
    ACameraIdList *ids = NULL;
    camera_status_t st = ACameraManager_getCameraIdList(mgr, &ids);
    if (st != ACAMERA_OK || !ids || ids->numCameras < 1) { LOG("no cameras (status %d)", st); return 1; }
    const char *id = CAMID ? CAMID : NULL;
    for (int i = 0; i < ids->numCameras; i++) {
        ACameraMetadata *md = NULL;
        ACameraManager_getCameraCharacteristics(mgr, ids->cameraIds[i], &md);
        ACameraMetadata_const_entry e;
        int facing = -1, orient = -1;
        if (md && ACameraMetadata_getConstEntry(md, ACAMERA_LENS_FACING, &e) == ACAMERA_OK) facing = e.data.u8[0];
        if (md && ACameraMetadata_getConstEntry(md, ACAMERA_SENSOR_ORIENTATION, &e) == ACAMERA_OK) orient = e.data.i32[0];
        LOG("camera %s facing=%d orientation=%d", ids->cameraIds[i], facing, orient);
        if (md && ACameraMetadata_getConstEntry(md, ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS, &e) == ACAMERA_OK) {
            char line[1024]; int lp = 0;
            for (uint32_t k = 0; k + 3 < e.count && lp < 900; k += 4)
                if (e.data.i32[k] == AIMAGE_FORMAT_YUV_420_888 && !e.data.i32[k + 3])
                    lp += snprintf(line + lp, sizeof line - lp, " %dx%d", e.data.i32[k + 1], e.data.i32[k + 2]);
            LOG("  yuv sizes:%s", line);
        }
        if (!id && facing == ACAMERA_LENS_FACING_BACK) id = ids->cameraIds[i];
        if (md) ACameraMetadata_free(md);
    }
    if (!id) id = ids->cameraIds[0];

    ACameraDevice_StateCallbacks dcb = { NULL, dev_disc, dev_err };
    ACameraDevice *dev = NULL;
    st = ACameraManager_openCamera(mgr, id, &dcb, &dev);
    if (st == ACAMERA_ERROR_PERMISSION_DENIED) {
        /* cameraserver: "Callers from device user 0 are not currently allowed" until someone (system_server on
         * Android, here us) sends ICameraService.notifySystemEvent(USER_SWITCHED, [0]) (transaction 15) */
        LOG("permission denied: allowing device user 0 (service call media.camera 15)");
        system("service call media.camera 15 i32 1 i32 1 i32 0 >/dev/null 2>&1");
        usleep(300000);
        st = ACameraManager_openCamera(mgr, id, &dcb, &dev);
    }
    if (st != ACAMERA_OK) { LOG("openCamera %s failed: %d", id, st); return 1; }
    LOG("opened camera %s, %dx%d rot %d", id, W, H, ROT);

    AImageReader *rd = NULL;
    if (AImageReader_new(W, H, AIMAGE_FORMAT_YUV_420_888, 3, &rd) != AMEDIA_OK) { LOG("AImageReader_new failed"); return 1; }
    AImageReader_ImageListener il = { NULL, on_image };
    AImageReader_setImageListener(rd, &il);
    ANativeWindow *win = NULL;
    AImageReader_getWindow(rd, &win);

    ACaptureSessionOutputContainer *oc = NULL; ACaptureSessionOutput *so = NULL;
    ACaptureSessionOutputContainer_create(&oc);
    ACaptureSessionOutput_create(win, &so);
    ACaptureSessionOutputContainer_add(oc, so);
    AImageReader *srd = NULL; ANativeWindow *swin = NULL; ACaptureSessionOutput *sso = NULL;
    ACameraOutputTarget *stg = NULL; ACaptureRequest *sreq = NULL;
    AImageReader *jrd = NULL; ANativeWindow *jwin = NULL; ACaptureSessionOutput *jso = NULL; ACameraOutputTarget *jtg = NULL;
    ACaptureRequest *jreq = NULL;   /* the JPEG: its own request queued right after the YUV still's (see -J) */
    const char *jm = getenv("CAMGRAB_JPEG_MODE");
    jmode = jm && !strcmp(jm, "same") ? 2 : jm && !strcmp(jm, "next") ? 1 : 0;
    int jsep = jmode != 2;
    if (SW) {
        if (AImageReader_new(SW, SH, AIMAGE_FORMAT_YUV_420_888, 2, &srd) != AMEDIA_OK) { LOG("still reader %dx%d failed", SW, SH); SW = 0; }
        else {
            AImageReader_ImageListener sl = { NULL, on_still };
            AImageReader_setImageListener(srd, &sl);
            AImageReader_getWindow(srd, &swin);
            ACaptureSessionOutput_create(swin, &sso);
            ACaptureSessionOutputContainer_add(oc, sso);
            ACameraOutputTarget_create(swin, &stg);
            if (ACameraDevice_createCaptureRequest(dev, TEMPLATE_STILL_CAPTURE, &sreq) != ACAMERA_OK) {
                LOG("no still template, using preview");
                ACameraDevice_createCaptureRequest(dev, TEMPLATE_PREVIEW, &sreq);
            }
            ACaptureRequest_addTarget(sreq, stg);
            if (JQ && AImageReader_new(SW, SH, AIMAGE_FORMAT_JPEG, 2, &jrd) != AMEDIA_OK) { LOG("jpeg reader %dx%d failed", SW, SH); JQ = 0; jrd = NULL; }
            if (JQ) {
                AImageReader_ImageListener jl = { NULL, on_jpeg };
                AImageReader_setImageListener(jrd, &jl);
                AImageReader_getWindow(jrd, &jwin);
                ACaptureSessionOutput_create(jwin, &jso);
                ACaptureSessionOutputContainer_add(oc, jso);
                ACameraOutputTarget_create(jwin, &jtg);
                if (jsep && ACameraDevice_createCaptureRequest(dev, TEMPLATE_STILL_CAPTURE, &jreq) != ACAMERA_OK) jreq = NULL;
                ACaptureRequest *r = jreq ? jreq : sreq;
                ACaptureRequest_addTarget(r, jtg);
                uint8_t q = (uint8_t)JQ;
                int32_t o = ROT == 90 || ROT == 180 || ROT == 270 ? ROT : 0;
                ACaptureRequest_setEntry_u8(r, ACAMERA_JPEG_QUALITY, 1, &q);
                ACaptureRequest_setEntry_i32(r, ACAMERA_JPEG_ORIENTATION, 1, &o);
            }
        }
    }
    ACameraOutputTarget *tg = NULL; ACameraOutputTarget_create(win, &tg);
    ACaptureRequest *req = NULL;
    ACameraDevice_createCaptureRequest(dev, TEMPLATE_PREVIEW, &req);
    ACaptureRequest_addTarget(req, tg);
    ACameraCaptureSession_stateCallbacks scb = { 0 };
    ACameraCaptureSession *ses = NULL;
    st = ACameraDevice_createCaptureSession(dev, oc, &scb, &ses);
    if (st != ACAMERA_OK && JQ) {
        /* the HAL refused preview + YUV still + JPEG: stills without the full-size JPEG */
        LOG("createCaptureSession with a %dx%d JPEG stream failed (%d): no full-size JPEG", SW, SH, st);
        ACaptureSessionOutputContainer_remove(oc, jso);
        ACaptureRequest_removeTarget(jreq ? jreq : sreq, jtg);
        JQ = 0;
        st = ACameraDevice_createCaptureSession(dev, oc, &scb, &ses);
    }
    if (st != ACAMERA_OK && SW) {
        /* the HAL refused preview + still: drop the still stream */
        LOG("createCaptureSession with a %dx%d still stream failed (%d): preview only", SW, SH, st);
        ACaptureSessionOutputContainer_remove(oc, sso);
        SW = 0;
        st = ACameraDevice_createCaptureSession(dev, oc, &scb, &ses);
    }
    if (st != ACAMERA_OK) { LOG("createCaptureSession failed: %d", st); return 1; }
    st = ACameraCaptureSession_setRepeatingRequest(ses, NULL, 1, &req, NULL);
    if (st != ACAMERA_OK) { LOG("setRepeatingRequest failed: %d", st); return 1; }
    LOG("streaming%s%s", SW ? " (+ stills on SIGUSR1)" : "", JQ ? " (+ full-size JPEG)" : "");

    pthread_mutex_lock(&mu);
    while (!done) {
        struct timespec ts; clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_nsec += 50000000; if (ts.tv_nsec >= 1000000000) { ts.tv_nsec -= 1000000000; ts.tv_sec++; }
        pthread_cond_timedwait(&cv, &mu, &ts);
        if (getppid() == 1 && !OUT) done = 1;  /* parent died */
        if (still_req) {
            still_req = 0;
            if (SW) {
                camera_status_t cs = ACameraCaptureSession_capture(ses, NULL, 1, &sreq, NULL);
                LOG("still request (%d)", cs);
                if (JQ && jreq && jmode == 1) {   /* queued behind the YUV still */
                    cs = ACameraCaptureSession_capture(ses, NULL, 1, &jreq, NULL);
                    LOG("jpeg request (%d)", cs);
                }
            } else {
                /* no still stream: the next preview frame doubles as the still */
                LOG("still request without a still stream");
            }
        }
        if (jpeg_req) {
            jpeg_req = 0;
            if (JQ && jreq) LOG("jpeg request (%d)", ACameraCaptureSession_capture(ses, NULL, 1, &jreq, NULL));
        }
    }
    pthread_mutex_unlock(&mu);
    LOG("stop: %d frames out, %d seen, %d stills, %d jpeg", nout, nseen, nstill, njpeg);
    ACameraCaptureSession_stopRepeating(ses);
    ACameraCaptureSession_close(ses);
    ACameraDevice_close(dev);
    AImageReader_delete(rd);
    if (srd) AImageReader_delete(srd);
    if (jrd) AImageReader_delete(jrd);
    ACameraManager_deleteCameraIdList(ids);
    ACameraManager_delete(mgr);
    if (OUT) fclose(fo);
    _exit(done == 2 ? 1 : 0);
}
