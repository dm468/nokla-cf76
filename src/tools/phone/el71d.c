/* el71d.c — M2-L launcher helper daemon (root, phone).  Lets the KaiOS app "EL71" start EL71 mode, which needs root
 * (stop b2g/composer, grab /dev/input, fb0).  Tiny HTTP/1.0 server on 127.0.0.1:5471 only (not reachable from the
 * network):
 *   GET /status            -> {"running":0|1,"kaios":"running|stopped","installed":0|1}
 *   GET /start?t=TOKEN     -> runs "sh DIR/el71.sh start" detached (after 0.7 s, so the reply reaches the app before
 *                             KaiOS is stopped), replies {"ok":1} ; wrong/missing token -> 403
 *   GET /stop?t=TOKEN      -> "sh DIR/el71.sh stop" detached (only useful from adb/curl: while EL71 runs KaiOS is down)
 * TOKEN = contents of DIR/token (random, written by tools/el71-phone.sh install and baked into the app), so a web page
 * in the KaiOS browser cannot start EL71 by itself.  All replies carry Access-Control-Allow-Origin: *.
 *   el71d [-d DIR] [-p PORT] [-f]   DIR default /data/local/el71n, PORT 5471, -f = stay in the foreground
 * Started at boot by the updater-daemon hook (README-phone.md) and by el71-phone.sh install; single instance (bind
 * fails if one runs already -> exit 0).  Log: DIR/el71d.log.
 * Build: arm-linux-gnueabihf-gcc -O2 -static -o el71d el71d.c (runner/Makefile target `el71d`). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdarg.h>
#include <sys/time.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <time.h>
#include <dirent.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <netinet/in.h>
#include <arpa/inet.h>

static const char *dir = "/data/local/el71n";
static char token[128];

static void logf_(const char *fmt, ...)
{
    char p[256];
    snprintf(p, sizeof p, "%s/el71d.log", dir);
    FILE *f = fopen(p, "a");
    if (!f) return;
    time_t t = time(NULL);
    char ts[32];
    strftime(ts, sizeof ts, "%Y-%m-%d %H:%M:%S", localtime(&t));
    fprintf(f, "%s ", ts);
    va_list ap;
    va_start(ap, fmt);
    vfprintf(f, fmt, ap);
    va_end(ap);
    fputc('\n', f);
    fclose(f);
}

static void load_token(void)
{
    char p[256];
    snprintf(p, sizeof p, "%s/token", dir);
    token[0] = 0;
    FILE *f = fopen(p, "r");
    if (!f) return;
    if (!fgets(token, sizeof token, f)) token[0] = 0;
    fclose(f);
    token[strcspn(token, "\r\n \t")] = 0;
}

static int runner_running(void)
{
    DIR *d = opendir("/proc");
    if (!d) return 0;
    struct dirent *de;
    int found = 0;
    while (!found && (de = readdir(d))) {
        if (de->d_name[0] < '0' || de->d_name[0] > '9') continue;
        char p[64], comm[32] = "";
        snprintf(p, sizeof p, "/proc/%.20s/comm", de->d_name);
        int fd = open(p, O_RDONLY | O_CLOEXEC);
        if (fd < 0) continue;
        ssize_t n = read(fd, comm, sizeof comm - 1);
        close(fd);
        if (n > 0) { comm[n] = 0; comm[strcspn(comm, "\n")] = 0; found = !strcmp(comm, "el71run"); }
    }
    closedir(d);
    return found;
}

static const char *kaios_state(void)
{
    /* property service: cheapest is the shell, but this is only called on /status */
    static char buf[32];
    FILE *p = popen("getprop init.svc.b2g", "r");
    buf[0] = 0;
    if (p) { if (!fgets(buf, sizeof buf, p)) buf[0] = 0; pclose(p); }
    buf[strcspn(buf, "\r\n")] = 0;
    return buf[0] ? buf : "?";
}

static void spawn_el71(const char *verb)
{
    pid_t pid = fork();
    if (pid < 0) { logf_("fork: %s", strerror(errno)); return; }
    if (pid > 0) return;                    /* SIGCHLD is ignored: no zombie */
    setsid();
    pid = fork();                           /* grandchild: not a child of the daemon any more */
    if (pid != 0) _exit(0);
    usleep(700000);
    char script[256], logp[256];
    snprintf(script, sizeof script, "%s/el71.sh", dir);
    snprintf(logp, sizeof logp, "%.200s/el71d-%.8s.log", dir, verb);
    int fd = open(logp, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    int nul = open("/dev/null", O_RDONLY);
    if (nul >= 0) dup2(nul, 0);
    if (fd >= 0) { dup2(fd, 1); dup2(fd, 2); }
    signal(SIGCHLD, SIG_DFL);
    signal(SIGPIPE, SIG_DFL);
    execl("/system/bin/sh", "sh", script, verb, (char *)NULL);
    _exit(127);
}

static void reply(int c, int code, const char *body)
{
    char h[512];
    int n = snprintf(h, sizeof h, "HTTP/1.0 %d %s\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\n"
                     "Cache-Control: no-store\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n",
                     code, code == 200 ? "OK" : code == 403 ? "Forbidden" : "Not Found", strlen(body));
    if (write(c, h, n) < 0 || write(c, body, strlen(body)) < 0) { /* client gone */ }
}

static int token_ok(const char *q)
{
    load_token();
    if (!token[0]) return 0;
    const char *t = q ? strstr(q, "t=") : NULL;
    if (!t) return 0;
    t += 2;
    size_t n = strcspn(t, "& ");
    return n == strlen(token) && !memcmp(t, token, n);
}

static void handle(int c)
{
    char req[1024];
    size_t got = 0;
    struct timeval tv = { 2, 0 };
    setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    while (got < sizeof req - 1) {
        ssize_t k = read(c, req + got, sizeof req - 1 - got);
        if (k <= 0) break;
        got += k;
        req[got] = 0;
        if (strstr(req, "\r\n\r\n") || strstr(req, "\n\n")) break;
    }
    req[got] = 0;
    char method[8] = "", path[512] = "";
    if (sscanf(req, "%7s %511s", method, path) != 2) return;
    if (!strcmp(method, "OPTIONS")) { reply(c, 200, "{}"); return; }
    char *q = strchr(path, '?');
    if (q) *q++ = 0;
    char body[256];
    char sp[256];
    snprintf(sp, sizeof sp, "%s/el71.sh", dir);
    int installed = access(sp, R_OK) == 0;
    if (!strcmp(path, "/status")) {
        snprintf(body, sizeof body, "{\"running\":%d,\"kaios\":\"%s\",\"installed\":%d}", runner_running(), kaios_state(),
                 installed);
        reply(c, 200, body);
    } else if (!strcmp(path, "/start") || !strcmp(path, "/stop")) {
        if (!token_ok(q)) { logf_("%s: bad token", path); reply(c, 403, "{\"ok\":0,\"error\":\"token\"}"); return; }
        if (!installed) { reply(c, 200, "{\"ok\":0,\"error\":\"not installed\"}"); return; }
        int run = runner_running();
        if (!strcmp(path, "/start") && run) { reply(c, 200, "{\"ok\":1,\"already\":1}"); return; }
        logf_("%s requested", path);
        reply(c, 200, "{\"ok\":1}");
        shutdown(c, SHUT_WR);
        spawn_el71(path + 1);
    } else reply(c, 404, "{\"error\":\"not found\"}");
}

int main(int argc, char **argv)
{
    int port = 5471, fg = 0, o;
    while ((o = getopt(argc, argv, "d:p:f")) != -1) {
        if (o == 'd') dir = optarg;
        else if (o == 'p') port = atoi(optarg);
        else if (o == 'f') fg = 1;
        else { fprintf(stderr, "usage: el71d [-d DIR] [-p PORT] [-f]\n"); return 2; }
    }
    int s = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(port) };
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(s, (struct sockaddr *)&a, sizeof a) < 0) {
        fprintf(stderr, "el71d: 127.0.0.1:%d: %s (already running?)\n", port, strerror(errno));
        return errno == EADDRINUSE ? 0 : 1;
    }
    if (listen(s, 4) < 0) { perror("listen"); return 1; }
    FILE *f;
    signal(SIGCHLD, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);
    signal(SIGHUP, SIG_IGN);
    if (!fg) {
        /* the parent leaves only after the child has its own session: adbd kills the process group of a
         * finished "adb shell" (seen once: el71d gone right after el71-phone.sh install) */
        int pfd[2];
        if (pipe(pfd)) return 1;
        pid_t p = fork();
        if (p < 0) return 1;
        if (p > 0) { char b; close(pfd[1]); if (read(pfd[0], &b, 1) < 0) { } return 0; }
        setsid();
        close(pfd[0]);
        if (write(pfd[1], "1", 1) < 0) { }
        close(pfd[1]);
        int nul = open("/dev/null", O_RDWR);
        if (nul >= 0) { dup2(nul, 0); dup2(nul, 1); dup2(nul, 2); }
    }
    /* leave the memory cgroup of the starting service (/dev/memcg/apps/uid_0/pid_N of adbd or updater-daemon):
     * init kills every process of that cgroup when the service restarts, and adbd restarts whenever b2g starts
     * (USB gadget reset) -> el71d started from "adb shell" died after the first EL71 session */
    f = fopen("/dev/memcg/cgroup.procs", "w");
    if (f) { fprintf(f, "%d\n", getpid()); fclose(f); }
    /* the low-memory killer must not pick this tiny daemon while EL71 runs */
    f = fopen("/proc/self/oom_score_adj", "w");
    if (f) { fputs("-500", f); fclose(f); }
    logf_("el71d pid %d listening on 127.0.0.1:%d, dir %s", getpid(), port, dir);
    for (;;) {
        int c = accept4(s, NULL, NULL, SOCK_CLOEXEC);
        if (c < 0) { if (errno == EINTR) continue; logf_("accept: %s", strerror(errno)); sleep(1); continue; }
        handle(c);
        close(c);
    }
}
