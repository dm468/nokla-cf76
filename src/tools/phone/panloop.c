/* panloop.c (test helper for scn/fbflicker.sh; build: arm-linux-gnueabihf-gcc -O2 -static -o panloop panloop.c, push to /data/local/tmp/el71flk/panloop) —
 * panloop SECONDS HZ: second fd on fb0 (panel stays on: runner holds it), FBIOPAN_DISPLAY yoffset 0 at HZ =
 * the SPI load of an animating EL71 screen (the frame in fb0 memory is the runner's own: nothing visible changes) */
#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <sys/ioctl.h>
#include <linux/fb.h>
int main(int c, char **v)
{
    int sec = c > 1 ? atoi(v[1]) : 60, hz = c > 2 ? atoi(v[2]) : 10, fd = open("/dev/graphics/fb0", O_RDWR), n = 0, e = 0;
    struct fb_var_screeninfo var;
    if (fd < 0 || ioctl(fd, FBIOGET_VSCREENINFO, &var)) { perror("fb0"); return 1; }
    time_t end = time(NULL) + sec;
    while (time(NULL) < end) {
        var.xoffset = var.yoffset = 0; var.activate = FB_ACTIVATE_VBL;
        if (ioctl(fd, FBIOPAN_DISPLAY, &var)) e++; else n++;
        usleep(1000000 / hz);
    }
    printf("panloop: %d pans, %d errors\n", n, e);
    return 0;
}
