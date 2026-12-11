/* tests/test_crashdump.c — crash memory dump (src/crashdump.c): gzip encoder round trip through our inflate,
 * dump stream layout (header, runs, zero/unreadable pages left out), md5. */
#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/mman.h>
#include "test.h"
#include "crashdump.h"
#include "rsvc.h"
#include "rsvc_proto.h"

static uint8_t *read_all(int fd, size_t *n)
{
    off_t sz = lseek(fd, 0, SEEK_END);
    uint8_t *b = malloc((size_t)sz);
    *n = (size_t)pread(fd, b, (size_t)sz, 0);
    return b;
}

static int memfd(void) { return (int)memfd_create("cdtest", MFD_CLOEXEC); }

TEST(crashdump_gzip_roundtrip)
{
    /* mixed data: zero runs, repeats, pseudo-random, > one 1 MB chunk so the window slides */
    size_t n = (3u << 20) + 12345;
    uint8_t *src = malloc(n);
    uint32_t x = 12345;
    for (size_t i = 0; i < n; i++) {
        if ((i >> 16) % 3 == 0) src[i] = 0;
        else if ((i >> 16) % 3 == 1) src[i] = (uint8_t)("EL71 crash dump "[i % 16]);
        else { x = x * 1103515245u + 12345u; src[i] = (uint8_t)(x >> 16); }
    }
    int fd = memfd();
    CHECK(fd >= 0);
    gz_enc_t *g = gz_open(fd);
    CHECK(g != NULL);
    for (size_t k = 0; k < n; k += 7777) CHECK_EQ(gz_put(g, src + k, n - k < 7777 ? n - k : 7777), 0);
    uint64_t out = 0;
    CHECK_EQ(gz_close(g, &out), 0);
    size_t zl;
    uint8_t *z = read_all(fd, &zl);
    CHECK_EQ(zl, out);
    CHECK(zl < n / 2);
    uint8_t *dec = malloc(n + 16);
    uint32_t dl = 0, used = 0;
    CHECK_EQ(rsvc_inflate(z, (uint32_t)zl, dec, (uint32_t)n + 16, RSVC_INFLATE_GZIP, &dl, &used), 0);
    CHECK_EQ(dl, n);
    CHECK(!memcmp(dec, src, n));
    /* gzip trailer: CRC-32 and size */
    uint32_t crc = z[zl - 8] | z[zl - 7] << 8 | z[zl - 6] << 16 | (uint32_t)z[zl - 5] << 24;
    CHECK_EQ(crc, cd_crc32(0, src, n));
    CHECK_EQ(cd_crc32(0, "123456789", 9), 0xCBF43926u);
    free(src); free(z); free(dec);
    close(fd);
}

TEST(crashdump_layout)
{
    /* region A: 4 pages host buffer, page 1 all zero; region B: 2 pages */
    static uint8_t a[4 * 4096] __attribute__((aligned(4096))), b[2 * 4096] __attribute__((aligned(4096)));
    memset(a, 0x11, sizeof a);
    memset(a + 4096, 0, 4096);
    for (unsigned i = 0; i < sizeof b; i++) b[i] = (uint8_t)i;
    cd_region_t rg[2] = { { "ra", 0x00080000u, sizeof a, a }, { "rb", 0xA8000000u, sizeof b, b } };
    int fd = memfd();
    uint64_t raw = 0, gz = 0;
    CHECK_EQ(crashdump_write_fd(fd, rg, 2, "time: 1\nreason: test\n", &raw, &gz), 0);
    size_t zl;
    uint8_t *z = read_all(fd, &zl);
    CHECK_EQ(zl, gz);
    uint8_t *d = malloc(raw + 16);
    uint32_t dl = 0, used = 0;
    CHECK_EQ(rsvc_inflate(z, (uint32_t)zl, d, (uint32_t)raw + 16, RSVC_INFLATE_GZIP, &dl, &used), 0);
    CHECK_EQ(dl, raw);
    CHECK(!memcmp(d, "EL71RAM 1\ntime: 1\nreason: test\n", 31));
    /* runs: ra 00080000+1000, ra 00082000+2000, rb a8000000+2000; data at 4 KB aligned offsets */
    const char *r1 = strstr((char *)d, "run ra 00080000 00001000 ");
    const char *r2 = strstr((char *)d, "run ra 00082000 00002000 ");
    const char *r3 = strstr((char *)d, "run rb a8000000 00002000 ");
    CHECK(r1 && r2 && r3 && strstr((char *)d, "\nend\n"));
    if (r1 && r2 && r3) {
        unsigned long o1 = strtoul(r1 + 25, NULL, 16), o2 = strtoul(r2 + 25, NULL, 16), o3 = strtoul(r3 + 25, NULL, 16);
        CHECK_EQ(o1 % 4096, 0);
        CHECK_EQ(o2, o1 + 0x1000);
        CHECK_EQ(o3, o2 + 0x2000);
        CHECK_EQ(raw, o3 + 0x2000);
        CHECK(!memcmp(d + o1, a, 4096));
        CHECK(!memcmp(d + o2, a + 8192, 8192));
        CHECK(!memcmp(d + o3, b, sizeof b));
    }
    free(z); free(d);
    close(fd);
}

TEST(crashdump_partial)
{
    /* stopped before the first page: valid gzip with the full header (all runs listed) and no data */
    static uint8_t a[2 * 4096] __attribute__((aligned(4096)));
    memset(a, 0x22, sizeof a);
    cd_region_t rg[1] = { { "ra", 0x00080000u, sizeof a, a } };
    int fd = memfd();
    uint64_t raw = 0, gz = 0;
    crashdump_set_abort(1);
    CHECK_EQ(crashdump_write_fd(fd, rg, 1, "time: 2\n", &raw, &gz), 0);
    crashdump_set_abort(0);
    CHECK(crashdump_was_partial());
    size_t zl;
    uint8_t *z = read_all(fd, &zl);
    uint8_t *d = malloc(raw + 16);
    uint32_t dl = 0, used = 0;
    CHECK_EQ(rsvc_inflate(z, (uint32_t)zl, d, (uint32_t)raw + 16, RSVC_INFLATE_GZIP, &dl, &used), 0);
    CHECK_EQ(dl, raw);
    CHECK_EQ(raw, 4096);                                /* header page only */
    CHECK(strstr((char *)d, "run ra 00080000 00002000 ") != NULL);
    /* and a normal one again afterwards */
    int fd2 = memfd();
    CHECK_EQ(crashdump_write_fd(fd2, rg, 1, "time: 3\n", &raw, &gz), 0);
    CHECK(!crashdump_was_partial());
    CHECK_EQ(raw, 4096 + sizeof a);
    free(z); free(d);
    close(fd); close(fd2);
}

TEST(crashdump_md5)
{
    int fd = memfd();
    CHECK_EQ(write(fd, "abc", 3), 3);
    char path[64], m[33];
    snprintf(path, sizeof path, "/proc/self/fd/%d", fd);
    cd_md5_file(path, m);
    CHECK(!strcmp(m, "900150983cd24fb0d6963f7d28e17f72"));
    /* > one read buffer (64 KB) */
    static uint8_t big[200000];
    for (unsigned i = 0; i < sizeof big; i++) big[i] = (uint8_t)(i * 7);
    CHECK_EQ(ftruncate(fd, 0), 0);
    CHECK_EQ(pwrite(fd, big, sizeof big, 0), (ssize_t)sizeof big);
    cd_md5_file(path, m);
    CHECK(!strcmp(m, "0dc70e7e16bbf09a7fd2ced0d7b72376"));
    close(fd);
}
