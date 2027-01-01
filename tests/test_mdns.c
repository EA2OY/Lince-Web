/* SPDX-License-Identifier: GPL-3.0-only — ¿reconoce las preguntas por lince.local? gcc tests/test_mdns.c -o t && ./t */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#define MDNS_NAME "\x05lince\x05local"
/* copia de link_sys.c */
static bool mdns_asks_us(const uint8_t *q, int n)
{
    static const char NAME[] = MDNS_NAME;
    if (n < 12 || (q[2] & 0x80)) return false;
    int qd = q[4] << 8 | q[5], i = 12;
    while (qd-- > 0 && i < n) {
        int k = 0;
        bool same = true;
        while (i < n && q[i]) {
            if (q[i] >= 0xC0) return false;
            for (int m = q[i] + 1; m > 0 && i < n; m--, i++, k++)
                if (k >= (int)sizeof(NAME) - 1 || tolower(q[i]) != NAME[k]) same = false;
        }
        if (i + 5 > n) return false;
        int type = q[i + 1] << 8 | q[i + 2];
        i += 5;
        if (same && k == (int)sizeof(NAME) - 1 && (type == 1 || type == 255)) return true;
    }
    return false;
}


static int hz(uint8_t *b, const char *name, int type, int resp)
{
    memset(b, 0, 12); b[2] = resp ? 0x84 : 0; b[5] = 1; int k = 12;
    for (const char *p = name; *p;) { const char *e = strchr(p, '.'); int l = e ? (int)(e - p) : (int)strlen(p); b[k++] = (uint8_t)l; memcpy(b + k, p, (size_t)l); k += l; p += l + (e != NULL); }
    b[k++] = 0; b[k++] = 0; b[k++] = (uint8_t)type; b[k++] = 0x80; b[k++] = 1;
    return k;
}
int main(void)
{
    uint8_t b[256]; int mal = 0;
#define T(c, q) do { if (!(c)) { mal++; printf("MAL: %s\n", q); } } while (0)
    T(mdns_asks_us(b, hz(b, "lince.local", 1, 0)), "lince.local A");
    T(mdns_asks_us(b, hz(b, "LINCE.Local", 255, 0)), "mayúsculas, ANY");
    T(!mdns_asks_us(b, hz(b, "lince.local", 28, 0)), "AAAA no");
    T(!mdns_asks_us(b, hz(b, "lince.local", 1, 1)), "una respuesta no");
    T(!mdns_asks_us(b, hz(b, "lince.localx", 1, 0)), "más largo no");
    T(!mdns_asks_us(b, hz(b, "linc.local", 1, 0)), "más corto no");
    T(!mdns_asks_us(b, hz(b, "otro.local", 1, 0)), "otro no");
    int n = hz(b, "lince.local", 1, 0);
    for (int i = 0; i < n; i++) T(!mdns_asks_us(b, i), "cortada no");
    unsigned r = 7; for (int i = 0; i < 2000000; i++) { int l = (int)((r = r * 1103515245u + 12345u) >> 16) % 256; for (int k = 0; k < 24; k++) b[(r = r * 1103515245u + 12345u) >> 16 & 255] = (uint8_t)(r >> 24); (void)mdns_asks_us(b, l); }
    puts(mal ? "HAY FALLOS" : "TODO BIEN"); return mal;
}
