/* Prueba en el PC: test_deco cual < muestras.u8 (250 kS/s). Ver test_deco.py */
#include "../main/sdr_deco.h"
#include <stdio.h>
#include <stdlib.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
static void da(int c, const uint8_t *d, int n, float e) { printf("MSG %d %.0f ", c, e); for (int i = 0; i < n; i++) printf("%02x", d[i]); puts(""); }
int main(int n, char **a)
{
    static uint8_t b[4096]; size_t k; (void)n;
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
#endif
    deco_pon(atoi(a[1]), da); while ((k = fread(b, 1, sizeof b, stdin)) > 1) deco_mete(b, k / 2); return 0;
}
