/* Prueba en el PC: test_lora fs bw sf sync rf < muestras.u8 ; escribe lo leido. Ver test_lora.py */
#include "../main/lora_rx.h"
#include <stdio.h>
#include <stdlib.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
static void *pide(size_t n, bool r) { (void)r; return malloc(n); }
static void da(const lora_msg_t *m, void *c) { (void)c; printf("MSG snr=%.1f pot=%.1f err=%.0f cr=%d ", m->snr_db, m->pot_db, m->err_hz, m->cr); for (int i = 0; i < m->len; i++) printf("%02x", m->d[i]); puts(""); }
int main(int n, char **a)
{
    static uint8_t b[4096]; size_t k; (void)n;
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
#endif
    lora_cfg_t c = { .fs = (uint32_t)atoi(a[1]), .bw = (uint32_t)atoi(a[2]), .sf = (uint8_t)atoi(a[3]), .sync = (uint8_t)strtol(a[4], 0, 0), .rf_hz = (uint32_t)atoi(a[5]), .cb = da, .pide = pide, .suelta = free };
    lora_rx_t *l = lora_nuevo(&c); if (!l) { puts("NO"); return 1; }
    while ((k = fread(b, 1, sizeof b, stdin)) > 1) { lora_mete(l, b, k / 2); while (lora_busca(l)) { } }
    lora_cuenta_t q; lora_cuenta(l, &q); printf("CUENTA pre=%u sinc=%u cab=%u buenas=%u malas=%u perdidas=%u\n", q.preambulos, q.sincronias, q.cabeceras, q.buenas, q.malas, q.perdidas); return 0;
}
