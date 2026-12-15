/* Prueba en el PC:  gcc -std=gnu89 -I../src/comun test_bateria_pico.c ../src/comun/bateria_pico.c -o t && ./t */
#include <stdio.h>
#include <string.h>
#include "bateria_pico.h"
static int err = 0;
#define CHK(c,m) do { if (!(c)) { printf("FALLO: %s\n", m); err++; } } while (0)
static void trama(char *out, const char *cuerpo)
{
    unsigned x = 0; const char *p;
    for (p = cuerpo; *p; p++) x ^= (unsigned char)*p;
    sprintf(out, "$%s*%02X\r\n", cuerpo, x);
}
static int enviar(BatRx *r, const char *s, unsigned t)
{
    int n = 0;
    while (*s) n += bat_byte(r, (uint8_t)*s++, t);
    return n;
}
int main(void)
{
    BatRx r; char b[64];
    bat_iniciar(&r);
    trama(b, "BAT,10,12480,3520,812,0");
    CHK(enviar(&r, "basura", 1) == 0, "ignora basura");
    CHK(enviar(&r, b, 5) == 1, "trama válida");
    CHK(r.mv == 12480 && r.ma == 3520 && r.mah == 812 && r.seq == 10 && r.tick == 5, "campos");
    trama(b, "BAT,11,12470,-150,813,0");
    CHK(enviar(&r, b, 6) == 1 && r.ma == -150, "corriente negativa");
    b[8] ^= 1;
    CHK(enviar(&r, b, 7) == 0, "checksum malo se rechaza");
    trama(b, "BAT,14,12460,3500,815,2");
    enviar(&r, b, 8);
    CHK(r.perdidas == 2 && r.estado == 2, "detecta 2 perdidas y el estado");
    trama(b, "BAT,0,12450,3400,3,0");
    enviar(&r, b, 9);
    CHK(r.reinicios == 1 && r.mah_total == 818, "reinicio de la Pico conserva los mAh (815 + 3)");
    printf("ok=%u err=%u perdidas=%u reinicios=%u mAh=%ld\n", r.tramas_ok, r.tramas_err, r.perdidas,
           r.reinicios, (long)r.mah_total);
    printf(err ? "RESULTADO: %d FALLOS\n" : "RESULTADO: TODO CORRECTO\n", err);
    return err;
}
