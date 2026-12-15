/* Prueba en el PC del lector NMEA (comun/gps_nmea.c):
 *   gcc -std=gnu89 -Wall -Wextra -Wno-address-of-packed-member -I../src/comun -I../../mavlink \
 *       test_gps_nmea.c ../src/comun/gps_nmea.c -o t && ./t
 * Pasa las frases byte a byte por gps_byte_isr(), como haría la interrupción de la UART. */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "gps_nmea.h"

EstadoUgv g_ugv;
static int err = 0;
#define CHK(c, m) do { if (!(c)) { printf("FALLO: %s\n", m); err++; } } while (0)

/* Pone '$', el checksum y CR LF a una frase sin ellos */
static void frase(char *o, const char *cuerpo)
{
    unsigned char x = 0; const char *p;
    for (p = cuerpo; *p; p++) x ^= (unsigned char)*p;
    sprintf(o, "$%s*%02X\r\n", cuerpo, x);
}
static void enviar(GpsRx *r, const char *s, unsigned tick)
{
    while (*s) gps_byte_isr(r, (uint8_t)*s++, tick);
}
static void env(GpsRx *r, const char *cuerpo, unsigned tick)
{
    char b[200]; frase(b, cuerpo); enviar(r, b, tick);
}

int main(void)
{
    GpsRx r; Gps g; int n; char b[200];

    gps_iniciar(&r);

    /* 1) Arranque en frío: hora, sin posición → época con fix 1 */
    env(&r, "GNRMC,202314.00,V,,,,,,,151226,,,N,V", 100);
    env(&r, "GNGGA,202314.00,,,,,0,00,99.99,,,,,,", 101);
    n = gps_procesar(&r);
    CHK(n == 1 && r.ep.gps_fix == 1u, "arranque en frío: época sin fix");

    /* 2) Época buena: RMC, GGA, 4 GSA, GST (orden de u-blox) + GSV que se ignora */
    env(&r, "GNRMC,202314.20,A,0441.86600,N,07416.11600,W,1.944,87.30,151226,,,A,V", 120);
    env(&r, "GPGSV,3,1,11,02,45,123,40,05,30,210,38,12,60,045,44,15,10,300,30,1", 121);
    env(&r, "GNGGA,202314.20,0441.86600,N,07416.11600,W,1,12,0.78,2573.4,M,7.1,M,,", 122);
    env(&r, "GNGSA,A,3,02,05,12,15,,,,,,,,,1.35,0.78,1.10,1", 123);
    env(&r, "GNGSA,A,3,65,71,,,,,,,,,,,1.35,0.78,1.10,2", 123);
    n = gps_procesar(&r);
    CHK(n == 1, "época GGA + RMC publicada");
    gps_copiar(&r, &g);
    printf("lat=%ld lon=%ld alt=%.1f fix=%u sats=%u hdop=%u v=%.3f m/s cog=%.2f utc_us=%llu tick=%u\n",
           (long)g.latitude_e7, (long)g.longitude_e7, g.altitude_m, g.gps_fix, g.satelites, g.hdop_x100,
           g.vel_suelo_ms, g.cog_deg, (unsigned long long)g.utc_us, (unsigned)g.tick_epoca);
    CHK(g.latitude_e7 == 46977667L, "lat 4°41.866' N = 4.6977667");
    CHK(g.longitude_e7 == -742686000L, "lon 74°16.116' W = -74.2686");
    CHK(g.gps_fix == 3u && g.satelites == 12u && g.hdop_x100 == 78u, "fix 3D, 12 sat, HDOP 0.78");
    CHK(abs((int)(g.vel_suelo_ms * 1000.0f) - 1000) <= 1, "1.944 nudos = 1.000 m/s");
    CHK(abs((int)(g.cog_deg * 100.0f) - 8730) <= 1 && gps_cog_cdeg(&g) == 8730u, "cog 87.30°");
    CHK(g.hora_gps == 20u && g.min_gps == 23u && abs((int)(g.seg_gps * 100.0f) - 1420) <= 1, "hora 20:23:14.20");
    CHK(g.dia_gps == 15u && g.mes_gps == 12u && g.anio_gps == 2026u, "fecha 15/12/2026");
    CHK(g.utc_us == 1797366194200000ULL, "utc_us de 2026-12-15 20:23:14.20");
    CHK(g.tick_epoca == 120u, "tick del '$' de la primera frase (RMC)");
    CHK(r.vdop_x100 == 110u, "VDOP 1.10 de la GSA");

    /* 3) La GST llega después y completa h_acc / v_acc de la época publicada */
    env(&r, "GNGST,202314.20,12,0.30,0.20,45.0,0.30,0.40,0.80", 124);
    n = gps_procesar(&r);
    gps_copiar(&r, &g);
    CHK(n == 0 && abs((int)(g.h_acc_m * 100.0f) - 50) <= 1 && abs((int)(g.v_acc_m * 100.0f) - 80) <= 1,
        "GST: h_acc = √(0.3² + 0.4²) = 0.50 m, v_acc 0.80 m");

    /* 4) Checksum malo, frase cortada y basura: se cuentan y no rompen nada */
    {
        unsigned ok0 = r.frases_ok, er0 = r.frases_err;
        frase(b, "GNGGA,202314.40,0441.86700,N,07416.11600,W,1,12,0.78,2573.4,M,7.1,M,,");
        b[20] ^= 1; enviar(&r, b, 140);                               /* un bit cambiado */
        enviar(&r, "$GNRMC,202314.40,A,0441.86", 141);                /* cortada por el siguiente '$' */
        enviar(&r, "x\x01garbage\r\n", 141);
        env(&r, "GNRMC,202314.40,A,0441.86700,N,07416.11600,W,0.000,,151226,,,A,V", 142);
        n = gps_procesar(&r);
        CHK(n == 0, "sin GGA válida no hay época nueva");
        CHK(r.frases_err == er0 + 2u && r.frases_ok == ok0 + 1u, "cuenta 2 errores y 1 frase buena");
        env(&r, "GNGGA,202314.40,0441.86700,N,07416.11600,W,1,12,0.78,2573.4,M,7.1,M,,", 143);
        n = gps_procesar(&r);
        gps_copiar(&r, &g);
        CHK(n == 1 && g.latitude_e7 == 46977833L, "se recupera: época 14.40 con la lat nueva");
        CHK(g.cog_deg < 0.0f && gps_cog_cdeg(&g) == 65535u, "parado: cog vacío → -1 / 65535");
        CHK(g.tick_epoca == 142u, "tick de la RMC válida de 14.40");
    }

    /* 5) RTK fixed (calidad 4) → fix 6; RMC 'V' → fix 1 */
    env(&r, "GNRMC,202314.60,A,0441.86700,N,07416.11600,W,0.5,10.0,151226,,,R,V", 160);
    env(&r, "GNGGA,202314.60,0441.86700,N,07416.11600,W,4,15,0.50,2573.4,M,7.1,M,1.0,0000", 161);
    gps_procesar(&r); CHK(r.ep.gps_fix == 6u, "GGA calidad 4 = RTK fixed (6)");
    env(&r, "GNRMC,202314.80,V,0441.86700,N,07416.11600,W,0.5,10.0,151226,,,N,V", 180);
    env(&r, "GNGGA,202314.80,0441.86700,N,07416.11600,W,1,05,2.50,2573.4,M,7.1,M,,", 181);
    gps_procesar(&r); CHK(r.ep.gps_fix == 1u, "RMC 'V' = sin fix");

    /* 6) 2D por la GSA y hemisferio sur/este */
    env(&r, "GNGSA,A,2,02,05,12,,,,,,,,,,2.0,1.5,1.3,1", 199);
    env(&r, "GNRMC,202315.00,A,3351.12345,S,15112.54321,E,0.0,,151226,,,A,V", 200);
    env(&r, "GNGGA,202315.00,3351.12345,S,15112.54321,E,1,04,1.50,30.0,M,20.0,M,,", 201);
    gps_procesar(&r); gps_copiar(&r, &g);
    CHK(g.gps_fix == 2u, "GSA modo 2 → fix 2D");
    CHK(g.latitude_e7 == -338520575L && g.longitude_e7 == 1512090535L, "S y E con signo");

    /* 7) Ráfaga: 3 épocas (600 ms) sin procesar entre medias: caben en el anillo de 1024 B.
     *    En la Zynq se procesa cada 10 ms (~115 B), así que sobra margen. */
    {
        int i; unsigned e0 = r.epocas;
        for (i = 0; i < 3; i++) {
            char c1[120], c2[120];
            sprintf(c1, "GNRMC,2023%02d.%02d,A,0441.86600,N,07416.11600,W,1.944,87.30,151226,,,A,V", 16, i * 20);
            sprintf(c2, "GNGGA,2023%02d.%02d,0441.86600,N,07416.11600,W,1,12,0.78,2573.4,M,7.1,M,,", 16, i * 20);
            env(&r, c1, 300 + i * 20); env(&r, c2, 301 + i * 20);
            env(&r, "GNGSA,A,3,02,05,12,15,,,,,,,,,1.35,0.78,1.10,1", 302 + i * 20);
            env(&r, "GNGST,000000.00,12,0.30,0.20,45.0,0.30,0.40,0.80", 303 + i * 20);
        }
        n = gps_procesar(&r);
        CHK(n == 3 && r.epocas == e0 + 3u && r.desbordes == 0u, "3 épocas seguidas sin perder bytes");
        CHK(r.ep.tick_epoca == 340u, "la última con su tick");
    }

    /* 8) Anillo desbordado (bucle bloqueado ~1 s): cuenta los bytes perdidos y se recupera */
    {
        int i; unsigned er0;
        for (i = 0; i < 8; i++)
            env(&r, "GNGSA,A,3,02,05,12,15,,,,,,,,,1.35,0.78,1.10,1", 400);
        for (i = 0; i < 10; i++)
            env(&r, "GNGGA,202317.00,0441.86600,N,07416.11600,W,1,12,0.78,2573.4,M,7.1,M,,", 401);
        CHK(r.desbordes > 0u, "cuenta los bytes perdidos");
        er0 = r.frases_err;
        gps_procesar(&r);
        CHK(r.frases_err >= er0, "las frases rotas por el desborde se cuentan como error");
        env(&r, "GNRMC,202317.20,A,0441.86600,N,07416.11600,W,1.944,87.30,151226,,,A,V", 420);
        env(&r, "GNGGA,202317.20,0441.86600,N,07416.11600,W,1,12,0.78,2573.4,M,7.1,M,,", 421);
        n = gps_procesar(&r);
        CHK(n == 1 && r.ep.tick_epoca == 420u, "se recupera tras el desborde");
    }

    printf("frases ok %u · con error %u · épocas %u\n", (unsigned)r.frases_ok, (unsigned)r.frases_err, (unsigned)r.epocas);
    printf(err ? "HAY %d FALLOS\n" : "TODO CORRECTO\n", err);
    return err != 0;
}
