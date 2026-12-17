/* origen_cpu0.c — Origen WP0 de la tierra plana (ver origen_cpu0.h e ICD 4.2b) */
#include <string.h>
#include "origen_cpu0.h"

void origen_iniciar(OrigenAcum *a, Origen *o)
{
    memset(a, 0, sizeof(*a));
    memset(o, 0, sizeof(*o));
}

uint8_t origen_epoca_valida(const Gps *g)
{
    if (g->gps_fix < 3u) return 0;
    if (g->satelites < ORIGEN_MIN_SAT) return 0;
    if (g->hdop_x100 == 0u || g->hdop_x100 > ORIGEN_MAX_HDOP) return 0;
    if (g->latitude_e7 == 0 && g->longitude_e7 == 0) return 0;
    return 1;
}

uint8_t origen_epoca(OrigenAcum *a, Origen *o, const Gps *g, uint8_t fuente, uint32_t tick)
{
    if (o->valido) return 0;                   /* ya fijado: no cambia hasta reiniciar */
    if (!origen_epoca_valida(g)) { a->n = 0; return 0; }
    if (a->n == 0u) {
        a->lat0 = g->latitude_e7;  a->lon0 = g->longitude_e7;
        a->suma_lat = 0;  a->suma_lon = 0;  a->suma_alt = 0.0f;
    }
    a->suma_lat += (int64_t)g->latitude_e7  - a->lat0;
    a->suma_lon += (int64_t)g->longitude_e7 - a->lon0;
    a->suma_alt += g->altitude_m;
    a->n++;
    if (a->n < ORIGEN_EPOCAS) return 0;

    o->lat_e7 = a->lat0 + (int32_t)(a->suma_lat / (int64_t)a->n);
    o->lon_e7 = a->lon0 + (int32_t)(a->suma_lon / (int64_t)a->n);
    o->alt_m  = a->suma_alt / (float)a->n;
    o->fuente = fuente;
    o->tick   = tick;
    o->utc_us = g->utc_us;
    o->valido = 1;
    return 1;
}

/* Grados·1e7 → "-74.0817123" sin printf (bare-metal) */
static uint32_t grados(int32_t v, char *t, uint32_t k, uint32_t n)
{
    char d[12];
    uint32_t u, i = 0, j;
    if (v < 0) { if (k < n) t[k++] = '-'; u = (uint32_t)(-(int64_t)v); } else u = (uint32_t)v;
    for (j = 0; j < 7u; j++) { d[i++] = (char)('0' + u % 10u); u /= 10u; }
    d[i++] = '.';
    do { d[i++] = (char)('0' + u % 10u); u /= 10u; } while (u);
    while (i && k < n) t[k++] = d[--i];
    return k;
}

void origen_texto(const Origen *o, char *t, uint32_t n)
{
    static const char ini[] = "Origen WP0 ";
    uint32_t k = 0;
    const char *p = ini;
    if (n == 0u) return;
    n--;                                       /* sitio para el '\0' */
    while (*p && k < n) t[k++] = *p++;
    k = grados(o->lat_e7, t, k, n);
    if (k < n) t[k++] = ' ';
    k = grados(o->lon_e7, t, k, n);
    t[k] = '\0';
}
