/* gps_nmea.c · Lector NMEA del M9N / ZED-F9P (ver gps_nmea.h e ICD 10.1). C89. */
#include <string.h>
#include "gps_nmea.h"

#define MAX_CAMPOS 22

void gps_iniciar(GpsRx *r)
{
    memset((void *)r, 0, sizeof(*r));
    r->hora_cs = -1;
    r->hora_publicada = -1;
    r->ep.gps_fix = 1u;               /* 1 = sin fix (MAVLink GPS_FIX_TYPE_NO_FIX) */
}

void gps_byte_isr(GpsRx *r, uint8_t b, uint32_t tick)
{
    uint32_t sig = (r->esc + 1u) & (GPS_ANILLO - 1u);
    if (sig == r->lec) { r->desbordes++; return; }          /* lleno: se pierde el byte */
    if (b == (uint8_t)'$') {
        uint32_t ts = (r->t_esc + 1u) & (GPS_ANILLO_TICK - 1u);
        if (ts != r->t_lec) { r->ticks[r->t_esc] = tick; r->t_esc = ts; }
    }
    r->anillo[r->esc] = b;
    r->esc = sig;
}

/* ---------------- números ---------------- */
static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* Decimal "123.4567" → entero escalado por 10^dec (redondeando por truncado). -1 si roto. */
static int num_fijo(const char *s, int dec, long long *out)
{
    long long v = 0; int d = -1, neg = 0, dig = 0;
    if (*s == '-') { neg = 1; s++; }
    for (; *s; s++) {
        if (*s == '.') { if (d >= 0) return -1; d = 0; continue; }
        if (*s < '0' || *s > '9') return -1;
        if (d >= 0) { if (d >= dec) continue; d++; }
        v = v * 10 + (*s - '0'); dig++;
    }
    if (!dig) return -1;
    if (d < 0) d = 0;
    for (; d < dec; d++) v *= 10;
    *out = neg ? -v : v;
    return 0;
}

static int num_f(const char *s, float *f)
{
    long long v;
    if (!*s || num_fijo(s, 4, &v) != 0) return -1;
    *f = (float)v / 10000.0f;
    return 0;
}

/* "ddmm.mmmmm" / "dddmm.mmmmm" + hemisferio → grados × 1e7, sin float (ICD 10.1). */
static int coord_e7(const char *s, const char *hem, int grados_dig, int32_t *out)
{
    long long v, gr, min_e7;
    int i;
    if (!*s || !*hem) return -1;
    for (i = 0; i < grados_dig + 2; i++) if (s[i] < '0' || s[i] > '9') return -1;
    gr = 0; for (i = 0; i < grados_dig; i++) gr = gr * 10 + (s[i] - '0');
    if (num_fijo(s + grados_dig, 7, &min_e7) != 0) return -1;   /* minutos × 1e7 */
    if (min_e7 >= 600000000LL) return -1;
    v = gr * 10000000LL + (min_e7 + 30) / 60;
    if (*hem == 'S' || *hem == 'W') v = -v;
    else if (*hem != 'N' && *hem != 'E') return -1;
    if (v > 1800000000LL || v < -1800000000LL) return -1;
    *out = (int32_t)v;
    return 0;
}

/* "hhmmss.ss" → centésimas desde las 00:00 */
static int hora_cs(const char *s, int32_t *cs)
{
    long long v;
    int h, m;
    int i;
    for (i = 0; i < 6; i++) if (s[i] < '0' || s[i] > '9') return -1;
    h = (s[0] - '0') * 10 + (s[1] - '0');
    m = (s[2] - '0') * 10 + (s[3] - '0');
    if (num_fijo(s + 4, 2, &v) != 0) return -1;
    if (h > 23 || m > 59 || v >= 6100) return -1;
    *cs = (int32_t)((h * 3600L + m * 60L) * 100L + v);
    return 0;
}

/* Días desde 1970-01-01 (algoritmo de H. Hinnant, válido para el calendario gregoriano). */
static long dias_civil(int y, unsigned m, unsigned d)
{
    long era; unsigned yoe, doy, doe;
    y -= (m <= 2u);
    era = (y >= 0 ? y : y - 399) / 400;
    yoe = (unsigned)(y - era * 400);
    doy = (153u * (m + (m > 2u ? (unsigned)-3 : 9u)) + 2u) / 5u + d - 1u;
    doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    return era * 146097L + (long)doe - 719468L;
}

/* ---------------- época ---------------- */
static void calcular_fix(GpsRx *r, Gps *g)
{
    switch (r->gga_calidad) {
    case 0:  g->gps_fix = 1u; break;                              /* sin fix */
    case 2:  g->gps_fix = 4u; break;                              /* SBAS / DGPS */
    case 4:  g->gps_fix = 6u; break;                              /* RTK fixed */
    case 5:  g->gps_fix = 5u; break;                              /* RTK float */
    case 1:  g->gps_fix = (r->gsa_modo == 2u) ? 2u : 3u; break;   /* autónomo: 2D o 3D (GSA) */
    default: g->gps_fix = 1u; break;                              /* 6 estima (dead reckoning): no vale */
    }
    if (r->tiene & 2u && !r->rmc_valido) g->gps_fix = 1u;         /* RMC 'V' = dato no válido */
}

static void nueva_epoca(GpsRx *r, int32_t hcs, uint32_t tick)
{
    r->hora_cs = hcs;
    r->tiene = 0u;
    r->tick_epoca = tick;
    r->rmc_valido = 0u;
    r->p_cog_valido = 0u;
    /* se conserva lo que no cambia en cada frase (fecha, h_acc) del parcial anterior */
}

static void publicar(GpsRx *r)
{
    Gps *g = &r->p;
    calcular_fix(r, g);
    g->tick_epoca = r->tick_epoca;
    if (g->anio_gps >= 2000u) {
        long dias = dias_civil((int)g->anio_gps, g->mes_gps, g->dia_gps);
        g->utc_us = ((unsigned long long)dias * 86400ULL +
                     (unsigned long long)(r->hora_cs / 100)) * 1000000ULL +
                    (unsigned long long)(r->hora_cs % 100) * 10000ULL;
    } else g->utc_us = 0u;
    g->epoca_nueva = 1u;
    r->ep = *g;
    r->cog_valido = r->p_cog_valido;
    r->hora_publicada = r->hora_cs;
    r->epocas++;
    r->nueva = 1u;
}

/* Al llegar una frase con hora: si es otra hora, empieza época nueva. */
static void con_hora(GpsRx *r, const char *campo, uint32_t tick, int32_t *hcs)
{
    if (hora_cs(campo, hcs) != 0) { *hcs = -1; return; }
    if (*hcs != r->hora_cs) nueva_epoca(r, *hcs, tick);
}

/* ---------------- frases ---------------- */
static void f_gga(GpsRx *r, char **c, int n, uint32_t tick)
{
    Gps *g = &r->p;
    int32_t hcs, lat, lon;
    float f;
    if (n < 10) { r->frases_err++; return; }
    con_hora(r, c[1], tick, &hcs);
    if (hcs < 0) return;                                     /* sin hora todavía (arranque frío) */
    r->gga_calidad = (uint8_t)(*c[6] ? (*c[6] - '0') : 0);
    if (r->gga_calidad > 9u) r->gga_calidad = 0u;
    g->satelites = 0u;
    if (*c[7]) { long long s; if (num_fijo(c[7], 0, &s) == 0 && s >= 0 && s < 100) g->satelites = (uint8_t)s; }
    if (r->gga_calidad != 0u && coord_e7(c[2], c[3], 2, &lat) == 0 && coord_e7(c[4], c[5], 3, &lon) == 0) {
        g->latitude_e7 = lat; g->longitude_e7 = lon;
    } else r->gga_calidad = 0u;                              /* sin posición: sin fix */
    if (num_f(c[8], &f) == 0) g->hdop_x100 = (uint16_t)(f * 100.0f + 0.5f); else g->hdop_x100 = 9999u;
    if (num_f(c[9], &f) == 0) g->altitude_m = f;
    g->hora_gps = (uint8_t)(hcs / 360000L);
    g->min_gps  = (uint8_t)((hcs / 6000L) % 60L);
    g->seg_gps  = (float)(hcs % 6000L) / 100.0f;
    r->tiene |= 1u;
    if (r->tiene == 3u) publicar(r);
}

static void f_rmc(GpsRx *r, char **c, int n, uint32_t tick)
{
    Gps *g = &r->p;
    int32_t hcs;
    float f;
    if (n < 10) { r->frases_err++; return; }
    con_hora(r, c[1], tick, &hcs);
    if (hcs < 0) return;
    r->rmc_valido = (uint8_t)(*c[2] == 'A');
    g->vel_suelo_ms = (num_f(c[7], &f) == 0) ? f * 0.514444f : 0.0f;   /* nudos → m/s */
    if (num_f(c[8], &f) == 0) { g->cog_deg = f; r->p_cog_valido = 1u; }
    else r->p_cog_valido = 0u;                                         /* parado: vacío */
    if (strlen(c[9]) == 6u) {                                          /* ddmmyy */
        const char *d = c[9];
        g->dia_gps  = (uint8_t)((d[0] - '0') * 10 + (d[1] - '0'));
        g->mes_gps  = (uint8_t)((d[2] - '0') * 10 + (d[3] - '0'));
        g->anio_gps = (uint16_t)(2000 + (d[4] - '0') * 10 + (d[5] - '0'));
    }
    r->tiene |= 2u;
    if (r->tiene == 3u) publicar(r);
}

static void f_gst(GpsRx *r, char **c, int n)
{
    int32_t hcs;
    float slat, slon, salt;
    if (n < 9) { r->frases_err++; return; }
    if (hora_cs(c[1], &hcs) != 0) return;
    if (num_f(c[6], &slat) != 0 || num_f(c[7], &slon) != 0) return;
    {   /* √(σlat² + σlon²) sin libm: una iteración de Newton basta para cm */
        float s2 = slat * slat + slon * slon, x = slat + slon;
        if (x > 0.0f) { x = 0.5f * (x + s2 / x); x = 0.5f * (x + s2 / x); }
        r->p.h_acc_m = x;
    }
    if (num_f(c[8], &salt) == 0) r->p.v_acc_m = salt;
    if (hcs == r->hora_publicada) {                         /* completa la época ya publicada */
        r->ep.h_acc_m = r->p.h_acc_m;
        r->ep.v_acc_m = r->p.v_acc_m;
    }
}

static void f_gsa(GpsRx *r, char **c, int n)
{
    float f;
    if (n < 18) { r->frases_err++; return; }
    if (*c[2] >= '1' && *c[2] <= '3') r->gsa_modo = (uint8_t)(*c[2] - '0');
    if (num_f(c[17], &f) == 0) r->vdop_x100 = (uint16_t)(f * 100.0f + 0.5f);
}

int gps_frase(GpsRx *r, const char *s, uint32_t tick)
{
    char buf[GPS_LINEA_MAX + 1];
    char *c[MAX_CAMPOS];
    const char *ast;
    uint8_t x = 0;
    int n = 0, a, b;
    size_t len;
    char *p;

    ast = strchr(s, '*');
    if (ast == NULL || (size_t)(ast - s) > GPS_LINEA_MAX) { r->frases_err++; return 0; }
    for (p = (char *)s; p < ast; p++) x ^= (uint8_t)*p;
    a = hexval(ast[1]); b = (a >= 0) ? hexval(ast[2]) : -1;
    if (b < 0 || (uint8_t)(a * 16 + b) != x) { r->frases_err++; return 0; }
    r->frases_ok++;
    r->tick_ultima_ok = tick;

    len = (size_t)(ast - s);
    memcpy(buf, s, len); buf[len] = '\0';
    c[n++] = buf;
    for (p = buf; *p && n < MAX_CAMPOS; p++) if (*p == ',') { *p = '\0'; c[n++] = p + 1; }
    if (strlen(c[0]) != 5u) return 1;                       /* "GNGGA": talker (2) + frase (3) */
    if      (!strcmp(c[0] + 2, "GGA")) f_gga(r, c, n, tick);
    else if (!strcmp(c[0] + 2, "RMC")) f_rmc(r, c, n, tick);
    else if (!strcmp(c[0] + 2, "GST")) f_gst(r, c, n);
    else if (!strcmp(c[0] + 2, "GSA")) f_gsa(r, c, n);
    return 1;
}

int gps_procesar(GpsRx *r)
{
    uint32_t antes = r->epocas;
    while (r->lec != r->esc) {
        char ch = (char)r->anillo[r->lec];
        r->lec = (r->lec + 1u) & (GPS_ANILLO - 1u);
        if (ch == '$') {
            if (r->en_frase) r->frases_err++;               /* la anterior se cortó */
            r->en_frase = 1u; r->n = 0u;
            if (r->t_lec != r->t_esc) { r->tick_frase = r->ticks[r->t_lec];
                                        r->t_lec = (r->t_lec + 1u) & (GPS_ANILLO_TICK - 1u); }
            continue;
        }
        if (!r->en_frase) continue;
        if (ch == '\r' || ch == '\n') {
            r->linea[r->n] = '\0';
            r->en_frase = 0u;
            if (r->n) gps_frase(r, r->linea, r->tick_frase);
            continue;
        }
        if (r->n >= GPS_LINEA_MAX) { r->en_frase = 0u; r->frases_err++; continue; }
        r->linea[r->n++] = ch;
    }
    return (int)(r->epocas - antes);
}

void gps_copiar(const GpsRx *r, Gps *g)
{
    *g = r->ep;
    if (!r->cog_valido) g->cog_deg = -1.0f;                 /* -1 = sin rumbo (parado) */
}

uint16_t gps_cog_cdeg(const Gps *g)
{
    if (g->cog_deg < 0.0f) return 65535u;
    return (uint16_t)(g->cog_deg * 100.0f + 0.5f) % 36000u;
}
