/* bateria_pico.c · ver bateria_pico.h (C89) */
#include <string.h>
#include "bateria_pico.h"

void bat_iniciar(BatRx *r)
{
    memset(r, 0, sizeof(*r));
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* Lee un entero con signo desde *p hasta ',' o '*'. Devuelve 0 si bien. */
static int entero(const char **p, int32_t *v)
{
    int32_t x = 0;
    int neg = 0, dig = 0;
    if (**p == '-') { neg = 1; (*p)++; }
    while (**p >= '0' && **p <= '9') { x = x * 10 + (**p - '0'); (*p)++; dig++; }
    if (!dig || dig > 9) return -1;
    if (**p == ',') (*p)++;
    else if (**p != '*') return -1;
    *v = neg ? -x : x;
    return 0;
}

/* linea = "BAT,...*hh" (sin '$') */
static int analizar(BatRx *r)
{
    const char *p = r->linea;
    const char *ast = strchr(r->linea, '*');
    uint8_t x = 0;
    int h1, h2;
    int32_t seq, mv, ma, mah, est;

    if (ast == NULL || (uint8_t)(ast - r->linea) + 3u > r->n) return -1;
    for (p = r->linea; p < ast; p++) x ^= (uint8_t)*p;
    h1 = hexval(ast[1]); h2 = hexval(ast[2]);
    if (h1 < 0 || h2 < 0 || x != (uint8_t)(h1 * 16 + h2)) return -1;

    p = r->linea;
    if (strncmp(p, "BAT,", 4) != 0) return -1;
    p += 4;
    if (entero(&p, &seq) || entero(&p, &mv) || entero(&p, &ma) ||
        entero(&p, &mah) || entero(&p, &est) || p != ast) return -1;
    if (seq < 0 || seq > 65535 || mv < 0 || est < 0 || est > 255) return -1;

    /* pérdidas y reinicios de la Pico */
    if (r->tiene_seq) {
        uint16_t esperado = (uint16_t)(r->seq + 1u);
        if ((uint16_t)seq == esperado) { /* bien */ }
        else if (seq < 3 && r->seq > 3) { r->reinicios++; r->mah_base += r->mah; }
        else r->perdidas += (uint16_t)((uint16_t)seq - esperado);
    }
    r->tiene_seq = 1;
    r->seq = (uint16_t)seq; r->mv = mv; r->ma = ma; r->mah = mah;
    r->estado = (uint8_t)est;
    r->mah_total = r->mah_base + mah;
    r->tick = r->tick_dolar;
    return 0;
}

int bat_byte(BatRx *r, uint8_t c, uint32_t tick)
{
    if (c == '$') {                             /* empieza una trama (aunque la anterior no acabara) */
        if (r->dentro) r->tramas_err++;
        r->dentro = 1; r->n = 0; r->tick_dolar = tick;
        return 0;
    }
    if (!r->dentro) return 0;
    if (c == '\r' || c == '\n') {
        r->dentro = 0;
        r->linea[r->n] = '\0';
        if (analizar(r) == 0) { r->tramas_ok++; r->nueva = 1; return 1; }
        r->tramas_err++;
        return 0;
    }
    if (r->n >= BAT_LINEA_MAX - 1u) {           /* demasiado larga: basura */
        r->dentro = 0; r->tramas_err++;
        return 0;
    }
    r->linea[r->n++] = (char)c;
    return 0;
}
