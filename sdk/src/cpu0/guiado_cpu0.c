/* =============================================================================
 * guiado_cpu0.c · guiado del UGV: persecución pura sobre los tramos de la misión
 * ============================================================================= */
#include <math.h>
#include "guiado_cpu0.h"
#include "eventos_cpu0.h"

#define MODO_MANUAL 0u
#define MODO_HOLD   1u
#define MODO_AUTO   2u
#define MODO_RTL    3u

#define R_TIERRA   6371000.0
#define D2R        0.017453292519943295
#define R2D        57.29577951308232
#define DT         0.01f                 /* 100 Hz */
#define FLAG_DIFERENCIAL GRIFO_UGV_CONFIG_DIFFERENTIAL   /* bandera de UGV_CONFIG_DRIVE */
#define FIX_MINIMO 3u                    /* 3D o mejor */
#define POS_VIEJA  100u                  /* ticks: 1 s sin época nueva = sin posición */

static float def(float v, float d) { return v > 0.0f ? v : d; }

/* Posición de B respecto de A en metros (norte, este), Tierra plana local: sobra para tramos
 * de cientos de metros. En double: 1e-7° ≈ 1 cm. */
static void ne(int32_t lat_a, int32_t lon_a, int32_t lat_b, int32_t lon_b, double *n, double *e)
{
    const double la = (double)lat_a * 1e-7 * D2R;
    *n = (double)(lat_b - lat_a) * 1e-7 * D2R * R_TIERRA;
    *e = (double)(lon_b - lon_a) * 1e-7 * D2R * R_TIERRA * cos(la);
}

static float rumbo_de(double n, double e)
{
    float r = (float)(atan2(e, n) * R2D);
    return r < 0.0f ? r + 360.0f : r;
}

float guia_rumbo(int32_t lat_a, int32_t lon_a, int32_t lat_b, int32_t lon_b)
{
    double n, e;
    ne(lat_a, lon_a, lat_b, lon_b, &n, &e);
    return rumbo_de(n, e);
}

float guia_distancia(int32_t lat_a, int32_t lon_a, int32_t lat_b, int32_t lon_b)
{
    double n, e;
    ne(lat_a, lon_a, lat_b, lon_b, &n, &e);
    return (float)sqrt(n * n + e * e);
}

static float envolver180(float a)
{
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static float recortar(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }

void guia_iniciar(Guia *g)
{
    g->modo_ant = 0xFFu;
    g->rtl_lat_e7 = g->rtl_lon_e7 = 0;
    g->v_ant = 0.0f;
    g->tick_pos_ok = 0;
}

/* Referencias finales: rampa de velocidad, δ, diferencial y ruedas */
static void salidas(Guia *g, EstadoUgv *u, float v_obj, float delta, float kappa, float psi_ref)
{
    const ConfigUgv *c = &u->config;
    Guiado *gd = &u->guiado;
    const float vmax = def(c->vel_max, 2.0f), radio = def(c->radio_rueda, 0.055f);
    const float batalla = def(c->batalla, 0.34f), via = def(c->via, 0.233f);
    const float subir = def(c->acel_max, 0.5f) * DT, bajar = def(c->frenado_max, 1.0f) * DT;
    float v, k = 0.0f, vl, vr, m;

    v_obj = recortar(v_obj, vmax);
    if (fabsf(v_obj) > fabsf(g->v_ant) || v_obj * g->v_ant < 0.0f)   /* acelerar (o cambiar de sentido) */
        v = g->v_ant + recortar(v_obj - g->v_ant, subir);
    else
        v = g->v_ant + recortar(v_obj - g->v_ant, bajar);
    g->v_ant = v;

    delta = recortar(delta, def(c->angulo_max, 30.0f));
    if (c->flags & FLAG_DIFERENCIAL) k = via * tanf(delta * (float)D2R) / (2.0f * batalla);
    vl = v * (1.0f + k);                       /* δ > 0 a la derecha: la izquierda es la exterior */
    vr = v * (1.0f - k);
    m = fabsf(vl) > fabsf(vr) ? fabsf(vl) : fabsf(vr);
    if (m > vmax) { vl *= vmax / m; vr *= vmax / m; }   /* mantener la proporción */

    gd->guiado_vel_ref_out = v;
    gd->guiado_ruedaL_ref_out = vl / radio;
    gd->guiado_ruedaR_ref_out = vr / radio;
    gd->guiado_kappa_ref_out = kappa;
    gd->guiado_r_ref_out = v * kappa * (float)R2D;
    gd->guiado_heading_ref_out = psi_ref;
    u->control.delta_ref = delta;
}

static uint8_t posicion_valida(const EstadoUgv *u, uint32_t tick)
{
    return (uint8_t)(u->gps.gps_fix >= FIX_MINIMO && tick - u->gps.tick_epoca <= POS_VIEJA);
}

/* Persigue el tramo A → B. Devuelve 1 si ya llegó a B (dentro del radio o pasado de largo). */
static int perseguir(Guia *g, EstadoUgv *u, int32_t la, int32_t oa, int32_t lb, int32_t ob,
                     float radio_llegada, int ultimo)
{
    const ConfigUgv *c = &u->config;
    Guiado *gd = &u->guiado;
    const int32_t lp = u->gps.latitude_e7, op = u->gps.longitude_e7;
    const float L = def(c->lookahead, 1.5f), batalla = def(c->batalla, 0.34f);
    double bn, be, pn, pe, largo, tn, te, s, xte, an, ae, falta;
    float psi, psi_ref, alfa, kappa, delta, v, dist;

    ne(la, oa, lb, ob, &bn, &be);                 /* B y P respecto de A */
    ne(la, oa, lp, op, &pn, &pe);
    largo = sqrt(bn * bn + be * be);
    dist = guia_distancia(lp, op, lb, ob);
    gd->dist_wp_m = dist;
    gd->rumbo_wp_deg = guia_rumbo(lp, op, lb, ob);
    if (largo < 0.01) { tn = 0; te = 0; s = 0; xte = 0; }
    else {
        tn = bn / largo; te = be / largo;          /* dirección del tramo */
        s = pn * tn + pe * te;                    /* avance sobre el tramo */
        xte = pn * te - pe * tn;                  /* + = a la izquierda del tramo; se guarda + derecha */
        xte = -xte;
    }
    gd->xte_m = (float)xte;
    if (dist <= radio_llegada || (largo >= 0.01 && s >= largo)) return 1;

    /* Punto objetivo: L metros por delante de la proyección, sin pasar de B */
    if (largo < 0.01 || dist <= L) { an = bn; ae = be; }
    else {
        falta = s + (double)L;
        if (falta > largo) falta = largo;
        if (falta < 0.0) falta = 0.0;
        an = tn * falta; ae = te * falta;
    }
    psi_ref = rumbo_de(an - pn, ae - pe);
    psi = u->fusion.rumbo_valido ? u->fusion.rumbo_fusionado : u->gps.cog_deg;
    alfa = (psi < 0.0f) ? 0.0f : envolver180(psi_ref - psi);   /* cog -1 = parado, sin rumbo: recto */
    kappa = 2.0f * sinf(alfa * (float)D2R) / L;    /* persecución pura */
    delta = (float)(atan(batalla * kappa) * R2D);

    v = def(c->vel_crucero, 1.0f);
    if (ultimo) {                                   /* frenar para parar dentro del radio */
        float vf = sqrtf(2.0f * def(c->frenado_max, 1.0f) * 0.5f * dist);
        if (vf < v) v = vf;
        if (v < 0.2f) v = 0.2f;
    }
    salidas(g, u, v, delta, kappa, psi_ref);
    return 0;
}

static void parar(Guia *g, EstadoUgv *u)
{
    salidas(g, u, 0.0f, 0.0f, 0.0f, u->fusion.rumbo_fusionado);
}

void guia_tick(Guia *g, EstadoUgv *u, uint32_t tick)
{
    Guiado *gd = &u->guiado;
    Mision *m = &u->mision;
    const uint8_t modo = u->estado.modo;
    const uint8_t pos = posicion_valida(u, tick);
    uint16_t k;

    if (pos) g->tick_pos_ok = tick;
    if (modo == MODO_RTL && g->modo_ant != MODO_RTL) {   /* RTL: tramo desde donde está */
        g->rtl_lat_e7 = u->gps.latitude_e7;
        g->rtl_lon_e7 = u->gps.longitude_e7;
    }
    if (modo != g->modo_ant && (modo == MODO_AUTO || modo == MODO_RTL)) g->tick_pos_ok = tick;  /* 1 s de gracia */
    g->modo_ant = modo;

    switch (modo) {
    case MODO_MANUAL: {
        const RadioControl *rc = &u->rc;
        const float vmax = def(u->config.vel_max, 2.0f);
        float acel = rc->pwm_ch[RC_CH_ACELERADOR] > 1000u ? (float)(rc->pwm_ch[RC_CH_ACELERADOR] - 1000u) / 1000.0f : 0.0f;
        float dir = rc->pwm_ch[RC_CH_DIRECCION] ? ((float)rc->pwm_ch[RC_CH_DIRECCION] - 1500.0f) / 500.0f : 0.0f;
        if (acel > 1.0f) acel = 1.0f;
        if (rc->radio_perdida) acel = 0.0f;
        gd->fuente_ref = 2u;
        g->v_ant = (float)rc->sentido * acel * vmax;   /* en manual, sin rampa: manda el piloto */
        salidas(g, u, g->v_ant, recortar(dir, 1.0f) * def(u->config.angulo_max, 30.0f), 0.0f, u->fusion.rumbo_fusionado);
        return;
    }
    case MODO_AUTO:
    case MODO_RTL:
        gd->fuente_ref = 1u;
        if (!pos) {
            parar(g, u);
            if (tick - g->tick_pos_ok > POS_VIEJA) {
                u->estado.modo = MODO_HOLD;
                ev_enviar(EVT_SIN_POSICION, SEV_CRITICA, "Sin posicion GPS: HOLD");
            }
            return;
        }
        if (modo == MODO_RTL) {
            if (m->n < 1u) { u->estado.modo = MODO_HOLD; parar(g, u); return; }
            if (perseguir(g, u, g->rtl_lat_e7, g->rtl_lon_e7, m->wp[0].lat_e7, m->wp[0].lon_e7,
                          def(m->wp[0].radio_llegada_m, def(u->config.radio_wp, 1.0f)), 1)) {
                u->estado.modo = MODO_HOLD;
                parar(g, u);
                ev_enviar(EVT_HOME_ALCANZADO, SEV_INFO, "Llegada a Home");
            }
            return;
        }
        k = gd->wp_actual;
        if (k < 1u) k = 1u;
        while (k < m->n) {
            const Waypoint *a = &m->wp[k - 1u], *b = &m->wp[k];
            if (!perseguir(g, u, a->lat_e7, a->lon_e7, b->lat_e7, b->lon_e7,
                           def(b->radio_llegada_m, def(u->config.radio_wp, 1.0f)), k + 1u == m->n)) break;
            k++;                                       /* alcanzado: la CPU1 graba "WPk alcanzado" */
        }
        gd->wp_actual = k;
        if (k >= m->n) {                               /* misión completa */
            gd->wp_actual = (uint16_t)(m->n - 1u);
            u->estado.modo = MODO_HOLD;
            parar(g, u);
            ev_enviar(EVT_MISION_COMPLETA, SEV_INFO, "Mision completa");
        }
        return;
    default:                                           /* HOLD (TUNING no pasa por aquí) */
        gd->fuente_ref = 0u;
        g->v_ant = 0.0f;
        salidas(g, u, 0.0f, 0.0f, 0.0f, u->fusion.rumbo_fusionado);
        return;
    }
}
