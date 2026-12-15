/* bateria_cpu0.c · Umbrales por celda (ver bateria_cpu0.h e ICD 10.7). C89. */
#include <string.h>
#include "bateria_cpu0.h"
#include "eventos_cpu0.h"

static float def(float v, float d) { return v > 0.0f ? v : d; }

void bat_iniciar(ProtBateria *p) { memset(p, 0, sizeof(*p)); }

/* LiPo en reposo, % aproximado por celda (solo si no hay cuenta de carga) */
static int8_t pct_por_voltaje(float vc)
{
    static const float v[] = { 3.30f, 3.60f, 3.70f, 3.80f, 3.90f, 4.00f, 4.10f, 4.20f };
    static const float c[] = { 0.0f,  10.0f, 30.0f, 55.0f, 70.0f, 82.0f, 92.0f, 100.0f };
    int i;
    if (vc <= v[0]) return 0;
    if (vc >= v[7]) return 100;
    for (i = 1; i < 8; i++)
        if (vc < v[i]) return (int8_t)(c[i - 1] + (c[i] - c[i - 1]) * (vc - v[i - 1]) / (v[i] - v[i - 1]) + 0.5f);
    return 100;
}

int bat_tick(ProtBateria *p, EstadoUgv *u, const Bateria *nueva)
{
    Bateria *b = &u->bateria;
    const ConfigUgv *c = &u->config;
    float umbral[4], vc, cap;
    int n, accion = BAT_NADA;

    /* lo que mide la Pico (lo demás lo calcula la CPU0) */
    b->v_mv = nueva->v_mv;  b->i_ca = nueva->i_ca;  b->consumido_mah = nueva->consumido_mah;
    b->pico_seq = nueva->pico_seq;  b->pico_estado = nueva->pico_estado;
    b->sin_medida = nueva->sin_medida;  b->tick_ultima = nueva->tick_ultima;
    b->tramas_ok = nueva->tramas_ok;  b->tramas_err = nueva->tramas_err;

    if (b->sin_medida || b->v_mv == 0u) {
        b->restante_pct = -1; b->i_ca = -1;
        if (!p->avisado_sin_medida && p->inicializado) {          /* se perdió en marcha */
            ev_enviar(EVT_FS_BATERIA, SEV_AVISO, "Sin medida de bateria");
            p->avisado_sin_medida = 1u;
        }
        return BAT_NADA;                                          /* sin protección por voltaje */
    }
    p->avisado_sin_medida = 0u;

    if (!p->inicializado) {
        p->v_filt = (float)b->v_mv;
        p->inicializado = 1u;
        b->celdas = (c->celdas == 3u || c->celdas == 6u) ? c->celdas
                  : (uint8_t)(b->v_mv > BAT_6S_MV ? 6u : 3u);     /* CELDAS = 0: detectar */
    } else p->v_filt += ((float)b->v_mv - p->v_filt) * (BAT_DT / BAT_TAU);
    b->v_filtrada_mv = (uint16_t)(p->v_filt + 0.5f);
    vc = p->v_filt / 1000.0f / (float)b->celdas;

    cap = (float)(c->capacidad_mah ? c->capacidad_mah : 5000u);
    if (b->i_ca >= 0 || b->consumido_mah > 0.0f) {
        float r = 100.0f * (1.0f - b->consumido_mah / cap);
        b->restante_pct = (int8_t)(r < 0.0f ? 0 : (r > 100.0f ? 100 : r + 0.5f));
    } else b->restante_pct = pct_por_voltaje(vc);

    umbral[1] = def(c->vcelda_aviso, 3.50f);
    umbral[2] = def(c->vcelda_crit,  3.30f);
    umbral[3] = def(c->vcelda_hold,  3.20f);
    for (n = 1; n <= 3; n++) {
        if (vc < umbral[n]) { if (p->cuenta[n] < 255u) p->cuenta[n]++; }
        else p->cuenta[n] = 0u;
        if (p->cuenta[n] >= BAT_SEGUIDOS && b->estado < (uint8_t)n) {
            b->estado = (uint8_t)n;                               /* no se rearma al subir */
            if (n == 1) ev_enviar(EVT_FS_BATERIA, SEV_AVISO, "Bateria en aviso");
            else if (n == 2) {
                if (u->estado.modo == 2u) {                       /* AUTO → Home */
                    accion = BAT_A_RTL;
                    ev_enviar(EVT_FS_BATERIA, SEV_CRITICA, "Bateria critica: volviendo a Home");
                } else ev_enviar(EVT_FS_BATERIA, SEV_CRITICA, "Bateria critica");
            } else {
                accion = BAT_A_HOLD;
                ev_enviar(EVT_FS_BATERIA, SEV_CRITICA, "Bateria en proteccion: HOLD");
            }
        }
    }
    return accion;
}

float bat_factor_pwm(const EstadoUgv *u)
{
    float f;
    if (u->config.motor_vnom <= 0.0f || u->bateria.sin_medida || u->bateria.v_filtrada_mv < 3000u) return 1.0f;
    f = u->config.motor_vnom * 1000.0f / (float)u->bateria.v_filtrada_mv;
    return f > 1.0f ? 1.0f : f;          /* solo reduce: con la 3S no se sube por encima del 100 % */
}
