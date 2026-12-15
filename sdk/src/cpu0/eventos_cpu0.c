/* =============================================================================
 * eventos_cpu0.c · eventos de la CPU0, failsafes y pruebas de sintonización
 * ============================================================================= */
#include <string.h>
#include "eventos_cpu0.h"
#include "memoria_compartida.h"
#include "amp_config.h"

#define MODO_MANUAL 0u
#define MODO_HOLD   1u
#define MODO_AUTO   2u
#define MODO_TUNING 4u

#define RADIO_RUEDA_DEF 0.055f
#define FS_ENLACE_DEF   200u      /* ticks: FSDATALINK = 2 s */
#define FS_RC_DEF       100u      /* ticks: FSRC = 1 s */
#define PERIODO_DEF      20u      /* ticks entre consignas si aún no se pudo medir (5 Hz) */

/* ---------------- STATUSTEXT "E<código> <texto>" ---------------- */
void ev_enviar(uint8_t codigo, uint8_t severidad, const char *texto)
{
    char t[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN];
    mavlink_message_t msg;
    uint32_t k = 0;
    char d[3];
    int n = 0;

    memset(t, 0, sizeof(t));
    t[k++] = 'E';
    do { d[n++] = (char)('0' + codigo % 10u); codigo = (uint8_t)(codigo / 10u); } while (codigo && n < 3);
    while (n) t[k++] = d[--n];
    t[k++] = ' ';
    while (*texto && k < sizeof(t) && k < 44u) {          /* "E17 " + 40 caracteres */
        char c = *texto++;
        if (c == ',' || c == '*' || (unsigned char)c < 32u || (unsigned char)c > 126u) c = ' ';
        t[k++] = c;
    }
    mavlink_msg_statustext_pack(UGV_SYSID, UGV_COMPID, &msg, severidad, t, 0, 0);
    ev_responder(&msg);                /* la CPU1 lo envía a GRIFO y lo graba como $GUEVT */
}

void ev_responder(const mavlink_message_t *msg)
{
    McMensaje r;
    if (msg->len > MC_PAYLOAD) return;
    r.msgid = msg->msgid; r.len = msg->len; r.sysid = 0; r.compid = 0; r.reservado = 0;
    memcpy(r.payload, _MAV_PAYLOAD(msg), msg->len);
    mc_resp_poner(&r);
}

static uint32_t segundos_a_ticks(float s, uint32_t def)
{
    return s > 0.0f ? (uint32_t)(s * 100.0f + 0.5f) : def;
}

/* ---------------- failsafes ---------------- */
void failsafes_vigilar(Failsafes *f, EstadoUgv *u, uint32_t hb_gcs_tick)
{
    const uint32_t tick = u->estado.tick;
    const uint32_t t_enlace = segundos_a_ticks(u->config.fs_datalink, FS_ENLACE_DEF);
    const uint32_t t_rc = segundos_a_ticks(u->config.fs_rc, FS_RC_DEF);
    uint8_t sin_enlace, sin_radio;

    /* Enlace: sin HEARTBEAT de GRIFO durante FSDATALINK */
    sin_enlace = (uint8_t)(tick - hb_gcs_tick > t_enlace);
    if (sin_enlace && !f->enlace) {
        if (u->estado.modo == MODO_AUTO || u->estado.modo == MODO_TUNING) {
            u->estado.modo = MODO_HOLD;
            ev_enviar(EVT_FS_ENLACE, SEV_CRITICA, "Failsafe de enlace: HOLD");
        } else {
            ev_enviar(EVT_FS_ENLACE, SEV_AVISO, "Sin enlace con GRIFO");
        }
    } else if (!sin_enlace && f->enlace) {
        ev_enviar(EVT_FS_ENLACE, SEV_INFO, "Enlace recuperado");
    }
    if (sin_enlace && (u->estado.modo == MODO_AUTO || u->estado.modo == MODO_TUNING))
        u->estado.modo = MODO_HOLD;    /* tampoco se puede volver a AUTO mientras dure */
    f->enlace = sin_enlace;

    /* Radio: rc.radio_perdida durante FSRC */
    if (!u->rc.radio_perdida) f->radio_desde = 0;
    else if (f->radio_desde == 0) f->radio_desde = tick ? tick : 1u;
    sin_radio = (uint8_t)(f->radio_desde != 0 && tick - f->radio_desde >= t_rc);
    if (sin_radio && !f->radio) {
        if (u->estado.modo == MODO_MANUAL || u->estado.modo == MODO_TUNING) {
            u->estado.modo = MODO_HOLD;
            ev_enviar(EVT_FS_RADIO, SEV_CRITICA, "Failsafe de radio: HOLD");
        } else if (u->estado.modo == MODO_AUTO) {
            ev_enviar(EVT_FS_RADIO, SEV_AVISO, "Radio perdida: sigue la mision");
        } else {
            ev_enviar(EVT_FS_RADIO, SEV_AVISO, "Radio perdida");
        }
    } else if (!sin_radio && f->radio) {
        ev_enviar(EVT_FS_RADIO, SEV_INFO, "Radio recuperada");
    }
    if (sin_radio && (u->estado.modo == MODO_MANUAL || u->estado.modo == MODO_TUNING))
        u->estado.modo = MODO_HOLD;
    f->radio = sin_radio;
}

/* ---------------- pruebas de sintonización ---------------- */
void prueba_iniciar(Prueba *p)
{
    memset(p, 0, sizeof(*p));
    p->periodo = PERIODO_DEF;
    p->lazo = GRIFO_TUNING_LOOP_NONE;
    p->estado = GRIFO_TUNING_STATE_IDLE;
}

static void prueba_terminar(Prueba *p, EstadoUgv *u, uint8_t estado)
{
    p->estado = estado;
    p->test_id = 0;
    p->lazo = GRIFO_TUNING_LOOP_NONE;
    u->estado.test_id = 0;             /* la CPU1 lo ve y graba "Fin de prueba" */
}

uint8_t prueba_consigna(Prueba *p, EstadoUgv *u, const mavlink_grifo_tuning_setpoint_t *sp, uint32_t tick)
{
    if (sp->loop == GRIFO_TUNING_LOOP_NONE) {          /* fin del bypass (también la PARADA) */
        prueba_terminar(p, u, GRIFO_TUNING_STATE_IDLE);
        return GRIFO_TUNING_STATE_IDLE;
    }
    if (u->estado.modo != MODO_TUNING || u->estado.bloqueo_ganancias != GRIFO_GAIN_LOCK_STATE_UNLOCKED ||
        sp->test_id == 0u || sp->loop > GRIFO_TUNING_LOOP_UGV_STEERING) {
        if (p->rechazada_id != sp->test_id) {          /* una sola vez por prueba (llegan a 5 Hz) */
            p->rechazada_id = sp->test_id;
            ev_enviar(EVT_CONSIGNA_RECHAZADA, SEV_AVISO,
                      u->estado.modo != MODO_TUNING ? "Consigna rechazada: no esta en TUNING"
                      : u->estado.bloqueo_ganancias != GRIFO_GAIN_LOCK_STATE_UNLOCKED
                        ? "Consigna rechazada: ganancias bloqueadas" : "Consigna rechazada: lazo no valido");
        }
        if (p->test_id == 0u) { p->estado = GRIFO_TUNING_STATE_REJECTED; p->ultimo_id = sp->test_id; }  /* no tapa una prueba en curso */
        return GRIFO_TUNING_STATE_REJECTED;
    }
    if (sp->test_id != p->test_id) {                   /* prueba nueva */
        p->periodo = PERIODO_DEF;
        p->psi_inicio = u->fusion.rumbo_fusionado;
    } else if (tick - p->tick_ultima >= 5u && tick - p->tick_ultima <= 150u) {
        p->periodo = tick - p->tick_ultima;            /* mide la tasa real: 20 a 5 Hz, 100 a 1 Hz */
    }
    p->test_id = sp->test_id;
    p->seq = sp->seq;
    p->lazo = sp->loop;
    p->referencia = sp->reference;
    p->aux = sp->aux;
    p->tick_ultima = tick;
    p->estado = GRIFO_TUNING_STATE_ACTIVE;
    p->ultimo_id = sp->test_id;
    u->estado.test_id = sp->test_id;
    return GRIFO_TUNING_STATE_ACTIVE;
}

void prueba_vigilar(Prueba *p, EstadoUgv *u, uint32_t tick)
{
    if (p->test_id == 0u) { u->estado.test_id = 0; return; }
    if (u->estado.modo != MODO_TUNING) {               /* la radio, un failsafe o GRIFO salió de TUNING */
        prueba_terminar(p, u, (u->estado.modo == MODO_MANUAL || u->rc.radio_perdida)
                              ? GRIFO_TUNING_STATE_STOPPED_RC : GRIFO_TUNING_STATE_IDLE);
        return;
    }
    if (tick - p->tick_ultima > 3u * p->periodo) {     /* watchdog: 3 periodos sin consigna */
        ev_enviar(EVT_WATCHDOG_PRUEBA, SEV_CRITICA, "Watchdog de prueba: HOLD");
        u->estado.modo = MODO_HOLD;
        prueba_terminar(p, u, GRIFO_TUNING_STATE_STOPPED_WATCHDOG);
    }
}

static float recortar(float x, float lim)
{
    if (lim <= 0.0f) return x;
    return x > lim ? lim : (x < -lim ? -lim : x);
}

int prueba_aplicar(const Prueba *p, EstadoUgv *u)
{
    Guiado *g = &u->guiado;
    const ConfigUgv *c = &u->config;
    const float radio = c->radio_rueda > 0.0f ? c->radio_rueda : RADIO_RUEDA_DEF;
    float v, h;

    if (p->test_id == 0u || u->estado.modo != MODO_TUNING) return 0;
    g->fuente_ref = 3u;                                /* GRIFO_REF_SOURCE: sintonización */
    g->guiado_kappa_ref_out = 0.0f;
    switch (p->lazo) {
    case GRIFO_TUNING_LOOP_UGV_WHEEL_LEFT:
    case GRIFO_TUNING_LOOP_UGV_WHEEL_RIGHT:
    case GRIFO_TUNING_LOOP_UGV_SPEED:
        v = recortar(p->referencia, c->vel_max);
        g->guiado_ruedaL_ref_out = p->lazo == GRIFO_TUNING_LOOP_UGV_WHEEL_RIGHT ? 0.0f : v / radio;
        g->guiado_ruedaR_ref_out = p->lazo == GRIFO_TUNING_LOOP_UGV_WHEEL_LEFT  ? 0.0f : v / radio;
        g->guiado_vel_ref_out = p->lazo == GRIFO_TUNING_LOOP_UGV_SPEED ? v : v * 0.5f;
        u->control.delta_ref = 0.0f;                   /* dirección recta (servo al centro + BIAS) */
        break;
    case GRIFO_TUNING_LOOP_UGV_STEERING:
        v = recortar(p->aux, c->vel_max);              /* avance durante la prueba */
        g->guiado_vel_ref_out = v;
        g->guiado_ruedaL_ref_out = g->guiado_ruedaR_ref_out = v / radio;
        if (u->ganancias.dir_variable == 0u) {         /* rumbo, relativo al de inicio */
            h = p->psi_inicio + p->referencia;
            while (h >= 360.0f) h -= 360.0f;
            while (h < 0.0f) h += 360.0f;
            g->guiado_heading_ref_out = h;
        } else if (u->ganancias.dir_variable == 1u) {  /* guiñada */
            g->guiado_r_ref_out = p->referencia;
        } else {                                       /* ángulo de ruedas */
            u->control.delta_ref = recortar(p->referencia, c->angulo_max);
        }
        break;
    default:
        return 0;
    }
    return 1;
}

/* Diferencia de ángulos en -180..180 */
static float dif_angulo(float a, float b)
{
    float d = a - b;
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

void prueba_estado(const Prueba *p, EstadoUgv *u)
{
    Sintonizacion *s = &u->sint;
    const float radio = u->config.radio_rueda > 0.0f ? u->config.radio_rueda : RADIO_RUEDA_DEF;
    const float vl = u->motores.wl * radio, vr = u->motores.wr * radio;

    s->test_id = p->ultimo_id;
    s->seq = p->seq;
    s->lazo = p->lazo;
    s->estado = p->estado;
    if (p->test_id == 0u) {            /* sin prueba: se conserva lo último (GRIFO ve dónde paró) */
        return;
    }
    switch (p->lazo) {
    case GRIFO_TUNING_LOOP_UGV_WHEEL_LEFT:
        s->referencia = u->guiado.guiado_ruedaL_ref_out * radio;
        s->medida = s->medida2 = vl;
        s->salida = s->salida2 = u->control.control_ruedaL_pwm_out;
        break;
    case GRIFO_TUNING_LOOP_UGV_WHEEL_RIGHT:
        s->referencia = u->guiado.guiado_ruedaR_ref_out * radio;
        s->medida = s->medida2 = vr;
        s->salida = s->salida2 = u->control.control_ruedaR_pwm_out;
        break;
    case GRIFO_TUNING_LOOP_UGV_SPEED:
        s->referencia = u->guiado.guiado_vel_ref_out;
        s->medida = vl;                                /* GRIFO dibuja las dos ruedas */
        s->medida2 = vr;
        s->salida = u->control.control_ruedaL_pwm_out;
        s->salida2 = u->control.control_ruedaR_pwm_out;
        break;
    case GRIFO_TUNING_LOOP_UGV_STEERING:
        if (u->ganancias.dir_variable == 0u) {         /* rumbo relativo al de inicio, como la consigna */
            s->referencia = dif_angulo(u->guiado.guiado_heading_ref_out, p->psi_inicio);
            s->medida = dif_angulo(u->fusion.rumbo_fusionado, p->psi_inicio);
        } else if (u->ganancias.dir_variable == 1u) {
            s->referencia = u->guiado.guiado_r_ref_out;
            s->medida = u->imu.r_dps;
        } else {
            s->referencia = u->control.delta_ref;
            s->medida = u->control.delta_estimado;
        }
        s->medida2 = s->medida;
        s->salida = s->salida2 = u->control.delta_ref;  /* grados de rueda pedidos al servo */
        break;
    default:
        break;
    }
}
