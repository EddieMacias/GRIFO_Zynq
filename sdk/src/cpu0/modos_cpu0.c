/* =============================================================================
 * modos_cpu0.c · FSM de modo de la CPU0 (interruptor CH5 y comandos de GRIFO)
 * ============================================================================= */
#include "modos_cpu0.h"
#include "eventos_cpu0.h"

#define MODO_MANUAL 0u
#define MODO_HOLD   1u
#define MODO_AUTO   2u
#define MODO_RTL    3u
#define MODO_TUNING 4u

#define RES_ACEPTADO  0u   /* MAV_RESULT_ACCEPTED */
#define RES_DENEGADO  2u   /* MAV_RESULT_DENIED */
#define RES_NO_SOPORT 3u   /* MAV_RESULT_UNSUPPORTED */

#define CMD_SET_MODE  176u
#define CMD_ARMAR     400u
#define CMD_RTL        20u
#define CMD_MISION    300u

#define UMBRAL_BAJO  1200u
#define UMBRAL_ALTO  1700u
#define HISTERESIS     50u

void fsm_iniciar(FsmModo *f)
{
    f->pos_modo = POS_CENTRO;
    f->pos_sentido = POS_CENTRO;
    f->inicializado = 0;
}

/* Interruptor de 3 posiciones con histéresis: para salir de abajo hay que pasar de 1250 µs,
 * para salir de arriba hay que bajar de 1650 µs. 0 µs (sin pulso) deja la posición anterior. */
static uint8_t tres_posiciones(uint16_t us, uint8_t ant)
{
    if (us == 0u) return ant;
    if (ant == POS_ABAJO && us < UMBRAL_BAJO + HISTERESIS) return POS_ABAJO;
    if (ant == POS_ARRIBA && us > UMBRAL_ALTO - HISTERESIS) return POS_ARRIBA;
    if (us < UMBRAL_BAJO) return POS_ABAJO;
    if (us > UMBRAL_ALTO) return POS_ARRIBA;
    return POS_CENTRO;
}

static void rechazar(const char *motivo)
{
    ev_enviar(EVT_MODO_RECHAZADO, SEV_AVISO, motivo);
}

/* ¿Se puede entrar en este modo? Devuelve NULL si sí, o el motivo si no. */
static const char *motivo_no(const FsmModo *f, const EstadoUgv *u, uint8_t modo, uint8_t sin_enlace)
{
    if (modo == MODO_HOLD) return 0;
    if (modo == MODO_MANUAL) return "MANUAL solo con el interruptor";
    if (f->pos_modo != POS_ARRIBA) return "Interruptor de modo no esta arriba";
    if (u->rc.radio_perdida && modo == MODO_TUNING) return "Radio perdida";
    if (sin_enlace) return "Sin enlace con GRIFO";
    if (!u->estado.armado) return "Vehiculo desarmado";
    switch (modo) {
    case MODO_AUTO:
        if (u->bateria.sin_medida) return "Sin medida de bateria";
        if (u->bateria.estado >= 1u) return "Bateria baja";
        if (u->estado.bloqueo_ganancias != 1u) return "Ganancias sin bloquear";   /* LOCKED */
        if (u->mision.n < 2u) return "Sin mision cargada";
        if (!u->origen.valido) return "Sin origen WP0: espera al GPS";
        if (!u->fusion.rumbo_valido) return "Sin rumbo: avanza unos metros";
        return 0;
    case MODO_RTL:
        if (u->mision.n < 1u) return "Sin Home";
        if (u->bateria.estado >= 3u) return "Bateria en proteccion";
        if (!u->origen.valido) return "Sin origen WP0: espera al GPS";
        if (!u->fusion.rumbo_valido) return "Sin rumbo: avanza unos metros";
        return 0;
    case MODO_TUNING:
        if (u->bateria.estado >= 2u) return "Bateria critica";
        if (u->estado.bloqueo_ganancias != 0u) return "Ganancias bloqueadas";    /* UNLOCKED */
        return 0;
    default:
        return "Modo no valido";
    }
}

void fsm_modo_tick(FsmModo *f, EstadoUgv *u, uint8_t sin_enlace)
{
    RadioControl *rc = &u->rc;
    uint8_t ant = f->pos_modo;
    const char *m;

    if (!rc->radio_perdida) {
        f->pos_modo = tres_posiciones(rc->pwm_ch[RC_CH_MODO], f->pos_modo);
        f->pos_sentido = tres_posiciones(rc->pwm_ch[RC_CH_SENTIDO], f->pos_sentido);
    }
    rc->modo_pedido = f->pos_modo;                    /* 0 MANUAL, 1 HOLD, 2 AUTO (= GRIFO_MODE) */
    rc->sentido = (int8_t)(f->pos_sentido == POS_ARRIBA ? 1 : (f->pos_sentido == POS_ABAJO ? -1 : 0));

    if (!f->inicializado) {                           /* al arrancar no se actúa sobre la posición */
        if (rc->radio_perdida) return;
        f->inicializado = 1;
        if (f->pos_modo == POS_ABAJO) u->estado.modo = MODO_MANUAL;
        return;
    }
    if (rc->radio_perdida) return;                    /* el interruptor no cuenta: failsafes */

    if (f->pos_modo != POS_ABAJO) f->manual_bloqueado = 0u;
    if (f->pos_modo == POS_ABAJO) {                   /* la radio siempre gana */
        u->estado.modo = f->manual_bloqueado ? MODO_HOLD : MODO_MANUAL;
    } else if (f->pos_modo == POS_CENTRO) {           /* nadie mueve el UGV */
        u->estado.modo = MODO_HOLD;
    } else if (ant != POS_ARRIBA) {                   /* acaba de subir: intentar AUTO */
        m = motivo_no(f, u, MODO_AUTO, sin_enlace);
        if (m == 0) u->estado.modo = MODO_AUTO;
        else { u->estado.modo = MODO_HOLD; rechazar(m); }
    }
    /* Arriba y sin cambio: manda GRIFO (fsm_comando) y los failsafes; nada que hacer aquí. */
}

uint8_t fsm_comando(FsmModo *f, EstadoUgv *u, uint8_t sin_enlace, uint16_t cmd, float p1, float p2)
{
    uint8_t modo;
    const char *m;

    switch (cmd) {
    case CMD_SET_MODE:
        if (p2 < 0.0f || p2 > 4.5f) { rechazar("Modo no valido"); return RES_DENEGADO; }
        modo = (uint8_t)(p2 + 0.5f);
        break;
    case CMD_RTL:    modo = MODO_RTL;  break;
    case CMD_MISION: modo = MODO_AUTO; break;
    case CMD_ARMAR:
        if (p1 > 0.5f) {
            if (u->estado.armado) return RES_ACEPTADO;
            if (u->estado.modo != MODO_HOLD) { rechazar("Armar solo en HOLD"); return RES_DENEGADO; }
            if (u->estado.bloqueo_ganancias == 2u) { rechazar("CRC de ganancias no coincide"); return RES_DENEGADO; }
            u->estado.armado = 1u;
        } else {
            u->estado.armado = 0u;                     /* desarmar siempre se acepta */
            if (u->estado.modo != MODO_MANUAL) u->estado.modo = MODO_HOLD;
        }
        return RES_ACEPTADO;
    default:
        return RES_NO_SOPORT;
    }
    if (f->pos_modo == POS_ABAJO) { rechazar("La radio tiene el control"); return RES_DENEGADO; }
    if (modo == u->estado.modo) return RES_ACEPTADO;
    m = motivo_no(f, u, modo, sin_enlace);
    if (m != 0) { rechazar(m); return RES_DENEGADO; }
    u->estado.modo = modo;
    return RES_ACEPTADO;
}
