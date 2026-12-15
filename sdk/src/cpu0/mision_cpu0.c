/* =============================================================================
 * mision_cpu0.c · carga y relectura de la misión en la CPU0
 * ============================================================================= */
#include <string.h>
#include "mision_cpu0.h"
#include "eventos_cpu0.h"
#include "amp_config.h"

#define TIMEOUT_ITEM   100u   /* ticks (1 s) */
#define MAX_REINTENTOS 3u
#define CMD_WAYPOINT   16u
#define FRAME_GLOBAL_INT     5u
#define FRAME_REL_ALT_INT    6u

uint32_t mision_crc(const Mision *m)
{
    uint32_t c = 0xFFFFFFFFu, i;
    int b, k;
    for (i = 0; i < m->n && i < UGV_MAX_WP; i++) {
        const uint8_t *p = (const uint8_t *)&m->wp[i];
        for (k = 0; k < (int)sizeof(Waypoint); k++) {
            c ^= p[k];
            for (b = 0; b < 8; b++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
        }
    }
    return ~c;
}

void mision_iniciar(CargaMision *c)
{
    memset(c, 0, sizeof(*c));
}

static void ack(const CargaMision *c, uint8_t tipo)
{
    mavlink_message_t m;
    mavlink_msg_mission_ack_pack(UGV_SYSID, UGV_COMPID, &m, c->gcs_sys, c->gcs_comp, tipo, 0, 0);
    ev_responder(&m);
}

static void pedir(CargaMision *c, uint32_t tick)
{
    mavlink_message_t m;
    mavlink_msg_mission_request_int_pack(UGV_SYSID, UGV_COMPID, &m, c->gcs_sys, c->gcs_comp, c->esperando, 0);
    ev_responder(&m);
    c->tick_peticion = tick;
}

static void enviar_item(const CargaMision *c, const EstadoUgv *u, uint16_t seq)
{
    mavlink_message_t m;
    const Waypoint *w = &u->mision.wp[seq];
    mavlink_msg_mission_item_int_pack(UGV_SYSID, UGV_COMPID, &m, c->gcs_sys, c->gcs_comp, seq,
                                      FRAME_GLOBAL_INT, CMD_WAYPOINT, (uint8_t)(seq == u->guiado.wp_actual), 1u,
                                      0.0f, w->radio_llegada_m, 0.0f, 0.0f, w->lat_e7, w->lon_e7, 0.0f, 0);
    ev_responder(&m);
}

/* Valida un ítem: devuelve MAV_MISSION_ACCEPTED o el error */
static uint8_t validar(const mavlink_mission_item_int_t *it)
{
    if (it->frame != FRAME_GLOBAL_INT && it->frame != FRAME_REL_ALT_INT) return MAV_MISSION_UNSUPPORTED_FRAME;
    if (it->command != CMD_WAYPOINT) return MAV_MISSION_UNSUPPORTED;
    if (it->x < -900000000 || it->x > 900000000 || it->x == 0) return MAV_MISSION_INVALID_PARAM5_X;
    if (it->y < -1800000000 || it->y > 1800000000 || it->y == 0) return MAV_MISSION_INVALID_PARAM6_Y;
    if (it->param2 < 0.0f || it->param2 > 100.0f) return MAV_MISSION_INVALID_PARAM2;
    return MAV_MISSION_ACCEPTED;
}

static int en_movimiento(const EstadoUgv *u)
{
    return u->estado.modo == 2u || u->estado.modo == 3u;      /* AUTO o RTL */
}

int mision_mensaje(CargaMision *c, EstadoUgv *u, const mavlink_message_t *msg, uint32_t tick)
{
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_MISSION_COUNT: {
        const uint16_t n = mavlink_msg_mission_count_get_count(msg);
        c->gcs_sys = msg->sysid; c->gcs_comp = msg->compid;
        c->activa = 0;
        if (en_movimiento(u)) { ack(c, MAV_MISSION_DENIED); ev_enviar(18u, SEV_AVISO, "Mision rechazada: en AUTO o RTL"); return 1; }
        if (n > UGV_MAX_WP)   { ack(c, MAV_MISSION_NO_SPACE); return 1; }
        if (n == 0u) {                                   /* misión vacía = borrar */
            memset(&u->mision, 0, sizeof(u->mision));
            ack(c, MAV_MISSION_ACCEPTED);
            return 1;
        }
        memset(&c->nueva, 0, sizeof(c->nueva));
        c->nueva.n = n;
        c->esperando = 0;
        c->reintentos = 0;
        c->activa = 1;
        pedir(c, tick);
        return 1;
    }
    case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
        mavlink_mission_item_int_t it;
        uint8_t r;
        if (!c->activa) return 1;                        /* no se pidió: se ignora */
        mavlink_msg_mission_item_int_decode(msg, &it);
        if (it.seq != c->esperando) { pedir(c, tick); return 1; }   /* repetido o adelantado: pedir el que toca */
        r = validar(&it);
        if (r != MAV_MISSION_ACCEPTED) { c->activa = 0; ack(c, r); return 1; }   /* se queda la misión anterior */
        c->nueva.wp[it.seq].lat_e7 = it.x;
        c->nueva.wp[it.seq].lon_e7 = it.y;
        c->nueva.wp[it.seq].radio_llegada_m = it.param2;
        c->esperando++;
        c->reintentos = 0;
        if (c->esperando < c->nueva.n) { pedir(c, tick); return 1; }
        c->activa = 0;                                   /* completa: se copia entera */
        if (en_movimiento(u)) { ack(c, MAV_MISSION_DENIED); return 1; }
        c->nueva.crc = mision_crc(&c->nueva);
        u->mision = c->nueva;
        u->guiado.wp_actual = c->nueva.n > 1u ? 1u : 0u;   /* el primero tras Home */
        ack(c, MAV_MISSION_ACCEPTED);
        return 1;
    }
    case MAVLINK_MSG_ID_MISSION_REQUEST_LIST: {          /* relectura: el eco */
        mavlink_message_t m;
        c->gcs_sys = msg->sysid; c->gcs_comp = msg->compid;
        mavlink_msg_mission_count_pack(UGV_SYSID, UGV_COMPID, &m, c->gcs_sys, c->gcs_comp, u->mision.n, 0, 0);
        ev_responder(&m);
        return 1;
    }
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
    case MAVLINK_MSG_ID_MISSION_REQUEST: {
        const uint16_t seq = msg->msgid == MAVLINK_MSG_ID_MISSION_REQUEST_INT
                             ? mavlink_msg_mission_request_int_get_seq(msg) : mavlink_msg_mission_request_get_seq(msg);
        c->gcs_sys = msg->sysid; c->gcs_comp = msg->compid;
        if (seq >= u->mision.n) { ack(c, MAV_MISSION_INVALID_SEQUENCE); return 1; }
        enviar_item(c, u, seq);
        return 1;
    }
    case MAVLINK_MSG_ID_MISSION_CLEAR_ALL:
        c->gcs_sys = msg->sysid; c->gcs_comp = msg->compid;
        c->activa = 0;
        if (en_movimiento(u)) { ack(c, MAV_MISSION_DENIED); return 1; }
        memset(&u->mision, 0, sizeof(u->mision));
        ack(c, MAV_MISSION_ACCEPTED);
        return 1;
    case MAVLINK_MSG_ID_MISSION_ACK:                     /* fin de la relectura: nada que hacer */
        return 1;
    default:
        return 0;
    }
}

void mision_tick(CargaMision *c, EstadoUgv *u, uint32_t tick)
{
    (void)u;
    if (!c->activa || tick - c->tick_peticion < TIMEOUT_ITEM) return;
    if (c->reintentos >= MAX_REINTENTOS) {
        c->activa = 0;
        ack(c, MAV_MISSION_OPERATION_CANCELLED);
        ev_enviar(18u, SEV_AVISO, "Carga de mision cancelada: sin respuesta");
        return;
    }
    c->reintentos++;
    pedir(c, tick);
}
