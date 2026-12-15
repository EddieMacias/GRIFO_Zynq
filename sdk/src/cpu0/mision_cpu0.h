/* =============================================================================
 * mision_cpu0.h · carga y relectura de la misión (ICD 4.2, protocolo estándar MAVLink)
 * =============================================================================
 * Subida (GRIFO → UGV): MISSION_COUNT(n) → el UGV pide cada ítem con MISSION_REQUEST_INT,
 *   GRIFO responde MISSION_ITEM_INT; al recibir el último, MISSION_ACK. La misión nueva se
 *   copia a g_ugv.mision solo cuando está completa y es válida (todo o nada).
 * Relectura (el ECO): MISSION_REQUEST_LIST → MISSION_COUNT; MISSION_REQUEST_INT(i) →
 *   MISSION_ITEM_INT(i). GRIFO compara con lo que envió.
 * seq 0 = Home. Ítems: MAV_CMD_NAV_WAYPOINT (16), frame GLOBAL_INT (5) o
 *   GLOBAL_RELATIVE_ALT_INT (6), x = lat·1e7, y = lon·1e7, param2 = radio de llegada.
 * No se acepta una misión nueva en AUTO ni en RTL (MAV_MISSION_DENIED).
 * ============================================================================= */
#ifndef MISION_CPU0_H
#define MISION_CPU0_H

#include <stdint.h>
#include "estado_ugv.h"
#include "grifo/mavlink.h"

typedef struct {
    Mision   nueva;            /* se llena aquí y se copia entera al terminar */
    uint16_t esperando;        /* seq que se ha pedido */
    uint8_t  activa;           /* 1 durante una subida */
    uint8_t  reintentos;
    uint32_t tick_peticion;    /* para el timeout */
    uint8_t  gcs_sys, gcs_comp;
} CargaMision;

void mision_iniciar(CargaMision *c);

/* Mensaje de subida. Devuelve 1 si era de misión (y ya lo atendió). */
int mision_mensaje(CargaMision *c, EstadoUgv *u, const mavlink_message_t *msg, uint32_t tick);

/* Cada 10 ms: si GRIFO no manda el ítem pedido en 1 s, se pide otra vez; tras 3
 * reintentos la subida se cancela (MISSION_ACK OPERATION_CANCELLED) y se queda la misión anterior. */
void mision_tick(CargaMision *c, EstadoUgv *u, uint32_t tick);

uint32_t mision_crc(const Mision *m);   /* CRC-32 igual que el del log ($GUMIS) */

#endif
