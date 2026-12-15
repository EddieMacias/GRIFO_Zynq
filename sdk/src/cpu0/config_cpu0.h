/* =============================================================================
 * config_cpu0.h · Parámetros, bloques UGV_CONFIG_* y bloqueo de ganancias (CPU0)
 *
 * ICD 4.1  PARAM_SET / PARAM_REQUEST_LIST / PARAM_REQUEST_READ, siempre con eco
 *          PARAM_VALUE del valor que QUEDÓ guardado (el anterior si se rechaza).
 * ICD 4.3  GRIFO_GAIN_LOCK: el vehículo calcula su propio CRC-32 de las ganancias;
 *          solo bloquea si coincide con el de GRIFO. Solo desarmado.
 * ICD 4.11 UGV_CONFIG_GEOMETRY / _STEERING / _DRIVE / _SAFETY: todo o nada,
 *          solo en HOLD y desarmado, eco con result. Lectura con
 *          COMMAND_LONG MAV_CMD_REQUEST_MESSAGE (512), param1 = id del mensaje.
 *
 * Las respuestas salen por la cola resp (CPU0 → CPU1), que la CPU1 envía a GRIFO.
 * Pendiente: guardar config y ganancias en la flash / SD con su CRC.
 * =========================================================================== */
#ifndef CONFIG_CPU0_H
#define CONFIG_CPU0_H

#include <stdint.h>
#include "estado_ugv.h"
#include "grifo/mavlink.h"

/* Estados de GRIFO_GAIN_LOCK_STATUS */
#define BLOQ_DESBLOQUEADO  0u
#define BLOQ_BLOQUEADO     1u
#define BLOQ_CRC_DISTINTO  2u

/* Resultados de los bloques UGV_CONFIG_* (GRIFO_CONFIG_RESULT) */
#define CFG_ACEPTADO       0u
#define CFG_RANGO          1u
#define CFG_ESTADO         2u
#define CFG_INFORME        3u

/* Pone todos los parámetros a su valor por defecto (ICD 7) y calcula el CRC. */
void cfg_defectos(EstadoUgv *u);

/* Atiende un mensaje de GRIFO. Devuelve 1 si era suyo (PARAM_*, GRIFO_GAIN_LOCK,
 * UGV_CONFIG_*, o COMMAND_LONG 512 de un bloque), 0 si no. */
int cfg_mensaje(EstadoUgv *u, const mavlink_message_t *msg);

/* Llamar en cada tick: envía poco a poco la lista de PARAM_REQUEST_LIST. */
void cfg_tick(EstadoUgv *u);

/* CRC-32 de las ganancias (ICD 4.3), con los valores actuales. */
uint32_t cfg_crc_ganancias(const EstadoUgv *u);

/* Número de parámetros y LOG_HZ guardado (lo usa la CPU1 vía el eco PARAM_VALUE). */
uint16_t cfg_num_parametros(void);
uint8_t  cfg_log_hz(void);

#endif
