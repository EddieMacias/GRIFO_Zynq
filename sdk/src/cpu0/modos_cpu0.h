/* =============================================================================
 * modos_cpu0.h · FSM de modo de la CPU0 (ICD 10.4 y 10.6)
 * =============================================================================
 * Quién manda lo decide el interruptor CH5 (SA) de la Futaba:
 *   abajo  (< 1200 µs)  MANUAL  manda la radio; GRIFO no puede cambiar el modo
 *   centro              HOLD    nadie mueve el UGV; GRIFO solo lee y envía parámetros
 *   arriba (> 1700 µs)  manda GRIFO: al subir el interruptor entra en AUTO si se puede;
 *                       después GRIFO elige HOLD, AUTO, RTL o TUNING con sus comandos
 * Con histéresis de 50 µs. Si la radio está perdida, el interruptor no cuenta (se queda
 * el último valor) y actúan los failsafes (eventos_cpu0.c).
 *
 * Los cambios de modo los graba la CPU1 sola en el log (HOLD>AUTO…); aquí solo se avisa
 * por qué se RECHAZA un cambio (evento 18).
 * ============================================================================= */
#ifndef MODOS_CPU0_H
#define MODOS_CPU0_H

#include <stdint.h>
#include "estado_ugv.h"

#define EVT_MODO_RECHAZADO 18u   /* $GUEVT: cambio de modo o armado rechazado, con el motivo */

/* Posición de un interruptor de 3 posiciones: 0 abajo, 1 centro, 2 arriba */
#define POS_ABAJO  0u
#define POS_CENTRO 1u
#define POS_ARRIBA 2u

typedef struct {
    uint8_t pos_modo;       /* posición de CH5 con histéresis */
    uint8_t pos_sentido;    /* posición de CH6 con histéresis */
    uint8_t inicializado;   /* la primera lectura válida no cuenta como cambio */
    uint8_t manual_bloqueado; /* 1 = protección de batería: MANUAL solo tras sacar y volver a bajar CH5 */
} FsmModo;

void fsm_iniciar(FsmModo *f);

/* Cada 10 ms, después de leer la radio: interpreta CH5 y CH6 (rc.modo_pedido, rc.sentido)
 * y aplica el interruptor al modo. sin_enlace: 1 si no hay HEARTBEAT de GRIFO. */
void fsm_modo_tick(FsmModo *f, EstadoUgv *u, uint8_t sin_enlace);

/* COMMAND_LONG de GRIFO. Devuelve MAV_RESULT (0 aceptado, 2 denegado, 3 no soportado).
 * Atiende: 176 DO_SET_MODE (param2 = GRIFO_MODE), 400 ARM_DISARM (param1 1/0),
 *          20 RETURN_TO_LAUNCH, 300 MISSION_START. */
uint8_t fsm_comando(FsmModo *f, EstadoUgv *u, uint8_t sin_enlace, uint16_t cmd, float p1, float p2);

#endif
