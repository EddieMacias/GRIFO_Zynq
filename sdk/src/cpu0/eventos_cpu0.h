/* =============================================================================
 * eventos_cpu0.h · eventos de la CPU0 y pruebas de sintonización (ICD 4.10 y 4.12)
 * =============================================================================
 * La CPU0 conoce cosas que la CPU1 no ve en el estado: por qué saltó un failsafe, el
 * watchdog de una prueba, una consigna rechazada, el fin de la misión. Las avisa con
 * STATUSTEXT "E<código> <texto>" por la cola de respuestas: la CPU1 lo reenvía a GRIFO
 * y lo graba en la SD como $GUEVT.
 *
 * Los cambios de modo, armado, waypoint y prueba (inicio y fin) NO se avisan: la CPU1 los
 * ve sola al comparar dos fotos del estado (log_sd.c).
 * ============================================================================= */
#ifndef EVENTOS_CPU0_H
#define EVENTOS_CPU0_H

#include <stdint.h>
#include "estado_ugv.h"
#include "grifo/mavlink.h"

/* Códigos de $GUEVT que envía la CPU0 (los mismos números que log_sd.h) */
#define EVT_FS_ENLACE          5u    /* sin HEARTBEAT de GRIFO en FSDATALINK (AUTO o TUNING → HOLD) */
#define EVT_FS_RADIO           6u    /* radio Futaba perdida (MANUAL → HOLD; en AUTO sigue) */
#define EVT_FS_BATERIA         7u    /* umbral de batería por celda (aviso, RTL o HOLD) */
#define EVT_MISION_COMPLETA   10u    /* último waypoint alcanzado */
#define EVT_WATCHDOG_PRUEBA   16u    /* sin consigna en 3 periodos durante una prueba → HOLD */
#define EVT_CONSIGNA_RECHAZADA 17u   /* TUNING_SETPOINT fuera de TUNING o con ganancias bloqueadas */
#define EVT_ORIGEN            21u    /* origen WP0 fijado con la primera posición GPS válida */

/* Severidad MAV_SEVERITY (cómo lo muestra GRIFO) */
#define SEV_CRITICA  2u
#define SEV_AVISO    4u
#define SEV_INFO     6u

/* Pone un mensaje ya armado en la cola de respuestas: la CPU1 lo envía a GRIFO (y lo graba si toca). */
void ev_responder(const mavlink_message_t *msg);

/* Envía "E<código> <texto>" (texto ASCII, sin comas ni '*', hasta 40 caracteres). */
void ev_enviar(uint8_t codigo, uint8_t severidad, const char *texto);

/* ---------------- failsafes ---------------- */
typedef struct {
    uint8_t  enlace;     /* 1 mientras dura cada failsafe (para avisar solo en el flanco) */
    uint8_t  radio;
    uint32_t radio_desde;  /* tick en que la radio empezó a faltar (0 = hay radio) */
} Failsafes;

/* Llamar cada 10 ms, después de leer la radio. Aplica (ICD 6, tabla de 10.6):
 *   enlace: sin HEARTBEAT de GRIFO durante FSDATALINK → en AUTO o TUNING, HOLD;
 *   radio:  rc.radio_perdida durante FSRC → en MANUAL o TUNING, HOLD (en AUTO sigue la misión).
 * Avisa una vez al entrar en cada uno (y otra al recuperarse).
 * hb_gcs_tick: tick del último HEARTBEAT de GRIFO (lo escribe la CPU1). */
void failsafes_vigilar(Failsafes *f, EstadoUgv *u, uint32_t hb_gcs_tick);

/* ---------------- pruebas de sintonización (bypass del guiado) ---------------- */
typedef struct {
    uint16_t test_id;          /* 0 = sin prueba */
    uint16_t seq;
    uint8_t  lazo;             /* GRIFO_TUNING_LOOP */
    float    referencia, aux;
    uint32_t tick_ultima;      /* tick de la última consigna */
    uint32_t periodo;          /* ticks entre consignas (20 a 5 Hz, 100 a 1 Hz) */
    float    psi_inicio;       /* rumbo al empezar la prueba (DIRVARIABLE = 0 es relativo a él) */
    uint8_t  estado;           /* GRIFO_TUNING_STATE: se mantiene tras parar hasta la prueba siguiente */
    uint16_t ultimo_id;        /* test_id de la última consigna aplicada (para GRIFO_TUNING_STATUS) */
    uint16_t rechazada_id;     /* para avisar una sola vez por prueba rechazada */
} Prueba;

void prueba_iniciar(Prueba *p);

/* Una consigna de GRIFO. Devuelve GRIFO_TUNING_STATE: ACTIVE, IDLE (lazo 255 = fin) o REJECTED. */
uint8_t prueba_consigna(Prueba *p, EstadoUgv *u, const mavlink_grifo_tuning_setpoint_t *sp, uint32_t tick);

/* Cada 10 ms, antes del guiado: watchdog (3 periodos sin consigna → HOLD) y fin de la
 * prueba si el modo ya no es TUNING. Mantiene g_ugv.estado.test_id. */
void prueba_vigilar(Prueba *p, EstadoUgv *u, uint32_t tick);

/* Cada 10 ms en TUNING, en lugar del guiado: copia la consigna a las referencias del control
 * (fuente_ref = 3). Devuelve 1 si escribió referencias. */
int prueba_aplicar(const Prueba *p, EstadoUgv *u);

/* Cada 10 ms, después del control: rellena u->sint (lo que la CPU1 envía en GRIFO_TUNING_STATUS):
 * consigna aplicada, medida y salida del PID del lazo en prueba. */
void prueba_estado(const Prueba *p, EstadoUgv *u);

#endif
