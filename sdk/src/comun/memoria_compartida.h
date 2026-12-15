/* =============================================================================
 * memoria_compartida.h · Memoria compartida entre CPU0 y CPU1 (AMP, bare-metal)
 * =============================================================================
 * Reparto:
 *   CPU0 (ARM 1) · control y guiado: sensores, fusión, FSM de modo, guiado, PID, PWM.
 *   CPU1 (ARM 2) · comunicaciones:   MAVLink por el XBee, RPi4, log en la SD.
 *
 * Dónde vive: en la OCM alta (0xFFFF0000), marcada SIN caché en los dos núcleos
 * (mc_preparar_ocm()). Así lo que escribe un núcleo lo ve el otro sin limpiar cachés.
 * Los últimos 16 KB de la OCM (0xFFFFC000…) no se tocan: los usa la Boot ROM
 * para tener esperando a la CPU1 (lee su dirección de arranque en 0xFFFFFFF0).
 *
 * Regla de oro (en vez de un cerrojo): CADA PALABRA LA ESCRIBE UN SOLO NÚCLEO.
 *   - El "semáforo" para despertar: CPU0 suma 1 en ritmo_cnt[] del ritmo que tocó
 *     (100, 50, 10, 5, 1 Hz) y lanza la interrupción software SGI 1 a la CPU1.
 *     La CPU1 compara con lo último que vio: nunca pierde un aviso y sabe si se saltó alguno.
 *   - Datos grandes (estado del UGV): con contador de secuencia (seqlock). CPU0 lo pone
 *     impar mientras escribe y par al terminar; CPU1 copia y repite si cambió a mitad.
 *   - Colas (log, comandos de subida, respuestas): anillos de un productor y un
 *     consumidor. El productor solo escribe "cabeza"; el consumidor solo escribe "cola".
 *
 * Todo el código es C89 (compila con el SDK de Vivado 2014.4).
 * ============================================================================= */
#ifndef MEMORIA_COMPARTIDA_H
#define MEMORIA_COMPARTIDA_H

#include <stdint.h>
#include "estado_ugv.h"

/* ---------------- dónde y qué ---------------- */
#define MC_BASE            0xFFFF0000u   /* inicio de la OCM alta */
#define MC_TAM_MAX         0xC000u       /* 48 KB usables (hasta 0xFFFFBFFF) */
#define MC_MAGIA           0x47524D43u   /* "GRMC": la memoria está iniciada */
#define MC_VERSION         1u

#define MC_CPU1_ARRANQUE   0xFFFFFFF0u   /* la Boot ROM salta aquí para despertar a la CPU1 */

/* Interrupciones software (SGI, IDs 0..15) */
#define MC_SGI_DESPERTAR   1u            /* CPU0 → CPU1: hay trabajo (ver ritmo_cnt) */

/* ---------------- ritmos (los canales de ticks_grifo) ---------------- */
#define MC_R_100HZ   0
#define MC_R_50HZ    1
#define MC_R_10HZ    2
#define MC_R_5HZ     3
#define MC_R_1HZ     4
#define MC_N_RITMOS  5

/* ---------------- tamaños de las colas (potencias de 2) ---------------- */
#define MC_LOG_N     8     /* fotos del estado para la SD (8 × 10 ms de margen) */
#define MC_CMD_N     16    /* mensajes de subida CPU1 → CPU0 */
#define MC_RESP_N    32    /* ecos y avisos CPU0 → CPU1 */
#define MC_PAYLOAD   64    /* bytes de carga MAVLink (sobra para todos los de subida) */

/* Un mensaje MAVLink sin cabecera: el ID y la carga tal como viajan. */
typedef struct {
    uint32_t msgid;
    uint8_t  len;
    uint8_t  sysid, compid;      /* de quién vino (subida) o 0 (respuestas) */
    uint8_t  reservado;
    uint8_t  payload[MC_PAYLOAD];
} McMensaje;

typedef struct {
    /* --- cabecera (CPU0 escribe magia/version; cada uno su "listo") --- */
    volatile uint32_t magia, version;
    volatile uint32_t cpu0_listo;               /* escribe CPU0 */
    volatile uint32_t cpu1_listo;               /* escribe CPU1 */

    /* --- despertar: escribe CPU0 --- */
    volatile uint32_t tick;                     /* último tick que procesó la CPU0 */
    volatile uint32_t ritmo_cnt[MC_N_RITMOS];   /* veces que disparó cada ritmo */

    /* --- enlace: escribe CPU1 (palabras sueltas, no hace falta secuencia) --- */
    volatile uint32_t hb_gcs_tick;              /* tick del último HEARTBEAT de GRIFO (failsafe) */
    volatile uint32_t hb_rpi_tick;              /* tick del último HEARTBEAT de la RPi4 */
    volatile uint32_t cpu1_atrasos;             /* veces que la CPU1 se saltó un 100 Hz */

    /* --- estado del UGV: escribe CPU0, lee CPU1 (seqlock) --- */
    volatile uint32_t estado_seq;
    EstadoUgv         estado;

    /* --- log a la SD: CPU0 produce, CPU1 consume --- */
    volatile uint32_t log_cabeza;               /* escribe CPU0 */
    volatile uint32_t log_cola;                 /* escribe CPU1 */
    volatile uint32_t log_perdidos;             /* escribe CPU0: la SD fue lenta */
    EstadoUgv         log[MC_LOG_N];

    /* --- subida (parámetros, misión, comandos): CPU1 produce, CPU0 consume --- */
    volatile uint32_t cmd_cabeza;               /* escribe CPU1 */
    volatile uint32_t cmd_cola;                 /* escribe CPU0 */
    McMensaje         cmd[MC_CMD_N];

    /* --- respuestas y ecos (PARAM_VALUE, COMMAND_ACK, MISSION_*, configs): CPU0 → CPU1 --- */
    volatile uint32_t resp_cabeza;              /* escribe CPU0 */
    volatile uint32_t resp_cola;                /* escribe CPU1 */
    McMensaje         resp[MC_RESP_N];
} MemCompartida;

#define MC ((MemCompartida *)MC_BASE)

/* Comprobación en compilación: si no cabe en 48 KB, este typedef da error (tamaño negativo). */
typedef char mc_comprobar_tamano[(sizeof(MemCompartida) <= MC_TAM_MAX) ? 1 : -1];

/* ---------------- los dos núcleos ---------------- */
void mc_preparar_ocm(void);                     /* marca la OCM alta sin caché (llamar al arrancar) */

/* ---------------- CPU0 ---------------- */
void mc_iniciar_cpu0(void);                     /* borra la memoria y escribe la magia */
void mc_arrancar_cpu1(uint32_t direccion);      /* escribe 0xFFFFFFF0 y lanza SEV */
int  mc_esperar_cpu1(uint32_t intentos);        /* 0 si la CPU1 dijo "listo" */
void mc_publicar_estado(const EstadoUgv *e);    /* seqlock: escribe el estado */
void mc_avisar_ritmos(uint32_t tick, uint32_t ritmos);   /* suma ritmo_cnt[] de los bits dados */
int  mc_log_poner(const EstadoUgv *e);          /* 0 bien, -1 cola llena (se cuenta como perdido) */
int  mc_cmd_sacar(McMensaje *m);                /* 1 si sacó un mensaje de subida */
int  mc_resp_poner(const McMensaje *m);         /* 0 bien, -1 cola llena */

/* ---------------- CPU1 ---------------- */
int  mc_esperar_magia(uint32_t intentos);       /* 0 cuando la CPU0 ya inició la memoria */
void mc_leer_estado(EstadoUgv *e);              /* seqlock: copia coherente del estado */
uint32_t mc_ritmos_nuevos(uint32_t visto[MC_N_RITMOS]);  /* bits de ritmos que avanzaron */
int  mc_log_sacar(EstadoUgv *e);                /* 1 si sacó una foto para la SD */
int  mc_cmd_poner(const McMensaje *m);          /* 0 bien, -1 cola llena */
int  mc_resp_sacar(McMensaje *m);               /* 1 si sacó una respuesta para enviar */

#endif
