/* =============================================================================
 * memoria_compartida.h · Memoria compartida entre CPU0 y CPU1 (AMP, bare-metal)
 * =============================================================================
 * Reparto:
 *   CPU0 (ARM0) · control: IMU, GPS, encoders, radio Futaba, fusión, FSM de modo,
 *                 guiado, PID, PWM de motores y PWM del servo.
 *   CPU1 (ARM1) · comunicaciones: MAVLink por el XBee, RPi4, log en la SD y lectura
 *                 de la batería (Pico + INA226), que publica para los failsafes de la CPU0.
 *
 * Dónde vive: en la OCM alta (0xFFFF0000), marcada SIN caché en los dos núcleos
 * (mc_preparar_ocm()). Así lo que escribe un núcleo lo ve el otro sin limpiar cachés.
 * Los últimos 16 KB de la OCM (0xFFFFC000…) no se tocan.
 *
 * Arranque de la CPU1: como en tu prueba ASM_TEST1 (probada en la Zybo):
 * BSP standalone_v4_91 modificado (sdk_repo), vector cpu1_catch en 0x24, y
 * reset de la CPU1 por el SLCR (A9_CPU_RST_CTRL). Ver mc_arrancar_cpu1().
 *
 * Despertar: cada núcleo tiene sus propios fit_timer en la PL (timers_fit.h):
 * fit_cpu0_* → GIC de la CPU0; fit_cpu1_* → AXI INTC → Core1_nIRQ de la CPU1.
 * Todos usan el mismo reloj (FCLK_CLK1) y salen del reset a la vez: van en fase sin SGI.
 *
 * Regla de oro (en vez de un cerrojo): CADA PALABRA LA ESCRIBE UN SOLO NÚCLEO.
 *   - El "semáforo": CPU0 escribe en 'tick' el último tick que publicó. La CPU1
 *     compara con el que vio: si cambió, hay estado nuevo.
 *   - Los tiempos (hb_gcs_tick…) se miden con reloj_ticks() (tu IP MAINLOOP_COUNTER, 100 Hz),
 *     que los dos núcleos leen igual (reloj.h).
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
#define MC_VERSION         3u            /* 3: la batería la lee la CPU1 */

/* Arranque de la CPU1 (BSP standalone_v4_91 de sdk_repo, como en ASM_TEST1) */
#define MC_CPU1_CATCH      0x00000024u   /* el boot.S modificado salta a lo que haya aquí */
#define MC_SLCR_BASE       0xF8000000u
#define MC_SLCR_LOCK       (MC_SLCR_BASE + 0x004u)
#define MC_SLCR_UNLOCK     (MC_SLCR_BASE + 0x008u)
#define MC_A9_CPU_RST_CTRL (MC_SLCR_BASE + 0x244u)
#define MC_CPU1_RST        0x02u         /* A9_RST1 */
#define MC_CPU1_CLKSTOP    0x20u         /* A9_CLKSTOP1 */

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

    /* --- semáforo: escribe CPU0 --- */
    volatile uint32_t tick;                     /* último tick publicado por la CPU0 */

    /* --- enlace: escribe CPU1 (palabras sueltas, no hace falta secuencia) --- */
    volatile uint32_t hb_gcs_tick;              /* tick del último HEARTBEAT de GRIFO (failsafe) */
    volatile uint32_t hb_rpi_tick;              /* tick del último HEARTBEAT de la RPi4 */
    volatile uint32_t cpu1_atrasos;             /* ticks de 100 Hz que la CPU1 no alcanzó a atender */

    /* --- batería (Pico + INA226): escribe CPU1, lee CPU0 a 10 Hz (seqlock) --- */
    volatile uint32_t bat_seq;
    Bateria           bateria;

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
void mc_arrancar_cpu1(uint32_t direccion);      /* 0x24 = dirección + reset de la CPU1 por el SLCR */
int  mc_esperar_cpu1(uint32_t intentos);        /* 0 si la CPU1 dijo "listo" */
void mc_publicar_estado(const EstadoUgv *e);    /* seqlock: escribe el estado */
void mc_avisar_tick(uint32_t tick);             /* semáforo: estado nuevo publicado */
void mc_leer_bateria(Bateria *b);              /* seqlock: última medida que publicó la CPU1 */
int  mc_log_poner(const EstadoUgv *e);          /* 0 bien, -1 cola llena (se cuenta como perdido) */
int  mc_cmd_sacar(McMensaje *m);                /* 1 si sacó un mensaje de subida */
int  mc_resp_poner(const McMensaje *m);         /* 0 bien, -1 cola llena */

/* ---------------- CPU1 ---------------- */
int  mc_esperar_magia(uint32_t intentos);       /* 0 cuando la CPU0 ya inició la memoria */
void mc_leer_estado(EstadoUgv *e);              /* seqlock: copia coherente del estado */
int  mc_hay_estado_nuevo(uint32_t *visto);      /* 1 si la CPU0 publicó desde la última vez */
int  mc_log_sacar(EstadoUgv *e);                /* 1 si sacó una foto para la SD */
int  mc_cmd_poner(const McMensaje *m);          /* 0 bien, -1 cola llena */
int  mc_resp_sacar(McMensaje *m);               /* 1 si sacó una respuesta para enviar */
void mc_publicar_bateria(const Bateria *b);    /* seqlock: escribe la batería */

#endif
