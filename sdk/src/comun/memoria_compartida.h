/* =============================================================================
 * memoria_compartida.h · Memoria compartida entre CPU0 y CPU1 (AMP, bare-metal)
 * =============================================================================
 * Reparto (dic. 2026):
 *   CPU0 (ARM0) · entradas y comunicaciones: lee IMU, GPS, radio, encoders y batería,
 *                 habla MAVLink por el XBee y atiende a la RPi4 (y al lidar en el futuro).
 *   CPU1 (ARM1) · fusión, FSM de modo, guiado, PID, PWM de motores y servo, log en la SD.
 *
 * Flujo en cada tick de 10 ms:
 *   1. ticks_grifo interrumpe a los dos núcleos a la vez (irq e irq1).
 *   2. La CPU0 lee los encoders (copiados por la PL en ese tick) y la radio, junta las
 *      últimas medidas de las UART y publica el bloque SENSORES; luego escribe el tick
 *      en el SEMÁFORO 'tick'.
 *   3. La CPU1 espera ese semáforo (≤ 1 ms), copia SENSORES, calcula el control, escribe
 *      los PWM, publica el ESTADO completo para la telemetría y escribe el log en la SD.
 *
 * Dónde vive: en la OCM alta (0xFFFF0000), marcada SIN caché en los dos núcleos
 * (mc_preparar_ocm()). Así lo que escribe un núcleo lo ve el otro sin limpiar cachés.
 * Los últimos 16 KB de la OCM (0xFFFFC000…) no se tocan.
 *
 * Arranque de la CPU1: como en tu prueba ASM_TEST1 (probada en la Zybo):
 * BSP standalone_v4_91 modificado (sdk_repo), vector cpu1_catch en 0x24, y
 * reset de la CPU1 por el SLCR (A9_CPU_RST_CTRL). Ver mc_arrancar_cpu1().
 *
 * Despertar: cada núcleo tiene su propia interrupción del MISMO bloque ticks_grifo
 * (irq → GIC de la CPU0; irq1 → AXI INTC → Core1_nIRQ de la CPU1). Los dos ritmos
 * salen del mismo contador, así que van sincronizados sin SGI.
 *
 * Regla de oro (en vez de un cerrojo): CADA PALABRA LA ESCRIBE UN SOLO NÚCLEO.
 *   - El "semáforo": la CPU0 escribe en 'tick' el tick cuyos SENSORES acaba de publicar.
 *     La CPU1 espera a que coincida con el tick actual antes de calcular el control.
 *   - Los tiempos (hb_gcs_tick…) se miden con el contador TICKS del bloque, que
 *     los dos núcleos leen igual.
 *   - Bloques grandes (SENSORES de la CPU0, ESTADO de la CPU1): con contador de secuencia
 *     (seqlock). Quien escribe lo pone impar mientras escribe y par al terminar; quien lee
 *     copia y repite si cambió a mitad.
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
#define MC_VERSION         3u            /* 3: CPU0 entradas y MAVLink, CPU1 control, PWM y log */

/* Arranque de la CPU1 (BSP standalone_v4_91 de sdk_repo, como en ASM_TEST1) */
#define MC_CPU1_CATCH      0x00000024u   /* el boot.S modificado salta a lo que haya aquí */
#define MC_SLCR_BASE       0xF8000000u
#define MC_SLCR_LOCK       (MC_SLCR_BASE + 0x004u)
#define MC_SLCR_UNLOCK     (MC_SLCR_BASE + 0x008u)
#define MC_A9_CPU_RST_CTRL (MC_SLCR_BASE + 0x244u)
#define MC_CPU1_RST        0x02u         /* A9_RST1 */
#define MC_CPU1_CLKSTOP    0x20u         /* A9_CLKSTOP1 */

/* ---------------- tamaños de las colas (potencias de 2) ---------------- */
#define MC_CMD_N     16    /* mensajes de subida CPU0 → CPU1 (parámetros, misión, comandos) */
#define MC_RESP_N    32    /* ecos y avisos CPU1 → CPU0 (los envía la CPU0 por el XBee) */
#define MC_PAYLOAD   64    /* bytes de carga MAVLink (sobra para todos los de subida) */

/* Un mensaje MAVLink sin cabecera: el ID y la carga tal como viajan. */
typedef struct {
    uint32_t msgid;
    uint8_t  len;
    uint8_t  sysid, compid;      /* de quién vino (subida) o 0 (respuestas) */
    uint8_t  reservado;
    uint8_t  payload[MC_PAYLOAD];
} McMensaje;

/* Lo que mide la CPU0 y necesita la CPU1 para controlar (y la telemetría para enviar). */
typedef struct {
    uint32_t     tick;              /* tick de la PL en que se tomaron (encoders copiados ahí) */
    SensorStatus salud;             /* SENSOR STATUS y contadores de todos los buses */
    Gps          gps;               /* M9N */
    Gps          dgps;              /* ZED-F9P (futuro) */
    Imu          imu;               /* Yahboom CMP10A */
    Motores      motores;           /* encoders: cuentas y velocidad de cada rueda */
    RadioControl rc;                /* Futaba: canales, modo pedido, failsafe */
    Bateria      bateria;           /* Pico + INA226 */
    Enlace       enlace;            /* XBee: último HEARTBEAT de GRIFO (failsafe), estadísticas */
} SensoresUgv;

typedef struct {
    /* --- cabecera (CPU0 escribe magia/version; cada uno su "listo") --- */
    volatile uint32_t magia, version;
    volatile uint32_t cpu0_listo;               /* escribe CPU0 */
    volatile uint32_t cpu1_listo;               /* escribe CPU1 */

    /* --- semáforo: escribe CPU0 --- */
    volatile uint32_t tick;                     /* tick de los últimos SENSORES publicados */

    /* --- escribe CPU1 (palabras sueltas) --- */
    volatile uint32_t cpu1_atrasos;             /* ticks de control que la CPU1 no alcanzó */
    volatile uint32_t cpu1_sin_sensores;        /* ticks en que la CPU0 no publicó a tiempo */
    volatile uint32_t sd_perdidos;              /* fotos del log que la SD no alcanzó a escribir */

    /* --- SENSORES: escribe CPU0, lee CPU1 (seqlock) --- */
    volatile uint32_t sens_seq;
    SensoresUgv       sens;

    /* --- ESTADO completo (con guiado y control): escribe CPU1, lee CPU0 para la telemetría --- */
    volatile uint32_t estado_seq;
    EstadoUgv         estado;

    /* --- subida (parámetros, misión, comandos): CPU0 produce, CPU1 consume --- */
    volatile uint32_t cmd_cabeza;               /* escribe CPU0 */
    volatile uint32_t cmd_cola;                 /* escribe CPU1 */
    McMensaje         cmd[MC_CMD_N];

    /* --- respuestas y ecos (PARAM_VALUE, COMMAND_ACK, MISSION_*, configs): CPU1 → CPU0 --- */
    volatile uint32_t resp_cabeza;              /* escribe CPU1 */
    volatile uint32_t resp_cola;                /* escribe CPU0 */
    McMensaje         resp[MC_RESP_N];
} MemCompartida;

#define MC ((MemCompartida *)MC_BASE)

/* Comprobación en compilación: si no cabe en 48 KB, este typedef da error (tamaño negativo). */
typedef char mc_comprobar_tamano[(sizeof(MemCompartida) <= MC_TAM_MAX) ? 1 : -1];

/* ---------------- los dos núcleos ---------------- */
void mc_preparar_ocm(void);                     /* marca la OCM alta sin caché (llamar al arrancar) */

/* ---------------- CPU0 (entradas y comunicaciones) ---------------- */
void mc_iniciar_cpu0(void);                     /* borra la memoria y escribe la magia */
void mc_arrancar_cpu1(uint32_t direccion);      /* 0x24 = dirección + reset de la CPU1 por el SLCR */
int  mc_esperar_cpu1(uint32_t intentos);        /* 0 si la CPU1 dijo "listo" */
void mc_publicar_sensores(const SensoresUgv *s);/* seqlock: escribe SENSORES */
void mc_avisar_tick(uint32_t tick);             /* semáforo: SENSORES de este tick listos */
void mc_leer_estado(EstadoUgv *e);              /* seqlock: copia del ESTADO para la telemetría */
int  mc_cmd_poner(const McMensaje *m);          /* 0 bien, -1 cola llena */
int  mc_resp_sacar(McMensaje *m);               /* 1 si sacó un eco para enviar */

/* ---------------- CPU1 (control, PWM y log) ---------------- */
int  mc_esperar_magia(uint32_t intentos);       /* 0 cuando la CPU0 ya inició la memoria */
int  mc_esperar_sensores(uint32_t tick, uint32_t intentos); /* 1 si el semáforo llegó a 'tick' */
void mc_leer_sensores(SensoresUgv *s);          /* seqlock: copia coherente de SENSORES */
void mc_publicar_estado(const EstadoUgv *e);    /* seqlock: escribe el ESTADO */
int  mc_cmd_sacar(McMensaje *m);                /* 1 si sacó un mensaje de subida */
int  mc_resp_poner(const McMensaje *m);         /* 0 bien, -1 cola llena */

#endif
