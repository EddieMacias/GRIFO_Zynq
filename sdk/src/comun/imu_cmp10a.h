/* =============================================================================
 * imu_cmp10a.h · Lector de la IMU Yahboom de 10 ejes (módulo CMP10A)
 * =============================================================================
 * Protocolo estilo WitMotion (ICD 10.2): tramas de 11 bytes
 *     0x55 · tipo · 8 bytes (4 × int16 little-endian) · checksum
 *     checksum = suma de los 10 bytes anteriores (módulo 256)
 *   0x51 aceleración  ×16 g/32768      0x52 giro  ×2000 °/s/32768
 *   0x53 ángulos      ×180 °/32768     0x54 campo magnético (crudo)
 *
 * Configura el módulo UNA VEZ con el programa de Yahboom para PC:
 *   115200 baudios, 100 Hz, contenido Acceleration + Velocity + Angle, algoritmo 6 ejes.
 *
 * Uso (CPU0):
 *   - en la interrupción de la UART Lite de la IMU: por cada byte,
 *         imu_byte(&g_imu_rx, byte, reloj_ticks());
 *     (o guarda los bytes en un anillo y llama imu_byte() desde el bucle);
 *   - en el bucle de 100 Hz: if (g_imu_rx.nueva) { copiar a g_ugv.imu; g_imu_rx.nueva = 0; }
 *
 * C89 (SDK de Vivado 2014.4). No usa nada de Xilinx: se puede probar en el PC.
 * ============================================================================= */
#ifndef IMU_CMP10A_H
#define IMU_CMP10A_H

#include <stdint.h>

/* --- Signos: de los ejes del módulo (Z arriba) a NED (Z abajo), con su X hacia el frente.
 *     CONFÍRMALOS con la prueba de signos del ICD 10.2 y cambia aquí si hace falta. --- */
#ifndef IMU_SIGNO_ROLL
#  define IMU_SIGNO_ROLL   ( 1.0f)
#endif
#ifndef IMU_SIGNO_PITCH
#  define IMU_SIGNO_PITCH  (-1.0f)
#endif
#ifndef IMU_SIGNO_YAW
#  define IMU_SIGNO_YAW    (-1.0f)   /* rumbo relativo 6 ejes: ψ = −yaw */
#endif
#define IMU_SIGNO_P  IMU_SIGNO_ROLL
#define IMU_SIGNO_Q  IMU_SIGNO_PITCH
#define IMU_SIGNO_R  IMU_SIGNO_YAW   /* r = −gz */

#define IMU_TRAMA_LEN  11u

typedef struct {
    /* --- última medida completa (0x51 + 0x52 + 0x53), ya en NED --- */
    float    roll, pitch, yaw;        /* ° (yaw del módulo convertido: solo log/comparar) */
    float    p_dps, q_dps, r_dps;     /* °/s */
    int16_t  ax_mg, ay_mg, az_mg;     /* mg, ejes del módulo */
    int16_t  temp_cc;                 /* centésimas de °C (4.º valor de 0x51) */
    int16_t  mag[3];                  /* crudo (solo si RSW incluye 0x54) */
    uint32_t tick;                    /* tick capturado en el 0x55 de la 0x51 */
    volatile uint8_t nueva;           /* 1 = medida completa sin usar (la pone imu_byte) */

    /* --- estadísticas para GRIFO_SENSOR_HEALTH (bit 2) --- */
    uint32_t tramas_ok;               /* frames_ok[2] */
    uint32_t tramas_err;              /* frames_err[2]: checksum mal o tipo desconocido */
    uint32_t medidas;                 /* conjuntos completos */

    /* --- interno --- */
    uint8_t  buf[IMU_TRAMA_LEN];
    uint8_t  n;
    uint8_t  tiene;                   /* bits: 1 = 0x51, 2 = 0x52 del conjunto en curso */
    uint32_t tick_trama, tick_conj;
    float    t_p, t_q, t_r;           /* giro del conjunto en curso */
    int16_t  t_ax, t_ay, t_az, t_temp;
} ImuRx;

void imu_iniciar(ImuRx *r);

/* Pasa un byte recibido. 'tick' = reloj_ticks() al recibirlo.
 * Devuelve 1 si con este byte se completó una medida (r->nueva queda a 1). */
int  imu_byte(ImuRx *r, uint8_t b, uint32_t tick);

/* Comandos de 5 bytes (FF AA reg datoL datoH) por si algún día se configura desde la Zynq.
 * Orden: imu_cmd_desbloquear → imu_cmd_escribir(...) → imu_cmd_guardar.
 * Cada función llena 'cmd' (5 bytes) para enviarlo por la UART. */
void imu_cmd_escribir(uint8_t cmd[5], uint8_t reg, uint16_t valor);
void imu_cmd_desbloquear(uint8_t cmd[5]);              /* FF AA 69 88 B5 */
void imu_cmd_guardar(uint8_t cmd[5]);                  /* FF AA 00 00 00 */

/* Registros útiles (ICD 10.2) */
#define IMU_REG_RSW    0x02u   /* contenido: 0x000E = acel + giro + ángulos */
#define IMU_REG_RRATE  0x03u   /* 0x09 = 100 Hz, 0x0B = 200 Hz */
#define IMU_REG_AXIS6  0x24u   /* 1 = 6 ejes, 0 = 9 ejes */

#endif
