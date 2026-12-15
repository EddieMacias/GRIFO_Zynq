/* =============================================================================
 * bateria_pico.h · Lector de la trama $BAT de la Raspberry Pi Pico (ICD 10.7)
 * =============================================================================
 *   $BAT,<seq>,<mV>,<mA>,<mAh>,<estado>*hh\r\n      (10 Hz, 115200)
 *   hh = XOR de los caracteres entre '$' y '*', en hexadecimal.
 *
 * Uso (CPU0): en la interrupción de la UART Lite BAT, por cada byte
 *     bat_byte(&g_bat_rx, byte, reloj_ticks());
 * y en leer_bateria() (10 Hz) se usan los campos de g_bat_rx.
 * C89, sin nada de Xilinx: se prueba en el PC (sdk/test/test_bateria_pico.c).
 * ============================================================================= */
#ifndef BATERIA_PICO_H
#define BATERIA_PICO_H

#include <stdint.h>

#define BAT_LINEA_MAX 48u

typedef struct {
    /* --- última trama válida --- */
    uint16_t seq;
    int32_t  mv, ma, mah;
    uint8_t  estado;                  /* 0 bien, 1 INA226 sin respuesta, 2 shunt saturado */
    uint32_t tick;                    /* tick al recibir su '$' */
    volatile uint8_t nueva;

    /* --- cuenta de carga que sobrevive a reinicios de la Pico --- */
    int32_t  mah_base;                /* mAh acumulados antes del último reinicio */
    int32_t  mah_total;               /* mah_base + mah */

    /* --- estadísticas --- */
    uint32_t tramas_ok, tramas_err, perdidas, reinicios;

    /* --- interno --- */
    char     linea[BAT_LINEA_MAX];
    uint8_t  n;
    uint8_t  dentro;
    uint8_t  tiene_seq;
    uint32_t tick_dolar;
} BatRx;

void bat_iniciar(BatRx *r);

/* Pasa un byte. Devuelve 1 si con él se completó una trama válida (r->nueva = 1). */
int  bat_byte(BatRx *r, uint8_t c, uint32_t tick);

#endif
