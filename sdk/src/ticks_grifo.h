/* =============================================================================
 * ticks_grifo.h · Driver del bloque ticks_grifo (hdl/ticks_grifo.vhd)
 * =============================================================================
 * Base de tiempo a 100 Hz y 8 canales de interrupción (100/50/10/5/1 Hz por defecto).
 *
 * Uso típico (ver ejemplo_planificador.c):
 *   - la interrupción del bloque llama a tg_atender(), que devuelve QUÉ canales dispararon;
 *   - la rutina de interrupción solo guarda esos bits en una variable;
 *   - el bucle principal mira la variable y hace el trabajo (control, enviar MAVLink…).

 * Probado para el SDK de Vivado 2014.4 (C89 / gnu89) y versiones posteriores.
 * ============================================================================= */
#ifndef TICKS_GRIFO_H
#define TICKS_GRIFO_H

#include <stdint.h>

/* Dirección del bloque: cópiala del Address Editor de Vivado (columna "Master Base Address").
 * Si empaquetas el bloque como IP, xparameters.h la da como XPAR_TICKS_GRIFO_0_BASEADDR. */
#ifndef TG_BASE
#  ifdef XPAR_TICKS_GRIFO_0_BASEADDR
#    define TG_BASE XPAR_TICKS_GRIFO_0_BASEADDR
#  else
#    define TG_BASE 0x43C00000u
#  endif
#endif

/* Línea de interrupción en el GIC: IRQ_F2P[0] es el ID 61 en la Zynq-7000
 * (IRQ_F2P[1] = 62 … IRQ_F2P[7] = 68). Cámbialo si usas otra entrada del xlconcat. */
#ifndef TG_IRQ_ID
#  define TG_IRQ_ID 61u
#endif

/* Registros */
#define TG_CTRL      0x00u   /* bit0 marcha, bit1 reinicio */
#define TG_TICKS     0x04u   /* ticks a 100 Hz (al leerlo se congela SUBTICKS) */
#define TG_SUBTICKS  0x08u   /* µs dentro del tick */
#define TG_PENDING   0x0Cu   /* bits de canales disparados; se limpian escribiendo 1 */
#define TG_IRQ_EN    0x10u   /* qué canales generan interrupción */
#define TG_ID        0x14u   /* 0x47524946 = "GRIF" */
#define TG_CANAL(n)  (0x20u + 4u * (uint32_t)(n))   /* DIV (bits 15..0) y FASE (bits 31..16) */

#define TG_ID_ESPERADO 0x47524946u

/* Canales por defecto (los mismos que pone el VHDL al arrancar) */
#define TG_CH_100HZ  0
#define TG_CH_50HZ   1
#define TG_CH_10HZ   2
#define TG_CH_5HZ    3
#define TG_CH_1HZ    4

#define TG_EV_100HZ  (1u << TG_CH_100HZ)
#define TG_EV_50HZ   (1u << TG_CH_50HZ)
#define TG_EV_10HZ   (1u << TG_CH_10HZ)
#define TG_EV_5HZ    (1u << TG_CH_5HZ)
#define TG_EV_1HZ    (1u << TG_CH_1HZ)

/* Comprueba el ID, reinicia los contadores, pone los canales por defecto
 * y habilita sus interrupciones. Devuelve 0 si todo va bien, -1 si el bloque no responde. */
int      tg_iniciar(void);

/* Cambia un canal: dispara cada 'div' ticks (0 = apagado), en el tick 'fase' (0..div-1). */
void     tg_canal(int n, uint16_t div, uint16_t fase);

/* Ticks a 100 Hz desde el arranque (time_boot_ms = ticks × 10). */
uint32_t tg_ticks(void);

/* Ticks y µs dentro del tick, leídos juntos (marca de tiempo fina). */
void     tg_marca(uint32_t *ticks, uint32_t *us);

/* Para la rutina de interrupción: lee qué canales dispararon, los limpia y los devuelve. */
uint32_t tg_atender(void);

#endif
