/* =============================================================================
 * reloj.h · Tiempo común de las dos CPU 
 * =============================================================================
 * Usa el Global Timer del PS (64 bits, a la mitad del reloj de la CPU: 325 MHz en la Zybo).
 * Es UNO solo para los dos núcleos, así que la CPU0 y la CPU1 leen la misma hora sin
 * pasar nada por la memoria compartida. No ocupa nada de la PL.
 *
 *   reloj_ticks()  → "ticks" de 10 ms desde el arranque (la unidad del ICD: 100 = 1 s).
 *   reloj_us()     → microsegundos (para medir cuánto tarda el control, por ejemplo).
 *
 * Las interrupciones periódicas (100/50/10/5/1 Hz) NO salen de aquí: las dan los
 * fit_timer de la PL (ver timers_fit.h). Este reloj solo pone la hora a los datos.
 * ============================================================================= */
#ifndef RELOJ_H
#define RELOJ_H

#include <stdint.h>
#include "xparameters.h"
#include "xtime_l.h"        /* XTime_GetTime(), COUNTS_PER_SECOND */
#include "xil_io.h"

#define RELOJ_GT_CONTROL  0xF8F00208u   /* Global Timer Control Register */

/* Solo la CPU0, al arrancar: enciende el Global Timer si el FSBL no lo hizo.
 * No lo pone a cero (la CPU1 puede estar leyéndolo). */
static void reloj_iniciar(void)
{
    uint32_t c = Xil_In32(RELOJ_GT_CONTROL);
    if ((c & 1u) == 0u) Xil_Out32(RELOJ_GT_CONTROL, c | 1u);
}

static uint32_t reloj_ticks(void)
{
    XTime t;
    XTime_GetTime(&t);
    return (uint32_t)(t / (XTime)(COUNTS_PER_SECOND / 100u));
}

static uint32_t reloj_us(void)
{
    XTime t;
    XTime_GetTime(&t);
    return (uint32_t)(t / (XTime)(COUNTS_PER_SECOND / 1000000u));
}

#endif
