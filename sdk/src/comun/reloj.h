/* =============================================================================
 * reloj.h · Tiempo común de las dos CPU
 * =============================================================================
 *   reloj_ticks()  → ticks de 10 ms desde el arranque (la unidad del ICD: 100 = 1 s).
 *                    Por defecto lee TU IP MAINLOOP_COUNTER (contador de 100 Hz en la PL),
 *                    que las dos CPU leen por AXI igual. Con RELOJ_DESDE_PL = 0 usa el
 *                    Global Timer del PS (por si el IP no está en el diseño).
 *   reloj_us()     → microsegundos del Global Timer (para medir cuánto tarda el control).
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
#include "amp_config.h"      /* MAINLOOP_BASE */

#ifndef RELOJ_DESDE_PL
#  define RELOJ_DESDE_PL 1
#endif

#define RELOJ_GT_CONTROL  0xF8F00208u   /* Global Timer Control Register */

/* Solo la CPU0, al arrancar: enciende el Global Timer (lo usa reloj_us) si el FSBL no lo hizo.
 * No lo pone a cero (la CPU1 puede estar leyéndolo). */
static void reloj_iniciar(void)
{
    uint32_t c = Xil_In32(RELOJ_GT_CONTROL);
    if ((c & 1u) == 0u) Xil_Out32(RELOJ_GT_CONTROL, c | 1u);
}

static uint32_t reloj_ticks(void)
{
#if RELOJ_DESDE_PL
    return Xil_In32(MAINLOOP_BASE);
#else
    XTime t;
    XTime_GetTime(&t);
    return (uint32_t)(t / (XTime)(COUNTS_PER_SECOND / 100u));
#endif
}

static uint32_t reloj_us(void)
{
    XTime t;
    XTime_GetTime(&t);
    return (uint32_t)(t / (XTime)(COUNTS_PER_SECOND / 1000000u));
}

#endif
