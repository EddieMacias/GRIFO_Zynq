/* ticks_grifo.c · Driver del bloque ticks_grifo (ver ticks_grifo.h) */
#include "ticks_grifo.h"
#include "xil_io.h"

/* u32: así compila con el SDK 2014.4 (no tiene UINTPTR) y con versiones nuevas. */
#define LEE(r)       Xil_In32((u32)(TG_BASE + (r)))
#define ESCRIBE(r,v) Xil_Out32((u32)(TG_BASE + (r)), (u32)(v))

int tg_iniciar(void)
{
    int n;

    if (LEE(TG_ID) != TG_ID_ESPERADO)
        return -1;                       /* dirección mal puesta o bloque sin reloj */

    ESCRIBE(TG_IRQ_EN, 0);
    ESCRIBE(TG_IRQ_EN1, 0);
    tg_canal(TG_CH_100HZ,   1, 0);       /* CPU0: lee sensores y levanta el semáforo */
    tg_canal(TG_CH_50HZ,    2, 0);
    tg_canal(TG_CH_10HZ,   10, 3);       /* fases distintas: 10, 5 y 1 Hz nunca caen juntos */
    tg_canal(TG_CH_5HZ,    20, 5);
    tg_canal(TG_CH_1HZ,   100, 7);
    tg_canal(TG_CH_CPU1,    1, 0);       /* CPU1: control (mismo instante; espera el semáforo) */
    for (n = 6; n < 8; n++)
        tg_canal(n, 0, 0);

    ESCRIBE(TG_CTRL, 0x3);               /* marcha + reinicio de contadores */
    ESCRIBE(TG_PENDING, 0xFF);
    ESCRIBE(TG_IRQ_EN,  TG_CPU0);         /* irq  → GIC (CPU0): 100, 50, 10, 5 y 1 Hz */
    ESCRIBE(TG_IRQ_EN1, TG_CPU1);         /* irq1 → AXI INTC (CPU1): su 100 Hz */
    return 0;
}

void tg_canal(int n, uint16_t div, uint16_t fase)
{
    if (n < 0 || n > 7) return;
    ESCRIBE(TG_CANAL(n), ((uint32_t)fase << 16) | div);
}

uint32_t tg_ticks(void)
{
    return LEE(TG_TICKS);
}

void tg_marca(uint32_t *ticks, uint32_t *us)
{
    *ticks = LEE(TG_TICKS);              /* esta lectura congela SUBTICKS */
    *us    = LEE(TG_SUBTICKS);
}

uint32_t tg_atender(uint32_t mascara)
{
    uint32_t p = LEE(TG_PENDING) & mascara & 0xFFu;
    if (p)
        ESCRIBE(TG_PENDING, p);          /* W1C: limpia solo los canales de este núcleo */
    return p;
}
