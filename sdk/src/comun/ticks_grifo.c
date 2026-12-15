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
    tg_canal(TG_CH_100HZ,   1, 0);       /* bucle de control */
    tg_canal(TG_CH_50HZ,    2, 0);
    tg_canal(TG_CH_10HZ,   10, 3);       /* fases distintas: 10, 5 y 1 Hz nunca caen juntos */
    tg_canal(TG_CH_5HZ,    20, 5);
    tg_canal(TG_CH_1HZ,   100, 7);
    for (n = 5; n < 8; n++)
        tg_canal(n, 0, 0);

    ESCRIBE(TG_CTRL, 0x3);               /* marcha + reinicio de contadores */
    ESCRIBE(TG_PENDING, 0xFF);
    ESCRIBE(TG_IRQ_EN, TG_EV_100HZ | TG_EV_50HZ | TG_EV_10HZ | TG_EV_5HZ | TG_EV_1HZ);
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

uint32_t tg_atender(void)
{
    uint32_t p = LEE(TG_PENDING) & 0xFFu;
    ESCRIBE(TG_PENDING, p);              /* limpia solo lo que se leyó */
    return p;
}
