/* Sustituto para probar en el PC: captura lo que la CPU1 escribe en la FIFO de salida del XBee. */
#ifndef STUB_XIL_IO_H
#define STUB_XIL_IO_H
#include <stdint.h>
#ifndef U32_DEF
#define U32_DEF
typedef uint32_t u32;
#endif
extern uint32_t stub_tick;                 /* lo que devuelve MAINLOOP_COUNTER */
extern uint8_t  stub_tx[65536];            /* bytes enviados al XBee */
extern uint32_t stub_tx_n;
uint32_t Xil_In32(uint32_t a);
void     Xil_Out32(uint32_t a, uint32_t v);
#endif
