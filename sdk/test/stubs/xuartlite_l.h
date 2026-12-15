#include "xil_io.h"
#define XUL_RX_FIFO_OFFSET        0
#define XUL_TX_FIFO_OFFSET        4
#define XUL_STATUS_REG_OFFSET     8
#define XUL_CONTROL_REG_OFFSET    12
#define XUL_SR_RX_FIFO_VALID_DATA 0x01
#define XUL_SR_TX_FIFO_EMPTY      0x04
#define XUL_SR_TX_FIFO_FULL       0x08
#define XUL_SR_OVERRUN_ERROR      0x20
#define XUL_CR_FIFO_TX_RESET      0x01
#define XUL_CR_FIFO_RX_RESET      0x02
#define XUL_CR_ENABLE_INTR        0x10
#define XUartLite_ReadReg(b,o)    Xil_In32((b)+(o))
#define XUartLite_WriteReg(b,o,v) Xil_Out32((b)+(o),(v))
