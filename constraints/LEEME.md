# constraints/ · Restricciones (.xdc)

El `.xdc` de la Zybo con los pines usados: encoders, PWM, servo, canales de la radio, UART.
Anota en un comentario junto a cada pin a qué cable o conector va.

## UART Lite: fija los baudios en el block design

El AXI UART Lite viene por defecto a **9600 baudios** (así está `axi_uartlite_COMMS` en tu
diseño `System_Comms`). Para GRIFO todas van a **115200, 8N1**: doble clic en cada UART Lite →
*Baud Rate* = 115200, o en Tcl:

```tcl
set_property -dict [list CONFIG.C_BAUDRATE {115200}] [get_bd_cells axi_uartlite_XBEE]
```
