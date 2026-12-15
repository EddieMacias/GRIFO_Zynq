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

## `grifo_zybo.xdc`

- **Parte 1:** tu pinout actual (`constraints.xdc` de tu proyecto en Drive), con un comentario por pin.
- **Parte 2:** propuesta comentada para lo que falta: IMU (JD3/JD9), batería (JC8/JC2), RPi4
  (reutiliza la UART del datalogger) y ZED-F9P futuro (JD8/JD2). Descoméntala al confirmar
  los pines en el PCB de Eagle.
- **CH6 (sentido en MANUAL):** el PCB solo tiene 5 entradas de radio. Como CH4 no se usa en el
  ICD, enchufa el cable **RX4** del PCB en la salida **CH6** del R7008SB. La CPU0 ya lee
  `RX_RCV_3` como CH6 (`RC_RX4_ES_CH6 = 1` en `main_cpu0.c`).
