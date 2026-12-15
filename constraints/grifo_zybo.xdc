## =============================================================================
## grifo_zybo.xdc · Pines de la Zybo (xc7z010-1clg400) para GRIFO
## =============================================================================
## Parte 1: TU pinout actual (constraints.xdc / ZYBO_PINOUT.xlsx "Hoja1 (2)"), sin cambios.
## Parte 2: PROPUESTA para lo que falta (IMU, batería, RPi4, CH6, F9P). Está comentada:
##          descoméntala cuando confirmes los pines con tu PCB de Eagle.
## Los nombres de puerto son los de tu design_1_wrapper; si cambias un nombre en el
## block design, cámbialo aquí también.
## Todos son LVCMOS33. "5V" = pasa por el adaptador de nivel de tu PCB.
## =============================================================================

## ---------------- Parte 1 · pinout actual ----------------
## PMOD JB
set_property -dict {PACKAGE_PIN T20 IOSTANDARD LVCMOS33} [get_ports A_L]              ;# JB1  encoder L canal A (3,3 V)
set_property -dict {PACKAGE_PIN U20 IOSTANDARD LVCMOS33} [get_ports RX_CH3]           ;# JB2  Futaba CH3 acelerador (5V)
set_property -dict {PACKAGE_PIN V20 IOSTANDARD LVCMOS33} [get_ports RX_CH2]           ;# JB3  Futaba CH2 (sin uso en el ICD) (5V)
set_property -dict {PACKAGE_PIN W20 IOSTANDARD LVCMOS33} [get_ports RX_CH1]           ;# JB4  Futaba CH1 dirección (5V)
set_property -dict {PACKAGE_PIN Y18 IOSTANDARD LVCMOS33} [get_ports B_L]              ;# JB7  encoder L canal B (3,3 V)
set_property -dict {PACKAGE_PIN Y19 IOSTANDARD LVCMOS33} [get_ports MOTOR_LF]         ;# JB8  motor L adelante / DIR (5V)
set_property -dict {PACKAGE_PIN W18 IOSTANDARD LVCMOS33} [get_ports MOTOR_LR]         ;# JB9  motor L atrás (5V)
set_property -dict {PACKAGE_PIN W19 IOSTANDARD LVCMOS33} [get_ports PWM_OUT_L]        ;# JB10 motor L PWM (ENA) (5V)
## PMOD JC
set_property -dict {PACKAGE_PIN V15 IOSTANDARD LVCMOS33} [get_ports RX_CH5]           ;# JC1  Futaba CH5 modo MAN/HOLD/AUTO (5V)
set_property -dict {PACKAGE_PIN T11 IOSTANDARD LVCMOS33} [get_ports UART_XBEE_rxd]    ;# JC3  XBee → Zybo
set_property -dict {PACKAGE_PIN T10 IOSTANDARD LVCMOS33} [get_ports UART_GPS_txd]     ;# JC4  Zybo → GPS M9N
set_property -dict {PACKAGE_PIN W14 IOSTANDARD LVCMOS33} [get_ports RX_CH4]           ;# JC7  Futaba "CH4": enchúfalo en CH6 del R7008SB (sentido) (5V)
set_property -dict {PACKAGE_PIN T12 IOSTANDARD LVCMOS33} [get_ports UART_XBEE_txd]    ;# JC9  Zybo → XBee
set_property -dict {PACKAGE_PIN U12 IOSTANDARD LVCMOS33} [get_ports UART_GPS_rxd]     ;# JC10 GPS M9N → Zybo
## PMOD JD
set_property -dict {PACKAGE_PIN R14 IOSTANDARD LVCMOS33} [get_ports UART_DATALOG_txd] ;# JD4  datalogger TX
set_property -dict {PACKAGE_PIN U14 IOSTANDARD LVCMOS33} [get_ports PWM_OUT_STEER]    ;# JD7  servo S3102 (5V)
set_property -dict {PACKAGE_PIN V18 IOSTANDARD LVCMOS33} [get_ports UART_DATALOG_rxd] ;# JD10 datalogger RX
## PMOD JE
set_property -dict {PACKAGE_PIN V12 IOSTANDARD LVCMOS33} [get_ports UART_DEBUG2_txd]  ;# JE1  consola de la CPU1 (ARM1)
set_property -dict {PACKAGE_PIN W16 IOSTANDARD LVCMOS33} [get_ports UART_DEBUG2_rxd]  ;# JE2  consola de la CPU1 (ARM1)
set_property -dict {PACKAGE_PIN H15 IOSTANDARD LVCMOS33} [get_ports B_R]              ;# JE4  encoder R canal B (3,3 V)
set_property -dict {PACKAGE_PIN V13 IOSTANDARD LVCMOS33} [get_ports PWM_OUT_R]        ;# JE7  motor R PWM (ENA) (5V)
set_property -dict {PACKAGE_PIN U17 IOSTANDARD LVCMOS33} [get_ports MOTOR_RR]         ;# JE8  motor R atrás (5V)
set_property -dict {PACKAGE_PIN T17 IOSTANDARD LVCMOS33} [get_ports MOTOR_RF]         ;# JE9  motor R adelante / DIR (5V)
set_property -dict {PACKAGE_PIN Y17 IOSTANDARD LVCMOS33} [get_ports A_R]              ;# JE10 encoder R canal A (3,3 V)
## Placa
set_property -dict {PACKAGE_PIN M14 IOSTANDARD LVCMOS33} [get_ports LED0]
set_property -dict {PACKAGE_PIN M15 IOSTANDARD LVCMOS33} [get_ports LED1]
set_property -dict {PACKAGE_PIN G14 IOSTANDARD LVCMOS33} [get_ports LED2]
set_property -dict {PACKAGE_PIN D18 IOSTANDARD LVCMOS33} [get_ports LED3]
set_property -dict {PACKAGE_PIN R18 IOSTANDARD LVCMOS33} [get_ports RST]              ;# BTN0

## ---------------- Parte 2 · PROPUESTA (pines libres de tu hoja) ----------------
## IMU Yahboom CMP10A · UART 115200 · 3,3 V  → la "UART2" libre de JD (sin adaptador)
#set_property -dict {PACKAGE_PIN P14 IOSTANDARD LVCMOS33} [get_ports UART_IMU_txd]    ;# JD3  Zybo → IMU (solo para configurarla; opcional)
#set_property -dict {PACKAGE_PIN V17 IOSTANDARD LVCMOS33} [get_ports UART_IMU_rxd]    ;# JD9  IMU → Zybo
## Batería · Pico + INA226 · UART 115200 · 3,3 V  → spares D1 / D2 de JC
#set_property -dict {PACKAGE_PIN Y14 IOSTANDARD LVCMOS33} [get_ports UART_BAT_rxd]    ;# JC8  Pico TX → Zybo
#set_property -dict {PACKAGE_PIN W15 IOSTANDARD LVCMOS33} [get_ports UART_BAT_txd]    ;# JC2  Zybo → Pico (opcional)
## RPi4 · UART 115200 · 3,3 V  → reutiliza la UART del datalogger (el log ahora va a la SD de la CPU1):
##   renombra UART_DATALOG_* a UART_RPI_* en el block design y aquí (mismos pines R14 / V18).
## ZED-F9P (futuro) · UART 115200  → la "UART1" de JD. OJO: pasa por el adaptador de 5 V de tu
##   PCB; el F9P es de 3,3 V: comprueba que el adaptador entregue 3,3 V a su lado o usa otro pin.
#set_property -dict {PACKAGE_PIN U15 IOSTANDARD LVCMOS33} [get_ports UART_DGPS_txd]   ;# JD8  Zybo → F9P
#set_property -dict {PACKAGE_PIN T15 IOSTANDARD LVCMOS33} [get_ports UART_DGPS_rxd]   ;# JD2  F9P → Zybo
## Libres después de esto: JD1 T14 (servo 2, 5V) y JE3 J15 (D3, 5V).
