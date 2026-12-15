/* =============================================================================
 * amp_config.h · Qué núcleo atiende cada interrupción y direcciones de la PL
 * =============================================================================
 * Recomendación para Vivado: nombra las instancias así, y xparameters.h dará
 * las direcciones solas:  axi_uartlite_gps, axi_uartlite_imu, axi_uartlite_xbee,
 * axi_uartlite_rpi, ticks_grifo_0.
 *
 * IDs del GIC: IRQ_F2P[0..7] = 61..68. El orden es el de las entradas del bloque Concat.
 *   IRQ_F2P[0] ticks_grifo      → CPU0
 *   IRQ_F2P[1] UART Lite GPS    → CPU0
 *   IRQ_F2P[2] UART Lite IMU    → CPU0
 *   IRQ_F2P[3] UART Lite XBee   → CPU1
 *   IRQ_F2P[4] UART Lite RPi4   → CPU1
 * ============================================================================= */
#ifndef AMP_CONFIG_H
#define AMP_CONFIG_H

#define IRQ_TICKS   61u
#define IRQ_GPS     62u
#define IRQ_IMU     63u
#define IRQ_XBEE    64u
#define IRQ_RPI     65u

#ifndef XBEE_BASE
#  ifdef XPAR_AXI_UARTLITE_XBEE_BASEADDR
#    define XBEE_BASE XPAR_AXI_UARTLITE_XBEE_BASEADDR
#  else
#    define XBEE_BASE 0x42C20000u   /* cópiala del Address Editor si cambia */
#  endif
#endif

/* Dirección donde empieza el programa de la CPU1 (la de su linker script, ver LEEME_AMP.md). */
#define CPU1_INICIO 0x02000000u

/* MAVLink */
#define UGV_SYSID   1u
#define UGV_COMPID  1u      /* MAV_COMP_ID_AUTOPILOT1 */

#endif
