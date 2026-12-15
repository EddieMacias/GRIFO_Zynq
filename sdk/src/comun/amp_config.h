/* =============================================================================
 * amp_config.h · Qué núcleo atiende cada interrupción y direcciones de la PL
 * =============================================================================
 * Reparto (dic. 2026):
 *   CPU0 (ARM0) · entradas y comunicaciones: IMU, GPS, radio, encoders, batería (Pico),
 *                 XBee (MAVLink con GRIFO) y RPi4 (lidar en el futuro).
 *   CPU1 (ARM1, la "ARM2" de tus notas) · fusión, FSM de modo, guiado, PID,
 *                 PWM de motores y servo, y log en la SD.
 *
 * Recomendación para Vivado: nombra las instancias así, y xparameters.h dará
 * las direcciones solas:  axi_uartlite_gps, axi_uartlite_imu, axi_uartlite_bat,
 * axi_uartlite_xbee, axi_uartlite_rpi, ticks_grifo_0.
 *
 * CPU0 · GIC. IRQ_F2P[0..7] = IDs 61..68, en el orden de las entradas de xlconcat_0:
 *   In0 ticks_grifo/irq      → 61
 *   In1 UART Lite GPS        → 62
 *   In2 UART Lite IMU        → 63
 *   In3 UART Lite BAT (Pico) → 64   (trama $BAT, ICD 10.7)
 *   In4 UART Lite XBee       → 65
 *   In5 UART Lite RPi4       → 66   (HEARTBEAT; lidar en el futuro)
 *
 * CPU1 · AXI INTC (axi_intc_0) → Core1_nIRQ, como en ASM_TEST1. Una sola entrada:
 *   In0 ticks_grifo/irq1     → bit 0   (nivel alto: Interrupt Type = Level, Active High)
 * ============================================================================= */
#ifndef AMP_CONFIG_H
#define AMP_CONFIG_H

#define IRQ_TICKS   61u
#define IRQ_GPS     62u
#define IRQ_IMU     63u
#define IRQ_BAT     64u
#define IRQ_XBEE    65u
#define IRQ_RPI     66u

/* Entrada del AXI INTC de la CPU1 */
#define INTC_TICKS  0u

#ifndef INTC1_ID
#  define INTC1_ID  XPAR_INTC_0_DEVICE_ID
#endif

#ifndef IMU_BASE
#  ifdef XPAR_AXI_UARTLITE_IMU_BASEADDR
#    define IMU_BASE XPAR_AXI_UARTLITE_IMU_BASEADDR
#  else
#    define IMU_BASE 0x42C10000u    /* cópiala del Address Editor si cambia */
#  endif
#endif

#ifndef BAT_BASE
#  ifdef XPAR_AXI_UARTLITE_BAT_BASEADDR
#    define BAT_BASE XPAR_AXI_UARTLITE_BAT_BASEADDR
#  else
#    define BAT_BASE 0x42C40000u    /* cópiala del Address Editor si cambia */
#  endif
#endif

#ifndef XBEE_BASE
#  ifdef XPAR_AXI_UARTLITE_XBEE_BASEADDR
#    define XBEE_BASE XPAR_AXI_UARTLITE_XBEE_BASEADDR
#  else
#    define XBEE_BASE 0x42C20000u   /* cópiala del Address Editor si cambia */
#  endif
#endif

/* Dirección donde empieza el programa de la CPU1 (la de su linker script, ver LEEME_AMP.md). */
#define CPU1_INICIO 0x04000000u   /* ARM1: ORIGIN de su lscript.ld (igual que ASM_TEST1) */

/* La CPU1 espera las medidas del tick actual como mucho este número de vueltas (~1 ms). */
#define CPU1_ESPERA_SENSORES 200000u

/* MAVLink */
#define UGV_SYSID   1u
#define UGV_COMPID  1u      /* MAV_COMP_ID_AUTOPILOT1 */

#endif
