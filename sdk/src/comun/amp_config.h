/* =============================================================================
 * amp_config.h · Qué núcleo atiende cada interrupción y direcciones de la PL
 * =============================================================================
 * Reparto (dic. 2026):
 *   CPU0 (ARM0) · control: IMU, GPS M9N, DGPS F9P (futuro), encoders, radio Futaba, guiado, control,
 *                 PWM de motores (MDD10A) y PWM del servo S3102.
 *   CPU1 (ARM1) · comunicaciones: MAVLink por el XBee, RPi4 (y lidar futuro), log en la SD y batería (Pico).
 *
 * Recomendación para Vivado: nombra las instancias así, y xparameters.h dará
 * las direcciones solas:  axi_uartlite_gps, axi_uartlite_imu, axi_uartlite_xbee,
 * axi_uartlite_rpi, ticks_grifo_0.
 *
 * Esquema de tu prueba ASM_TEST1 (probado en la Zybo):
 *
 * CPU0 · GIC. IRQ_F2P[0..7] = IDs 61..68, en el orden de las entradas de xlconcat_0:
 *   In0 ticks_grifo/irq      → 61
 *   In1 UART Lite GPS        → 62
 *   In2 UART Lite IMU        → 63
 *   In3 UART Lite F9P (DGPS) → 64   (futuro: cuando compres el ZED-F9P)
 *
 * CPU1 · AXI INTC (axi_intc_0) cuya salida irq va a Core1_nIRQ del PS
 * (Zynq → Interrupts → PL-PS Interrupt Ports → Core1_nIRQ). Entradas por xlconcat_1:
 *   In0 ticks_grifo/irq1     → bit 0
 *   In1 UART Lite XBee       → bit 1
 *   In2 UART Lite RPi4       → bit 2
 *   In3 UART Lite BAT (Pico) → bit 3   (trama $BAT, ICD 10.7)
 *   (las 4 son de nivel alto: en el INTC, Interrupt Type = Level, Level = Active High)
 * ============================================================================= */
#ifndef AMP_CONFIG_H
#define AMP_CONFIG_H

#define IRQ_TICKS   61u
#define IRQ_GPS     62u
#define IRQ_IMU     63u
#define IRQ_DGPS    64u     /* ZED-F9P (futuro) */

/* Entradas del AXI INTC de la CPU1 */
#define INTC_TICKS  0u
#define INTC_XBEE   1u
#define INTC_RPI    2u
#define INTC_BAT    3u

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

/* MAVLink */
#define UGV_SYSID   1u
#define UGV_COMPID  1u      /* MAV_COMP_ID_AUTOPILOT1 */

#endif
