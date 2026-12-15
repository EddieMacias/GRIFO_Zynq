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
 * axi_uartlite_rpi, axi_uartlite_bat, fit_cpu0_100hz… (ver timers_fit.h).
 *
 * Esquema de tu prueba ASM_TEST1 (probado en la Zybo):
 *
 * CPU0 · GIC. IRQ_F2P[0..7] = IDs 61..68, en el orden de las entradas de xlconcat_0:
 *   In0 fit_cpu0_100hz       → 61   (flanco de subida)
 *   In1 fit_cpu0_50hz        → 62   (flanco de subida)
 *   In2 fit_cpu0_10hz        → 63   (flanco de subida)
 *   In3 UART Lite GPS        → 64
 *   In4 UART Lite IMU        → 65
 *   In5 UART Lite F9P (DGPS) → 66   (futuro: cuando compres el ZED-F9P)
 *   (La interrupción de la AXI UART Lite también es de flanco de subida.)
 *
 * CPU1 · AXI INTC (axi_intc_0) cuya salida irq va a Core1_nIRQ del PS
 * (Zynq → Interrupts → PL-PS Interrupt Ports → Core1_nIRQ). Entradas por xlconcat_1:
 *   In0 fit_cpu1_100hz       → bit 0
 *   In1 fit_cpu1_5hz         → bit 1
 *   In2 fit_cpu1_1hz         → bit 2
 *   In3 UART Lite XBee       → bit 3
 *   In4 UART Lite RPi4       → bit 4
 *   In5 UART Lite BAT (Pico) → bit 5   (trama $BAT, ICD 10.7)
 *   (axi_intc_0: Number of Interrupt Inputs = 6; tipo de cada entrada en "Auto", Vivado lo
 *    toma de cada IP: los FIT y las UART Lite son de flanco de subida.)
 * ============================================================================= */
#ifndef AMP_CONFIG_H
#define AMP_CONFIG_H

#define IRQ_FIT100  61u
#define IRQ_FIT50   62u
#define IRQ_FIT10   63u
#define IRQ_GPS     64u
#define IRQ_IMU     65u
#define IRQ_DGPS    66u     /* ZED-F9P (futuro) */

/* Entradas del AXI INTC de la CPU1 */
#define INTC_FIT100 0u
#define INTC_FIT5   1u
#define INTC_FIT1   2u
#define INTC_XBEE   3u
#define INTC_RPI    4u
#define INTC_BAT    5u

#ifndef INTC1_ID
#  define INTC1_ID  XPAR_INTC_0_DEVICE_ID
#endif

#ifndef GPS_BASE
#  ifdef XPAR_AXI_UARTLITE_GPS_BASEADDR
#    define GPS_BASE XPAR_AXI_UARTLITE_GPS_BASEADDR
#  else
#    define GPS_BASE 0x42C00000u    /* cópiala del Address Editor si cambia */
#  endif
#endif

/* ZED-F9P (futuro): define DGPS_BASE (o añade la UART "DGPS" en Vivado) y la CPU0 lo lee
 * con el mismo parser NMEA. Sin él, no se conecta nada. */
#if !defined(DGPS_BASE) && defined(XPAR_AXI_UARTLITE_DGPS_BASEADDR)
#  define DGPS_BASE XPAR_AXI_UARTLITE_DGPS_BASEADDR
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

/* Tu IP MAINLOOP_COUNTER (contador de 100 Hz): la hora común de las dos CPU (reloj.h). */
#ifndef MAINLOOP_BASE
#  ifdef XPAR_MAINLOOP_COUNTER_0_S00_AXI_BASEADDR
#    define MAINLOOP_BASE XPAR_MAINLOOP_COUNTER_0_S00_AXI_BASEADDR
#  else
#    define MAINLOOP_BASE 0x43CE0000u   /* cópiala del Address Editor */
#  endif
#endif

/* Dirección donde empieza el programa de la CPU1 (la de su linker script, ver LEEME_AMP.md). */
#define CPU1_INICIO 0x04000000u   /* ARM1: ORIGIN de su lscript.ld (igual que ASM_TEST1) */

/* MAVLink */
#define UGV_SYSID   1u
#define UGV_COMPID  1u      /* MAV_COMP_ID_AUTOPILOT1 */

#endif
