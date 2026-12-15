/* =============================================================================
 * perifericos_pl.h · Drivers de TUS IP empaquetados (los de tu proyecto en Drive)
 * =============================================================================
 * Solo los usa la CPU0 (control). Registros tal como están en tu VHDL:
 *
 *   IP                    Registro 0 (offset 0x00)                         Reloj
 *   GEARMOTOR_DECODER R/L  [15:0] cuentas ×4 en la última ventana de ~100 ms 100 MHz
 *                          (sin signo; se actualiza cada 110 ms: CLK_DIV_100ms
 *                           cuenta 100 ms y descansa 10 ms)
 *   RX_RCV_0..4 (CH1..CH5) [15:0] ancho del pulso en ciclos de 5 MHz          5 MHz
 *                          (1000 µs = 5000, 2000 µs = 10000)
 *   PWM_2KHZ_PULSE L/R     [15:0] duty en ciclos de 100 MHz; periodo 50 000    100 MHz
 *                          (2 kHz; 0 = parado, 50 000 = 100 %)
 *   MOTOR_LF/LR/RF/RR      [0] nivel del pin de sentido (0/1)
 *   STD_SERVO              [17:0] ancho en ciclos de 100 MHz; periodo 20 ms    100 MHz
 *                          (1 µs = 100: 1500 µs = 150 000)
 *   MAINLOOP_COUNTER       [31:0] ticks de 100 Hz desde el reset               100 MHz
 *
 * Las direcciones salen de xparameters.h con los nombres de tu block design
 * (jerarquías INPUTS_ y OUTPUTS_). Si cambian, ponlas aquí desde el Address Editor.
 * ============================================================================= */
#ifndef PERIFERICOS_PL_H
#define PERIFERICOS_PL_H

#include <stdint.h>
#include "xparameters.h"
#include "xil_io.h"

/* ---------- direcciones (las de tu design_1; las de respaldo son de ejemplo) ---------- */
#ifdef XPAR_INPUTS_GEARMOTOR_DECODER_R_S00_AXI_BASEADDR
#  define ENC_R_BASE XPAR_INPUTS_GEARMOTOR_DECODER_R_S00_AXI_BASEADDR
#  define ENC_L_BASE XPAR_INPUTS_GEARMOTOR_DECODER_L_S00_AXI_BASEADDR
#else
#  define ENC_R_BASE 0x43C00000u
#  define ENC_L_BASE 0x43C10000u
#endif
#ifdef XPAR_INPUTS_RADIO_RECEIVER_RX_RCV_0_S00_AXI_BASEADDR
#  define RC_CH1_BASE XPAR_INPUTS_RADIO_RECEIVER_RX_RCV_0_S00_AXI_BASEADDR
#  define RC_CH2_BASE XPAR_INPUTS_RADIO_RECEIVER_RX_RCV_1_S00_AXI_BASEADDR
#  define RC_CH3_BASE XPAR_INPUTS_RADIO_RECEIVER_RX_RCV_2_S00_AXI_BASEADDR
#  define RC_CH4_BASE XPAR_INPUTS_RADIO_RECEIVER_RX_RCV_3_S00_AXI_BASEADDR
#  define RC_CH5_BASE XPAR_INPUTS_RADIO_RECEIVER_RX_RCV_4_S00_AXI_BASEADDR
#else
#  define RC_CH1_BASE 0x43C20000u
#  define RC_CH2_BASE 0x43C30000u
#  define RC_CH3_BASE 0x43C40000u
#  define RC_CH4_BASE 0x43C50000u
#  define RC_CH5_BASE 0x43C60000u
#endif
#ifdef XPAR_OUTPUTS_MOTOR_L_CONTROL_PWM_2KHZ_PULSE_L_S00_AXI_BASEADDR
#  define PWM_L_BASE  XPAR_OUTPUTS_MOTOR_L_CONTROL_PWM_2KHZ_PULSE_L_S00_AXI_BASEADDR
#  define PWM_R_BASE  XPAR_OUTPUTS_MOTOR_R_CONTROL_PWM_2KHZ_PULSE_R_S00_AXI_BASEADDR
#  define DIR_LF_BASE XPAR_OUTPUTS_MOTOR_L_CONTROL_MOTOR_LF_S00_AXI_BASEADDR
#  define DIR_LR_BASE XPAR_OUTPUTS_MOTOR_L_CONTROL_MOTOR_LR_S00_AXI_BASEADDR
#  define DIR_RF_BASE XPAR_OUTPUTS_MOTOR_R_CONTROL_MOTOR_RF_S00_AXI_BASEADDR
#  define DIR_RR_BASE XPAR_OUTPUTS_MOTOR_R_CONTROL_MOTOR_RR_S00_AXI_BASEADDR
#else
#  define PWM_L_BASE  0x43C70000u
#  define PWM_R_BASE  0x43C80000u
#  define DIR_LF_BASE 0x43C90000u
#  define DIR_LR_BASE 0x43CA0000u
#  define DIR_RF_BASE 0x43CB0000u
#  define DIR_RR_BASE 0x43CC0000u
#endif
#ifndef SERVO_BASE
#  define SERVO_BASE  0x43CD0000u   /* pon aquí XPAR_..._STD_SERVO_..._S00_AXI_BASEADDR */
#endif
/* MAINLOOP_BASE está en amp_config.h (lo leen las dos CPU, ver reloj.h). */
#include "amp_config.h"

/* ---------- constantes de tus IP ---------- */
/* PWM del MDD10A a 20 kHz: 100 MHz / 5000. Si tu PWM_2KHZ sigue con counter = 49 999 (2 kHz),
 * pon 50000: con 5000 y el IP a 2 kHz los motores solo llegarían al 10 % (falla del lado seguro). */
#ifndef PWM_PERIODO
#  define PWM_PERIODO    5000u
#endif
#define SERVO_CICLOS_US  100u      /* STD_SERVO: 100 ciclos de 100 MHz = 1 µs */
#define RC_CICLOS_US     5u        /* RX_RCV: 5 ciclos de 5 MHz = 1 µs */
#define ENC_VENTANA_S    0.100f    /* CLK_DIV_100ms: cuenta durante 100 ms */
#define ENC_PERIODO_TICKS 11u      /* ...y se actualiza cada 110 ms = 11 ticks */

/* ---------------- entradas ---------------- */
static uint16_t enc_leer_r(void) { return (uint16_t)(Xil_In32(ENC_R_BASE) & 0xFFFFu); }
static uint16_t enc_leer_l(void) { return (uint16_t)(Xil_In32(ENC_L_BASE) & 0xFFFFu); }

/* Ancho del canal en µs (0 = sin pulso). canal 1..5 */
static uint16_t rc_leer_us(unsigned canal)
{
    static const uint32_t base[5] = { RC_CH1_BASE, RC_CH2_BASE, RC_CH3_BASE, RC_CH4_BASE, RC_CH5_BASE };
    if (canal < 1u || canal > 5u) return 0u;
    return (uint16_t)((Xil_In32(base[canal - 1u]) & 0xFFFFu) / RC_CICLOS_US);
}


/* ---------------- salidas ---------------- */
/* Un canal del Cytron MDD10A, en modo signo-magnitud: PWM = magnitud, DIR = sentido.
 * milesimas con signo (-1000..+1000): DIR = 1 adelante, DIR = 0 atrás (si sale al revés,
 * usa INVERTIRMOTORIZQ / INVERTIRMOTORDER, no cambies cables).
 * Cableado: PWM_OUT_x → PWMx del MDD10A y MOTOR_xF → DIRx. MOTOR_xR no se usa con el MDD10A
 * (viene de tus IP para un L298N): se deja siempre a 0. Con PWM = 0 el motor se para,
 * sea cual sea DIR; DIR se deja como estaba para no conmutar sin necesidad. */
static void motor_escribir(uint32_t pwm, uint32_t pin_dir, uint32_t pin_sin_uso, int16_t milesimas)
{
    uint32_t m = (uint32_t)(milesimas < 0 ? -milesimas : milesimas);
    if (m > 1000u) m = 1000u;
    Xil_Out32(pin_sin_uso, 0u);
    if (milesimas > 0)      Xil_Out32(pin_dir, 1u);
    else if (milesimas < 0) Xil_Out32(pin_dir, 0u);
    Xil_Out32(pwm, m * (PWM_PERIODO / 1000u));
}

static void motores_escribir(int16_t izq, int16_t der)
{
    motor_escribir(PWM_L_BASE, DIR_LF_BASE, DIR_LR_BASE, izq);
    motor_escribir(PWM_R_BASE, DIR_RF_BASE, DIR_RR_BASE, der);
}

/* Servo S3102: ancho en µs, limitado a 900..2100 por seguridad (además de PWMMIN..PWMMAX). */
static void servo_escribir_us(uint16_t us)
{
    if (us < 900u)  us = 900u;
    if (us > 2100u) us = 2100u;
    Xil_Out32(SERVO_BASE, (uint32_t)us * SERVO_CICLOS_US);
}

#endif
