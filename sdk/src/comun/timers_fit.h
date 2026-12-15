/* =============================================================================
 * timers_fit.h · Interrupciones periódicas de cada CPU con fit_timer (como ASM_TEST1)
 * =============================================================================
 * Cada ritmo es un IP "Fixed Interval Timer" (fit_timer v2.0) de Xilinx: un contador que,
 * al desbordarse cada C_NO_CLOCKS ciclos, da un pulso de 1 ciclo en su salida Interrupt.
 * No tiene registros ni bus AXI: no hay nada que configurar ni que limpiar desde C.
 *
 * Reloj de los FIT: FCLK_CLK1 = 1 MHz (igual que en tu ASM_TEST1), con su reset del
 * proc_sys_reset que tiene slowest_sync_clk = FCLK_CLK1.
 *
 *   Instancia             C_NO_CLOCKS   Ritmo    Va a
 *   fit_cpu0_100hz           10 000     100 Hz   xlconcat_0 In0 → GIC ID 61  (y latch de encoders)
 *   fit_cpu0_50hz            20 000      50 Hz   xlconcat_0 In1 → GIC ID 62
 *   fit_cpu0_10hz           100 000      10 Hz   xlconcat_0 In2 → GIC ID 63
 *   fit_cpu1_100hz           10 000     100 Hz   xlconcat_1 In0 → axi_intc_0 bit 0
 *   fit_cpu1_5hz            200 000       5 Hz   xlconcat_1 In1 → axi_intc_0 bit 1
 *   fit_cpu1_1hz          1 000 000       1 Hz   xlconcat_1 In2 → axi_intc_0 bit 2
 *
 *   C_NO_CLOCKS = f_reloj / f_ritmo. Con FCLK_CLK1 = 1 MHz: 1 000 000 / ritmo.
 *   (Si usas FCLK_CLK0 = 100 MHz, multiplica por 100.)  C_INACCURACY = 0.
 *
 * Todos arrancan juntos al soltar el reset, así que los ritmos de las dos CPU van en fase.
 * La ISR de cada FIT solo levanta un bit de evento; el trabajo se hace en el bucle principal.
 * ============================================================================= */
#ifndef TIMERS_FIT_H
#define TIMERS_FIT_H

/* Bits de evento (los levanta la ISR de cada FIT) */
#define EV_100HZ  0x01u
#define EV_50HZ   0x02u
#define EV_10HZ   0x04u
#define EV_5HZ    0x08u
#define EV_1HZ    0x10u

/* Frecuencia del reloj de los FIT y C_NO_CLOCKS de cada uno (para comprobar en Vivado) */
#define FIT_RELOJ_HZ    1000000u
#define FIT_NO_CLOCKS(hz) (FIT_RELOJ_HZ / (hz))

#endif
