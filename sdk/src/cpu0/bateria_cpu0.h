/* =============================================================================
 * bateria_cpu0.h · Umbrales de batería por celda y carga restante (ICD 10.7) · CPU0
 * =============================================================================
 * Cada 100 ms (leer_bateria) con la última trama $BAT que publicó la CPU1:
 *   - voltaje filtrado con un paso bajo de 2 s (al acelerar cae un momento: no debe disparar);
 *   - celdas: CELDAS (3 o 6) o, con 0, detectadas en la primera medida (> 13.5 V → 6S);
 *   - estado por celda, cada uno tras 3 s seguidos por debajo y sin rearmarse al subir:
 *       1 aviso      < VCELDAAVISO (3.50)  evento 7 + AUTO se rechaza
 *       2 crítica    < VCELDACRIT  (3.30)  en AUTO → RTL (sin Home → HOLD)
 *       3 protección < VCELDAHOLD  (3.20)  HOLD en cualquier modo; MANUAL solo bajando
 *                                          otra vez el interruptor (decisión del piloto)
 *   - carga restante: 100·(1 − mAh/CAPACIDAD); sin corriente, por el voltaje (orientativa);
 *   - sin tramas $BAT 1 s: aviso una vez, restante −1, sin protección por voltaje.
 *   - compensación de voltaje del PWM: u·MOTORVNOM/V_bat (solo si GRIFO envió MOTORVNOM).
 * C89. No usa nada de Xilinx: se puede probar en el PC.
 * ============================================================================= */
#ifndef BATERIA_CPU0_H
#define BATERIA_CPU0_H

#include <stdint.h>
#include "estado_ugv.h"

#define BAT_DT        0.1f     /* se llama a 10 Hz */
#define BAT_TAU       2.0f     /* s, filtro del voltaje */
#define BAT_SEGUIDOS  30u      /* 3 s a 10 Hz */
#define BAT_6S_MV     13500u

/* Lo que debe hacer la CPU0 tras bat_tick() */
enum { BAT_NADA = 0, BAT_A_RTL = 1, BAT_A_HOLD = 2 };

typedef struct {
    float    v_filt;               /* mV */
    uint8_t  inicializado;
    uint8_t  cuenta[4];            /* décimas seguidas por debajo de cada umbral (1..3) */
    uint8_t  avisado_sin_medida;
} ProtBateria;

void bat_iniciar(ProtBateria *p);

/* 'nueva' = copia de la CPU1 (mc_leer_bateria). Rellena u->bateria (crudo + filtrado,
 * celdas, estado, restante_pct), envía los eventos 7 y devuelve BAT_NADA/BAT_A_RTL/BAT_A_HOLD. */
int  bat_tick(ProtBateria *p, EstadoUgv *u, const Bateria *nueva);

/* Factor de compensación de voltaje del PWM (1 si no hay MOTORVNOM o medida). */
float bat_factor_pwm(const EstadoUgv *u);

#endif
