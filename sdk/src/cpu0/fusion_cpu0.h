/* =============================================================================
 * fusion_cpu0.h · Fusión del rumbo IMU + GPS (filtro complementario, ICD 10.2) · CPU0
 * =============================================================================
 *   Cada medida de la IMU (100 Hz):  ψ̂ ← ψ̂ + (r − b̂)·dt                (giróscopo)
 *   Cada época fiable del GPS (5 Hz): e = cog − ψ̂
 *                                     ψ̂ ← ψ̂ + (dt/FUSTAU)·e             (corrige el rumbo)
 *                                     b̂ ← b̂ − FUSKBIAS·e·dt             (corrige el sesgo)
 *   Época fiable: fix 3D o mejor, cog válido, v_gps > FUSVMIN, avanzando (encoders)
 *   y sin girar fuerte (|r| < FUS_R_MAX: en curva el cog va retrasado).
 *
 * Añadidos al ICD:
 *   - Arranque: ψ̂ se inicializa con el cog cuando 3 épocas fiables seguidas coinciden (±10°).
 *     Hasta entonces rumbo_valido = 0 (AUTO y RTL lo exigen).
 *   - Parado (encoders a 0 durante 1 s), el giro real es 0: b̂ se ajusta a la media del
 *     giróscopo (constante FUS_TAU_PARADO). Así el rumbo apenas deriva mientras espera.
 *   - Sin IMU durante 1 s: rumbo_valido = 0 (vuelve solo al volver la IMU).
 *
 * C89. No usa nada de Xilinx: se puede probar en el PC.
 * ============================================================================= */
#ifndef FUSION_CPU0_H
#define FUSION_CPU0_H

#include <stdint.h>
#include "estado_ugv.h"

#define FUS_R_MAX        30.0f    /* °/s: con más guiñada no se usa el cog */
#define FUS_TAU_PARADO   5.0f     /* s: filtro del sesgo parado */
#define FUS_SESGO_MAX    5.0f     /* °/s: límite de b̂ */
#define FUS_IMU_TIMEOUT  100u     /* ticks (1 s) */

typedef struct {
    /* parámetros (ICD 10.2: FUSTAU, FUSVMIN, FUSKBIAS) */
    float    tau, vmin, kbias;

    float    psi, sesgo;
    uint8_t  inicializado;
    uint8_t  corrigio;            /* 1 = la última época del GPS corrigió (log) */
    float    ultimo_error;        /* e de la última corrección, ° (log) */
    uint32_t tick_imu;            /* de la última medida usada */
    uint32_t epoca_ant;           /* tick_epoca del GPS ya procesada */
    uint8_t  n_coinciden;         /* épocas fiables seguidas para arrancar */
    float    cog_ant;
    uint16_t ticks_parado;
} FusionRumbo;

void fus_iniciar(FusionRumbo *f);

/* En cada tick de 100 Hz, después de leer_sensores(). Consume imu.medida_nueva
 * y escribe u->fusion (rumbo_fusionado 0..360, sesgo_gyro_dps, rumbo_valido). */
void fus_tick(FusionRumbo *f, EstadoUgv *u, uint32_t tick);

#endif
