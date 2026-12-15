/* =============================================================================
 * guiado_cpu0.h · guiado del UGV (ICD 10.4): de la misión o la radio a las referencias
 * =============================================================================
 * Se llama cada 10 ms (salvo en TUNING, donde manda la consigna de GRIFO). Según el modo:
 *   HOLD    referencias a 0, dirección al centro.
 *   MANUAL  v_ref = sentido (CH6) × acelerador (CH3) × VELMAX; δ_ref = CH1 × ANGULOMAX.
 *   AUTO    persecución pura (pure pursuit) del tramo wp[k-1] → wp[k]: punto objetivo a
 *           LOOKAHEAD metros por delante sobre el tramo → rumbo de referencia, curvatura y
 *           δ_ref (Ackermann). Llega al waypoint dentro de su radio (o al pasarlo de largo) y
 *           sigue con el siguiente; tras el último, HOLD + evento 10.
 *   RTL     igual, en línea recta desde donde estaba hasta Home; al llegar, HOLD + evento 19.
 * Velocidad: VELCRUCERO, frenando al acercarse al último punto, con rampa ACELMAX/FRENADOMAX.
 * Diferencial electrónico (bandera DIFFERENTIAL): k = VIA·tan(δ)/(2·BATALLA).
 * Sin posición GPS válida durante 1 s en AUTO o RTL → HOLD + evento 20.
 * Salidas: g_ugv.guiado.* y control.delta_ref (el control los sigue con sus PID).
 * ============================================================================= */
#ifndef GUIADO_CPU0_H
#define GUIADO_CPU0_H

#include <stdint.h>
#include "estado_ugv.h"

#define EVT_HOME_ALCANZADO 19u
#define EVT_SIN_POSICION   20u

typedef struct {
    uint8_t  modo_ant;
    int32_t  rtl_lat_e7, rtl_lon_e7;   /* punto de partida del RTL */
    float    v_ant;                    /* velocidad de referencia del tick anterior (rampa) */
    uint32_t tick_pos_ok;              /* último tick con posición válida */
} Guia;

void guia_iniciar(Guia *g);
void guia_tick(Guia *g, EstadoUgv *u, uint32_t tick);

/* Útiles (también para las pruebas): rumbo y distancia de A a B, en ° (0 = norte, horario) y m */
float guia_rumbo(int32_t lat_a, int32_t lon_a, int32_t lat_b, int32_t lon_b);
float guia_distancia(int32_t lat_a, int32_t lon_a, int32_t lat_b, int32_t lon_b);

#endif
