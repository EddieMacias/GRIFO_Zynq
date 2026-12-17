/* =============================================================================
 * origen_cpu0.h — Origen WP0 de la tierra plana (ICD 4.2b)
 *
 * El guiado y la navegación trabajan en metros: x = norte, y = este desde WP0.
 * WP0 lo fija el propio UGV con la PRIMERA posición GPS válida y estable:
 *   - fix 3D o mejor, al menos ORIGEN_MIN_SAT satélites y HDOP ≤ ORIGEN_MAX_HDOP;
 *   - ORIGEN_EPOCAS épocas seguidas así (2 s a 5 Hz); una mala reinicia la cuenta;
 *   - WP0 = la MEDIA de esas épocas (quita parte del ruido del GPS).
 * Una vez fijado no cambia hasta reiniciar la Zynq, así la ruta nunca salta a mitad
 * de misión. Los waypoints y Home viajan en LLA, así que el origen no los mueve.
 * La CPU1 lo envía a GRIFO con GPS_GLOBAL_ORIGIN (checklist y mapa).
 * ============================================================================= */
#ifndef ORIGEN_CPU0_H
#define ORIGEN_CPU0_H

#include <stdint.h>
#include "estado_ugv.h"

#define ORIGEN_EPOCAS     10u    /* épocas seguidas válidas (2 s con el M9N a 5 Hz) */
#define ORIGEN_MIN_SAT     6u    /* el mismo mínimo que el checklist de GRIFO */
#define ORIGEN_MAX_HDOP  200u    /* HDOP × 100 */

typedef struct {
    int64_t  suma_lat, suma_lon;   /* en 1e-7 °, relativas a la primera época (sin desbordes) */
    int32_t  lat0, lon0;
    float    suma_alt;
    uint8_t  n;
} OrigenAcum;

void origen_iniciar(OrigenAcum *a, Origen *o);

/* ¿Esta época sirve para fijar el origen? */
uint8_t origen_epoca_valida(const Gps *g);

/* Llamar con cada época NUEVA del GPS. Devuelve 1 solo en la época en que se fija WP0. */
uint8_t origen_epoca(OrigenAcum *a, Origen *o, const Gps *g, uint8_t fuente, uint32_t tick);

/* Texto corto para el evento 21: "Origen WP0 4.6097123 -74.0817123" (sin comas) */
void origen_texto(const Origen *o, char *t, uint32_t n);

#endif /* ORIGEN_CPU0_H */
