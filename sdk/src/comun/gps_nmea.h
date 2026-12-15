/* =============================================================================
 * gps_nmea.h · Lector NMEA del GPS u-blox M9N (y del ZED-F9P futuro) · ICD 10.1
 * =============================================================================
 * Frases que usa (el talker GP/GN/GL… se ignora; solo cuentan las 3 letras):
 *   GGA  hora, lat/lon, calidad del fix, satélites, HDOP, altitud
 *   RMC  fecha, estado A/V, velocidad sobre el suelo, rumbo de avance
 *   GST  σ de lat, lon y altitud  → h_acc, v_acc
 *   GSA  modo 2D/3D (para fix_type) y VDOP
 * Las demás (GSV, GLL, VTG, TXT…) se cuentan como válidas si el checksum está bien
 * y se ignoran. Configura el M9N para no sacarlas (ICD 10.1).
 *
 * Época = GGA + RMC con la misma hora hhmmss.ss. Solo cuando está completa se publica
 * (r->ep, r->nueva = 1). La GST de esa misma hora llega después y completa h_acc/v_acc
 * de la época ya publicada.
 *
 * Uso (CPU0):
 *   - interrupción de la UART Lite del GPS: por cada byte,
 *         gps_byte_isr(&g_gps_rx, byte, reloj_ticks());     (solo guarda: muy corta)
 *   - bucle de 100 Hz:
 *         gps_procesar(&g_gps_rx);                           (analiza lo recibido)
 *         if (g_gps_rx.nueva) { gps_copiar(&g_gps_rx, &g_ugv.gps); g_gps_rx.nueva = 0; }
 *
 * C89 (SDK de Vivado 2014.4). No usa nada de Xilinx: se puede probar en el PC.
 * ============================================================================= */
#ifndef GPS_NMEA_H
#define GPS_NMEA_H

#include <stdint.h>
#include "estado_ugv.h"

#define GPS_ANILLO      1024u   /* potencia de 2. A 115200 llegan ~115 B cada 10 ms */
#define GPS_ANILLO_TICK 32u     /* ticks de los '$' pendientes (potencia de 2) */
#define GPS_LINEA_MAX   100u    /* NMEA: 82 como mucho; u-blox hasta ~90 con NMEA 4.10 */

typedef struct {
    /* --- la época publicada (mismos nombres que Gps de estado_ugv.h) --- */
    Gps      ep;
    uint8_t  cog_valido;              /* 0 = parado / RMC sin rumbo (MAVLink cog = 65535) */
    uint16_t vdop_x100;
    volatile uint8_t nueva;           /* 1 = época completa sin usar */

    /* --- estadísticas (GRIFO_SENSOR_HEALTH bit 1 / 4) --- */
    uint32_t frases_ok;               /* checksum correcto */
    uint32_t frases_err;              /* checksum mal, sin '*', demasiado larga o campo roto */
    uint32_t epocas;
    uint32_t desbordes;               /* bytes perdidos porque el anillo estaba lleno */
    uint32_t tick_ultima_ok;          /* tick de la última frase válida (timeout del bit) */

    /* --- anillo que llena la interrupción --- */
    volatile uint8_t  anillo[GPS_ANILLO];
    volatile uint32_t esc, lec;
    volatile uint32_t ticks[GPS_ANILLO_TICK];
    volatile uint32_t t_esc, t_lec;

    /* --- análisis (fuera de la interrupción) --- */
    char     linea[GPS_LINEA_MAX + 1];
    uint16_t n;
    uint8_t  en_frase;
    uint32_t tick_frase;

    /* época en construcción */
    int32_t  hora_cs;                 /* hhmmss.ss en centésimas desde las 00:00; -1 = ninguna */
    uint8_t  tiene;                   /* bits: 1 GGA, 2 RMC */
    uint32_t tick_epoca;
    Gps      p;                       /* parcial */
    uint8_t  p_cog_valido;
    uint8_t  gga_calidad;
    uint8_t  gsa_modo;                /* último modo de GSA: 1 sin fix, 2 2D, 3 3D (0 = no llegó) */
    uint8_t  rmc_valido;              /* 'A' */
    int32_t  hora_publicada;          /* para que la GST complete la época ya publicada */
} GpsRx;

void gps_iniciar(GpsRx *r);

/* En la interrupción: guarda el byte (y el tick si es '$'). */
void gps_byte_isr(GpsRx *r, uint8_t b, uint32_t tick);

/* En el bucle: analiza todo lo pendiente. Devuelve cuántas épocas nuevas completó. */
int  gps_procesar(GpsRx *r);

/* Analiza una frase completa sin '$' ni CR/LF (p. ej. "GNGGA,...*5C"). La usa gps_procesar;
 * pública para las pruebas. Devuelve 1 si el checksum es correcto. */
int  gps_frase(GpsRx *r, const char *s, uint32_t tick);

/* Copia la época publicada a la pizarra (con las interrupciones como estén: no toca el anillo). */
void gps_copiar(const GpsRx *r, Gps *g);

/* De la época a GPS_RAW_INT: cog en cdeg (65535 = sin dato), vel en cm/s, alt en mm… */
uint16_t gps_cog_cdeg(const Gps *g);

#endif
