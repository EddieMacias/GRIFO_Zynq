/* =============================================================================
 * log_sd.h · CPU1: log de la micro SD en tramas $GU (ICD 4.12)
 * =============================================================================
 * Cada línea:  $GUCTL,tick,campo,campo,...*hh<CR><LF>
 *   - hh = XOR de los caracteres entre '$' y '*' (checksum NMEA).
 *   - Primer campo: tick de 10 ms (MAINLOOP_COUNTER).
 *   - Textos solo ASCII, sin comas ni '*' (log_sd los limpia).
 *
 * Ritmos (ICD 4.12):
 *   GUCTL, GURUE, GUIMU : LOG_HZ (20 por defecto) · 100 Hz en TUNING
 *                         (GUIMU = media de los ticks desde la grabación anterior)
 *   GUNAV, GURCI        : 10 Hz
 *   GUGPS               : en cada época nueva del GPS (5 Hz)
 *   GUBAT, GUSYS        : 1 Hz
 *   GUHDR, GUPAR, GUMIS, GUWPT, GUCMD, GUREF, GUEVT : cuando ocurren
 *
 * Escritura: búfer en RAM y f_write por sectores de 512 B; f_sync cada 1 s y al
 * desarmar (se pierde como mucho 1 s si se corta la alimentación).
 *
 * Uso desde main_cpu1.c:
 *   log_sd_abrir(GRIFO_FW, "GRIFO-UGV1", 20, reloj_ticks());   al arrancar
 *   log_sd_tick(&foto, &enlace);                       por cada foto del estado (cada 10 ms)
 *   log_sd_par / log_sd_cmd / log_sd_mision / log_sd_ref / log_sd_evento   asíncronas
 *
 * Compilación en el PC (pruebas): -DLOG_SD_PC escribe con stdio en vez de FatFs.
 * ============================================================================= */
#ifndef LOG_SD_H
#define LOG_SD_H

#include <stdint.h>
#include "estado_ugv.h"

#ifndef GRIFO_FW
#define GRIFO_FW "0.3.0"
#endif

#define LOG_LINEA_MAX 128u     /* ninguna trama pasa de ~100 caracteres */
#define LOG_SECTOR    512u

/* Códigos de $GUEVT (ICD 4.12) */
enum {
    LOG_EVT_ARRANQUE = 1, LOG_EVT_MODO = 2, LOG_EVT_ARMADO = 3, LOG_EVT_DESARMADO = 4,
    LOG_EVT_FS_ENLACE = 5, LOG_EVT_FS_RADIO = 6, LOG_EVT_FS_BATERIA = 7,
    LOG_EVT_INICIO_MISION = 8, LOG_EVT_WP = 9, LOG_EVT_MISION_COMPLETA = 10,
    LOG_EVT_INICIO_PRUEBA = 11, LOG_EVT_FIN_PRUEBA = 12, LOG_EVT_LOG_100HZ = 13, LOG_EVT_LOG_NORMAL = 14,
    LOG_EVT_ERROR_SD = 15, LOG_EVT_WATCHDOG_PRUEBA = 16, LOG_EVT_CONSIGNA_RECHAZADA = 17, LOG_EVT_MODO_RECHAZADO = 18,
    LOG_EVT_HOME_ALCANZADO = 19, LOG_EVT_SIN_POSICION = 20,
    LOG_EVT_ORIGEN = 21                                     /* 5-7, 10, 16-21: los envía la CPU0 */
};

typedef struct {
    uint32_t bytes;            /* escritos en la SD */
    uint32_t tramas;
    uint32_t errores_sd;       /* f_write / f_sync que fallaron */
    uint8_t  abierto;
    uint16_t numero;           /* nnnn de LOG_nnnn.TXT */
} LogSdEstado;

/* Abre LOG_nnnn.TXT (el primer número libre) y escribe $GUHDR y el evento de arranque con ese tick.
 * log_hz: 10, 20, 50 o 100 (parámetro LOG_HZ). Devuelve 0 si pudo abrir el archivo. */
int  log_sd_abrir(const char *fw, const char *vehiculo, uint8_t log_hz, uint32_t tick);
void log_sd_set_hz(uint8_t log_hz);                 /* al cambiar el parámetro LOG_HZ */

/* Una foto del estado (cada 10 ms). Decide qué tramas tocan y detecta los eventos que se
 * ven en el estado: cambio de modo, armado/desarmado, waypoint alcanzado, inicio y fin de prueba. */
void log_sd_tick(const EstadoUgv *e, const Enlace *enlace);

/* Asíncronas: se graban con el tick de la última foto */
void log_sd_par(const char *nombre, float valor, uint8_t resultado);
void log_sd_cmd(uint16_t comando, float p1, float p2, uint8_t resultado);
void log_sd_mision(const Mision *m, uint8_t resultado);     /* $GUMIS + un $GUWPT por ítem */
void log_sd_ref(uint16_t test_id, uint16_t seq, uint8_t lazo, float referencia, float aux);  /* solo si cambia */
void log_sd_evento(uint8_t codigo, const char *texto);

void log_sd_sync(void);                             /* fuerza f_sync (p. ej. antes de apagar) */
const LogSdEstado *log_sd_estado(void);

/* Checksum NMEA: XOR de los n caracteres que van entre '$' y '*' */
uint8_t log_sd_checksum(const char *texto, uint32_t n);

#endif /* LOG_SD_H */
