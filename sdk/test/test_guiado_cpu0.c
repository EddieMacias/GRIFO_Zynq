/* Prueba en el PC del guiado (cpu0/guiado_cpu0.c) en lazo cerrado con un modelo de bicicleta
 * del UGV (batalla 0,34 m, servo a 180 °/s, velocidad con retardo de 0,3 s) y GPS a 5 Hz.
 * Recorre una misión de 4 waypoints, vuelve a Home con RTL y prueba la pérdida del GPS.
 * Escribe además LOG_nnnn.TXT con tramas $GU para verlo en GRIFO (Análisis → Log):
 *   gcc -std=gnu89 -Wall -Wextra -Wno-address-of-packed-member -DLOG_SD_PC -I../src/cpu0 -I../src/cpu1 \
 *       -I../src/comun -I../../mavlink -I../../mavlink/c test_guiado_cpu0.c ../src/cpu0/guiado_cpu0.c \
 *       ../src/cpu0/eventos_cpu0.c ../src/cpu1/log_sd.c -lm -o t && ./t */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "guiado_cpu0.h"
#include "eventos_cpu0.h"
#include "memoria_compartida.h"
#include "log_sd.h"

EstadoUgv g_ugv;
static int err = 0;
#define CHK(c, m) do { if (!(c)) { printf("FALLO: %s\n", m); err++; } } while (0)
static int n_ev = 0;
static char ultimo[64];

int mc_resp_poner(const McMensaje *m)   /* sustituto: los eventos van al log, como haría la CPU1 */
{
    mavlink_message_t msg;
    char t[51];
    unsigned c = 0; int i = 1;
    memset(&msg, 0, sizeof(msg));
    msg.msgid = m->msgid; msg.len = m->len;
    memcpy(_MAV_PAYLOAD_NON_CONST(&msg), m->payload, m->len);
    mavlink_msg_statustext_get_text(&msg, t); t[50] = 0;
    strcpy(ultimo, t);
    printf("  evento: \"%s\"\n", t);
    while (t[i] >= '0' && t[i] <= '9') c = c * 10u + (unsigned)(t[i++] - '0');
    log_sd_evento((uint8_t)c, t + i + 1);
    n_ev++;
    return 0;
}

/* Modelo: posición en metros respecto de Home */
static double X_n = 0, X_e = 0, psi = 0, v = 0, delta = 0;
static const double LAT0 = 40.45, LON0 = -3.73;
static void a_gps(uint32_t tick)
{
    g_ugv.gps.latitude_e7 = (int32_t)floor((LAT0 + X_n / 6371000.0 * 57.29577951308232) * 1e7 + 0.5);
    g_ugv.gps.longitude_e7 = (int32_t)floor((LON0 + X_e / (6371000.0 * cos(LAT0 * 0.017453292519943295)) * 57.29577951308232) * 1e7 + 0.5);
    g_ugv.gps.gps_fix = 3; g_ugv.gps.satelites = 14;
    g_ugv.gps.vel_suelo_ms = (float)v;
    g_ugv.gps.cog_deg = (float)psi;
    g_ugv.gps.tick_epoca = tick;
}
static int32_t lat_de(double n) { return (int32_t)floor((LAT0 + n / 6371000.0 * 57.29577951308232) * 1e7 + 0.5); }
static int32_t lon_de(double e) { return (int32_t)floor((LON0 + e / (6371000.0 * cos(LAT0 * 0.017453292519943295)) * 57.29577951308232) * 1e7 + 0.5); }

static void paso(void)                 /* 10 ms del vehículo */
{
    const double dt = 0.01, L = 0.34;
    double d = g_ugv.control.delta_ref - delta;
    if (d > 1.8) d = 1.8;                                /* servo: 180 °/s */
    if (d < -1.8) d = -1.8;
    delta += d;
    v += (g_ugv.guiado.guiado_vel_ref_out - v) * dt / 0.3;
    psi += v / L * tan(delta * 0.017453292519943295) * dt * 57.29577951308232;
    while (psi >= 360) psi -= 360;
    while (psi < 0) psi += 360;
    X_n += v * cos(psi * 0.017453292519943295) * dt;
    X_e += v * sin(psi * 0.017453292519943295) * dt;
    g_ugv.fusion.rumbo_fusionado = (float)psi; g_ugv.fusion.rumbo_valido = 1;
    g_ugv.motores.wl = g_ugv.motores.wr = (float)(v / 0.055);
    g_ugv.motores.v = (float)v;
    g_ugv.control.delta_estimado = (float)delta;
}

int main(void)
{
    Guia g;
    Enlace enl;
    uint32_t tick = 1000, t0;
    double max_xte = 0, ultimo_wp_tick = 0;
    uint16_t wp_ant = 1;
    int i, orden_ok = 1;
    const double WN[5] = {0, 30, 30, 0, 0}, WE[5] = {0, 0, 40, 40, 15};

    memset(&g_ugv, 0, sizeof(g_ugv));
    memset(&enl, 0, sizeof(enl));
    g_ugv.config.vel_crucero = 1.2f; g_ugv.config.vel_max = 2.0f; g_ugv.config.lookahead = 2.5f;
    g_ugv.config.radio_wp = 2.0f; g_ugv.config.batalla = 0.34f; g_ugv.config.via = 0.233f;
    g_ugv.config.angulo_max = 30.0f; g_ugv.config.radio_rueda = 0.055f;
    g_ugv.config.acel_max = 0.5f; g_ugv.config.frenado_max = 1.0f;
    g_ugv.config.flags = GRIFO_UGV_CONFIG_DIFFERENTIAL;
    g_ugv.mision.n = 5;
    for (i = 0; i < 5; i++) { g_ugv.mision.wp[i].lat_e7 = lat_de(WN[i]); g_ugv.mision.wp[i].lon_e7 = lon_de(WE[i]); g_ugv.mision.wp[i].radio_llegada_m = 2.0f; }
    g_ugv.guiado.wp_actual = 1;
    g_ugv.estado.modo = 2; g_ugv.estado.armado = 1; g_ugv.estado.tick = tick;
    psi = 10.0;                                          /* sale torcido */
    a_gps(tick);
    guia_iniciar(&g);
    log_sd_abrir("test_guiado", "GRIFO-UGV1", 20u, tick);
    log_sd_mision(&g_ugv.mision, 0);

    printf("1. AUTO: Home → WP1 (30 m N) → WP2 (40 m E) → WP3 → WP4\n");
    for (t0 = tick; tick - t0 < 20000u && g_ugv.estado.modo == 2; tick++) {
        g_ugv.estado.tick = tick;
        if (tick % 20u == 0u) a_gps(tick);               /* GPS a 5 Hz */
        guia_tick(&g, &g_ugv, tick);
        paso();
        if (g_ugv.guiado.wp_actual != wp_ant) {
            if (g_ugv.guiado.wp_actual != wp_ant + 1) orden_ok = 0;
            wp_ant = g_ugv.guiado.wp_actual; ultimo_wp_tick = tick;
        }
        if (tick - t0 > 800u && fabs(g_ugv.guiado.xte_m) > max_xte && tick - ultimo_wp_tick > 600)
            max_xte = fabs(g_ugv.guiado.xte_m);          /* fuera de las curvas */
        log_sd_tick(&g_ugv, &enl);
    }
    printf("  %.1f s, error transversal máx. en recta %.2f m, final a %.2f m de WP4\n",
           (tick - t0) / 100.0, max_xte, sqrt((X_n - WN[4]) * (X_n - WN[4]) + (X_e - WE[4]) * (X_e - WE[4])));
    CHK(strstr(ultimo, "E10 Mision completa") != 0, "misión completa");
    CHK(g_ugv.estado.modo == 1, "HOLD al terminar");
    CHK(orden_ok, "waypoints en orden");
    CHK(max_xte < 0.5, "error transversal en recta < 0,5 m");
    CHK(sqrt((X_n - WN[4]) * (X_n - WN[4]) + (X_e - WE[4]) * (X_e - WE[4])) < 2.5, "para dentro del radio del último WP");
    CHK(tick - t0 < 15000u, "tiempo razonable (< 150 s)");
    for (i = 0; i < 300; i++, tick++) { g_ugv.estado.tick = tick; guia_tick(&g, &g_ugv, tick); paso(); log_sd_tick(&g_ugv, &enl); }
    CHK(v < 0.05, "parado en HOLD");

    printf("2. RTL a Home\n");
    g_ugv.estado.modo = 3;
    for (t0 = tick; tick - t0 < 10000u && g_ugv.estado.modo == 3; tick++) {
        g_ugv.estado.tick = tick;
        if (tick % 20u == 0u) a_gps(tick);
        guia_tick(&g, &g_ugv, tick); paso(); log_sd_tick(&g_ugv, &enl);
    }
    CHK(strstr(ultimo, "E19 Llegada a Home") != 0 && g_ugv.estado.modo == 1, "Home alcanzado y HOLD");
    CHK(sqrt(X_n * X_n + X_e * X_e) < 2.5, "a menos de 2,5 m de Home");

    printf("3. Se pierde el GPS en AUTO: HOLD tras 1 s\n");
    g_ugv.guiado.wp_actual = 1; g_ugv.estado.modo = 2;
    for (t0 = tick; tick - t0 < 300u; tick++) {
        g_ugv.estado.tick = tick;
        if (tick - t0 < 50u && tick % 20u == 0u) a_gps(tick);   /* el GPS se calla a los 0,5 s */
        guia_tick(&g, &g_ugv, tick); paso(); log_sd_tick(&g_ugv, &enl);
    }
    CHK(strstr(ultimo, "E20 Sin posicion GPS") != 0 && g_ugv.estado.modo == 1, "HOLD por falta de GPS");

    printf("4. MANUAL: acelerador al 50 %%, adelante, dirección a la derecha\n");
    g_ugv.estado.modo = 0; g_ugv.rc.sentido = 1;
    g_ugv.rc.pwm_ch[RC_CH_ACELERADOR] = 1500; g_ugv.rc.pwm_ch[RC_CH_DIRECCION] = 1750;
    guia_tick(&g, &g_ugv, ++tick);
    CHK(fabsf(g_ugv.guiado.guiado_vel_ref_out - 1.0f) < 0.01f && fabsf(g_ugv.control.delta_ref - 15.0f) < 0.01f && g_ugv.guiado.fuente_ref == 2,
        "v_ref 1 m/s, δ 15°, fuente radio");
    CHK(g_ugv.guiado.guiado_ruedaL_ref_out > g_ugv.guiado.guiado_ruedaR_ref_out, "diferencial: la izquierda (exterior) más rápida");

    log_sd_sync();
    printf(err ? "\n%d FALLOS\n" : "\nTODO CORRECTO (%d eventos)\n", err ? err : n_ev);
    return err != 0;
}
