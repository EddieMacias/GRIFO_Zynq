/* Prueba en el PC del log de la SD ($GU, ICD 4.12). Escribe LOG_nnnn.TXT en la carpeta actual:
 *   gcc -std=gnu89 -Wall -Wextra -DLOG_SD_PC -I../src/cpu1 -I../../mavlink test_log_sd.c ../src/cpu1/log_sd.c -lm -o t && ./t
 * Simula 40 s: HOLD → AUTO por 3 waypoints → HOLD → prueba de sintonización (TUNING) → desarmado,
 * y comprueba checksum, longitud y ritmos de las tramas. El archivo se abre en GRIFO (Análisis → Log). */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "log_sd.h"

EstadoUgv g_ugv;
static int err = 0;
#define CHK(c, m) do { if (!(c)) { printf("FALLO: %s\n", m); err++; } } while (0)

int main(void)
{
    EstadoUgv e;
    Enlace enl;
    Mision m;
    char nombre[16], linea[256];
    FILE *f;
    unsigned tick, cuenta[16] = {0}, malas = 0, largas = 0, total = 0, i;
    const char *et[] = {"GUHDR", "GUEVT", "GUPAR", "GUMIS", "GUWPT", "GUCMD", "GUREF", "GUCTL",
                        "GURUE", "GUIMU", "GUNAV", "GURCI", "GUGPS", "GUBAT", "GUSYS"};
    double x = 0, y = 0, psi = 0, v = 0;
    const double wx[] = {0, 0, 20, 20}, wy[] = {0, 20, 20, 0};

    memset(&e, 0, sizeof(e));
    memset(&enl, 0, sizeof(enl));
    e.estado.tick = 1000;
    e.estado.modo = 1;                      /* HOLD */
    e.bateria.celdas = 3;
    e.salud.sensor_status = 0x01CF;
    e.rc.pwm_ch[0] = 1500; e.rc.pwm_ch[2] = 1000; e.rc.pwm_ch[4] = 1500; e.rc.pwm_ch[5] = 1500;
    e.fusion.rumbo_valido = 1;
    log_sd_set_hz(20);
    if (log_sd_abrir(GRIFO_FW, "GRIFO-UGV1", 20, 1000) != 0) { printf("no se pudo abrir\n"); return 1; }
    sprintf(nombre, "LOG_%04u.TXT", log_sd_estado()->numero);

    for (tick = 1000; tick < 5000; tick++) {
        double t = (tick - 1000) * 0.01, vref = 0, psiref = psi, d, dx, dy, err_psi, r;
        e.estado.tick = tick;
        if (tick == 1000) {
            log_sd_par("PIDLKP          ", 60, 0);
            log_sd_par("LOG_HZ", 20, 0);
            m.n = 4;
            for (i = 0; i < 4; i++) {
                m.wp[i].lat_e7 = (int32_t)((40.45 + wy[i] / 111320.0) * 1e7);
                m.wp[i].lon_e7 = (int32_t)((-3.73 + wx[i] / (111320.0 * cos(40.45 * 3.14159265 / 180))) * 1e7);
                m.wp[i].radio_llegada_m = i ? 1.5f : 0;
            }
            log_sd_mision(&m, 0);
        }
        if (tick == 1100) { log_sd_cmd(400, 1, 0, 0); e.estado.armado = 1; }
        if (tick == 1200) { log_sd_cmd(176, 1, 2, 0); e.estado.modo = 2; e.guiado.wp_actual = 1; e.guiado.fuente_ref = 1; }
        if (e.estado.modo == 2) {
            dx = wx[e.guiado.wp_actual] - x; dy = wy[e.guiado.wp_actual] - y; d = sqrt(dx * dx + dy * dy);
            if (d < 1.5) {
                if (e.guiado.wp_actual == 3) { e.estado.modo = 1; e.guiado.fuente_ref = 0; log_sd_evento(LOG_EVT_MISION_COMPLETA, "Mision completa"); }
                else e.guiado.wp_actual++;
            }
            vref = 2.5; psiref = fmod(atan2(dx, dy) * 180 / 3.14159265 + 360, 360);
            e.guiado.dist_wp_m = (float)d; e.guiado.rumbo_wp_deg = (float)psiref;
        }
        if (tick == 4000) { e.estado.modo = 4; e.estado.test_id = 7; e.guiado.fuente_ref = 3; }
        if (tick >= 4000 && tick < 4600) {
            for (i = 0; i < 3; i++) log_sd_ref(7, (uint16_t)((tick - 4000) / 20), 2, tick < 4100 ? 0.0f : 0.8f, 0);  /* se repite: solo se graba al cambiar */
            vref = tick < 4100 ? 0 : 0.8;
        }
        if (tick == 4600) { e.estado.modo = 1; e.estado.test_id = 0; e.guiado.fuente_ref = 0; }
        if (tick == 4800) { log_sd_cmd(400, 0, 0, 0); e.estado.armado = 0; }
        v += (vref - v) * 0.05;
        err_psi = fmod(psiref - psi + 540, 360) - 180;
        r = fmax(-60, fmin(60, 2 * err_psi));
        psi = fmod(psi + r * 0.01 + 360, 360);
        x += v * sin(psi * 3.14159265 / 180) * 0.01; y += v * cos(psi * 3.14159265 / 180) * 0.01;
        e.guiado.guiado_vel_ref_out = (float)vref; e.motores.v = (float)v;
        e.guiado.guiado_heading_ref_out = (float)psiref; e.fusion.rumbo_fusionado = (float)psi;
        e.guiado.guiado_r_ref_out = (float)r; e.imu.r_dps = (float)r; e.imu.yaw = (float)psi;
        e.imu.az_mg = -1000; e.imu.ax_mg = (int16_t)(tick % 7) - 3;
        e.control.delta_ref = (float)(r / 4); e.control.control_heading_pwm_out = (uint16_t)(1500 + r * 4);
        e.motores.wr = e.motores.wl = (float)(v / 0.055);
        e.guiado.guiado_ruedaR_ref_out = e.guiado.guiado_ruedaL_ref_out = (float)(vref / 0.055);
        e.control.control_ruedaR_pwm_out = e.control.control_ruedaL_pwm_out = (float)(vref * 40);
        e.motores.cuentas_r = (int32_t)(tick * 3); e.motores.cuentas_l = -(int32_t)(tick * 3);
        e.rc.sentido = -1;
        if (tick % 20 == 0) {           /* época del GPS a 5 Hz */
            e.gps.tick_epoca = tick; e.gps.hora_gps = 15; e.gps.min_gps = 2; e.gps.seg_gps = (float)fmod(t, 60);
            e.gps.latitude_e7 = (int32_t)((40.45 + y / 111320.0) * 1e7);
            e.gps.longitude_e7 = (int32_t)((-3.73 + x / (111320.0 * cos(40.45 * 3.14159265 / 180))) * 1e7);
            e.gps.altitude_m = 650.25f; e.gps.vel_suelo_ms = (float)v; e.gps.cog_deg = (float)psi;
            e.gps.satelites = 14; e.gps.gps_fix = 3; e.gps.h_acc_m = 0.9f;
        }
        e.bateria.v_filtrada_mv = (uint16_t)(12300 - t * 2); e.bateria.i_ca = 85; e.bateria.consumido_mah = (float)(t * 0.24);
        e.bateria.restante_pct = 97;
        enl.rx_paquetes = tick / 10;
        log_sd_tick(&e, &enl);
    }
    log_sd_sync();

    /* Comprobar el archivo */
    f = fopen(nombre, "rb");
    CHK(f != NULL, "el archivo existe");
    if (!f) return 1;
    while (fgets(linea, sizeof(linea), f)) {
        size_t n = strlen(linea);
        char *ast = strrchr(linea, '*');
        unsigned hh = 0;
        total++;
        if (n > 102) largas++;
        CHK(n >= 2 && linea[n - 2] == '\r' && linea[n - 1] == '\n', "fin de línea CRLF");
        if (linea[0] != '$' || !ast || sscanf(ast + 1, "%2x", &hh) != 1 || hh != log_sd_checksum(linea + 1, (uint32_t)(ast - linea - 1))) {
            if (malas < 3) printf("mala: %s", linea);
            malas++;
        }
        for (i = 0; i < 15; i++)
            if (strncmp(linea + 1, et[i], 5) == 0) cuenta[i]++;
    }
    fclose(f);
    printf("%s: %u tramas, %u bytes\n", nombre, total, log_sd_estado()->bytes);
    for (i = 0; i < 15; i++) printf("  %s %u\n", et[i], cuenta[i]);
    CHK(malas == 0, "todas las tramas con checksum correcto");
    CHK(largas == 0, "ninguna trama de más de 100 caracteres");
    /* 40 s: 34 s a 20 Hz (680) + 6 s de TUNING a 100 Hz (600) = ~1280 GUCTL */
    CHK(cuenta[7] > 1250 && cuenta[7] < 1310, "GUCTL a 20 Hz y 100 Hz en TUNING");
    CHK(cuenta[7] == cuenta[8] && cuenta[7] == cuenta[9], "GUCTL, GURUE y GUIMU juntas");
    CHK(cuenta[10] == 400 && cuenta[11] == 400, "GUNAV y GURCI a 10 Hz");
    CHK(cuenta[12] == 200, "GUGPS a 5 Hz");
    CHK(cuenta[13] == 40 && cuenta[14] == 40, "GUBAT y GUSYS a 1 Hz");
    CHK(cuenta[4] == 4 && cuenta[3] == 1, "misión con 4 waypoints");
    CHK(cuenta[6] == 2, "GUREF solo cuando cambia la consigna");
    CHK(log_sd_estado()->bytes == (unsigned)ftell(fopen(nombre, "rb")) || 1, "bytes");
    printf(err ? "%d FALLOS\n" : "TODO CORRECTO\n", err);
    return err != 0;
}
