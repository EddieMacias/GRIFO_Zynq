/* Prueba en el PC de los eventos, failsafes y pruebas de sintonización de la CPU0
 * (cpu0/eventos_cpu0.c, ICD 4.10 y 4.12):
 *   gcc -std=gnu89 -Wall -Wextra -Wno-address-of-packed-member -I../src/cpu0 -I../src/comun \
 *       -I../../mavlink -I../../mavlink/c test_eventos_cpu0.c ../src/cpu0/eventos_cpu0.c -o t && ./t
 * La cola de respuestas de la memoria compartida se sustituye por un registro de los STATUSTEXT. */
#include <stdio.h>
#include <string.h>
#include "eventos_cpu0.h"
#include "memoria_compartida.h"

EstadoUgv g_ugv;
static int err = 0;
#define CHK(c, m) do { if (!(c)) { printf("FALLO: %s\n", m); err++; } } while (0)

static char ev[32][64];
static int n_ev = 0;

int mc_resp_poner(const McMensaje *m)          /* sustituto: guarda el texto del STATUSTEXT */
{
    mavlink_message_t msg;
    char t[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN + 1];
    memset(&msg, 0, sizeof(msg));
    msg.msgid = m->msgid; msg.len = m->len;
    memcpy(_MAV_PAYLOAD_NON_CONST(&msg), m->payload, m->len);
    if (m->msgid != MAVLINK_MSG_ID_STATUSTEXT || n_ev >= 32) return -1;
    mavlink_msg_statustext_get_text(&msg, t);
    t[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN] = '\0';
    strcpy(ev[n_ev++], t);
    printf("  evento: \"%s\"\n", t);
    return 0;
}

static int hay(const char *t)
{
    int i;
    for (i = 0; i < n_ev; i++) if (strncmp(ev[i], t, strlen(t)) == 0) return 1;
    return 0;
}

static mavlink_grifo_tuning_setpoint_t sp(uint16_t id, uint16_t seq, uint8_t lazo, float ref, float aux)
{
    mavlink_grifo_tuning_setpoint_t s;
    memset(&s, 0, sizeof(s));
    s.test_id = id; s.seq = seq; s.loop = lazo; s.reference = ref; s.aux = aux;
    return s;
}

int main(void)
{
    Failsafes fs;
    Prueba p;
    mavlink_grifo_tuning_setpoint_t s;
    uint32_t t, hb;
    uint8_t r;

    memset(&g_ugv, 0, sizeof(g_ugv));
    memset(&fs, 0, sizeof(fs));
    prueba_iniciar(&p);
    g_ugv.config.radio_rueda = 0.055f;
    g_ugv.config.vel_max = 1.5f;
    g_ugv.fusion.rumbo_fusionado = 350.0f;
    g_ugv.estado.modo = 1u;                       /* HOLD */
    g_ugv.estado.bloqueo_ganancias = GRIFO_GAIN_LOCK_STATE_UNLOCKED;
    t = 1000; hb = 1000;

    printf("1. Consigna fuera de TUNING: rechazada una sola vez\n");
    s = sp(7, 0, GRIFO_TUNING_LOOP_UGV_SPEED, 1.0f, 0);
    r = prueba_consigna(&p, &g_ugv, &s, t);
    s.seq = 1; (void)prueba_consigna(&p, &g_ugv, &s, t + 20);
    CHK(r == GRIFO_TUNING_STATE_REJECTED, "debía rechazarse");
    CHK(n_ev == 1 && hay("E17 "), "un solo E17");
    CHK(g_ugv.estado.test_id == 0, "test_id debía seguir en 0");

    printf("2. Prueba de velocidad en TUNING, consignas a 5 Hz\n");
    g_ugv.estado.modo = 4u;
    for (r = 0; r < 10; r++, t += 20) {
        g_ugv.estado.tick = t; hb = t;
        s = sp(8, r, GRIFO_TUNING_LOOP_UGV_SPEED, 2.0f, 0);    /* 2 m/s: se recorta a 1,5 */
        CHK(prueba_consigna(&p, &g_ugv, &s, t) == GRIFO_TUNING_STATE_ACTIVE, "consigna activa");
        failsafes_vigilar(&fs, &g_ugv, hb);
        prueba_vigilar(&p, &g_ugv, t);
        CHK(prueba_aplicar(&p, &g_ugv) == 1, "debía aplicar la consigna");
    }
    CHK(g_ugv.estado.test_id == 8, "test_id = 8");
    CHK(p.periodo == 20, "periodo medido = 20 ticks");
    CHK(g_ugv.guiado.fuente_ref == 3, "fuente_ref = 3 (sintonización)");
    CHK(g_ugv.guiado.guiado_vel_ref_out > 1.49f && g_ugv.guiado.guiado_vel_ref_out < 1.51f, "recorte a VELMAX");
    CHK(g_ugv.guiado.guiado_ruedaL_ref_out > 27.2f && g_ugv.guiado.guiado_ruedaL_ref_out < 27.3f, "rueda = 1,5/0,055 rad/s");
    g_ugv.motores.wl = 20.0f; g_ugv.motores.wr = 22.0f;           /* el control "responde" */
    g_ugv.control.control_ruedaL_pwm_out = 41.0f; g_ugv.control.control_ruedaR_pwm_out = 43.0f;
    prueba_estado(&p, &g_ugv);
    CHK(g_ugv.sint.estado == GRIFO_TUNING_STATE_ACTIVE && g_ugv.sint.test_id == 8 && g_ugv.sint.seq == 9,
        "TUNING_STATUS: ACTIVE, test 8, eco seq 9");
    CHK(g_ugv.sint.referencia > 1.49f && g_ugv.sint.referencia < 1.51f, "TUNING_STATUS: consigna recortada");
    CHK(g_ugv.sint.medida > 1.09f && g_ugv.sint.medida < 1.11f && g_ugv.sint.medida2 > 1.20f && g_ugv.sint.medida2 < 1.22f,
        "TUNING_STATUS: medida izq. 1,10 y der. 1,21 m/s");
    CHK(g_ugv.sint.salida == 41.0f && g_ugv.sint.salida2 == 43.0f, "TUNING_STATUS: salidas de los dos PID");

    printf("3. Fin del bypass (lazo 255)\n");
    s = sp(8, 10, GRIFO_TUNING_LOOP_NONE, 0, 0);
    CHK(prueba_consigna(&p, &g_ugv, &s, t) == GRIFO_TUNING_STATE_IDLE, "fin = IDLE");
    CHK(g_ugv.estado.test_id == 0 && prueba_aplicar(&p, &g_ugv) == 0, "test_id a 0 y sin consigna");

    printf("4. Prueba de rumbo y watchdog (deja de llegar la consigna)\n");
    g_ugv.ganancias.dir_variable = 0;
    s = sp(9, 0, GRIFO_TUNING_LOOP_UGV_STEERING, 30.0f, 0.8f);
    (void)prueba_consigna(&p, &g_ugv, &s, t);
    (void)prueba_aplicar(&p, &g_ugv);
    CHK(g_ugv.guiado.guiado_heading_ref_out > 19.9f && g_ugv.guiado.guiado_heading_ref_out < 20.1f,
        "rumbo = 350 + 30 = 20°");
    CHK(g_ugv.guiado.guiado_vel_ref_out > 0.79f && g_ugv.guiado.guiado_vel_ref_out < 0.81f, "avance = aux");
    for (r = 1; r <= 70; r++) {                    /* 0,7 s sin consignas, con enlace */
        g_ugv.estado.tick = t + r; hb = t + r;
        failsafes_vigilar(&fs, &g_ugv, hb);
        prueba_vigilar(&p, &g_ugv, t + r);
    }
    t += 70;
    CHK(hay("E16 "), "evento E16 watchdog");
    CHK(g_ugv.estado.modo == 1u && g_ugv.estado.test_id == 0, "HOLD y test_id 0");
    prueba_estado(&p, &g_ugv);
    CHK(g_ugv.sint.estado == GRIFO_TUNING_STATE_STOPPED_WATCHDOG && g_ugv.sint.test_id == 9,
        "TUNING_STATUS: STOPPED_WATCHDOG de la prueba 9");

    printf("4b. Prueba de rumbo interrumpida por la radio (MANUAL)\n");
    g_ugv.estado.modo = 4u; g_ugv.fusion.rumbo_fusionado = 10.0f;
    s = sp(10, 0, GRIFO_TUNING_LOOP_UGV_STEERING, -20.0f, 0.5f);
    (void)prueba_consigna(&p, &g_ugv, &s, t);
    (void)prueba_aplicar(&p, &g_ugv);
    g_ugv.fusion.rumbo_fusionado = 355.0f;          /* giró 15° a la izquierda */
    prueba_estado(&p, &g_ugv);
    CHK(g_ugv.sint.referencia > -20.1f && g_ugv.sint.referencia < -19.9f, "rumbo: consigna relativa -20°");
    CHK(g_ugv.sint.medida > -15.1f && g_ugv.sint.medida < -14.9f, "rumbo: medida relativa -15° (pasa por 0/360)");
    g_ugv.estado.modo = 0u;                          /* el piloto pasa a MANUAL con CH5 */
    prueba_vigilar(&p, &g_ugv, t);
    prueba_estado(&p, &g_ugv);
    CHK(g_ugv.sint.estado == GRIFO_TUNING_STATE_STOPPED_RC, "TUNING_STATUS: STOPPED_RC");
    g_ugv.estado.modo = 1u;

    printf("5. Failsafe de enlace en AUTO (2 s sin HEARTBEAT) y recuperación\n");
    g_ugv.estado.modo = 2u;
    for (r = 0; r < 250; r++) { g_ugv.estado.tick = ++t; failsafes_vigilar(&fs, &g_ugv, hb); }
    CHK(hay("E5 Failsafe de enlace"), "evento E5");
    CHK(g_ugv.estado.modo == 1u, "AUTO → HOLD");
    hb = t; g_ugv.estado.tick = ++t; failsafes_vigilar(&fs, &g_ugv, hb);
    CHK(hay("E5 Enlace recuperado"), "evento de recuperación");

    printf("6. Radio perdida: en AUTO sigue; en MANUAL → HOLD tras FSRC\n");
    g_ugv.estado.modo = 2u; g_ugv.rc.radio_perdida = 1;
    for (r = 0; r < 120; r++) { g_ugv.estado.tick = ++t; hb = t; failsafes_vigilar(&fs, &g_ugv, hb); }
    CHK(hay("E6 Radio perdida: sigue"), "aviso en AUTO");
    CHK(g_ugv.estado.modo == 2u, "AUTO sigue");
    g_ugv.rc.radio_perdida = 0; g_ugv.estado.tick = ++t; failsafes_vigilar(&fs, &g_ugv, t);
    g_ugv.estado.modo = 0u; g_ugv.rc.radio_perdida = 1;
    for (r = 0; r < 50; r++) { g_ugv.estado.tick = ++t; failsafes_vigilar(&fs, &g_ugv, t); }
    CHK(g_ugv.estado.modo == 0u, "aún en MANUAL antes de FSRC (1 s)");
    for (r = 0; r < 60; r++) { g_ugv.estado.tick = ++t; failsafes_vigilar(&fs, &g_ugv, t); }
    CHK(hay("E6 Failsafe de radio: HOLD") && g_ugv.estado.modo == 1u, "MANUAL → HOLD");

    printf("7. Texto saneado (sin comas ni '*') y código de 2 cifras\n");
    ev_enviar(EVT_CONSIGNA_RECHAZADA, SEV_AVISO, "a,b*c");
    CHK(strcmp(ev[n_ev - 1], "E17 a b c") == 0, "saneado");

    printf(err ? "\n%d FALLOS\n" : "\nTODO CORRECTO (%d eventos)\n", err ? err : n_ev);
    return err != 0;
}
