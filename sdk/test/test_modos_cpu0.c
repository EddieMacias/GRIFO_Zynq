/* Prueba en el PC de la FSM de modo de la CPU0 (cpu0/modos_cpu0.c, ICD 10.4 y 10.6):
 *   gcc -std=gnu89 -Wall -Wextra -Wno-address-of-packed-member -I../src/cpu0 -I../src/comun \
 *       -I../../mavlink -I../../mavlink/c test_modos_cpu0.c ../src/cpu0/modos_cpu0.c ../src/cpu0/eventos_cpu0.c -o t && ./t */
#include <stdio.h>
#include <string.h>
#include "modos_cpu0.h"
#include "eventos_cpu0.h"
#include "memoria_compartida.h"

EstadoUgv g_ugv;
static int err = 0;
#define CHK(c, m) do { if (!(c)) { printf("FALLO: %s\n", m); err++; } } while (0)
static char ultimo[64];
static int n_ev = 0;

int mc_resp_poner(const McMensaje *m)          /* sustituto: guarda el último STATUSTEXT */
{
    mavlink_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.msgid = m->msgid; msg.len = m->len;
    memcpy(_MAV_PAYLOAD_NON_CONST(&msg), m->payload, m->len);
    mavlink_msg_statustext_get_text(&msg, ultimo);
    ultimo[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN] = '\0';
    printf("  evento: \"%s\"\n", ultimo);
    n_ev++;
    return 0;
}

static FsmModo f;
static void sa(uint16_t us, int ticks)          /* pone CH5 y corre la FSM unos ticks */
{
    int i;
    g_ugv.rc.pwm_ch[RC_CH_MODO] = us;
    for (i = 0; i < ticks; i++) fsm_modo_tick(&f, &g_ugv, 0);
}
#define MODO g_ugv.estado.modo

int main(void)
{
    memset(&g_ugv, 0, sizeof(g_ugv));
    fsm_iniciar(&f);
    MODO = 1;
    g_ugv.rc.pwm_ch[RC_CH_SENTIDO] = 1500;

    printf("1. Arranque con el interruptor arriba: no entra solo en AUTO\n");
    sa(1900, 3);
    CHK(MODO == 1 && n_ev == 0, "sigue en HOLD sin avisos");

    printf("2. Abajo → MANUAL, con histéresis\n");
    sa(1100, 1); CHK(MODO == 0, "MANUAL");
    sa(1230, 1); CHK(MODO == 0, "1230 µs: sigue MANUAL (histéresis)");
    sa(1300, 1); CHK(MODO == 1, "1300 µs: HOLD");

    printf("3. Arriba sin armar: rechazado\n");
    sa(1900, 1); CHK(MODO == 1 && strstr(ultimo, "E18 Vehiculo desarmado") != 0, "HOLD + E18 desarmado");

    printf("4. Armar y pedir AUTO por GRIFO\n");
    CHK(fsm_comando(&f, &g_ugv, 0, 400, 1, 0) == 0 && g_ugv.estado.armado, "armado en HOLD");
    CHK(fsm_comando(&f, &g_ugv, 0, 176, 1, 2) == 2 && strstr(ultimo, "Ganancias sin bloquear"), "AUTO sin bloqueo: denegado");
    g_ugv.estado.bloqueo_ganancias = 1;
    CHK(fsm_comando(&f, &g_ugv, 0, 300, 0, 0) == 2 && strstr(ultimo, "Sin mision"), "AUTO sin misión: denegado");
    g_ugv.mision.n = 4;
    CHK(fsm_comando(&f, &g_ugv, 0, 300, 0, 0) == 2 && strstr(ultimo, "Sin origen WP0"), "AUTO sin origen WP0: denegado");
    CHK(fsm_comando(&f, &g_ugv, 0, 20, 0, 0) == 2 && strstr(ultimo, "Sin origen WP0"), "RTL sin origen WP0: denegado");
    g_ugv.origen.valido = 1;
    CHK(fsm_comando(&f, &g_ugv, 0, 300, 0, 0) == 2 && strstr(ultimo, "Sin rumbo"), "AUTO sin rumbo: denegado");
    g_ugv.fusion.rumbo_valido = 1;
    CHK(fsm_comando(&f, &g_ugv, 1, 300, 0, 0) == 2 && strstr(ultimo, "Sin enlace"), "AUTO sin enlace: denegado");
    CHK(fsm_comando(&f, &g_ugv, 0, 300, 0, 0) == 0 && MODO == 2, "MISSION_START → AUTO");
    CHK(fsm_comando(&f, &g_ugv, 0, 20, 0, 0) == 0 && MODO == 3, "RTL");
    CHK(fsm_comando(&f, &g_ugv, 0, 176, 1, 4) == 2 && strstr(ultimo, "Ganancias bloqueadas"), "TUNING bloqueado: denegado");
    g_ugv.estado.bloqueo_ganancias = 0;
    CHK(fsm_comando(&f, &g_ugv, 0, 176, 1, 4) == 0 && MODO == 4, "TUNING con ganancias abiertas");
    CHK(fsm_comando(&f, &g_ugv, 0, 176, 1, 0) == 2, "MANUAL por GRIFO: denegado");
    CHK(fsm_comando(&f, &g_ugv, 0, 999, 0, 0) == 3, "comando desconocido: no soportado");

    printf("5. Radio perdida: el interruptor no cuenta\n");
    g_ugv.rc.radio_perdida = 1;
    sa(1100, 5); CHK(MODO == 4, "sigue en TUNING (actúan los failsafes, no el interruptor)");
    g_ugv.rc.radio_perdida = 0;

    printf("6. El piloto baja el interruptor: MANUAL y GRIFO ya no manda\n");
    sa(1100, 1); CHK(MODO == 0, "MANUAL");
    CHK(fsm_comando(&f, &g_ugv, 0, 176, 1, 1) == 2 && strstr(ultimo, "La radio tiene el control"), "HOLD por GRIFO en MANUAL: denegado");
    CHK(fsm_comando(&f, &g_ugv, 0, 400, 0, 0) == 0 && !g_ugv.estado.armado && MODO == 0, "desarmar en MANUAL: sigue MANUAL");

    printf("7. Interruptor al centro: HOLD siempre\n");
    sa(1500, 1); CHK(MODO == 1, "HOLD");
    CHK(fsm_comando(&f, &g_ugv, 0, 400, 1, 0) == 0, "armar");
    CHK(fsm_comando(&f, &g_ugv, 0, 300, 0, 0) == 2 && strstr(ultimo, "no esta arriba"), "AUTO con el interruptor al centro: denegado");

    printf("8. Sentido (CH6)\n");
    g_ugv.rc.pwm_ch[RC_CH_SENTIDO] = 1900; sa(1500, 1); CHK(g_ugv.rc.sentido == 1, "arriba = adelante");
    g_ugv.rc.pwm_ch[RC_CH_SENTIDO] = 1680; sa(1500, 1); CHK(g_ugv.rc.sentido == 1, "1680 µs: sigue adelante (histéresis)");
    g_ugv.rc.pwm_ch[RC_CH_SENTIDO] = 1500; sa(1500, 1); CHK(g_ugv.rc.sentido == 0, "centro = neutro");
    g_ugv.rc.pwm_ch[RC_CH_SENTIDO] = 1100; sa(1500, 1); CHK(g_ugv.rc.sentido == -1, "abajo = atrás");
    CHK(g_ugv.rc.modo_pedido == 1, "modo_pedido = HOLD");

    printf(err ? "\n%d FALLOS\n" : "\nTODO CORRECTO (%d eventos)\n", err ? err : n_ev);
    return err != 0;
}
