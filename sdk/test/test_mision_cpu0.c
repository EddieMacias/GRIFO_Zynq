/* Prueba en el PC de la carga y relectura de la misión (cpu0/mision_cpu0.c, ICD 4.2).
 * Simula el lado de GRIFO: sube 5 ítems (Home + 4 WP) perdiendo uno por el camino, relee la
 * misión y la compara, y prueba los rechazos:
 *   gcc -std=gnu89 -Wall -Wextra -Wno-address-of-packed-member -I../src/cpu0 -I../src/comun \
 *       -I../../mavlink -I../../mavlink/c test_mision_cpu0.c ../src/cpu0/mision_cpu0.c \
 *       ../src/cpu0/modos_cpu0.c ../src/cpu0/eventos_cpu0.c -o t && ./t */
#include <stdio.h>
#include <string.h>
#include "mision_cpu0.h"
#include "modos_cpu0.h"
#include "eventos_cpu0.h"
#include "memoria_compartida.h"

EstadoUgv g_ugv;
static int err = 0;
#define CHK(c, m) do { if (!(c)) { printf("FALLO: %s\n", m); err++; } } while (0)

/* Respuestas del UGV (lo que la CPU1 enviaría a GRIFO) */
static mavlink_message_t resp[64];
static int n_resp = 0;
int mc_resp_poner(const McMensaje *m)
{
    mavlink_message_t *r = &resp[n_resp % 64];
    memset(r, 0, sizeof(*r));
    r->msgid = m->msgid; r->len = m->len;
    memcpy(_MAV_PAYLOAD_NON_CONST(r), m->payload, m->len);
    n_resp++;
    if (m->msgid == MAVLINK_MSG_ID_STATUSTEXT) {
        char t[51]; mavlink_msg_statustext_get_text(r, t); t[50] = 0; printf("  evento: \"%s\"\n", t);
    }
    return 0;
}

static CargaMision c;
static uint32_t tick = 1000;
static const int32_t LAT[5] = {404500000, 404501800, 404501800, 404500000, 404500900};
static const int32_t LON[5] = {-37300000, -37300000, -37297600, -37297600, -37298800};

static void gcs(const mavlink_message_t *m) { (void)mision_mensaje(&c, &g_ugv, m, tick); }

static void enviar_count(uint16_t n)
{
    mavlink_message_t m;
    mavlink_msg_mission_count_pack(255, 190, &m, 1, 1, n, 0, 0);
    gcs(&m);
}
static void enviar_item(uint16_t seq, uint16_t cmd)
{
    mavlink_message_t m;
    mavlink_msg_mission_item_int_pack(255, 190, &m, 1, 1, seq, 5, cmd, 0, 1, 0, 2.5f, 0, 0,
                                      LAT[seq], LON[seq], 0, 0);
    gcs(&m);
}
/* Último mensaje de un tipo en las respuestas nuevas desde 'desde' */
static const mavlink_message_t *ultimo(int desde, uint32_t id)
{
    int i; const mavlink_message_t *r = 0;
    for (i = desde; i < n_resp; i++) if (resp[i % 64].msgid == id) r = &resp[i % 64];
    return r;
}

int main(void)
{
    FsmModo f;
    int i, d, perdido = 0, pasos = 0;
    const mavlink_message_t *r;

    memset(&g_ugv, 0, sizeof(g_ugv));
    mision_iniciar(&c);
    fsm_iniciar(&f);
    g_ugv.estado.modo = 1;

    printf("1. Subida de 5 ítems; el ítem 2 se pierde una vez\n");
    d = n_resp;
    enviar_count(5);
    while (pasos++ < 50) {
        r = ultimo(d, MAVLINK_MSG_ID_MISSION_ACK);
        if (r) break;
        r = ultimo(d, MAVLINK_MSG_ID_MISSION_REQUEST_INT);
        CHK(r != 0, "el UGV pide un ítem");
        if (!r) break;
        i = mavlink_msg_mission_request_int_get_seq(r);
        d = n_resp;
        if (i == 2 && !perdido) {            /* se pierde: el UGV vuelve a pedirlo al pasar 1 s */
            perdido = 1;
            tick += 101; mision_tick(&c, &g_ugv, tick);
            continue;
        }
        enviar_item((uint16_t)i, 16);
    }
    CHK(r && mavlink_msg_mission_ack_get_type(r) == MAV_MISSION_ACCEPTED, "MISSION_ACK ACCEPTED");
    CHK(g_ugv.mision.n == 5 && g_ugv.mision.wp[3].lon_e7 == LON[3], "misión copiada");
    CHK(g_ugv.mision.wp[4].radio_llegada_m == 2.5f, "radio de llegada");
    CHK(g_ugv.mision.crc == mision_crc(&g_ugv.mision) && g_ugv.mision.crc != 0, "CRC calculado");
    CHK(g_ugv.guiado.wp_actual == 1, "wp_actual = 1");

    printf("2. Relectura (eco)\n");
    d = n_resp;
    { mavlink_message_t m; mavlink_msg_mission_request_list_pack(255, 190, &m, 1, 1, 0); gcs(&m); }
    r = ultimo(d, MAVLINK_MSG_ID_MISSION_COUNT);
    CHK(r && mavlink_msg_mission_count_get_count(r) == 5, "MISSION_COUNT 5");
    for (i = 0; i < 5; i++) {
        mavlink_message_t m;
        d = n_resp;
        mavlink_msg_mission_request_int_pack(255, 190, &m, 1, 1, (uint16_t)i, 0); gcs(&m);
        r = ultimo(d, MAVLINK_MSG_ID_MISSION_ITEM_INT);
        CHK(r && mavlink_msg_mission_item_int_get_x(r) == LAT[i] && mavlink_msg_mission_item_int_get_y(r) == LON[i]
            && mavlink_msg_mission_item_int_get_param2(r) == 2.5f, "ítem releído igual");
    }

    printf("3. Con misión: AUTO se acepta\n");
    g_ugv.rc.pwm_ch[RC_CH_MODO] = 1900; fsm_modo_tick(&f, &g_ugv, 0); fsm_modo_tick(&f, &g_ugv, 0);
    g_ugv.estado.armado = 1; g_ugv.estado.bloqueo_ganancias = 1; g_ugv.fusion.rumbo_valido = 1; g_ugv.origen.valido = 1;
    CHK(fsm_comando(&f, &g_ugv, 0, 300, 0, 0) == 0 && g_ugv.estado.modo == 2, "MISSION_START → AUTO");

    printf("4. En AUTO no se acepta una misión nueva\n");
    d = n_resp; enviar_count(3);
    r = ultimo(d, MAVLINK_MSG_ID_MISSION_ACK);
    CHK(r && mavlink_msg_mission_ack_get_type(r) == MAV_MISSION_DENIED && g_ugv.mision.n == 5, "DENIED y misión intacta");
    g_ugv.estado.modo = 1;

    printf("5. Ítem no válido (comando 22): se queda la misión anterior\n");
    d = n_resp; enviar_count(2); enviar_item(0, 16); enviar_item(1, 22);
    r = ultimo(d, MAVLINK_MSG_ID_MISSION_ACK);
    CHK(r && mavlink_msg_mission_ack_get_type(r) == MAV_MISSION_UNSUPPORTED && g_ugv.mision.n == 5, "UNSUPPORTED y misión intacta");

    printf("6. GRIFO deja de responder: 3 reintentos y se cancela\n");
    d = n_resp; enviar_count(4);
    for (i = 0; i < 5; i++) { tick += 101; mision_tick(&c, &g_ugv, tick); }
    r = ultimo(d, MAVLINK_MSG_ID_MISSION_ACK);
    CHK(r && mavlink_msg_mission_ack_get_type(r) == MAV_MISSION_OPERATION_CANCELLED && g_ugv.mision.n == 5, "CANCELLED y misión intacta");

    printf("7. Borrar la misión\n");
    d = n_resp;
    { mavlink_message_t m; mavlink_msg_mission_clear_all_pack(255, 190, &m, 1, 1, 0); gcs(&m); }
    CHK(g_ugv.mision.n == 0, "misión borrada");

    printf(err ? "\n%d FALLOS\n" : "\nTODO CORRECTO (%d respuestas del UGV)\n", err ? err : n_resp);
    return err != 0;
}
