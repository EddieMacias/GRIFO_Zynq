/* Prueba en el PC de cpu0/config_cpu0.c: parámetros con eco, bloqueo de ganancias (CRC del
 * ICD 4.3) y bloques UGV_CONFIG_*. Compilar:
 *   gcc -std=gnu89 -Wall -Wextra -Wno-address-of-packed-member -I../src/cpu0 -I../src/comun \
 *       -I../../mavlink -I../../mavlink/c test_config_cpu0.c ../src/cpu0/config_cpu0.c -o t && ./t */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "config_cpu0.h"
#include "memoria_compartida.h"

EstadoUgv g_ugv;
static McMensaje cola[256]; static int n_cola, llena;
static char ultimo_evt[64]; static int n_evt;
static int fallos;

int  mc_resp_poner(const McMensaje *m) { if (llena || n_cola >= 256) return -1; cola[n_cola++] = *m; return 0; }
void ev_enviar(uint8_t c, uint8_t s, const char *t) { (void)c; (void)s; strncpy(ultimo_evt, t, 63); n_evt++; }

#define OK(c, txt) do { if (!(c)) { printf("FALLO: %s\n", txt); fallos++; } else printf("ok   %s\n", txt); } while (0)

static void a_msg(const McMensaje *r, mavlink_message_t *m)
{ memset(m, 0, sizeof(*m)); m->msgid = r->msgid; m->len = r->len; memcpy(_MAV_PAYLOAD_NON_CONST(m), r->payload, r->len); }

static void enviar(mavlink_message_t *m) { m->sysid = 255; m->compid = 190; cfg_mensaje(&g_ugv, m); }

static void pset(const char *id, float v)
{ mavlink_message_t m; char n[16]; memset(n, 0, 16); strncpy(n, id, 16);
  mavlink_msg_param_set_pack(255, 190, &m, 1, 1, n, v, MAV_PARAM_TYPE_REAL32); enviar(&m); }

static float eco_param(const char *id)
{ mavlink_message_t m; mavlink_param_value_t pv;
  if (n_cola == 0) return NAN;
  a_msg(&cola[n_cola - 1], &m);
  if (m.msgid != MAVLINK_MSG_ID_PARAM_VALUE) return NAN;
  mavlink_msg_param_value_decode(&m, &pv);
  if (strncmp(pv.param_id, id, 16)) return NAN;
  return pv.param_value; }

static mavlink_grifo_gain_lock_status_t lock(uint8_t acc, uint32_t crc)
{ mavlink_message_t m; mavlink_grifo_gain_lock_status_t st; char pid[16]; memset(pid, 0, 16); strcpy(pid, "GRIFO-UGV1");
  mavlink_msg_grifo_gain_lock_pack(255, 190, &m, 1, 1, acc, crc, pid); enviar(&m);
  a_msg(&cola[n_cola - 1], &m); mavlink_msg_grifo_gain_lock_status_decode(&m, &st); return st; }

int main(void)
{
    mavlink_message_t m; int i;
    memset(&g_ugv, 0, sizeof(g_ugv)); g_ugv.estado.modo = 1;          /* HOLD, desarmado */
    cfg_defectos(&g_ugv);
    printf("CRC por defecto = 0x%08X (%u parametros)\n", cfg_crc_ganancias(&g_ugv), cfg_num_parametros());
    OK(cfg_crc_ganancias(&g_ugv) == 0xA2D0C657u, "CRC de las ganancias por defecto = 0xA2D0C657 (vector del ICD 4.3)");
    OK(g_ugv.config.batalla == 0.34f && g_ugv.config.encoder_cpr == 2048u && g_ugv.config.pwm_centro == 1500u &&
       g_ugv.config.motor_vnom == 0.0f && cfg_log_hz() == 20u, "valores por defecto de la configuracion");

    /* --- PARAM_SET --- */
    pset("PIDLKP", 75.0f);
    OK(eco_param("PIDLKP") == 75.0f && g_ugv.ganancias.rueda_l.kp == 75.0f, "PARAM_SET ganancia aceptado, eco 75");
    OK(g_ugv.estado.crc_ganancias_actual != 0xA2D0C657u, "el CRC actual cambia con la ganancia");
    n_evt = 0; pset("PIDLKP", 5000.0f);
    OK(eco_param("PIDLKP") == 75.0f && n_evt == 1, "fuera de rango: eco del valor anterior + aviso");
    n_evt = 0; i = n_cola; pset("NOEXISTE", 1.0f);
    OK(n_cola == i && n_evt == 1, "parametro desconocido: solo aviso, sin eco");
    pset("PWMMIN", 1600.0f);
    OK(eco_param("PWMMIN") == 1000.0f, "PWMMIN > PWMCENTRO rechazado (coherencia), eco 1000");
    pset("CELDAS", 4.0f);
    OK(eco_param("CELDAS") == 0.0f, "CELDAS = 4 rechazado");
    pset("INVERTIRSERVO", 1.0f);
    OK(eco_param("INVERTIRSERVO") == 1.0f && (g_ugv.config.flags & 1u), "bandera INVERTIRSERVO");
    pset("LOG_HZ", 30.0f);  OK(eco_param("LOG_HZ") == 20.0f, "LOG_HZ = 30 rechazado");
    g_ugv.estado.armado = 1; g_ugv.estado.modo = 4;
    pset("LOG_HZ", 100.0f); OK(eco_param("LOG_HZ") == 100.0f, "LOG_HZ se cambia aunque este armado");
    pset("VELMAX", 3.0f);   OK(eco_param("VELMAX") == 2.0f, "config armado: rechazada");
    pset("DIRKP", 2.0f);    OK(eco_param("DIRKP") == 2.0f, "ganancia armado en TUNING y desbloqueada: aceptada");

    /* --- bloqueo --- */
    OK(lock(1, cfg_crc_ganancias(&g_ugv)).state == 0, "LOCK armado: rechazado");
    g_ugv.estado.armado = 0; g_ugv.estado.modo = 1;
    OK(lock(1, 0x12345678u).state == 0, "LOCK con CRC distinto: sigue UNLOCKED");
    { uint32_t c = cfg_crc_ganancias(&g_ugv); mavlink_grifo_gain_lock_status_t st = lock(1, c);
      OK(st.state == 1 && st.crc32_locked == c && st.crc32_current == c && !strncmp(st.platform_id, "GRIFO-UGV1", 16),
         "LOCK con el CRC correcto: LOCKED y platform_id guardado"); }
    pset("DIRKP", 3.0f);    OK(eco_param("DIRKP") == 2.0f, "ganancia con LOCKED: rechazada");
    OK(lock(0, 0).state == 1, "QUERY: LOCKED");
    OK(lock(2, 0).state == 0, "UNLOCK");

    /* --- bloques --- */
    mavlink_msg_ugv_config_drive_pack(255, 190, &m, 1, 1, 3, 2.5f, 1.2f, 2.0f, 1.5f, 1.5f, 3.0f, -7.0f, 80, 8 | 1);
    n_cola = 0; enviar(&m);
    { mavlink_ugv_config_drive_t d; a_msg(&cola[0], &m); mavlink_msg_ugv_config_drive_decode(&m, &d);
      OK(m.msgid == MAVLINK_MSG_ID_UGV_CONFIG_DRIVE && d.result == 0 && d.vel_max == 2.5f && d.lookahead == 3.0f &&
         d.flags == 8 && (g_ugv.config.flags & 9u) == 9u, "DRIVE aceptado, eco y banderas (no toca INVERTIRSERVO)"); }
    mavlink_msg_ugv_config_safety_pack(255, 190, &m, 1, 1, 3, 2.0f, 1.0f, 3, 5000, 3.3f, 3.5f, 3.2f, 0.0f);
    n_cola = 0; enviar(&m);
    { mavlink_ugv_config_safety_t s; a_msg(&cola[0], &m); mavlink_msg_ugv_config_safety_decode(&m, &s);
      OK(s.result == 1 && s.vcelda_aviso == 3.5f && g_ugv.config.celdas == 0, "SAFETY incoherente: REJECTED_RANGE, eco anterior"); }
    mavlink_msg_ugv_config_geometry_pack(255, 190, &m, 1, 1, 3, 500, 300, 170, 0.06f, 0.35f, 0.24f, 1024, 20.0f);
    g_ugv.estado.modo = 2;  n_cola = 0; enviar(&m);
    { mavlink_ugv_config_geometry_t g; a_msg(&cola[0], &m); mavlink_msg_ugv_config_geometry_decode(&m, &g);
      OK(g.result == 2 && g.largo == 450, "GEOMETRY en AUTO: REJECTED_STATE"); }
    g_ugv.estado.modo = 1;  n_cola = 0; mavlink_msg_ugv_config_geometry_pack(255, 190, &m, 1, 1, 3, 500, 300, 170, 0.06f, 0.35f, 0.24f, 1024, 20.0f); enviar(&m);
    OK(g_ugv.config.largo_mm == 500 && g_ugv.config.encoder_cpr == 1024, "GEOMETRY en HOLD: aplicada");

    /* --- REQUEST_MESSAGE 512 --- */
    mavlink_msg_command_long_pack(255, 190, &m, 1, 1, MAV_CMD_REQUEST_MESSAGE, 0, 42512, 0, 0, 0, 0, 0, 0);
    n_cola = 0; enviar(&m);
    { mavlink_ugv_config_steering_t s; mavlink_message_t a; mavlink_command_ack_t ack;
      a_msg(&cola[0], &a); mavlink_msg_ugv_config_steering_decode(&a, &s); a_msg(&cola[1], &a); mavlink_msg_command_ack_decode(&a, &ack);
      OK(n_cola == 2 && s.result == 3 && s.flags == 1 && ack.result == MAV_RESULT_ACCEPTED, "REQUEST_MESSAGE STEERING: informe + ACK"); }
    mavlink_msg_command_long_pack(255, 190, &m, 1, 1, MAV_CMD_REQUEST_MESSAGE, 0, 33, 0, 0, 0, 0, 0, 0);
    OK(cfg_mensaje(&g_ugv, &m) == 0, "REQUEST_MESSAGE de otro mensaje: lo atiende la FSM");

    /* --- PARAM_REQUEST_LIST con la cola llena a ratos --- */
    mavlink_msg_param_request_list_pack(255, 190, &m, 1, 1); n_cola = 0; enviar(&m);
    for (i = 0; i < 100; i++) { llena = (i % 3 == 1); cfg_tick(&g_ugv); }
    llena = 0;
    { int ok = (n_cola == cfg_num_parametros()); int k;
      for (k = 0; k < n_cola && ok; k++) { mavlink_param_value_t pv; a_msg(&cola[k], &m); mavlink_msg_param_value_decode(&m, &pv);
        ok = (pv.param_index == k && pv.param_count == cfg_num_parametros()); }
      OK(ok, "PARAM_REQUEST_LIST: todos, en orden, aunque la cola se llene"); }
    mavlink_msg_param_request_read_pack(255, 190, &m, 1, 1, "BATALLA", -1); n_cola = 0; enviar(&m);
    OK(eco_param("BATALLA") == 0.35f, "PARAM_REQUEST_READ por nombre");

    printf(fallos ? "\n%d FALLOS\n" : "\nTODO CORRECTO\n", fallos);
    return fallos != 0;
}
