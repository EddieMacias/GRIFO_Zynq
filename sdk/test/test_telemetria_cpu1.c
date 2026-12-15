/* Prueba en el PC de la telemetría de la CPU1 (cpu1/main_cpu1.c, ICD 2b y 3): arma los mensajes
 * de 5 Hz y 1 Hz con un estado conocido, captura los bytes que irían al XBee y los decodifica.
 *   gcc -std=gnu89 -Wall -Wextra -Wno-address-of-packed-member -Wno-unused-function -Istubs \
 *       -I../src/comun -I../src/cpu1 -I../../mavlink -I../../mavlink/c test_telemetria_cpu1.c -lm -o t && ./t */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "memoria_compartida.h"

/* La memoria compartida, en una variable (en la Zynq está en la OCM) */
static MemCompartida g_mc;
#undef  MC
#define MC (&g_mc)

/* Registros: MAINLOOP_COUNTER y la FIFO de salida del XBee */
uint32_t stub_tick = 1000;
uint8_t  stub_tx[65536];
uint32_t stub_tx_n;
#define main main_cpu1                      /* el main() de la CPU1 no se ejecuta aquí */
#include "../src/cpu1/main_cpu1.c"
#undef main
uint32_t Xil_In32(uint32_t a)
{
    if (a == MAINLOOP_BASE) return stub_tick;
    return 0;                               /* estado de las UART: FIFO de salida nunca llena, nada recibido */
}
void Xil_Out32(uint32_t a, uint32_t v)
{
    if (a == XBEE_BASE + XUL_TX_FIFO_OFFSET && stub_tx_n < sizeof(stub_tx)) stub_tx[stub_tx_n++] = (uint8_t)v;
}

/* Lo que main_cpu1.c usa y aquí no hace falta */
EstadoUgv g_ugv;
void mc_preparar_ocm(void) {}
int  mc_esperar_magia(uint32_t i) { (void)i; return 0; }
void mc_leer_estado(EstadoUgv *e) { (void)e; }
int  mc_hay_estado_nuevo(uint32_t *v) { (void)v; return 0; }
int  mc_log_sacar(EstadoUgv *e) { (void)e; return 0; }
int  mc_cmd_poner(const McMensaje *m) { (void)m; return 0; }
int  mc_resp_sacar(McMensaje *m) { (void)m; return 0; }
void mc_publicar_bateria(const Bateria *b) { (void)b; }
int  log_sd_abrir(const char *f, const char *v, uint8_t h, uint32_t t) { (void)f; (void)v; (void)h; (void)t; return 0; }
void log_sd_set_hz(uint8_t h) { (void)h; }
void log_sd_tick(const EstadoUgv *e, const Enlace *l) { (void)e; (void)l; }
void log_sd_par(const char *n, float v, uint8_t r) { (void)n; (void)v; (void)r; }
void log_sd_cmd(uint16_t c, float a, float b, uint8_t r) { (void)c; (void)a; (void)b; (void)r; }
void log_sd_mision(const Mision *m, uint8_t r) { (void)m; (void)r; }
void log_sd_ref(uint16_t a, uint16_t b, uint8_t c, float d, float e) { (void)a; (void)b; (void)c; (void)d; (void)e; }
void log_sd_evento(uint8_t c, const char *t) { (void)c; (void)t; }
void bat_iniciar(BatRx *r) { (void)r; }
int  bat_byte(BatRx *r, uint8_t c, uint32_t t) { (void)r; (void)c; (void)t; return 0; }

static int err = 0;
#define CHK(c, m) do { if (!(c)) { printf("FALLO: %s\n", m); err++; } else printf("  ok: %s\n", m); } while (0)
static int cuenta[65536 / 2];
static mavlink_message_t ult[1024];          /* último de cada id (los propios: id - 42000) */
static int idx(uint32_t id) { return id >= 42000u ? (int)(id - 42000u + 300u) : (int)id; }

/* Decodifica lo enviado */
static int decodificar(void)
{
    mavlink_message_t m; mavlink_status_t s; uint32_t i; int n = 0;
    memset(&s, 0, sizeof(s));
    for (i = 0; i < stub_tx_n; i++)
        if (mavlink_parse_char(MAVLINK_COMM_2, stub_tx[i], &m, &s)) {
            cuenta[idx(m.msgid)]++; ult[idx(m.msgid)] = m; n++;
        }
    return n;
}
/* Pasa un mensaje "de GRIFO" por el parser de la CPU1 */
static void recibir(mavlink_message_t *m)
{
    uint8_t b[MAVLINK_MAX_PACKET_LEN]; uint16_t n = mavlink_msg_to_send_buffer(b, m), i; mavlink_message_t r;
    for (i = 0; i < n; i++) if (leer_byte(b[i], &r)) procesar(&r);
}

int main(void)
{
    uint32_t b5, b1; int n, i;
    mavlink_message_t m;

    memset(&ugv, 0, sizeof(ugv));
    ugv.estado.tick = 5000; ugv.estado.modo = 2; ugv.estado.armado = 1;
    ugv.gps.latitude_e7 = 46977667; ugv.gps.longitude_e7 = -742686000; ugv.gps.altitude_m = 2573.4f;
    ugv.gps.gps_fix = 3; ugv.gps.satelites = 12; ugv.gps.hdop_x100 = 78; ugv.gps.vel_suelo_ms = 1.0f;
    ugv.gps.cog_deg = 90.0f; ugv.gps.utc_us = 1797366194200000ULL; ugv.gps.tick_epoca = 4990; ugv.gps.h_acc_m = 0.5f;
    ugv.dgps.gps_fix = 6; ugv.dgps.latitude_e7 = 46977667 + 18; ugv.dgps.longitude_e7 = -742686000 + 24;   /* 0,20 m N y 0,27 m E */
    ugv.fusion.rumbo_fusionado = 87.5f; ugv.fusion.rumbo_valido = 1;
    ugv.imu.roll = 1.0f; ugv.imu.r_dps = 3.0f;
    ugv.motores.v = 1.02f; ugv.motores.wl = 18.0f; ugv.motores.wr = 19.0f;
    ugv.guiado.guiado_vel_ref_out = 1.1f; ugv.guiado.guiado_heading_ref_out = 92.0f; ugv.guiado.rumbo_wp_deg = 95.0f;
    ugv.guiado.dist_wp_m = 12.4f; ugv.guiado.xte_m = -0.3f; ugv.guiado.wp_actual = 2; ugv.guiado.fuente_ref = 1;
    ugv.control.control_ruedaL_pwm_out = 40.0f; ugv.control.control_ruedaR_pwm_out = 45.0f;
    ugv.control.control_heading_pwm_out = 1620; ugv.control.delta_ref = 5.0f;
    ugv.mision.n = 4; ugv.mision.crc = 0x1234ABCDu;
    ugv.rc.pwm_ch[0] = 1500; ugv.rc.pwm_ch[2] = 1100; ugv.rc.pwm_ch[4] = 1900; ugv.rc.pwm_ch[5] = 1900;
    ugv.salud.sensor_status = 0x01CE; ugv.salud.frames_ok[1] = 500; ugv.salud.frames_ok[SENSOR_BIT_DGPS] = 10;
    ugv.bateria.v_filtrada_mv = 11800; ugv.bateria.i_ca = 250; ugv.bateria.restante_pct = 70;
    stub_tick = 5000;

    printf("1. Mensajes de 5 Hz\n");
    enlace.ultimo_heartbeat_gcs_tick = 4950;
    enviar_5hz(); b5 = stub_tx_n;
    n = decodificar();
    printf("     %d mensajes, %u B\n", n, (unsigned)b5);
    CHK(cuenta[MAVLINK_MSG_ID_ATTITUDE] == 1 && cuenta[MAVLINK_MSG_ID_GLOBAL_POSITION_INT] == 1 &&
        cuenta[idx(MAVLINK_MSG_ID_UGV_CONTROL_STATUS)] == 1 && cuenta[idx(MAVLINK_MSG_ID_GRIFO_SENSOR_HEALTH)] == 1,
        "ATTITUDE, GLOBAL_POSITION_INT, UGV_CONTROL_STATUS y GRIFO_SENSOR_HEALTH");
    m = ult[MAVLINK_MSG_ID_GLOBAL_POSITION_INT];
    printf("     hdg %u, vx %d, vy %d cm/s\n", mavlink_msg_global_position_int_get_hdg(&m),
           mavlink_msg_global_position_int_get_vx(&m), mavlink_msg_global_position_int_get_vy(&m));
    CHK(mavlink_msg_global_position_int_get_hdg(&m) == 8750 && mavlink_msg_global_position_int_get_lat(&m) == 46977667 &&
        mavlink_msg_global_position_int_get_vy(&m) == 100 && abs(mavlink_msg_global_position_int_get_vx(&m)) <= 1,
        "GLOBAL_POSITION_INT: lat, hdg fusionado, hacia el este a 1 m/s");
    m = ult[idx(MAVLINK_MSG_ID_UGV_CONTROL_STATUS)];
    CHK(mavlink_msg_ugv_control_status_get_u_l(&m) == 400 && mavlink_msg_ugv_control_status_get_servo_pwm(&m) == 1620 &&
        fabsf(mavlink_msg_ugv_control_status_get_psi(&m) - 87.5f) < 0.01f && mavlink_msg_ugv_control_status_get_ref_source(&m) == 1,
        "UGV_CONTROL_STATUS: PWM en d%, servo, rumbo y origen");
    m = ult[idx(MAVLINK_MSG_ID_GRIFO_SENSOR_HEALTH)];
    {
        uint16_t ok[16];
        mavlink_msg_grifo_sensor_health_get_frames_ok(&m, ok);
        printf("     status 0x%04X present 0x%04X\n", mavlink_msg_grifo_sensor_health_get_status(&m), mavlink_msg_grifo_sensor_health_get_present(&m));
        CHK(mavlink_msg_grifo_sensor_health_get_status(&m) == 0x01CF, "bit 0 (XBee) encendido por el HEARTBEAT de GRIFO");
        CHK(mavlink_msg_grifo_sensor_health_get_present(&m) == 0x01DF && ok[1] == 500, "instalados: los de siempre + F9P (llegaron tramas)");
    }

    printf("2. Mensajes de 1 Hz\n");
    stub_tx_n = 0; memset(cuenta, 0, sizeof(cuenta));
    enviar_1hz(); b1 = stub_tx_n;
    n = decodificar();
    printf("     %d mensajes, %u B\n", n, (unsigned)b1);
    CHK(n == 12, "12 mensajes: HEARTBEAT, SYS_STATUS, GPS_RAW_INT, SERVO_OUTPUT_RAW, MISSION_CURRENT, NAV_CONTROLLER_OUTPUT, RC_CHANNELS, VFR_HUD, TIME_SYNC, LINK_STATS, GAIN_LOCK_STATUS, GNSS_SELECT");
    m = ult[MAVLINK_MSG_ID_MISSION_CURRENT];
    CHK(mavlink_msg_mission_current_get_seq(&m) == 2 && mavlink_msg_mission_current_get_total(&m) == 4 &&
        mavlink_msg_mission_current_get_mission_state(&m) == 3, "MISSION_CURRENT: WP 2 de 4, en curso");
    m = ult[MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT];
    CHK(mavlink_msg_nav_controller_output_get_wp_dist(&m) == 12 && mavlink_msg_nav_controller_output_get_target_bearing(&m) == 95,
        "NAV_CONTROLLER_OUTPUT: distancia y rumbo al WP");
    m = ult[MAVLINK_MSG_ID_SERVO_OUTPUT_RAW];
    CHK(mavlink_msg_servo_output_raw_get_servo1_raw(&m) == 1700 && mavlink_msg_servo_output_raw_get_servo3_raw(&m) == 1620,
        "SERVO_OUTPUT_RAW: motor izq. 40 % → 1700, servo 1620 µs");
    m = ult[MAVLINK_MSG_ID_RC_CHANNELS];
    CHK(mavlink_msg_rc_channels_get_chan5_raw(&m) == 1900 && mavlink_msg_rc_channels_get_chancount(&m) == 6, "RC_CHANNELS CH5");
    m = ult[idx(MAVLINK_MSG_ID_GRIFO_TIME_SYNC)];
    CHK(mavlink_msg_grifo_time_sync_get_time_unix_usec(&m) == 1797366194200000ULL && mavlink_msg_grifo_time_sync_get_ticks_pps(&m) == 4990 &&
        mavlink_msg_grifo_time_sync_get_clk_hz(&m) == 0, "GRIFO_TIME_SYNC: hora de la época y su tick, clk_hz 0 (sin PPS)");
    m = ult[idx(MAVLINK_MSG_ID_GRIFO_GNSS_SELECT)];
    printf("     diferencia M9N–F9P %u cm\n", mavlink_msg_grifo_gnss_select_get_discrepancy_cm(&m));
    CHK(mavlink_msg_grifo_gnss_select_get_source(&m) == 1 && abs((int)mavlink_msg_grifo_gnss_select_get_discrepancy_cm(&m) - 33) <= 1,
        "GRIFO_GNSS_SELECT: GPS1 y 0,33 m de diferencia");

    printf("3. Presupuesto del enlace (perfil NORMAL)\n");
    printf("     5 × %u + %u = %u B/s (%.0f %% de 11 520 B/s)\n", (unsigned)b5, (unsigned)b1, (unsigned)(5 * b5 + b1), (5 * b5 + b1) * 100.0 / 11520.0);
    CHK(5 * b5 + b1 < 2900u, "telemetría < 25 % de la UART a 115200");

    printf("4. Desde GRIFO: TIMESYNC, saltos de secuencia y CRC malo\n");
    stub_tx_n = 0; memset(cuenta, 0, sizeof(cuenta));
    for (i = 0; i < 3; i++) {                                    /* HEARTBEAT con seq 0, 1 y 4 */
        mavlink_get_channel_status(MAVLINK_COMM_3)->current_tx_seq = (uint8_t)(i == 2 ? 4 : i);
        mavlink_msg_heartbeat_pack_chan(255, 190, MAVLINK_COMM_3, &m, MAV_TYPE_GCS, 8, 0, 0, 0);
        recibir(&m);
    }
    CHK(enlace.rx_paquetes == 3 && enlace.rx_perdidos == 2, "2 paquetes perdidos (seq 2 y 3)");
    mavlink_msg_timesync_pack_chan(255, 190, MAVLINK_COMM_3, &m, 0, 123456789LL, 1, 1);
    recibir(&m);
    decodificar();
    m = ult[MAVLINK_MSG_ID_TIMESYNC];
    CHK(cuenta[MAVLINK_MSG_ID_TIMESYNC] == 1 && mavlink_msg_timesync_get_ts1(&m) == 123456789LL &&
        mavlink_msg_timesync_get_tc1(&m) == 50000000000LL, "TIMESYNC respondido con el reloj del UGV");
    mavlink_msg_heartbeat_pack_chan(255, 190, MAVLINK_COMM_3, &m, MAV_TYPE_GCS, 8, 0, 0, 0);
    {
        uint8_t b[MAVLINK_MAX_PACKET_LEN]; uint16_t k, nb = mavlink_msg_to_send_buffer(b, &m); mavlink_message_t r;
        b[nb - 1] ^= 0x55;                                       /* CRC estropeado */
        for (k = 0; k < nb; k++) if (leer_byte(b[k], &r)) procesar(&r);
    }
    CHK(enlace.rx_errores_crc == 1, "1 paquete con CRC malo contado");

    printf("5. Anillo de salida lleno: se descarta el mensaje entero, no medio\n");
    tx_cabeza = tx_cola + TX_N - 10u;                            /* casi lleno */
    i = (int)enlace.tx_descartados;
    enviar_5hz();
    CHK(enlace.tx_descartados >= (uint16_t)(i + 4), "los 4 mensajes de 5 Hz descartados");

    printf(err ? "HAY %d FALLOS\n" : "TODO CORRECTO\n", err);
    return err != 0;
}
