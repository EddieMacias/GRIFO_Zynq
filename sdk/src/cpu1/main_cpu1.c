/* =============================================================================
 * main_cpu1.c · ARM1 (CPU1): comunicaciones, log SD y batería
 * =============================================================================
 * Esquema de tu prueba ASM_TEST1 (probado en la Zybo): la CPU1 NO usa el GIC.
 * Sus interrupciones llegan por un AXI INTC conectado a Core1_nIRQ:
 *   bit 0 fit_cpu1_100hz · bit 1 fit_cpu1_5hz · bit 2 fit_cpu1_1hz ·
 *   bit 3 XBee · bit 4 RPi4 · bit 5 batería (ver timers_fit.h y amp_config.h).
 * BSP: standalone_v4_91 de sdk_repo (el mismo de ASM_TEST1), ver LEEME_AMP.md.
 *
 * Duerme (WFI) hasta una interrupción del INTC. Entonces:
 *   - pasa los bytes recibidos por el parser MAVLink → HEARTBEAT de GRIFO al failsafe,
 *     el resto de mensajes de subida a la cola de la CPU0;
 *   - a 100 Hz: si la CPU0 publicó (semáforo 'tick'), copia el estado; envía ecos y escribe
 *     el log de la SD en tramas $GU (log_sd.c, ICD 4.12);
 *   - a 5 Hz y 1 Hz: envía la telemetría.
 * ============================================================================= */
#include <stddef.h>
#include <string.h>
#include <math.h>
#include "xparameters.h"
#include "xintc.h"
#include "xil_exception.h"
#include "xpseudo_asm.h"
#include "xuartlite_l.h"
#include "grifo/mavlink.h"
#include "amp_config.h"
#include "memoria_compartida.h"
#include "timers_fit.h"
#include "reloj.h"
#include "bateria_pico.h"
#include "log_sd.h"

static XIntc intc;
static volatile uint32_t g_ev;        /* ritmos pendientes (bits EV_*, timers_fit.h) */
static EstadoUgv ugv;                 /* copia local del estado publicado por la CPU0 */
static Enlace enlace;                 /* estadísticas del XBee (las lleva la CPU1) */
static BatRx g_bat_rx;                /* lector de la trama $BAT de la Pico (ICD 10.7) */
static Bateria bat;                   /* lo que se publica a la CPU0 */
static mavlink_status_t g_st;         /* estado del parser MAVLink */
#define NOMBRE_UGV "GRIFO-UGV1"

/* Para el log de la SD: lo que llegó de GRIFO, hasta que la CPU0 lo acepta o lo rechaza (eco) */
static Mision   mis_rx;               /* ítems de la misión según llegan (MISSION_COUNT + MISSION_ITEM_INT) */
static uint8_t  mis_subiendo;         /* 1 desde MISSION_COUNT hasta su MISSION_ACK (la relectura no se graba) */
static uint16_t cmd_rx;               /* último COMMAND_LONG: número y sus dos primeros parámetros */
static float    cmd_p1, cmd_p2;

/* Bytes del XBee: la interrupción los mete, el bucle los saca. */
#define RX_N 1024u
static volatile uint8_t  rx_buf[RX_N];
static volatile uint32_t rx_cabeza, rx_cola;

/* Bytes hacia el XBee: enviar() los mete en el anillo y la interrupción de la UART (FIFO de
 * salida vacío) los va sacando de 16 en 16. Así la CPU1 nunca espera a la UART. */
#define TX_N 4096u
static volatile uint8_t  tx_buf[TX_N];
static volatile uint32_t tx_cabeza, tx_cola;
static uint32_t tx_pico;               /* ocupación máxima del anillo en el último segundo */

static void tx_rellenar(void)          /* con las interrupciones enmascaradas o desde la ISR */
{
    while (tx_cola != tx_cabeza &&
           !(XUartLite_ReadReg(XBEE_BASE, XUL_STATUS_REG_OFFSET) & XUL_SR_TX_FIFO_FULL)) {
        XUartLite_WriteReg(XBEE_BASE, XUL_TX_FIFO_OFFSET, tx_buf[tx_cola & (TX_N - 1u)]);
        tx_cola++;
    }
}

static void isr_xbee(void *p)
{
    u32 sr;
    (void)p;
    for (;;) {
        sr = XUartLite_ReadReg(XBEE_BASE, XUL_STATUS_REG_OFFSET);
        if (sr & XUL_SR_OVERRUN_ERROR) enlace.uart_desbordes++;
        if (!(sr & XUL_SR_RX_FIFO_VALID_DATA)) break;
        rx_buf[rx_cabeza & (RX_N - 1u)] = (uint8_t)XUartLite_ReadReg(XBEE_BASE, XUL_RX_FIFO_OFFSET);
        rx_cabeza++;
    }
    tx_rellenar();                     /* la misma interrupción avisa de "FIFO de salida vacío" */
}

/* Batería: la interrupción de su UART Lite pasa cada byte al lector de $BAT. */
static void isr_bat(void *p)
{
    u32 t = reloj_ticks();
    (void)p;
    while (XUartLite_ReadReg(BAT_BASE, XUL_STATUS_REG_OFFSET) & XUL_SR_RX_FIFO_VALID_DATA)
        bat_byte(&g_bat_rx, (uint8_t)XUartLite_ReadReg(BAT_BASE, XUL_RX_FIFO_OFFSET), t);
}

/* 100 Hz: si llegó una trama $BAT, se publica; y se vigila su timeout (1 s). */
static void atender_bateria(uint32_t tick)
{
    uint8_t sin;

    if (g_bat_rx.nueva) {
        Xil_ExceptionDisable();
        bat.v_mv          = (uint16_t)g_bat_rx.mv;
        bat.i_ca          = (int16_t)(g_bat_rx.ma / 10);
        bat.consumido_mah = (float)g_bat_rx.mah_total;
        bat.pico_seq      = g_bat_rx.seq;
        bat.pico_estado   = g_bat_rx.estado;
        bat.tick_ultima   = g_bat_rx.tick;
        bat.tramas_ok     = g_bat_rx.tramas_ok;
        bat.tramas_err    = g_bat_rx.tramas_err;
        g_bat_rx.nueva = 0;
        Xil_ExceptionEnable();
        bat.sin_medida = 0;
        mc_publicar_bateria(&bat);
    }
    sin = (uint8_t)(bat.tick_ultima == 0u || tick - bat.tick_ultima > 100u);
    if (sin && !bat.sin_medida) {               /* acaba de perderse: se avisa una vez */
        bat.sin_medida = 1; bat.i_ca = -1; bat.restante_pct = -1;
        mc_publicar_bateria(&bat);
    }
}

/* El XIntc_InterruptHandler ya reconoce (ack) la entrada; aquí solo se anota el ritmo. */
static void isr_fit100(void *p) { (void)p; g_ev |= EV_100HZ; }
static void isr_fit5(void *p)   { (void)p; g_ev |= EV_5HZ; }
static void isr_fit1(void *p)   { (void)p; g_ev |= EV_1HZ; }

/* ---------------- envío ---------------- */
static void enviar(const mavlink_message_t *msg)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t n = mavlink_msg_to_send_buffer(buf, msg), i;
    uint32_t ocupado;

    Xil_ExceptionDisable();
    ocupado = tx_cabeza - tx_cola;
    if (ocupado + n > TX_N) {                         /* no cabe: se descarta el mensaje entero */
        enlace.tx_descartados++;
        Xil_ExceptionEnable();
        return;
    }
    for (i = 0; i < n; i++) { tx_buf[tx_cabeza & (TX_N - 1u)] = buf[i]; tx_cabeza++; }
    if (ocupado + n > tx_pico) tx_pico = ocupado + n;
    tx_rellenar();                                    /* arranca si la UART estaba parada */
    Xil_ExceptionEnable();
}

/* Lo que la CPU0 aceptó o rechazó va al log de la SD (ICD 4.12) */
static void anotar_en_log(const mavlink_message_t *msg)
{
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_PARAM_VALUE: {
        mavlink_param_value_t pv;
        mavlink_msg_param_value_decode(msg, &pv);
        log_sd_par(pv.param_id, pv.param_value, 0);
        if (strncmp(pv.param_id, "LOG_HZ", 16) == 0) log_sd_set_hz((uint8_t)pv.param_value);
        break;
    }
    case MAVLINK_MSG_ID_COMMAND_ACK: {
        const uint16_t c = mavlink_msg_command_ack_get_command(msg);
        log_sd_cmd(c, c == cmd_rx ? cmd_p1 : 0.0f, c == cmd_rx ? cmd_p2 : 0.0f, mavlink_msg_command_ack_get_result(msg));
        break;
    }
    case MAVLINK_MSG_ID_MISSION_ACK:
        if (mis_subiendo) { mis_subiendo = 0; log_sd_mision(&mis_rx, mavlink_msg_mission_ack_get_type(msg)); }
        break;
    case MAVLINK_MSG_ID_STATUSTEXT: {
        /* Eventos de la CPU0 (failsafes…): STATUSTEXT con el texto "E<código> <texto>", p. ej. "E5 Failsafe de enlace" */
        char t[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN + 1];
        unsigned codigo = 0;
        int i = 1;
        mavlink_msg_statustext_get_text(msg, t);
        t[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN] = '\0';
        if (t[0] != 'E') break;
        while (t[i] >= '0' && t[i] <= '9') codigo = codigo * 10u + (unsigned)(t[i++] - '0');
        if (i > 1 && t[i] == ' ') log_sd_evento((uint8_t)codigo, t + i + 1);
        break;
    }
    default:
        break;
    }
}

/* Un eco preparado por la CPU0: solo se le pone cabecera y CRC. */
static void enviar_respuesta(const McMensaje *m)
{
    mavlink_message_t msg;
    const mavlink_msg_entry_t *e = mavlink_get_msg_entry(m->msgid);
    if (e == NULL || m->len > MC_PAYLOAD) return;
    memset(&msg, 0, sizeof(msg));
    msg.msgid = m->msgid;
    memcpy(_MAV_PAYLOAD_NON_CONST(&msg), m->payload, m->len);
    mavlink_finalize_message_chan(&msg, UGV_SYSID, UGV_COMPID, MAVLINK_COMM_1,
                                  e->min_msg_len, m->len, e->crc_extra);
    enviar(&msg);
    anotar_en_log(&msg);
}

/* GRIFO_TUNING_STATUS (ICD 4.10): a 5 Hz mientras el modo es TUNING, una vez al salir y cada vez
 * que cambia el estado del bypass (p. ej. una consigna rechazada fuera de TUNING).
 * Los datos los rellena la CPU0 en ugv.sint (prueba_estado, cpu0/eventos_cpu0.c). */
static void enviar_sintonizacion(void)
{
    static uint8_t modo_ant = 0xFFu, estado_ant = 0u;
    const Sintonizacion *s = &ugv.sint;
    mavlink_message_t msg;

    if (ugv.estado.modo == 4u || modo_ant == 4u || s->estado != estado_ant) {
        mavlink_msg_grifo_tuning_status_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.estado.tick * 10u, ugv.estado.tick,
                                             s->test_id, s->seq, s->lazo, s->estado, s->referencia,
                                             s->medida, s->medida2, s->salida, s->salida2);
        enviar(&msg);
    }
    modo_ant = ugv.estado.modo;
    estado_ant = s->estado;
}

/* Ángulo en centésimas de grado 0..35999 (65535 = sin dato) */
static uint16_t cdeg(float grados, int valido)
{
    if (!valido || grados < 0.0f) return 65535u;
    return (uint16_t)((uint32_t)(grados * 100.0f + 0.5f) % 36000u);
}

/* Bits que pone la CPU1: XBEE (0) por el HEARTBEAT de GRIFO; RPI (5) cuando esté su receptor. */
#define SENSORES_DEF  0x01CFu   /* XBEE, GPS, IMU, RC, ENC_R, ENC_L, BAT instalados */
static void enviar_salud(mavlink_message_t *msg)
{
    SensorStatus *sa = &ugv.salud;
    uint32_t t = reloj_ticks(), fs = ugv.config.fs_datalink > 0.0f ? (uint32_t)(ugv.config.fs_datalink * 100.0f) : 200u;
    uint16_t presentes = sa->sensores_instalados ? sa->sensores_instalados : SENSORES_DEF;

    if (sa->frames_ok[SENSOR_BIT_DGPS]) presentes |= (uint16_t)(1u << SENSOR_BIT_DGPS);   /* llegó el F9P */
    if (enlace.ultimo_heartbeat_gcs_tick && t - enlace.ultimo_heartbeat_gcs_tick <= fs)
         sa->sensor_status |=  (uint16_t)(1u << SENSOR_BIT_XBEE);
    else sa->sensor_status &= (uint16_t)~(1u << SENSOR_BIT_XBEE);
    sa->frames_ok[SENSOR_BIT_XBEE]  = (uint16_t)enlace.rx_paquetes;
    sa->frames_err[SENSOR_BIT_XBEE] = (uint16_t)enlace.rx_errores_crc;
    mavlink_msg_grifo_sensor_health_pack(UGV_SYSID, UGV_COMPID, msg, ugv.estado.tick * 10u,
                                         presentes, sa->sensor_status, sa->frames_ok, sa->frames_err);
    enviar(msg);
}

/* Distancia horizontal entre dos posiciones (m), tierra plana: vale para pocos km. */
static double distancia_m(int32_t la1, int32_t lo1, int32_t la2, int32_t lo2)
{
    const double k = 0.011131949;                     /* m por 1e-7 grados de latitud */
    double dn = (double)(la2 - la1) * k;
    double de = (double)(lo2 - lo1) * k * cos((double)la1 * 1.745329252e-9);
    return sqrt(dn * dn + de * de);
}

static void enviar_5hz(void)
{
    mavlink_message_t msg;
    const float D2R = 0.0174532925f;
    mavlink_msg_attitude_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.estado.tick * 10u,
                              ugv.imu.roll * D2R, ugv.imu.pitch * D2R, ugv.fusion.rumbo_fusionado * D2R,
                              ugv.imu.p_dps * D2R, ugv.imu.q_dps * D2R, ugv.imu.r_dps * D2R);
    enviar(&msg);
    {   /* GLOBAL_POSITION_INT: posición del GPS, velocidad N/E desde el cog, hdg = rumbo fusionado */
        const Gps *g = &ugv.gps;
        int16_t vx = 0, vy = 0;
        if (g->cog_deg >= 0.0f) {
            vx = (int16_t)(g->vel_suelo_ms * 100.0f * cosf(g->cog_deg * D2R));
            vy = (int16_t)(g->vel_suelo_ms * 100.0f * sinf(g->cog_deg * D2R));
        }
        mavlink_msg_global_position_int_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.estado.tick * 10u,
                                             g->latitude_e7, g->longitude_e7, (int32_t)(g->altitude_m * 1000.0f), 0,
                                             vx, vy, 0, cdeg(ugv.fusion.rumbo_fusionado, ugv.fusion.rumbo_valido));
        enviar(&msg);
    }
    {   /* UGV_CONTROL_STATUS (42500): referencias y medidas del mismo tick */
        const Guiado *gd = &ugv.guiado;
        const Control *k = &ugv.control;
        mavlink_msg_ugv_control_status_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.estado.tick * 10u, ugv.estado.tick, 0,
                                            gd->guiado_vel_ref_out, gd->guiado_kappa_ref_out, k->delta_ref,
                                            gd->guiado_ruedaL_ref_out, gd->guiado_ruedaR_ref_out,
                                            ugv.motores.wl, ugv.motores.wr,
                                            (int16_t)(k->control_ruedaL_pwm_out * 10.0f), (int16_t)(k->control_ruedaR_pwm_out * 10.0f),
                                            k->control_heading_pwm_out, ugv.motores.v,
                                            gd->guiado_heading_ref_out, ugv.fusion.rumbo_fusionado,
                                            gd->guiado_r_ref_out, ugv.imu.r_dps, gd->fuente_ref);
        enviar(&msg);
    }
    enviar_salud(&msg);
    enviar_sintonizacion();
}

static void enviar_1hz(void)
{
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack(UGV_SYSID, UGV_COMPID, &msg,
                               MAV_TYPE_GROUND_ROVER, MAV_AUTOPILOT_GENERIC,
                               (uint8_t)(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
                                         (ugv.estado.armado ? MAV_MODE_FLAG_SAFETY_ARMED : 0)),
                               ugv.estado.modo, ugv.estado.system_status);
    enviar(&msg);
    mavlink_msg_sys_status_pack(UGV_SYSID, UGV_COMPID, &msg, 0, 0, 0, 0,
                                ugv.bateria.v_filtrada_mv, ugv.bateria.i_ca, ugv.bateria.restante_pct,
                                0, 0, 0, 0, 0, 0, 0, 0, 0);
    enviar(&msg);
    {   /* GPS_RAW_INT (ICD 10.1): la época del M9N que publicó la CPU0 */
        const Gps *g = &ugv.gps;
        uint16_t cog = (g->cog_deg < 0.0f) ? 65535u : (uint16_t)((uint32_t)(g->cog_deg * 100.0f + 0.5f) % 36000u);
        mavlink_msg_gps_raw_int_pack(UGV_SYSID, UGV_COMPID, &msg, g->utc_us, g->gps_fix,
                                     g->latitude_e7, g->longitude_e7, (int32_t)(g->altitude_m * 1000.0f),
                                     g->hdop_x100 ? g->hdop_x100 : 65535u, 65535u,
                                     (uint16_t)(g->vel_suelo_ms * 100.0f + 0.5f), cog, g->satelites,
                                     0, (uint32_t)(g->h_acc_m * 1000.0f), (uint32_t)(g->v_acc_m * 1000.0f),
                                     0, 0, 0);
        enviar(&msg);
    }
    {   /* GPS_GLOBAL_ORIGIN (ICD 4.2b): WP0 en cuanto se fija y luego cada 5 s */
        static uint8_t enviado = 0, cuenta = 0;
        const Origen *o = &ugv.origen;
        if (o->valido && (!enviado || ++cuenta >= 5u)) {
            mavlink_msg_gps_global_origin_pack(UGV_SYSID, UGV_COMPID, &msg, o->lat_e7, o->lon_e7,
                                               (int32_t)(o->alt_m * 1000.0f), o->utc_us);
            enviar(&msg);
            enviado = 1;  cuenta = 0;
        }
    }
    {   /* SERVO_OUTPUT_RAW: 1 motor izq., 2 motor der. (1500 ± 5 µs por %), 3 servo en µs */
        const Control *k = &ugv.control;
        mavlink_msg_servo_output_raw_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.estado.tick * 10000u, 0,
                                          (uint16_t)(1500.0f + 5.0f * k->control_ruedaL_pwm_out),
                                          (uint16_t)(1500.0f + 5.0f * k->control_ruedaR_pwm_out),
                                          k->control_heading_pwm_out, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
        enviar(&msg);
    }
    {   /* MISSION_CURRENT: estado 1 sin misión, 2 sin empezar, 3 en curso, 4 pausada, 5 completa */
        const uint16_t n = ugv.mision.n, k = ugv.guiado.wp_actual;
        uint8_t est = (n < 2u) ? 1u : (k >= n ? 5u : (ugv.estado.modo == 2u ? 3u : (k > 1u ? 4u : 2u)));
        mavlink_msg_mission_current_pack(UGV_SYSID, UGV_COMPID, &msg, k, n, est, 0, ugv.mision.crc, 0, 0);
        enviar(&msg);
    }
    {   /* NAV_CONTROLLER_OUTPUT: rumbo de referencia, rumbo al WP, distancia, error de velocidad y transversal */
        const Guiado *gd = &ugv.guiado;
        float d = gd->dist_wp_m;
        mavlink_msg_nav_controller_output_pack(UGV_SYSID, UGV_COMPID, &msg, 0.0f, 0.0f,
                                               (int16_t)gd->guiado_heading_ref_out, (int16_t)gd->rumbo_wp_deg,
                                               (uint16_t)(d < 0.0f ? 0.0f : (d > 65535.0f ? 65535.0f : d)), 0.0f,
                                               gd->guiado_vel_ref_out - ugv.motores.v, gd->xte_m);
        enviar(&msg);
    }
    {   /* RC_CHANNELS: CH1–CH6 de la Futaba; rssi 0 con la radio perdida, 255 = desconocido */
        const uint16_t *c = ugv.rc.pwm_ch;
        mavlink_msg_rc_channels_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.estado.tick * 10u, 6,
                                     c[0], c[1], c[2], c[3], c[4], c[5],
                                     65535u, 65535u, 65535u, 65535u, 65535u, 65535u,
                                     65535u, 65535u, 65535u, 65535u, 65535u, 65535u,
                                     (uint8_t)(ugv.rc.radio_perdida ? 0u : 255u));
        enviar(&msg);
    }
    {   /* VFR_HUD: velocidad de los encoders y del GPS, rumbo fusionado, acelerador = media |PWM| */
        const Control *k = &ugv.control;
        float acel = 0.5f * (fabsf(k->control_ruedaL_pwm_out) + fabsf(k->control_ruedaR_pwm_out));
        mavlink_msg_vfr_hud_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.motores.v, ugv.gps.vel_suelo_ms,
                                 (int16_t)ugv.fusion.rumbo_fusionado, (uint16_t)(acel > 100.0f ? 100.0f : acel),
                                 ugv.gps.altitude_m, 0.0f);
        enviar(&msg);
    }
    if (ugv.gps.utc_us != 0u) {   /* GRIFO_TIME_SYNC sin PPS (ICD 10.1): hora de la época + su tick, clk_hz = 0 */
        mavlink_msg_grifo_time_sync_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.gps.utc_us, ugv.gps.tick_epoca, 0, 0);
        enviar(&msg);
    }
    {   /* GRIFO_LINK_STATS: lo que ve el UGV del enlace */
        uint8_t pico = (uint8_t)(tx_pico * 100u / TX_N);
        tx_pico = 0;
        mavlink_msg_grifo_link_stats_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.estado.tick * 10u,
                                          enlace.rx_paquetes, enlace.rx_perdidos, enlace.rx_errores_crc,
                                          enlace.uart_desbordes, enlace.tx_descartados, pico);
        enviar(&msg);
    }
    /* GRIFO_GAIN_LOCK_STATUS: estado del bloqueo (el cálculo del CRC actual llega con GRIFO_GAIN_LOCK) */
    mavlink_msg_grifo_gain_lock_status_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.estado.tick * 10u,
                                            ugv.estado.bloqueo_ganancias, ugv.estado.crc_ganancias,
                                            ugv.estado.crc_ganancias_actual, NOMBRE_UGV);
    enviar(&msg);
    {   /* GRIFO_GNSS_SELECT: el guiado usa el M9N (GPS1); diferencia con el F9P si los dos tienen fix */
        const Gps *a = &ugv.gps, *b = &ugv.dgps;
        uint32_t dif = 0xFFFFFFFFu;
        if (a->gps_fix >= 3u && b->gps_fix >= 3u)
            dif = (uint32_t)(distancia_m(a->latitude_e7, a->longitude_e7, b->latitude_e7, b->longitude_e7) * 100.0 + 0.5);
        mavlink_msg_grifo_gnss_select_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.estado.tick * 10u,
                                           (uint8_t)(a->gps_fix >= 3u ? 1u : 0u), dif);
        enviar(&msg);
    }
}

/* ---------------- recepción ---------------- */
static void procesar(const mavlink_message_t *msg)
{
    McMensaje m;
    enlace.rx_paquetes++;
    if (enlace.rx_paquetes > 1u) {                       /* saltos en la secuencia de GRIFO */
        uint8_t salto = (uint8_t)(msg->seq - enlace.ultima_seq_gcs - 1u);
        if (salto < 128u) enlace.rx_perdidos += salto;
    }
    enlace.ultima_seq_gcs = msg->seq;

    if (msg->msgid == MAVLINK_MSG_ID_TIMESYNC) {         /* latencia: GRIFO pide (tc1 = 0) y el UGV responde */
        mavlink_message_t r;
        if (mavlink_msg_timesync_get_tc1(msg) == 0) {
            int64_t ahora_ns = (int64_t)reloj_ticks() * 10000000LL;
            mavlink_msg_timesync_pack(UGV_SYSID, UGV_COMPID, &r, ahora_ns, mavlink_msg_timesync_get_ts1(msg),
                                      msg->sysid, msg->compid);
            enviar(&r);
        }
        return;
    }
    if (msg->msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        if (mavlink_msg_heartbeat_get_type(msg) == MAV_TYPE_GCS) {
            MC->hb_gcs_tick = reloj_ticks();           /* failsafe de enlace de la CPU0 */
            enlace.ultimo_heartbeat_gcs_tick = MC->hb_gcs_tick;
        }
        return;
    }
    /* Para el log: se guarda lo necesario hasta que llegue el eco de la CPU0 */
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_COMMAND_LONG:
        cmd_rx = mavlink_msg_command_long_get_command(msg);
        cmd_p1 = mavlink_msg_command_long_get_param1(msg);
        cmd_p2 = mavlink_msg_command_long_get_param2(msg);
        break;
    case MAVLINK_MSG_ID_MISSION_COUNT:
        mis_rx.n = mavlink_msg_mission_count_get_count(msg);
        mis_subiendo = 1;
        if (mis_rx.n > UGV_MAX_WP) mis_rx.n = UGV_MAX_WP;
        break;
    case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
        const uint16_t k = mavlink_msg_mission_item_int_get_seq(msg);
        if (k < UGV_MAX_WP) {
            mis_rx.wp[k].lat_e7 = mavlink_msg_mission_item_int_get_x(msg);
            mis_rx.wp[k].lon_e7 = mavlink_msg_mission_item_int_get_y(msg);
            mis_rx.wp[k].radio_llegada_m = mavlink_msg_mission_item_int_get_param2(msg);
        }
        break;
    }
    case MAVLINK_MSG_ID_GRIFO_TUNING_SETPOINT:   /* se repite a 5 Hz: log_sd_ref solo graba los cambios */
        log_sd_ref(mavlink_msg_grifo_tuning_setpoint_get_test_id(msg), mavlink_msg_grifo_tuning_setpoint_get_seq(msg),
                   mavlink_msg_grifo_tuning_setpoint_get_loop(msg), mavlink_msg_grifo_tuning_setpoint_get_reference(msg),
                   mavlink_msg_grifo_tuning_setpoint_get_aux(msg));
        break;
    default:
        break;
    }
    if (msg->len > MC_PAYLOAD) return;
    m.msgid = msg->msgid; m.len = msg->len;
    m.sysid = msg->sysid; m.compid = msg->compid; m.reservado = 0;
    memcpy(m.payload, _MAV_PAYLOAD(msg), msg->len);
    if (mc_cmd_poner(&m) != 0) enlace.tx_descartados++;   /* la CPU0 no da abasto */
}

/* Como mavlink_parse_char(), pero contando los paquetes con CRC mal (GRIFO_LINK_STATS.rx_crc_errors). */
static int leer_byte(uint8_t c, mavlink_message_t *msg)
{
    uint8_t r = mavlink_frame_char(MAVLINK_COMM_0, c, msg, &g_st);
    if (r == MAVLINK_FRAMING_BAD_CRC || r == MAVLINK_FRAMING_BAD_SIGNATURE) {
        mavlink_message_t *rx = mavlink_get_channel_buffer(MAVLINK_COMM_0);
        mavlink_status_t *st = mavlink_get_channel_status(MAVLINK_COMM_0);
        enlace.rx_errores_crc++;
        st->msg_received = MAVLINK_FRAMING_INCOMPLETE;
        st->parse_state = MAVLINK_PARSE_STATE_IDLE;
        if (c == MAVLINK_STX) { st->parse_state = MAVLINK_PARSE_STATE_GOT_STX; rx->len = 0; mavlink_start_checksum(rx); }
        return 0;
    }
    return r == MAVLINK_FRAMING_OK;
}

/* Igual que en tu ARM1 de ASM_TEST1: XIntc en modo real + excepción IRQ de la CPU1. */
static int iniciar_intc(void)
{
    if (XIntc_Initialize(&intc, INTC1_ID) != XST_SUCCESS) return -1;
    if (XIntc_Connect(&intc, INTC_FIT100, (XInterruptHandler)isr_fit100, NULL) != XST_SUCCESS) return -1;
    if (XIntc_Connect(&intc, INTC_FIT5,   (XInterruptHandler)isr_fit5,   NULL) != XST_SUCCESS) return -1;
    if (XIntc_Connect(&intc, INTC_FIT1,   (XInterruptHandler)isr_fit1,   NULL) != XST_SUCCESS) return -1;
    if (XIntc_Connect(&intc, INTC_XBEE,   (XInterruptHandler)isr_xbee,   NULL) != XST_SUCCESS) return -1;
    if (XIntc_Connect(&intc, INTC_BAT,    (XInterruptHandler)isr_bat,    NULL) != XST_SUCCESS) return -1;
    /* INTC_RPI: conéctalo igual cuando escribas el receptor de la RPi4. */
    if (XIntc_Start(&intc, XIN_REAL_MODE) != XST_SUCCESS) return -1;

    Xil_ExceptionInit();
    Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
                                 (Xil_ExceptionHandler)XIntc_InterruptHandler, &intc);
    XIntc_Enable(&intc, INTC_FIT100);
    XIntc_Enable(&intc, INTC_FIT5);
    XIntc_Enable(&intc, INTC_FIT1);
    XIntc_Enable(&intc, INTC_XBEE);
    XIntc_Enable(&intc, INTC_BAT);
    Xil_ExceptionEnable();
    return 0;
}

int main(void)
{
    uint32_t ev, visto_tick = 0, t, t_ant = 0;
    mavlink_message_t msg;
    McMensaje m;
    EstadoUgv foto;
    uint8_t b;

    mc_preparar_ocm();
    if (mc_esperar_magia(100000000u) != 0) return -1;

    XUartLite_WriteReg(XBEE_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_FIFO_RX_RESET | XUL_CR_FIFO_TX_RESET);
    XUartLite_WriteReg(XBEE_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_ENABLE_INTR);
    bat_iniciar(&g_bat_rx);
    XUartLite_WriteReg(BAT_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_FIFO_RX_RESET | XUL_CR_FIFO_TX_RESET);
    XUartLite_WriteReg(BAT_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_ENABLE_INTR);
    if (iniciar_intc() != 0) return -2;
    MC->cpu1_listo = 1;                 /* los FIT ya corren desde el reset: solo avisamos */
    /* Log de la SD (ICD 4.12). Sin tarjeta, el UGV funciona igual, sin log. TODO: LOG_HZ guardado y nombre del vehículo */
    (void)log_sd_abrir(GRIFO_FW, NOMBRE_UGV, 20u, reloj_ticks());

    for (;;) {
        while (rx_cola != rx_cabeza) {                       /* 1. bytes recibidos */
            b = rx_buf[rx_cola & (RX_N - 1u)];
            rx_cola++;
            if (leer_byte(b, &msg)) procesar(&msg);
        }

        Xil_ExceptionDisable();
        ev = g_ev;
        g_ev = 0;
        if (ev == 0 && rx_cola == rx_cabeza) wfi();          /* despierta con IRQ aunque esté enmascarada */
        Xil_ExceptionEnable();
        if (ev == 0) continue;

        if (ev & EV_100HZ) {                                 /* 2. 100 Hz de la CPU1 */
            t = reloj_ticks();
            if (t_ant != 0u && t - t_ant > 1u) MC->cpu1_atrasos += t - t_ant - 1u;
            t_ant = t;
            if (mc_hay_estado_nuevo(&visto_tick)) mc_leer_estado(&ugv);   /* semáforo */
            while (mc_resp_sacar(&m)) enviar_respuesta(&m);                /* ecos */
            while (mc_log_sacar(&foto)) log_sd_tick(&foto, &enlace);       /* log $GU */
            atender_bateria(t);                                            /* Pico + INA226 */
        }
        if (ev & EV_5HZ) enviar_5hz();                       /* 3. telemetría */
        if (ev & EV_1HZ) enviar_1hz();
    }
}
