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

/* Para el log de la SD: lo que llegó de GRIFO, hasta que la CPU0 lo acepta o lo rechaza (eco) */
static Mision   mis_rx;               /* ítems de la misión según llegan (MISSION_COUNT + MISSION_ITEM_INT) */
static uint8_t  mis_subiendo;         /* 1 desde MISSION_COUNT hasta su MISSION_ACK (la relectura no se graba) */
static uint16_t cmd_rx;               /* último COMMAND_LONG: número y sus dos primeros parámetros */
static float    cmd_p1, cmd_p2;

/* Bytes del XBee: la interrupción los mete, el bucle los saca. */
#define RX_N 1024u
static volatile uint8_t  rx_buf[RX_N];
static volatile uint32_t rx_cabeza, rx_cola;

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
    for (i = 0; i < n; i++) XUartLite_SendByte(XBEE_BASE, buf[i]);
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

static void enviar_5hz(void)
{
    mavlink_message_t msg;
    const float D2R = 0.0174532925f;
    mavlink_msg_attitude_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.estado.tick * 10u,
                              ugv.imu.roll * D2R, ugv.imu.pitch * D2R, ugv.fusion.rumbo_fusionado * D2R,
                              ugv.imu.p_dps * D2R, ugv.imu.q_dps * D2R, ugv.imu.r_dps * D2R);
    enviar(&msg);
    enviar_sintonizacion();
    /* TODO: GLOBAL_POSITION_INT, UGV_CONTROL_STATUS, GRIFO_SENSOR_HEALTH (mismo patrón) */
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
    /* TODO: GRIFO_TIME_SYNC, GRIFO_LINK_STATS, RC_CHANNELS, … (ICD 2b) */
}

/* ---------------- recepción ---------------- */
static void procesar(const mavlink_message_t *msg)
{
    McMensaje m;
    enlace.rx_paquetes++;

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
    mavlink_status_t st;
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
    (void)log_sd_abrir(GRIFO_FW, "GRIFO-UGV1", 20u, reloj_ticks());

    for (;;) {
        while (rx_cola != rx_cabeza) {                       /* 1. bytes recibidos */
            b = rx_buf[rx_cola & (RX_N - 1u)];
            rx_cola++;
            if (mavlink_parse_char(MAVLINK_COMM_0, b, &msg, &st)) procesar(&msg);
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
