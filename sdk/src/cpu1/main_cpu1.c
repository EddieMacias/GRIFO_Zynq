/* =============================================================================
 * main_cpu1.c · ARM 2 (CPU1): comunicaciones
 * =============================================================================
 * IMPORTANTE: el BSP de este programa se compila con -DUSE_AMP=1 (ver LEEME_AMP.md):
 * así no reinicia la caché L2 ni el distribuidor del GIC, que son de la CPU0.
 *
 * Duerme (WFI) hasta que la CPU0 la despierta con la SGI 1, o hasta que llega un
 * byte del XBee. Entonces:
 *   - pasa los bytes recibidos por el parser MAVLink → HEARTBEAT de GRIFO al failsafe,
 *     el resto de mensajes de subida a la cola de la CPU0;
 *   - según los ritmos que avanzaron, envía la telemetría de 5 Hz y 1 Hz;
 *   - envía los ecos que dejó la CPU0 y escribe el log en la SD.
 * ============================================================================= */
#include <stddef.h>
#include <string.h>
#include "xparameters.h"
#include "xscugic.h"
#include "xil_exception.h"
#include "xpseudo_asm.h"
#include "xuartlite_l.h"
#include "grifo/mavlink.h"
#include "amp_config.h"
#include "memoria_compartida.h"

static XScuGic gic;
static EstadoUgv ugv;                 /* copia local del estado publicado por la CPU0 */
static Enlace enlace;                 /* estadísticas del XBee (las lleva la CPU1) */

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

static void isr_despertar(void *p) { (void)p; }   /* solo saca a la CPU1 del WFI */

/* ---------------- envío ---------------- */
static void enviar(const mavlink_message_t *msg)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t n = mavlink_msg_to_send_buffer(buf, msg), i;
    for (i = 0; i < n; i++) XUartLite_SendByte(XBEE_BASE, buf[i]);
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
}

static void enviar_5hz(void)
{
    mavlink_message_t msg;
    const float D2R = 0.0174532925f;
    mavlink_msg_attitude_pack(UGV_SYSID, UGV_COMPID, &msg, ugv.estado.tick * 10u,
                              ugv.imu.roll * D2R, ugv.imu.pitch * D2R, ugv.fusion.rumbo_fusionado * D2R,
                              ugv.imu.p_dps * D2R, ugv.imu.q_dps * D2R, ugv.imu.r_dps * D2R);
    enviar(&msg);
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
    /* TODO: GPS_RAW_INT, GRIFO_TIME_SYNC, GRIFO_LINK_STATS, RC_CHANNELS, … (ICD 2b) */
}

/* ---------------- recepción ---------------- */
static void procesar(const mavlink_message_t *msg)
{
    McMensaje m;
    enlace.rx_paquetes++;

    if (msg->msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        if (mavlink_msg_heartbeat_get_type(msg) == MAV_TYPE_GCS) {
            MC->hb_gcs_tick = MC->tick;             /* failsafe de enlace de la CPU0 */
            enlace.ultimo_heartbeat_gcs_tick = MC->tick;
        }
        return;
    }
    if (msg->len > MC_PAYLOAD) return;
    m.msgid = msg->msgid; m.len = msg->len;
    m.sysid = msg->sysid; m.compid = msg->compid; m.reservado = 0;
    memcpy(m.payload, _MAV_PAYLOAD(msg), msg->len);
    if (mc_cmd_poner(&m) != 0) enlace.tx_descartados++;   /* la CPU0 no da abasto */
}

static void log_sd_escribir(const EstadoUgv *e) { (void)e; /* TODO: xilffs (FatFs) */ }

static int iniciar_gic(void)
{
    XScuGic_Config *cfg = XScuGic_LookupConfig(XPAR_SCUGIC_SINGLE_DEVICE_ID);
    if (cfg == NULL) return -1;
    /* Con USE_AMP=1 esto solo prepara la interfaz de la CPU1, no el distribuidor. */
    if (XScuGic_CfgInitialize(&gic, cfg, cfg->CpuBaseAddress) != XST_SUCCESS) return -1;

    XScuGic_Connect(&gic, MC_SGI_DESPERTAR, isr_despertar, NULL);
    XScuGic_Enable(&gic, MC_SGI_DESPERTAR);

    XScuGic_SetPriorityTriggerType(&gic, IRQ_XBEE, 0x90, 0x1);
    XScuGic_Connect(&gic, IRQ_XBEE, isr_xbee, NULL);
    XScuGic_Enable(&gic, IRQ_XBEE);

    Xil_ExceptionInit();
    Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
                                 (Xil_ExceptionHandler)XScuGic_InterruptHandler, &gic);
    Xil_ExceptionEnable();
    return 0;
}

int main(void)
{
    uint32_t visto[MC_N_RITMOS], r, trabajo;
    mavlink_message_t msg;
    mavlink_status_t st;
    McMensaje m;
    EstadoUgv foto;
    uint8_t b;
    int i;

    mc_preparar_ocm();
    if (mc_esperar_magia(100000000u) != 0) return -1;
    for (i = 0; i < MC_N_RITMOS; i++) visto[i] = MC->ritmo_cnt[i];

    XUartLite_WriteReg(XBEE_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_FIFO_RX_RESET | XUL_CR_FIFO_TX_RESET);
    XUartLite_WriteReg(XBEE_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_ENABLE_INTR);
    if (iniciar_gic() != 0) return -2;
    MC->cpu1_listo = 1;

    for (;;) {
        trabajo = 0;

        while (rx_cola != rx_cabeza) {                       /* 1. bytes recibidos */
            b = rx_buf[rx_cola & (RX_N - 1u)];
            rx_cola++;
            if (mavlink_parse_char(MAVLINK_COMM_0, b, &msg, &st)) procesar(&msg);
            trabajo = 1;
        }

        r = mc_ritmos_nuevos(visto);                         /* 2. ¿qué ritmos tocaron? */
        if (r) {
            mc_leer_estado(&ugv);
            if (r & (1u << MC_R_5HZ)) enviar_5hz();
            if (r & (1u << MC_R_1HZ)) enviar_1hz();
            trabajo = 1;
        }

        while (mc_resp_sacar(&m)) { enviar_respuesta(&m); trabajo = 1; }   /* 3. ecos */
        while (mc_log_sacar(&foto)) { log_sd_escribir(&foto); trabajo = 1; } /* 4. log */

        if (!trabajo) wfi();       /* la SGI (cada 10 ms) o un byte del XBee la despiertan */
    }
}
