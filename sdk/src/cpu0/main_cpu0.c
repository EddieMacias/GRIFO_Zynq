/* =============================================================================
 * main_cpu0.c · ARM0 (CPU0): entradas y comunicaciones
 * =============================================================================
 * Lee TODOS los sensores y habla con GRIFO; no calcula el control.
 *   - UART por interrupción (GIC): GPS (62), IMU (63), batería/Pico (64), XBee (65), RPi4 (66).
 *   - A 100 Hz (ticks_grifo/irq): encoders y radio de la PL, junta las medidas y publica
 *     SENSORES en la OCM; después levanta el semáforo 'tick' para la CPU1.
 *   - Subida de GRIFO (parámetros, misión, comandos) → cola cmd → la CPU1 la aplica.
 *   - Telemetría a 5 Hz y 1 Hz con el ESTADO que publica la CPU1, y sus ecos.
 * En el futuro, el lidar también entra por aquí (UART de la RPi4).
 * Arranca a la CPU1 como en ASM_TEST1 (0x24 + reset por SLCR).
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
#include "ticks_grifo.h"
#include "memoria_compartida.h"
#include "imu_cmp10a.h"
#include "bateria_pico.h"

static SensoresUgv g_sens;            /* lo que mide la CPU0 (se publica cada 10 ms) */
static EstadoUgv  ugv;                /* copia del ESTADO de la CPU1, para la telemetría */

static XScuGic gic;
static volatile uint32_t g_eventos;   /* canales pendientes (bits TG_EV_*) */
static ImuRx g_imu_rx;                /* lector de la IMU Yahboom CMP10A (ICD 10.2) */
static BatRx g_bat_rx;                /* lector de la trama $BAT de la Pico (ICD 10.7) */

/* ============================== SENSORES ================================== */
/* IMU: la interrupción de su UART Lite pasa cada byte al lector, con el tick. */
static void isr_imu(void *p)
{
    u32 t = tg_ticks();
    (void)p;
    while (XUartLite_ReadReg(IMU_BASE, XUL_STATUS_REG_OFFSET) & XUL_SR_RX_FIFO_VALID_DATA)
        imu_byte(&g_imu_rx, (uint8_t)XUartLite_ReadReg(IMU_BASE, XUL_RX_FIFO_OFFSET), t);
}

/* 100 Hz: medidas de la IMU, encoders y radio → g_sens. */
static void leer_sensores(void)
{
    if (g_imu_rx.nueva) {                       /* medida de la IMU (100 Hz) */
        Xil_ExceptionDisable();
        g_sens.imu.roll  = g_imu_rx.roll;   g_sens.imu.pitch = g_imu_rx.pitch;  g_sens.imu.yaw = g_imu_rx.yaw;
        g_sens.imu.p_dps = g_imu_rx.p_dps;  g_sens.imu.q_dps = g_imu_rx.q_dps;  g_sens.imu.r_dps = g_imu_rx.r_dps;
        g_sens.imu.ax_mg = g_imu_rx.ax_mg;  g_sens.imu.ay_mg = g_imu_rx.ay_mg;  g_sens.imu.az_mg = g_imu_rx.az_mg;
        g_sens.imu.temp_cc = g_imu_rx.temp_cc;
        g_sens.imu.tick_medida = g_imu_rx.tick;
        g_imu_rx.nueva = 0;
        Xil_ExceptionEnable();
        g_sens.imu.medida_nueva = 1;            /* la CPU1 sabe que es nueva por tick_medida */
    }
    g_sens.salud.frames_ok[SENSOR_BIT_IMU]  = (uint16_t)g_imu_rx.tramas_ok;
    g_sens.salud.frames_err[SENSOR_BIT_IMU] = (uint16_t)g_imu_rx.tramas_err;
    /* TODO: GPS (NMEA, ISR 62), encoders (CUENTA_LATCH de la PL → motores.wr/wl/v),
     *       radio (lector_rc: CH1..CH6, failsafe, modo pedido con histéresis) */
}

/* Batería: la interrupción de su UART Lite pasa cada byte al lector de $BAT. */
static void isr_bat(void *p)
{
    u32 t = tg_ticks();
    (void)p;
    while (XUartLite_ReadReg(BAT_BASE, XUL_STATUS_REG_OFFSET) & XUL_SR_RX_FIFO_VALID_DATA)
        bat_byte(&g_bat_rx, (uint8_t)XUartLite_ReadReg(BAT_BASE, XUL_RX_FIFO_OFFSET), t);
}

/* 10 Hz: última medida de la Pico y vigilancia de su timeout (1 s). */
static void leer_bateria(void)
{
    Bateria *b = &g_sens.bateria;

    if (g_bat_rx.nueva) {
        Xil_ExceptionDisable();
        b->v_mv          = (uint16_t)g_bat_rx.mv;
        b->i_ca          = (int16_t)(g_bat_rx.ma / 10);
        b->consumido_mah = (float)g_bat_rx.mah_total;
        b->pico_seq      = g_bat_rx.seq;
        b->pico_estado   = g_bat_rx.estado;
        b->tick_ultima   = g_bat_rx.tick;
        b->tramas_ok     = g_bat_rx.tramas_ok;
        b->tramas_err    = g_bat_rx.tramas_err;
        g_bat_rx.nueva = 0;
        Xil_ExceptionEnable();
    }
    b->sin_medida = (uint8_t)(g_sens.tick - b->tick_ultima > 100u || b->tick_ultima == 0u);
    /* System Health: bit 8 (BAT) de SENSOR STATUS, 16 bits desde la v0.16.0 */
    g_sens.salud.frames_ok[SENSOR_BIT_BAT]  = (uint16_t)b->tramas_ok;
    g_sens.salud.frames_err[SENSOR_BIT_BAT] = (uint16_t)b->tramas_err;
    g_sens.salud.ultimo_tick[SENSOR_BIT_BAT] = b->tick_ultima;
    if (!b->sin_medida && b->pico_estado == 0u) g_sens.salud.sensor_status |=  (uint16_t)(1u << SENSOR_BIT_BAT);
    else                                        g_sens.salud.sensor_status &= (uint16_t)~(1u << SENSOR_BIT_BAT);
    if (b->sin_medida) { b->i_ca = -1; b->restante_pct = -1; }
    /* TODO: filtro de 2 s, CELDAS, umbrales por celda (aviso/crítica/protección), restante_pct */
}

/* ============================ COMUNICACIONES ============================== */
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
        if (sr & XUL_SR_OVERRUN_ERROR) g_sens.enlace.uart_desbordes++;
        if (!(sr & XUL_SR_RX_FIFO_VALID_DATA)) break;
        rx_buf[rx_cabeza & (RX_N - 1u)] = (uint8_t)XUartLite_ReadReg(XBEE_BASE, XUL_RX_FIFO_OFFSET);
        rx_cabeza++;
    }
}

/* ---------------- envío ---------------- */
static void enviar(const mavlink_message_t *msg)
{
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t n = mavlink_msg_to_send_buffer(buf, msg), i;
    for (i = 0; i < n; i++) XUartLite_SendByte(XBEE_BASE, buf[i]);
}

/* Un eco preparado por la CPU1: solo se le pone cabecera y CRC. */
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
    g_sens.enlace.rx_paquetes++;

    if (msg->msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        if (mavlink_msg_heartbeat_get_type(msg) == MAV_TYPE_GCS) {
            g_sens.enlace.ultimo_heartbeat_gcs_tick = tg_ticks();   /* failsafe de enlace (lo aplica la CPU1) */
        }
        return;
    }
    if (msg->len > MC_PAYLOAD) return;
    m.msgid = msg->msgid; m.len = msg->len;
    m.sysid = msg->sysid; m.compid = msg->compid; m.reservado = 0;
    memcpy(m.payload, _MAV_PAYLOAD(msg), msg->len);
    if (mc_cmd_poner(&m) != 0) g_sens.enlace.tx_descartados++;   /* la CPU1 no da abasto */
}

static void isr_ticks(void *p)
{
    (void)p;
    g_eventos |= tg_atender(TG_CPU0);   /* limpia solo los canales de la CPU0 */
}

static int conectar(uint32_t id, uint8_t prio, Xil_InterruptHandler f)
{
    XScuGic_SetPriorityTriggerType(&gic, id, prio, 0x1);          /* nivel alto */
    if (XScuGic_Connect(&gic, id, f, NULL) != XST_SUCCESS) return -1;
    XScuGic_Enable(&gic, id);
    return 0;
}

static int iniciar_gic(void)
{
    XScuGic_Config *cfg;

    cfg = XScuGic_LookupConfig(XPAR_SCUGIC_SINGLE_DEVICE_ID);
    if (cfg == NULL) return -1;
    if (XScuGic_CfgInitialize(&gic, cfg, cfg->CpuBaseAddress) != XST_SUCCESS) return -1;

    /* La CPU1 no usa el GIC (tiene su AXI INTC en Core1_nIRQ). Menor número = más urgente:
     * las UART vacían su FIFO de 16 B antes que nada. El GPS (62) y la RPi4 (66) se conectan
     * igual cuando escribas sus receptores. */
    if (conectar(IRQ_XBEE,  0x90, isr_xbee)  != 0) return -1;
    if (conectar(IRQ_IMU,   0x98, isr_imu)   != 0) return -1;
    if (conectar(IRQ_TICKS, 0xA0, isr_ticks) != 0) return -1;
    if (conectar(IRQ_BAT,   0xA8, isr_bat)   != 0) return -1;

    Xil_ExceptionInit();
    Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
                                 (Xil_ExceptionHandler)XScuGic_InterruptHandler, &gic);
    Xil_ExceptionEnable();
    return 0;
}

static void iniciar_uart(u32 base)
{
    XUartLite_WriteReg(base, XUL_CONTROL_REG_OFFSET, XUL_CR_FIFO_RX_RESET | XUL_CR_FIFO_TX_RESET);
    XUartLite_WriteReg(base, XUL_CONTROL_REG_OFFSET, XUL_CR_ENABLE_INTR);
}

int main(void)
{
    uint32_t ev;
    mavlink_message_t msg;
    mavlink_status_t st;
    McMensaje m;
    uint8_t b;

    mc_preparar_ocm();
    mc_iniciar_cpu0();
    imu_iniciar(&g_imu_rx);
    bat_iniciar(&g_bat_rx);
    iniciar_uart(IMU_BASE);
    iniciar_uart(BAT_BASE);
    iniciar_uart(XBEE_BASE);
    if (iniciar_gic() != 0) return -1;          /* antes de despertar a la CPU1 */

    mc_arrancar_cpu1(CPU1_INICIO);             /* igual que getReady_ARM1() de ASM_TEST1 */
    if (mc_esperar_cpu1(100000000u) != 0) {
        /* la CPU1 no arrancó: no hay control (motores parados), pero GRIFO sigue viendo el UGV */
    }
    if (tg_iniciar() != 0) return -2;

    for (;;) {
        while (rx_cola != rx_cabeza) {                       /* bytes del XBee → MAVLink */
            b = rx_buf[rx_cola & (RX_N - 1u)];
            rx_cola++;
            if (mavlink_parse_char(MAVLINK_COMM_0, b, &msg, &st)) procesar(&msg);
        }

        Xil_ExceptionDisable();
        ev = g_eventos;
        g_eventos = 0;
        if (ev == 0 && rx_cola == rx_cabeza) wfi();          /* despierta con IRQ aunque esté enmascarada */
        Xil_ExceptionEnable();
        if (ev == 0) continue;

        if (ev & TG_EV_100HZ) {                              /* lo primero: la CPU1 está esperando */
            g_sens.tick = tg_ticks();
            leer_sensores();
            mc_publicar_sensores(&g_sens);
            mc_avisar_tick(g_sens.tick);                     /* semáforo → la CPU1 calcula el control */

            mc_leer_estado(&ugv);                            /* lo último de la CPU1, para telemetría */
            while (mc_resp_sacar(&m)) enviar_respuesta(&m);  /* ecos de la CPU1 */
        }
        if (ev & TG_EV_10HZ) leer_bateria();
        if (ev & TG_EV_5HZ)  enviar_5hz();
        if (ev & TG_EV_1HZ)  enviar_1hz();
    }
}
