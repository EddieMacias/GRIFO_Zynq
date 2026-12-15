/* =============================================================================
 * main_cpu0.c · ARM0 (CPU0): control
 * =============================================================================
 * IMU, GPS M9N, DGPS ZED-F9P (futuro, ID 64), encoders, radio Futaba, guiado, control,
 * PWM de motores y del servo S3102.
 * 1. Prepara la memoria compartida y su GIC (ticks/irq, UART GPS, UART IMU).
 * 2. Arranca a la CPU1 como en ASM_TEST1 (0x24 + reset por SLCR) y espera "listo".
 * 3. Pone en marcha ticks_grifo: 100/50/10 Hz para la CPU0 (irq) y
 *    5 Hz, 1 Hz y su propio 100 Hz para la CPU1 (irq1 → AXI INTC).
 * 4. Cada 10 ms: lee subida, control, publica el estado (semáforo 'tick') y el log.
 * ============================================================================= */
#include <stddef.h>
#include <string.h>
#include "xparameters.h"
#include "xscugic.h"
#include "xil_exception.h"
#include "xpseudo_asm.h"
#include "grifo/mavlink.h"
#include "amp_config.h"
#include "ticks_grifo.h"
#include "memoria_compartida.h"
#include "imu_cmp10a.h"
#include "xuartlite_l.h"

EstadoUgv g_ugv;                      /* la pizarra de la CPU0 (la "verdad") */

static XScuGic gic;
static volatile uint32_t g_eventos;   /* canales pendientes (bits TG_EV_*) */
static ImuRx g_imu_rx;                /* lector de la IMU Yahboom CMP10A (ICD 10.2) */

/* ---------------- tus funciones (vacías en el ejemplo) ---------------- */
/* IMU: la interrupción de su UART Lite pasa cada byte al lector, con el tick. */
static void isr_imu(void *p)
{
    u32 t = tg_ticks();
    (void)p;
    while (XUartLite_ReadReg(IMU_BASE, XUL_STATUS_REG_OFFSET) & XUL_SR_RX_FIFO_VALID_DATA)
        imu_byte(&g_imu_rx, (uint8_t)XUartLite_ReadReg(IMU_BASE, XUL_RX_FIFO_OFFSET), t);
}

static void leer_sensores(void)
{
    if (g_imu_rx.nueva) {                       /* medida de la IMU (100 Hz) */
        Xil_ExceptionDisable();
        g_ugv.imu.roll  = g_imu_rx.roll;   g_ugv.imu.pitch = g_imu_rx.pitch;  g_ugv.imu.yaw = g_imu_rx.yaw;
        g_ugv.imu.p_dps = g_imu_rx.p_dps;  g_ugv.imu.q_dps = g_imu_rx.q_dps;  g_ugv.imu.r_dps = g_imu_rx.r_dps;
        g_ugv.imu.ax_mg = g_imu_rx.ax_mg;  g_ugv.imu.ay_mg = g_imu_rx.ay_mg;  g_ugv.imu.az_mg = g_imu_rx.az_mg;
        g_ugv.imu.temp_cc = g_imu_rx.temp_cc;
        g_ugv.imu.tick_medida = g_imu_rx.tick;
        g_imu_rx.nueva = 0;
        Xil_ExceptionEnable();
        g_ugv.imu.medida_nueva = 1;             /* la fusión la consume */
    }
    g_ugv.salud.frames_ok[SENSOR_BIT_IMU]  = (uint16_t)g_imu_rx.tramas_ok;
    g_ugv.salud.frames_err[SENSOR_BIT_IMU] = (uint16_t)g_imu_rx.tramas_err;
    /* TODO: GPS (NMEA), encoders, radio */
}
static void fusion_rumbo(void)   { }
static void fsm_modo(void)       { }
static void guiado(void)         { }
static void control(void)        { }
static void escribir_pwm(void)   { }
/* 10 Hz: la batería la lee la CPU1 (Pico + INA226) y la publica en la OCM. La CPU0 la copia
 * para sus failsafes (umbrales por celda, volver a Home, HOLD) y para el System Health. */
static void leer_bateria(void)
{
    Bateria *b = &g_ugv.bateria;

    mc_leer_bateria(b);
    g_ugv.salud.frames_ok[SENSOR_BIT_BAT]   = (uint16_t)b->tramas_ok;
    g_ugv.salud.frames_err[SENSOR_BIT_BAT]  = (uint16_t)b->tramas_err;
    g_ugv.salud.ultimo_tick[SENSOR_BIT_BAT] = b->tick_ultima;
    if (!b->sin_medida && b->pico_estado == 0u) g_ugv.salud.sensor_status |=  (uint16_t)(1u << SENSOR_BIT_BAT);
    else                                        g_ugv.salud.sensor_status &= (uint16_t)~(1u << SENSOR_BIT_BAT);
    /* TODO: filtro de 2 s, CELDAS, umbrales por celda (aviso/crítica/protección), restante_pct */
}

/* Mensajes de subida que llegan de la CPU1: aquí se aplican y se contesta el eco. */
static void atender_subida(const McMensaje *m)
{
    mavlink_message_t msg;
    McMensaje r;

    memset(&msg, 0, sizeof(msg));
    msg.msgid = m->msgid;
    msg.len   = m->len;
    memcpy(_MAV_PAYLOAD_NON_CONST(&msg), m->payload, m->len);

    switch (m->msgid) {
    case MAVLINK_MSG_ID_PARAM_SET: {
        mavlink_param_set_t ps;
        mavlink_message_t eco;
        mavlink_msg_param_set_decode(&msg, &ps);
        /* TODO: comprobar rango y bloqueo de ganancias, guardar en g_ugv.ganancias / config */
        mavlink_msg_param_value_pack(UGV_SYSID, UGV_COMPID, &eco,
                                     ps.param_id, ps.param_value, ps.param_type, 0, 0);
        r.msgid = eco.msgid; r.len = eco.len; r.sysid = 0; r.compid = 0; r.reservado = 0;
        memcpy(r.payload, _MAV_PAYLOAD(&eco), eco.len);
        mc_resp_poner(&r);              /* la CPU1 lo enviará a GRIFO */
        break;
    }
    /* TODO: MISSION_COUNT / MISSION_ITEM_INT, COMMAND_LONG, UGV_CONFIG_*, GRIFO_GAIN_LOCK,
     *       GRIFO_TUNING_SETPOINT … con el mismo patrón: decode, aplicar, eco por mc_resp_poner. */
    default:
        break;
    }
}

static void isr_ticks(void *p)
{
    (void)p;
    g_eventos |= tg_atender(TG_CPU0);   /* limpia solo los canales de la CPU0 */
}

static int iniciar_gic(void)
{
    XScuGic_Config *cfg;

    cfg = XScuGic_LookupConfig(XPAR_SCUGIC_SINGLE_DEVICE_ID);
    if (cfg == NULL) return -1;
    if (XScuGic_CfgInitialize(&gic, cfg, cfg->CpuBaseAddress) != XST_SUCCESS) return -1;

    /* La CPU1 no usa el GIC (tiene su AXI INTC en Core1_nIRQ), así que no hay que
     * repartir destinos en el distribuidor. La IMU (63) ya está; el GPS (62) se conecta igual
     * cuando escribas su parser. */
    XScuGic_SetPriorityTriggerType(&gic, IRQ_TICKS, 0xA0, 0x1);   /* nivel alto */
    if (XScuGic_Connect(&gic, IRQ_TICKS, isr_ticks, NULL) != XST_SUCCESS) return -1;
    XScuGic_Enable(&gic, IRQ_TICKS);

    XScuGic_SetPriorityTriggerType(&gic, IRQ_IMU, 0x98, 0x1);     /* IMU: más prioridad que ticks */
    if (XScuGic_Connect(&gic, IRQ_IMU, isr_imu, NULL) != XST_SUCCESS) return -1;
    XScuGic_Enable(&gic, IRQ_IMU);

    Xil_ExceptionInit();
    Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
                                 (Xil_ExceptionHandler)XScuGic_InterruptHandler, &gic);
    Xil_ExceptionEnable();
    return 0;
}

int main(void)
{
    uint32_t ev;
    McMensaje m;

    mc_preparar_ocm();
    mc_iniciar_cpu0();
    imu_iniciar(&g_imu_rx);
    XUartLite_WriteReg(IMU_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_FIFO_RX_RESET | XUL_CR_FIFO_TX_RESET);
    XUartLite_WriteReg(IMU_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_ENABLE_INTR);
    if (iniciar_gic() != 0) return -1;          /* antes de despertar a la CPU1 */

    mc_arrancar_cpu1(CPU1_INICIO);             /* igual que getReady_ARM1() de ASM_TEST1 */
    if (mc_esperar_cpu1(100000000u) != 0) {
        /* la CPU1 no arrancó: seguimos sin comunicaciones (HOLD por failsafe de enlace) */
    }
    if (tg_iniciar() != 0) return -2;

    for (;;) {
        Xil_ExceptionDisable();
        ev = g_eventos;
        g_eventos = 0;
        if (ev == 0) wfi();                      /* WFI despierta con la IRQ aunque esté enmascarada */
        Xil_ExceptionEnable();
        if (ev == 0) continue;

        if (ev & TG_EV_100HZ) {
            g_ugv.estado.tick = tg_ticks();
            while (mc_cmd_sacar(&m)) atender_subida(&m);

            /* Failsafe de enlace: sin HEARTBEAT de GRIFO en 2 s → HOLD (en AUTO o TUNING). */
            if (g_ugv.estado.tick - MC->hb_gcs_tick > 200u &&
                (g_ugv.estado.modo == 2u || g_ugv.estado.modo == 4u))
                g_ugv.estado.modo = 1u;

            leer_sensores(); fusion_rumbo(); fsm_modo(); guiado(); control(); escribir_pwm();

            mc_publicar_estado(&g_ugv);
            mc_log_poner(&g_ugv);
            mc_avisar_tick(g_ugv.estado.tick);   /* semáforo: la CPU1 verá estado nuevo */
        }
        if (ev & TG_EV_10HZ) leer_bateria();

    }
}
