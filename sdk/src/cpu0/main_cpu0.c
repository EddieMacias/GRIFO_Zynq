/* =============================================================================
 * main_cpu0.c · ARM0 (CPU0): control
 * =============================================================================
 * IMU, GPS M9N, DGPS ZED-F9P (futuro, ID 64), encoders, radio Futaba, guiado, control,
 * PWM de motores y del servo S3102.
 * 1. Prepara la memoria compartida, el reloj común y su GIC: fit_cpu0_100hz/50hz/10hz
 *    (IDs 61-63, flanco de subida), UART GPS (64) y UART IMU (65). Ver timers_fit.h.
 * 2. Arranca a la CPU1 como en ASM_TEST1 (0x24 + reset por SLCR) y espera "listo".
 * 3. Cada 10 ms (fit_cpu0_100hz): lee subida, control, publica el estado (semáforo 'tick')
 *    y el log. A 10 Hz copia la batería. 50 Hz queda libre.
 * ============================================================================= */
#include <stddef.h>
#include <string.h>
#include "xparameters.h"
#include "xscugic.h"
#include "xil_exception.h"
#include "xpseudo_asm.h"
#include "grifo/mavlink.h"
#include "amp_config.h"
#include "timers_fit.h"
#include "reloj.h"
#include "memoria_compartida.h"
#include "imu_cmp10a.h"
#include "gps_nmea.h"
#include "xuartlite_l.h"
#include "perifericos_pl.h"
#include "eventos_cpu0.h"
#include "modos_cpu0.h"
#include "mision_cpu0.h"
#include "config_cpu0.h"
#include "guiado_cpu0.h"
#include "fusion_cpu0.h"
#include "bateria_cpu0.h"
#include "origen_cpu0.h"

EstadoUgv g_ugv;                      /* la pizarra de la CPU0 (la "verdad") */

static XScuGic gic;
static volatile uint32_t g_eventos;   /* ritmos pendientes (bits EV_*, timers_fit.h) */
static ImuRx g_imu_rx;                /* lector de la IMU Yahboom CMP10A (ICD 10.2) */
static GpsRx g_gps_rx;                /* lector NMEA del M9N (ICD 10.1) */
#ifdef DGPS_BASE
static GpsRx g_dgps_rx;               /* lector NMEA del ZED-F9P (futuro) */
#endif
static Failsafes g_fs;                /* failsafes de enlace y radio (eventos_cpu0.c) */
static Prueba g_prueba;               /* prueba de sintonización en curso (ICD 4.10) */
static FsmModo g_fsm;                 /* interruptor CH5 y comandos de GRIFO (modos_cpu0.c) */
static CargaMision g_carga;           /* subida y relectura de la misión (mision_cpu0.c) */
static ProtBateria g_bat;             /* umbrales por celda (bateria_cpu0.c, ICD 10.7) */
static OrigenAcum g_orig;             /* WP0: primera posición GPS válida (origen_cpu0.c, ICD 4.2b) */
static FusionRumbo g_fus;             /* rumbo IMU + GPS (fusion_cpu0.c, ICD 10.2) */
static Guia g_guia;                   /* guiado por waypoints, RTL y manual (guiado_cpu0.c) */

/* ---------------- tus funciones (vacías en el ejemplo) ---------------- */
/* IMU: la interrupción de su UART Lite pasa cada byte al lector, con el tick. */
static void isr_imu(void *p)
{
    u32 t = reloj_ticks();
    (void)p;
    while (XUartLite_ReadReg(IMU_BASE, XUL_STATUS_REG_OFFSET) & XUL_SR_RX_FIFO_VALID_DATA)
        imu_byte(&g_imu_rx, (uint8_t)XUartLite_ReadReg(IMU_BASE, XUL_RX_FIFO_OFFSET), t);
}

/* GPS: la interrupción solo guarda los bytes (y el tick de cada '$'); el análisis va en el bucle. */
static void isr_gps(void *p)
{
    u32 t = reloj_ticks();
    (void)p;
    while (XUartLite_ReadReg(GPS_BASE, XUL_STATUS_REG_OFFSET) & XUL_SR_RX_FIFO_VALID_DATA)
        gps_byte_isr(&g_gps_rx, (uint8_t)XUartLite_ReadReg(GPS_BASE, XUL_RX_FIFO_OFFSET), t);
}
#ifdef DGPS_BASE
static void isr_dgps(void *p)
{
    u32 t = reloj_ticks();
    (void)p;
    while (XUartLite_ReadReg(DGPS_BASE, XUL_STATUS_REG_OFFSET) & XUL_SR_RX_FIFO_VALID_DATA)
        gps_byte_isr(&g_dgps_rx, (uint8_t)XUartLite_ReadReg(DGPS_BASE, XUL_RX_FIFO_OFFSET), t);
}
#endif

/* Analiza lo recibido, publica la época y actualiza su bit de SENSOR STATUS (timeout 1.5 s). */
#define GPS_TIMEOUT_TICKS 150u
static void leer_gps(GpsRx *rx, Gps *g, int bit)
{
    gps_procesar(rx);
    if (rx->nueva) { gps_copiar(rx, g); rx->nueva = 0; }
    else g->epoca_nueva = 0u;
    g_ugv.salud.frames_ok[bit]  = (uint16_t)rx->frases_ok;
    g_ugv.salud.frames_err[bit] = (uint16_t)rx->frases_err;
    if (rx->frases_ok && g_ugv.estado.tick - rx->tick_ultima_ok <= GPS_TIMEOUT_TICKS)
         g_ugv.salud.sensor_status |=  (uint16_t)(1u << bit);
    else g_ugv.salud.sensor_status &= (uint16_t)~(1u << bit);
}

/* Cuentas ×4 por vuelta de rueda. Tu main.c de prueba usa 679,2 (rpm = cuentas·60·1000/(100·679,2)).
 * Si GRIFO envía UGV_CONFIG_GEOMETRY, se usa 4 · encoder_cpr · reduccion. */
#define ENC_CUENTAS_VUELTA_DEF 679.2f
#define RADIO_RUEDA_DEF        0.055f     /* rueda de 11 cm */
#define DOS_PI                 6.2831853f

/* Encoders (tu GEARMOTOR_DECODER): cuentas en la ventana de 100 ms, SIN signo.
 * El sentido se toma del último PWM pedido a cada motor (hasta que el IP dé el signo). */
static int8_t g_sentido_l = 1, g_sentido_r = 1;

static void leer_encoders(void)
{
    const ConfigUgv *c = &g_ugv.config;
    float cpv = (c->encoder_cpr != 0u && c->reduccion > 0.0f)
                ? 4.0f * (float)c->encoder_cpr * c->reduccion : ENC_CUENTAS_VUELTA_DEF;
    float radio = c->radio_rueda > 0.0f ? c->radio_rueda : RADIO_RUEDA_DEF;
    uint16_t nr = enc_leer_r(), nl = enc_leer_l();

    g_ugv.motores.cuentas_r = (int32_t)nr * g_sentido_r;      /* cuentas de la última ventana */
    g_ugv.motores.cuentas_l = (int32_t)nl * g_sentido_l;
    g_ugv.motores.wr = (float)g_ugv.motores.cuentas_r / cpv / ENC_VENTANA_S * DOS_PI;   /* rad/s */
    g_ugv.motores.wl = (float)g_ugv.motores.cuentas_l / cpv / ENC_VENTANA_S * DOS_PI;
    g_ugv.motores.v  = 0.5f * (g_ugv.motores.wr + g_ugv.motores.wl) * radio;
    g_ugv.salud.frames_ok[SENSOR_BIT_ENC_R]++;
    g_ugv.salud.frames_ok[SENSOR_BIT_ENC_L]++;
    /* TODO: "encoder sin señal" (PWM pedido y 0 cuentas durante 0,3 s → HOLD, ICD 10.3) */
}

/* Radio (tus RX_RCV_0..4 = CH1..CH5). El ICD usa CH6 para el sentido en MANUAL y el PCB solo
 * tiene 5 entradas: enchufa el cable RX4 del PCB en la salida CH6 del R7008SB (CH4 no se usa).
 * Así el IP RX_RCV_3 mide CH6. Si prefieres no hacerlo, pon RC_RX4_ES_CH6 a 0. */
#ifndef RC_RX4_ES_CH6
#  define RC_RX4_ES_CH6 1
#endif
static void leer_radio(void)
{
    RadioControl *r = &g_ugv.rc;
    r->pwm_ch[0] = rc_leer_us(1u);
    r->pwm_ch[1] = rc_leer_us(2u);
    r->pwm_ch[2] = rc_leer_us(3u);
#if RC_RX4_ES_CH6
    r->pwm_ch[3] = 0u;
    r->pwm_ch[5] = rc_leer_us(4u);
#else
    r->pwm_ch[3] = rc_leer_us(4u);
    r->pwm_ch[5] = 0u;
#endif
    r->pwm_ch[4] = rc_leer_us(5u);
    r->radio_perdida = (uint8_t)(r->pwm_ch[2] < 1000u);   /* CH3 con failsafe a ~950 µs o sin pulso */
    if (!r->radio_perdida) {
        g_ugv.salud.frames_ok[SENSOR_BIT_RC]++;
        g_ugv.salud.sensor_status |= (uint16_t)(1u << SENSOR_BIT_RC);
    } else {
        g_ugv.salud.frames_err[SENSOR_BIT_RC]++;
        g_ugv.salud.sensor_status &= (uint16_t)~(1u << SENSOR_BIT_RC);
    }
    /* modo_pedido (CH5) y sentido (CH6), con histéresis, los calcula fsm_modo_tick() */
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
    if (g_imu_rx.tramas_ok && g_ugv.estado.tick - g_ugv.imu.tick_medida <= 100u)   /* timeout 1 s */
         g_ugv.salud.sensor_status |=  (uint16_t)(1u << SENSOR_BIT_IMU);
    else g_ugv.salud.sensor_status &= (uint16_t)~(1u << SENSOR_BIT_IMU);
    leer_gps(&g_gps_rx, &g_ugv.gps, SENSOR_BIT_GPS);
    if (g_ugv.gps.epoca_nueva && origen_epoca(&g_orig, &g_ugv.origen, &g_ugv.gps, 1u, g_ugv.estado.tick)) {
        char t[48];
        origen_texto(&g_ugv.origen, t, sizeof(t));
        ev_enviar(EVT_ORIGEN, SEV_INFO, t);     /* "E21 Origen WP0 4.6097123 -74.0817123" → $GUEVT */
    }
#ifdef DGPS_BASE
    leer_gps(&g_dgps_rx, &g_ugv.dgps, SENSOR_BIT_DGPS);
#endif
    leer_encoders();
    leer_radio();
}
static void fusion_rumbo(void)   { fus_tick(&g_fus, &g_ugv, g_ugv.estado.tick); }
static void control(void)        { }
/* Motores (tus PWM_2KHZ_PULSE + pines F/R) y servo (tu STD_SERVO). En HOLD todo a 0 / centro. */
static void escribir_pwm(void)
{
    const Control *k = &g_ugv.control;
    int16_t l = 0, r = 0;
    uint16_t servo = g_ugv.config.pwm_centro ? g_ugv.config.pwm_centro : 1500u;

    if (g_ugv.estado.modo != 1u) {                              /* 1 = HOLD */
        float fv = bat_factor_pwm(&g_ugv);                      /* compensación de voltaje (MOTORVNOM) */
        l = (int16_t)(k->control_ruedaL_pwm_out * 10.0f * fv);  /* % → milésimas */
        r = (int16_t)(k->control_ruedaR_pwm_out * 10.0f * fv);
        if (k->control_heading_pwm_out != 0u) servo = k->control_heading_pwm_out;
    }
    if (l > 0) g_sentido_l = 1; else if (l < 0) g_sentido_l = -1;   /* sentido lógico, para el signo del encoder */
    if (r > 0) g_sentido_r = 1; else if (r < 0) g_sentido_r = -1;
    {   /* Inversiones de la configuración (UGV_CONFIG_*: INVERTIRMOTORIZQ/DER, INVERTIRSERVO) */
        const ConfigUgv *c = &g_ugv.config;
        uint16_t centro = c->pwm_centro ? c->pwm_centro : 1500u;
        if (c->flags & 0x02u) l = (int16_t)-l;
        if (c->flags & 0x04u) r = (int16_t)-r;
        if ((c->flags & 0x01u) && servo != centro) servo = (uint16_t)(2 * (int)centro - (int)servo);
        if (c->pwm_min != 0u && servo < c->pwm_min) servo = c->pwm_min;
        if (c->pwm_max != 0u && servo > c->pwm_max) servo = c->pwm_max;
    }
    motores_escribir(l, r);
    servo_escribir_us(servo);
}
/* 10 Hz: la batería la lee la CPU1 (Pico + INA226) y la publica en la OCM. La CPU0 la copia
 * para sus failsafes (umbrales por celda, volver a Home, HOLD) y para el System Health. */
static void leer_bateria(void)
{
    Bateria *b = &g_ugv.bateria, nueva;

    mc_leer_bateria(&nueva);                     /* lo que midió la Pico (CPU1) */
    switch (bat_tick(&g_bat, &g_ugv, &nueva)) {  /* filtro, celdas, umbrales, % y evento 7 */
    case BAT_A_RTL:                              /* crítica en AUTO: a Home (sin Home, HOLD) */
        g_ugv.estado.modo = g_ugv.mision.n >= 1u ? 3u : 1u;
        break;
    case BAT_A_HOLD:                             /* protección: HOLD en cualquier modo */
        g_ugv.estado.modo = 1u;
        g_fsm.manual_bloqueado = 1u;             /* MANUAL solo si el piloto vuelve a bajar CH5 */
        break;
    default: break;
    }
    g_ugv.salud.frames_ok[SENSOR_BIT_BAT]   = (uint16_t)b->tramas_ok;
    g_ugv.salud.frames_err[SENSOR_BIT_BAT]  = (uint16_t)b->tramas_err;
    g_ugv.salud.ultimo_tick[SENSOR_BIT_BAT] = b->tick_ultima;
    if (!b->sin_medida && b->pico_estado == 0u) g_ugv.salud.sensor_status |=  (uint16_t)(1u << SENSOR_BIT_BAT);
    else                                        g_ugv.salud.sensor_status &= (uint16_t)~(1u << SENSOR_BIT_BAT);
}

/* Mensajes de subida que llegan de la CPU1: aquí se aplican y se contesta el eco. */
static void atender_subida(const McMensaje *m)
{
    mavlink_message_t msg;
    McMensaje r;

    memset(&msg, 0, sizeof(msg));
    msg.msgid = m->msgid;
    msg.len   = m->len;
    msg.sysid = m->sysid;
    msg.compid = m->compid;
    memcpy(_MAV_PAYLOAD_NON_CONST(&msg), m->payload, m->len);
    if (mision_mensaje(&g_carga, &g_ugv, &msg, g_ugv.estado.tick)) return;   /* MISSION_* (ICD 4.2) */
    if (cfg_mensaje(&g_ugv, &msg)) return;      /* PARAM_*, GRIFO_GAIN_LOCK, UGV_CONFIG_*, REQUEST_MESSAGE (ICD 4.1, 4.3, 4.11) */

    switch (m->msgid) {
    case MAVLINK_MSG_ID_COMMAND_LONG: {
        /* Modo (DO_SET_MODE, RTL, MISSION_START) y armado: la FSM decide y se contesta COMMAND_ACK */
        mavlink_command_long_t c;
        mavlink_message_t eco;
        uint8_t res;
        mavlink_msg_command_long_decode(&msg, &c);
        res = fsm_comando(&g_fsm, &g_ugv, g_fs.enlace, c.command, c.param1, c.param2);
        mavlink_msg_command_ack_pack(UGV_SYSID, UGV_COMPID, &eco, c.command, res, 0, 0, m->sysid, m->compid);
        r.msgid = eco.msgid; r.len = eco.len; r.sysid = 0; r.compid = 0; r.reservado = 0;
        memcpy(r.payload, _MAV_PAYLOAD(&eco), eco.len);
        mc_resp_poner(&r);              /* la CPU1 lo envía y lo graba como $GUCMD */
        break;
    }
    case MAVLINK_MSG_ID_GRIFO_TUNING_SETPOINT: {
        /* Consigna de una prueba de sintonización (ICD 4.10). Pone g_ugv.estado.test_id, que va
         * al log ($GUCTL) y hace que la CPU1 grabe "Inicio de prueba" / "Fin de prueba". */
        mavlink_grifo_tuning_setpoint_t sp;
        mavlink_msg_grifo_tuning_setpoint_decode(&msg, &sp);
        (void)prueba_consigna(&g_prueba, &g_ugv, &sp, g_ugv.estado.tick);
        break;
    }
    default:
        break;
    }
}

/* Un fit_timer no tiene nada que limpiar: su pulso dura 1 µs y el GIC (flanco) ya lo guardó. */
static void isr_fit100(void *p) { (void)p; g_eventos |= EV_100HZ; }
static void isr_fit50(void *p)  { (void)p; g_eventos |= EV_50HZ; }
static void isr_fit10(void *p)  { (void)p; g_eventos |= EV_10HZ; }

/* Prioridad (menor = más urgente, múltiplos de 8) y disparo 0x3 = flanco de subida. */
static int conectar(u32 id, uint8_t prio, Xil_InterruptHandler f)
{
    XScuGic_SetPriorityTriggerType(&gic, id, prio, 0x3);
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

    /* La CPU1 no usa el GIC (tiene su AXI INTC en Core1_nIRQ), así que no hay que
     * repartir destinos en el distribuidor. */
    if (conectar(IRQ_IMU,    0x98, isr_imu)    != 0) return -1;   /* UART: antes que los ritmos */
    if (conectar(IRQ_GPS,    0x98, isr_gps)    != 0) return -1;
#ifdef DGPS_BASE
    if (conectar(IRQ_DGPS,   0x98, isr_dgps)   != 0) return -1;
#endif
    if (conectar(IRQ_FIT100, 0xA0, isr_fit100) != 0) return -1;
    if (conectar(IRQ_FIT50,  0xA8, isr_fit50)  != 0) return -1;
    if (conectar(IRQ_FIT10,  0xA8, isr_fit10)  != 0) return -1;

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
    reloj_iniciar();
    mc_iniciar_cpu0();
    imu_iniciar(&g_imu_rx);
    gps_iniciar(&g_gps_rx);
    origen_iniciar(&g_orig, &g_ugv.origen);
#ifdef DGPS_BASE
    gps_iniciar(&g_dgps_rx);
#endif
    prueba_iniciar(&g_prueba);
    fsm_iniciar(&g_fsm);
    mision_iniciar(&g_carga);
    guia_iniciar(&g_guia);
    cfg_defectos(&g_ugv);                       /* parámetros por defecto (ICD 7) */
    fus_iniciar(&g_fus);
    bat_iniciar(&g_bat);
    g_ugv.estado.modo = 1u;                     /* arranca en HOLD (la memoria a cero sería MANUAL) */
    XUartLite_WriteReg(IMU_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_FIFO_RX_RESET | XUL_CR_FIFO_TX_RESET);
    XUartLite_WriteReg(IMU_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_ENABLE_INTR);
    XUartLite_WriteReg(GPS_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_FIFO_RX_RESET | XUL_CR_FIFO_TX_RESET);
    XUartLite_WriteReg(GPS_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_ENABLE_INTR);
#ifdef DGPS_BASE
    XUartLite_WriteReg(DGPS_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_FIFO_RX_RESET | XUL_CR_FIFO_TX_RESET);
    XUartLite_WriteReg(DGPS_BASE, XUL_CONTROL_REG_OFFSET, XUL_CR_ENABLE_INTR);
#endif
    if (iniciar_gic() != 0) return -1;          /* antes de despertar a la CPU1 */

    mc_arrancar_cpu1(CPU1_INICIO);             /* igual que getReady_ARM1() de ASM_TEST1 */
    if (mc_esperar_cpu1(100000000u) != 0) {
        /* la CPU1 no arrancó: seguimos sin comunicaciones (HOLD por failsafe de enlace) */
    }

    for (;;) {
        Xil_ExceptionDisable();
        ev = g_eventos;
        g_eventos = 0;
        if (ev == 0) wfi();                      /* WFI despierta con la IRQ aunque esté enmascarada */
        Xil_ExceptionEnable();
        if (ev == 0) continue;

        if (ev & EV_100HZ) {
            g_ugv.estado.tick = reloj_ticks();
            while (mc_cmd_sacar(&m)) atender_subida(&m);
            mision_tick(&g_carga, &g_ugv, g_ugv.estado.tick);     /* reintentos de la subida */
            cfg_tick(&g_ugv);                                    /* lista de parámetros, poco a poco */

            leer_sensores(); fusion_rumbo();
            fsm_modo_tick(&g_fsm, &g_ugv, g_fs.enlace);              /* interruptor CH5 → modo */
            failsafes_vigilar(&g_fs, &g_ugv, MC->hb_gcs_tick);   /* enlace y radio → HOLD + evento */
            prueba_vigilar(&g_prueba, &g_ugv, g_ugv.estado.tick); /* watchdog y fin de prueba */
            if (!prueba_aplicar(&g_prueba, &g_ugv))                 /* en TUNING manda la consigna */
                guia_tick(&g_guia, &g_ugv, g_ugv.estado.tick);       /* si no, el guiado */
            control(); escribir_pwm();
            prueba_estado(&g_prueba, &g_ugv);                     /* para GRIFO_TUNING_STATUS */

            mc_publicar_estado(&g_ugv);
            mc_log_poner(&g_ugv);
            mc_avisar_tick(g_ugv.estado.tick);   /* semáforo: la CPU1 verá estado nuevo */
        }
        if (ev & EV_10HZ) leer_bateria();
        /* EV_50HZ: libre (p. ej. ajuste en mesa). */

    }
}
