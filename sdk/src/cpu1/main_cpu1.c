/* =============================================================================
 * main_cpu1.c · ARM1 (CPU1, la "ARM2" de tus notas): control, PWM y log
 * =============================================================================
 * Esquema de tu prueba ASM_TEST1 (probado en la Zybo): la CPU1 NO usa el GIC.
 * Su única interrupción es ticks_grifo/irq1 (100 Hz) por un AXI INTC en Core1_nIRQ.
 * BSP: standalone_v4_91 de sdk_repo (el mismo de ASM_TEST1), ver LEEME_AMP.md.
 *
 * Cada 10 ms:
 *   1. espera el semáforo de la CPU0 (≤ 1 ms) y copia SENSORES;
 *   2. aplica la subida de GRIFO (parámetros, misión, comandos) y prepara los ecos;
 *   3. fusión del rumbo, FSM de modo (failsafes), guiado y PID;
 *   4. escribe los PWM de motores y servo en la PL;
 *   5. publica el ESTADO completo (la CPU0 lo envía a GRIFO);
 *   6. guarda la foto en el búfer del log; la SD se escribe en el tiempo libre.
 * ============================================================================= */
#include <stddef.h>
#include <string.h>
#include "xparameters.h"
#include "xintc.h"
#include "xil_exception.h"
#include "xpseudo_asm.h"
#include "grifo/mavlink.h"
#include "amp_config.h"
#include "memoria_compartida.h"
#include "ticks_grifo.h"

EstadoUgv g_ugv;                      /* la pizarra de la CPU1 (la "verdad" del control) */

static XIntc intc;
static volatile uint32_t g_ev;        /* canales de ticks_grifo pendientes (TG_CPU1) */
static SensoresUgv sens;              /* copia de lo que publicó la CPU0 */

/* ---------------- log en la SD: búfer de fotos, se vacía fuera del lazo ---------------- */
#define LOG_N 16u                     /* 160 ms de margen si la SD se atasca */
static EstadoUgv log_buf[LOG_N];
static uint32_t log_cab, log_col;

static void log_poner(const EstadoUgv *e)
{
    if (log_cab - log_col >= LOG_N) { MC->sd_perdidos++; return; }
    memcpy(&log_buf[log_cab & (LOG_N - 1u)], e, sizeof(EstadoUgv));
    log_cab++;
}
static void log_sd_escribir(const EstadoUgv *e) { (void)e; /* TODO: xilffs (FatFs), bloques de 512 B */ }

/* ---------------- copiar SENSORES a la pizarra ---------------- */
static void copiar_sensores(void)
{
    g_ugv.salud   = sens.salud;
    g_ugv.gps     = sens.gps;
    g_ugv.dgps    = sens.dgps;
    g_ugv.imu     = sens.imu;
    g_ugv.motores = sens.motores;
    g_ugv.rc      = sens.rc;
    g_ugv.bateria = sens.bateria;
    g_ugv.enlace  = sens.enlace;
}

/* ---------------- tus funciones (vacías en el ejemplo) ---------------- */
static void fusion_rumbo(void)   { }
static void fsm_modo(void)
{
    /* Failsafe de enlace: sin HEARTBEAT de GRIFO en 2 s → HOLD (en AUTO o TUNING). */
    if (g_ugv.estado.tick - g_ugv.enlace.ultimo_heartbeat_gcs_tick > 200u &&
        (g_ugv.estado.modo == 2u || g_ugv.estado.modo == 4u))
        g_ugv.estado.modo = 1u;
    /* TODO: interruptor CH5 (MANUAL/HOLD/AUTO), radio perdida, batería (ICD 5 y 10.6) */
}
static void guiado(void)         { }
static void control(void)        { }
static void escribir_pwm(void)   { /* TODO: DUTY_R, DUTY_L de pwm_motores y PULSO_US de pwm_servo */ }
static void parar_motores(void)  { /* TODO: DUTY_R = DUTY_L = 0, servo al centro */ }

/* Mensajes de subida que recibió la CPU0: aquí se aplican y se contesta el eco. */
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
        mc_resp_poner(&r);              /* la CPU0 lo enviará a GRIFO */
        break;
    }
    /* TODO: MISSION_COUNT / MISSION_ITEM_INT, COMMAND_LONG, UGV_CONFIG_*, GRIFO_GAIN_LOCK,
     *       GRIFO_TUNING_SETPOINT … con el mismo patrón: decode, aplicar, eco por mc_resp_poner. */
    default:
        break;
    }
}

static void isr_ticks1(void *p)
{
    (void)p;
    g_ev |= tg_atender(TG_CPU1);      /* limpia solo el canal de la CPU1 */
}

/* Igual que en tu ARM1 de ASM_TEST1: XIntc en modo real + excepción IRQ de la CPU1. */
static int iniciar_intc(void)
{
    if (XIntc_Initialize(&intc, INTC1_ID) != XST_SUCCESS) return -1;
    if (XIntc_Connect(&intc, INTC_TICKS, (XInterruptHandler)isr_ticks1, NULL) != XST_SUCCESS) return -1;
    if (XIntc_Start(&intc, XIN_REAL_MODE) != XST_SUCCESS) return -1;

    Xil_ExceptionInit();
    Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
                                 (Xil_ExceptionHandler)XIntc_InterruptHandler, &intc);
    XIntc_Enable(&intc, INTC_TICKS);
    Xil_ExceptionEnable();
    return 0;
}

int main(void)
{
    uint32_t ev, t, t_ant = 0;
    McMensaje m;

    mc_preparar_ocm();
    if (mc_esperar_magia(100000000u) != 0) return -1;
    parar_motores();
    g_ugv.estado.modo = 1u;                      /* arranca en HOLD */
    if (iniciar_intc() != 0) return -2;
    MC->cpu1_listo = 1;                          /* la CPU0 pone en marcha ticks_grifo después */

    for (;;) {
        Xil_ExceptionDisable();
        ev = g_ev;
        g_ev = 0;
        if (ev == 0 && log_col == log_cab) wfi();            /* despierta con IRQ aunque esté enmascarada */
        Xil_ExceptionEnable();

        if (ev & TG_EV_CPU1) {                               /* lazo de control a 100 Hz */
            t = tg_ticks();
            if (t_ant != 0u && t - t_ant > 1u) MC->cpu1_atrasos += t - t_ant - 1u;
            t_ant = t;
            g_ugv.estado.tick = t;

            if (mc_esperar_sensores(t, CPU1_ESPERA_SENSORES)) mc_leer_sensores(&sens);
            else MC->cpu1_sin_sensores++;                    /* se usan los del tick anterior */
            copiar_sensores();

            while (mc_cmd_sacar(&m)) atender_subida(&m);
            fusion_rumbo(); fsm_modo(); guiado(); control(); escribir_pwm();

            mc_publicar_estado(&g_ugv);                      /* la CPU0 lo envía a GRIFO */
            log_poner(&g_ugv);
        } else if (log_col != log_cab) {                     /* tiempo libre: la SD */
            log_sd_escribir(&log_buf[log_col & (LOG_N - 1u)]);
            log_col++;
        }
    }
}
