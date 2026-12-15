/* =============================================================================
 * ejemplo_planificador.c · Cómo usar ticks_grifo para el bucle y los envíos MAVLink
 * =============================================================================
 * Regla de oro: la interrupción SOLO anota qué toca hacer; el trabajo (control,
 * enviar por la UART) se hace en el bucle principal. Así una interrupción nunca
 * bloquea a otra y el envío de mensajes no retrasa el control.
 *
 * Qué se hace en cada canal (frecuencias del ICD, perfil NORMAL):
 *   100 Hz: bucle de control completo (leer sensores … actuadores) y log a la SD
 *    50 Hz: libre (perfil AJUSTE EN MESA, pruebas)
 *    10 Hz: leer la batería (INA226)
 *     5 Hz: UGV_CONTROL_STATUS, ATTITUDE, GLOBAL_POSITION_INT, GRIFO_SENSOR_HEALTH
 *     1 Hz: HEARTBEAT, SYS_STATUS, GPS_RAW_INT, GRIFO_TIME_SYNC, GRIFO_LINK_STATS,
 *           GRIFO_GAIN_LOCK_STATUS, RC_CHANNELS, SERVO_OUTPUT_RAW,
 *           NAV_CONTROLLER_OUTPUT, MISSION_CURRENT, VFR_HUD
 * ============================================================================= */
#include <stddef.h>
#include <stdint.h>
#include "xparameters.h"
#include "xscugic.h"
#include "xil_exception.h"
#include "ticks_grifo.h"

static XScuGic gic;

static volatile uint32_t g_eventos;   /* bits TG_EV_* pendientes de atender */
static volatile uint32_t g_atrasos;   /* veces que llegó un 100 Hz sin haber terminado el anterior */

/* ------------------------------------------------------------------ */
/* Tus funciones (vacías en el ejemplo)                                */
/* ------------------------------------------------------------------ */
static void bucle_control_100hz(void) { /* pasos 1..6 del diagrama + log SD */ }
static void leer_bateria_10hz(void)    { }
static void enviar_mavlink_5hz(void)   { }
static void enviar_mavlink_1hz(void)   { }

/* ------------------------------------------------------------------ */
/* Rutina de interrupción: corta y rápida                              */
/* ------------------------------------------------------------------ */
static void isr_ticks(void *p)
{
    (void)p;
    uint32_t nuevos = tg_atender();
    if (nuevos & g_eventos & TG_EV_100HZ)
        g_atrasos++;                     /* el bucle de 100 Hz va tarde */
    g_eventos |= nuevos;
}

static int configurar_interrupciones(void)
{
    /* Vitis clásico (2023.1 o anterior): XScuGic_LookupConfig(XPAR_SCUGIC_SINGLE_DEVICE_ID).
     * Vitis Unified (2023.2 o posterior): XScuGic_LookupConfig(XPAR_XSCUGIC_0_BASEADDR). */
#ifdef XPAR_SCUGIC_SINGLE_DEVICE_ID
    XScuGic_Config *cfg = XScuGic_LookupConfig(XPAR_SCUGIC_SINGLE_DEVICE_ID);
#else
    XScuGic_Config *cfg = XScuGic_LookupConfig(XPAR_XSCUGIC_0_BASEADDR);
#endif
    if (cfg == NULL) return -1;
    if (XScuGic_CfgInitialize(&gic, cfg, cfg->CpuBaseAddress) != XST_SUCCESS) return -1;

    /* Prioridad 0xA0 (menor número = más prioridad) y disparo por NIVEL ALTO (0x1). */
    XScuGic_SetPriorityTriggerType(&gic, TG_IRQ_ID, 0xA0, 0x1);
    if (XScuGic_Connect(&gic, TG_IRQ_ID, isr_ticks, NULL) != XST_SUCCESS) return -1;
    XScuGic_Enable(&gic, TG_IRQ_ID);

    Xil_ExceptionInit();
    Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
                                 (Xil_ExceptionHandler)XScuGic_InterruptHandler, &gic);
    Xil_ExceptionEnable();
    return 0;
}

int main(void)
{
    if (configurar_interrupciones() != 0) return -1;
    if (tg_iniciar() != 0)               return -2;   /* revisa TG_BASE */

    for (;;) {
        /* Copia y borra los eventos sin que la interrupción se cuele a mitad. */
        Xil_ExceptionDisable();
        uint32_t ev = g_eventos;
        g_eventos = 0;
        Xil_ExceptionEnable();

        if (ev & TG_EV_100HZ) bucle_control_100hz();   /* primero lo más importante */
        if (ev & TG_EV_10HZ)  leer_bateria_10hz();
        if (ev & TG_EV_5HZ)   enviar_mavlink_5hz();
        if (ev & TG_EV_1HZ)   enviar_mavlink_1hz();
    }
}
