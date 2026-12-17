/* Prueba en el PC de los umbrales de batería (cpu0/bateria_cpu0.c, ICD 10.7) y de cómo los
 * aplica la FSM de modo:
 *   gcc -std=gnu89 -Wall -Wextra -Wno-address-of-packed-member -I../src/cpu0 -I../src/comun \
 *       -I../../mavlink -I../../mavlink/c test_bateria_cpu0.c ../src/cpu0/bateria_cpu0.c \
 *       ../src/cpu0/modos_cpu0.c ../src/cpu0/eventos_cpu0.c -o t && ./t */
#include <stdio.h>
#include <string.h>
#include "bateria_cpu0.h"
#include "modos_cpu0.h"
#include "eventos_cpu0.h"
#include "memoria_compartida.h"

EstadoUgv g_ugv;
static int err = 0;
#define CHK(c, m) do { if (!(c)) { printf("FALLO: %s\n", m); err++; } else printf("  ok: %s\n", m); } while (0)
static char ultimo[64];
static int n_ev = 0;

int mc_resp_poner(const McMensaje *m)
{
    mavlink_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.msgid = m->msgid; msg.len = m->len;
    memcpy(_MAV_PAYLOAD_NON_CONST(&msg), m->payload, m->len);
    mavlink_msg_statustext_get_text(&msg, ultimo);
    ultimo[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN] = '\0';
    printf("     evento: \"%s\"\n", ultimo);
    n_ev++;
    return 0;
}

static ProtBateria p;
static FsmModo f;
static Bateria pico;                       /* lo que publicaría la CPU1 */

/* n pasos de 100 ms con el voltaje dado; aplica la acción como main_cpu0.c */
static int pasos(int n, unsigned mv)
{
    int i, a, ult = BAT_NADA;
    for (i = 0; i < n; i++) {
        pico.v_mv = (uint16_t)mv;
        a = bat_tick(&p, &g_ugv, &pico);
        if (a == BAT_A_RTL)  g_ugv.estado.modo = g_ugv.mision.n >= 1u ? 3u : 1u;
        if (a == BAT_A_HOLD) { g_ugv.estado.modo = 1u; f.manual_bloqueado = 1u; }
        if (a != BAT_NADA) ult = a;
    }
    return ult;
}
static void ch5(unsigned us) { int i; g_ugv.rc.pwm_ch[RC_CH_MODO] = (uint16_t)us; for (i = 0; i < 5; i++) fsm_modo_tick(&f, &g_ugv, 0); }

int main(void)
{
    memset(&g_ugv, 0, sizeof(g_ugv));
    bat_iniciar(&p); fsm_iniciar(&f);
    pico.i_ca = 250; pico.tramas_ok = 1; pico.tick_ultima = 1;

    printf("1. 3S llena (12.5 V): detecta 3 celdas y el %% sale de la carga consumida\n");
    pico.consumido_mah = 1000.0f;
    pasos(10, 12500);
    CHK(g_ugv.bateria.celdas == 3u && g_ugv.bateria.estado == 0u, "3S, estado OK");
    CHK(g_ugv.bateria.restante_pct == 80, "1000 de 5000 mAh: 80 %");

    printf("2. Caída de 2 s al acelerar (10.0 V) no dispara nada\n");
    pasos(20, 10000); pasos(50, 11800);
    CHK(g_ugv.bateria.estado == 0u && n_ev == 0, "sin evento: el filtro de 2 s y los 3 s seguidos lo absorben");

    printf("3. Baja a 10.4 V (3.47 V/celda): aviso; AUTO se rechaza\n");
    pasos(100, 10400);
    CHK(g_ugv.bateria.estado == 1u && strstr(ultimo, "Bateria en aviso"), "aviso");
    g_ugv.estado.armado = 1; g_ugv.estado.bloqueo_ganancias = 1; g_ugv.mision.n = 3; g_ugv.fusion.rumbo_valido = 1;
    g_ugv.origen.valido = 1;
    ch5(1500); ch5(1900);
    CHK(g_ugv.estado.modo == 1u && strstr(ultimo, "Bateria baja"), "subir CH5 con batería en aviso: HOLD + E18");

    printf("4. En AUTO baja a 9.8 V (3.27 V/celda): crítica → RTL\n");
    g_ugv.estado.modo = 2u;               /* (ya estaba en AUTO cuando empezó a bajar) */
    CHK(pasos(100, 9800) == BAT_A_RTL && g_ugv.estado.modo == 3u, "AUTO → RTL a Home");
    CHK(strstr(ultimo, "volviendo a Home") != 0, "evento 7: volviendo a Home");

    printf("5. Sube al parar (10.2 V): no se rearma\n");
    pasos(100, 10200);
    CHK(g_ugv.bateria.estado == 2u, "sigue en crítica");

    printf("6. En MANUAL baja a 9.4 V (3.13 V/celda): protección → HOLD; MANUAL solo rebajando CH5\n");
    ch5(1100); CHK(g_ugv.estado.modo == 0u, "el piloto toma el control: MANUAL");
    CHK(pasos(100, 9400) == BAT_A_HOLD && g_ugv.estado.modo == 1u, "HOLD");
    ch5(1100); CHK(g_ugv.estado.modo == 1u, "CH5 sigue abajo: se queda en HOLD");
    ch5(1500); ch5(1100); CHK(g_ugv.estado.modo == 0u, "CH5 al centro y otra vez abajo: MANUAL (decisión del piloto)");
    ch5(1500); ch5(1900);                 /* CH5 arriba (AUTO también se rechaza: batería) */
    CHK(fsm_comando(&f, &g_ugv, 0, 20, 0, 0) == 2 && strstr(ultimo, "proteccion"), "RTL rechazado en protección");

    printf("7. 6S (24 V) sin corriente medida: detecta 6 celdas; %% por voltaje; pérdida de la Pico\n");
    memset(&g_ugv.bateria, 0, sizeof(g_ugv.bateria));
    bat_iniciar(&p);
    pico.i_ca = -1; pico.consumido_mah = 0.0f;
    pasos(30, 23400);                     /* 3.90 V/celda */
    CHK(g_ugv.bateria.celdas == 6u && g_ugv.bateria.estado == 0u, "6S, estado OK");
    CHK(g_ugv.bateria.restante_pct == 70, "3.90 V/celda en reposo ≈ 70 %");
    pico.sin_medida = 1; n_ev = 0;
    pasos(5, 0);
    CHK(n_ev == 1 && strstr(ultimo, "Sin medida") && g_ugv.bateria.restante_pct == -1, "un solo aviso; % = -1");
    g_ugv.estado.modo = 1u; ch5(1500); ch5(1900);
    CHK(g_ugv.estado.modo == 1u && strstr(ultimo, "Sin medida de bateria"), "AUTO rechazado sin medida");

    printf("8. Compensación de voltaje con MOTORVNOM = 12 V\n");
    pico.sin_medida = 0; g_ugv.config.motor_vnom = 12.0f;
    pasos(100, 24000);
    printf("     factor con 24 V: %.3f\n", bat_factor_pwm(&g_ugv));
    CHK(bat_factor_pwm(&g_ugv) > 0.49f && bat_factor_pwm(&g_ugv) < 0.51f, "6S a 24 V: PWM × 0.5");
    g_ugv.config.motor_vnom = 0.0f;
    CHK(bat_factor_pwm(&g_ugv) == 1.0f, "sin MOTORVNOM: sin compensar");

    printf(err ? "HAY %d FALLOS\n" : "TODO CORRECTO\n", err);
    return err != 0;
}
