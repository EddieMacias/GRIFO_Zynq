/* memoria_compartida.c · ver memoria_compartida.h (C89, SDK 2014.4) */
#include <string.h>
#include "memoria_compartida.h"
#include "xil_mmu.h"
#include "xpseudo_asm.h"

/* Barrera: todo lo escrito antes es visible para el otro núcleo antes de seguir. */
#define BARRERA()  dmb()

void mc_preparar_ocm(void)
{
    /* Atributos de XAPP1079 (los mismos de tu ASM_TEST1): compartida, sin caché.
     * Una sección de 1 MB que contiene 0xFFFF0000. */
    Xil_SetTlbAttributes(MC_BASE, 0x14de2);
}

/* =============================== CPU0 ===================================== */
void mc_iniciar_cpu0(void)
{
    memset((void *)MC, 0, sizeof(MemCompartida));
    MC->version = MC_VERSION;
    BARRERA();
    MC->magia = MC_MAGIA;
    MC->cpu0_listo = 1;
    BARRERA();
}

/* Igual que getReady_ARM1() de tu ASM_TEST1 (ARM0/src/SharedMemory.c), probado en la Zybo.
 * Necesita el BSP standalone_v4_91 de sdk_repo: su boot.S manda a la CPU1 a cpu1_catch,
 * que salta a la dirección guardada en 0x24. */
void mc_arrancar_cpu1(uint32_t direccion)
{
    uint32_t r;

    Xil_SetTlbAttributes(0x00000000u, 0x14de2);   /* la palabra 0x24 sin caché */
    *(volatile uint32_t *)MC_CPU1_CATCH = direccion;
    dsb();

    *(volatile uint32_t *)MC_SLCR_UNLOCK = 0xDF0Du;          /* desbloquear el SLCR */
    r = *(volatile uint32_t *)MC_A9_CPU_RST_CTRL;
    r |= MC_CPU1_RST;      *(volatile uint32_t *)MC_A9_CPU_RST_CTRL = r;   /* reset CPU1 */
    r |= MC_CPU1_CLKSTOP;  *(volatile uint32_t *)MC_A9_CPU_RST_CTRL = r;   /* parar su reloj */
    r &= ~MC_CPU1_RST;     *(volatile uint32_t *)MC_A9_CPU_RST_CTRL = r;   /* soltar reset */
    r &= ~MC_CPU1_CLKSTOP; *(volatile uint32_t *)MC_A9_CPU_RST_CTRL = r;   /* arrancar reloj */
    *(volatile uint32_t *)MC_SLCR_LOCK = 0x767Bu;            /* volver a bloquear */
    dsb();
}

int mc_esperar_cpu1(uint32_t intentos)
{
    while (intentos--) {
        if (MC->cpu1_listo) return 0;
    }
    return -1;
}

void mc_publicar_estado(const EstadoUgv *e)
{
    MC->estado_seq++;                           /* impar: escribiendo */
    BARRERA();
    memcpy((void *)&MC->estado, e, sizeof(EstadoUgv));
    BARRERA();
    MC->estado_seq++;                           /* par: listo */
    BARRERA();
}

void mc_avisar_tick(uint32_t tick)
{
    BARRERA();
    MC->tick = tick;
    BARRERA();
}

int mc_log_poner(const EstadoUgv *e)
{
    uint32_t cab = MC->log_cabeza;
    if (cab - MC->log_cola >= MC_LOG_N) { MC->log_perdidos++; return -1; }
    memcpy((void *)&MC->log[cab & (MC_LOG_N - 1)], e, sizeof(EstadoUgv));
    BARRERA();
    MC->log_cabeza = cab + 1;
    return 0;
}

int mc_cmd_sacar(McMensaje *m)
{
    uint32_t cola = MC->cmd_cola;
    if (cola == MC->cmd_cabeza) return 0;
    BARRERA();
    memcpy(m, (const void *)&MC->cmd[cola & (MC_CMD_N - 1)], sizeof(McMensaje));
    BARRERA();
    MC->cmd_cola = cola + 1;
    return 1;
}

int mc_resp_poner(const McMensaje *m)
{
    uint32_t cab = MC->resp_cabeza;
    if (cab - MC->resp_cola >= MC_RESP_N) return -1;
    memcpy((void *)&MC->resp[cab & (MC_RESP_N - 1)], m, sizeof(McMensaje));
    BARRERA();
    MC->resp_cabeza = cab + 1;
    return 0;
}

/* =============================== CPU1 ===================================== */
int mc_esperar_magia(uint32_t intentos)
{
    while (intentos--) {
        if (MC->magia == MC_MAGIA && MC->version == MC_VERSION) return 0;
    }
    return -1;
}

void mc_leer_estado(EstadoUgv *e)
{
    uint32_t s1, s2;
    do {
        s1 = MC->estado_seq;
        BARRERA();
        memcpy(e, (const void *)&MC->estado, sizeof(EstadoUgv));
        BARRERA();
        s2 = MC->estado_seq;
    } while ((s1 & 1u) || s1 != s2);            /* la CPU0 escribía a mitad: repetir */
}

int mc_hay_estado_nuevo(uint32_t *visto)
{
    uint32_t t = MC->tick;
    if (t == *visto) return 0;
    *visto = t;
    return 1;
}

int mc_log_sacar(EstadoUgv *e)
{
    uint32_t cola = MC->log_cola;
    if (cola == MC->log_cabeza) return 0;
    BARRERA();
    memcpy(e, (const void *)&MC->log[cola & (MC_LOG_N - 1)], sizeof(EstadoUgv));
    BARRERA();
    MC->log_cola = cola + 1;
    return 1;
}

int mc_cmd_poner(const McMensaje *m)
{
    uint32_t cab = MC->cmd_cabeza;
    if (cab - MC->cmd_cola >= MC_CMD_N) return -1;
    memcpy((void *)&MC->cmd[cab & (MC_CMD_N - 1)], m, sizeof(McMensaje));
    BARRERA();
    MC->cmd_cabeza = cab + 1;
    return 0;
}

int mc_resp_sacar(McMensaje *m)
{
    uint32_t cola = MC->resp_cola;
    if (cola == MC->resp_cabeza) return 0;
    BARRERA();
    memcpy(m, (const void *)&MC->resp[cola & (MC_RESP_N - 1)], sizeof(McMensaje));
    BARRERA();
    MC->resp_cola = cola + 1;
    return 1;
}

/* ============================== batería ===================================== */
void mc_publicar_bateria(const Bateria *b)      /* CPU1 */
{
    MC->bat_seq++;
    BARRERA();
    memcpy((void *)&MC->bateria, b, sizeof(Bateria));
    BARRERA();
    MC->bat_seq++;
    BARRERA();
}

void mc_leer_bateria(Bateria *b)                /* CPU0 */
{
    uint32_t s1, s2;
    do {
        s1 = MC->bat_seq;
        BARRERA();
        memcpy(b, (const void *)&MC->bateria, sizeof(Bateria));
        BARRERA();
        s2 = MC->bat_seq;
    } while ((s1 & 1u) || s1 != s2);
}
