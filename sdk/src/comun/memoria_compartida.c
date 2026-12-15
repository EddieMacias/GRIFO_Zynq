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

/* ============================ seqlock genérico ============================== */
static void seq_escribir(volatile uint32_t *seq, volatile void *dst, const void *src, uint32_t n)
{
    *seq = *seq + 1u;                           /* impar: escribiendo */
    BARRERA();
    memcpy((void *)dst, src, n);
    BARRERA();
    *seq = *seq + 1u;                           /* par: listo */
    BARRERA();
}

static void seq_leer(volatile uint32_t *seq, void *dst, const volatile void *src, uint32_t n)
{
    uint32_t s1, s2;
    do {
        s1 = *seq;
        BARRERA();
        memcpy(dst, (const void *)src, n);
        BARRERA();
        s2 = *seq;
    } while ((s1 & 1u) || s1 != s2);            /* el otro núcleo escribía a mitad: repetir */
}

/* ===================== colas de un productor y un consumidor ================= */
static int cola_poner(volatile uint32_t *cab, volatile uint32_t *col, McMensaje *buf,
                      uint32_t n, const McMensaje *m)
{
    uint32_t c = *cab;
    if (c - *col >= n) return -1;
    memcpy(&buf[c & (n - 1u)], m, sizeof(McMensaje));
    BARRERA();
    *cab = c + 1u;
    return 0;
}

static int cola_sacar(volatile uint32_t *cab, volatile uint32_t *col, McMensaje *buf,
                      uint32_t n, McMensaje *m)
{
    uint32_t c = *col;
    if (c == *cab) return 0;
    BARRERA();
    memcpy(m, &buf[c & (n - 1u)], sizeof(McMensaje));
    BARRERA();
    *col = c + 1u;
    return 1;
}

/* =============================== CPU0 ===================================== */
void mc_publicar_sensores(const SensoresUgv *s) { seq_escribir(&MC->sens_seq, &MC->sens, s, sizeof(SensoresUgv)); }
void mc_leer_estado(EstadoUgv *e)               { seq_leer(&MC->estado_seq, e, &MC->estado, sizeof(EstadoUgv)); }
int  mc_cmd_poner(const McMensaje *m)  { return cola_poner(&MC->cmd_cabeza, &MC->cmd_cola, MC->cmd, MC_CMD_N, m); }
int  mc_resp_sacar(McMensaje *m)       { return cola_sacar(&MC->resp_cabeza, &MC->resp_cola, MC->resp, MC_RESP_N, m); }

void mc_avisar_tick(uint32_t tick)
{
    BARRERA();
    MC->tick = tick;
    BARRERA();
}

/* =============================== CPU1 ===================================== */
int mc_esperar_magia(uint32_t intentos)
{
    while (intentos--) {
        if (MC->magia == MC_MAGIA && MC->version == MC_VERSION) return 0;
    }
    return -1;
}

int mc_esperar_sensores(uint32_t tick, uint32_t intentos)
{
    while (intentos--) {
        if ((int32_t)(MC->tick - tick) >= 0) return 1;   /* ya publicó este tick (o uno posterior) */
    }
    return 0;
}

void mc_leer_sensores(SensoresUgv *s)     { seq_leer(&MC->sens_seq, s, &MC->sens, sizeof(SensoresUgv)); }
void mc_publicar_estado(const EstadoUgv *e) { seq_escribir(&MC->estado_seq, &MC->estado, e, sizeof(EstadoUgv)); }
int  mc_cmd_sacar(McMensaje *m)        { return cola_sacar(&MC->cmd_cabeza, &MC->cmd_cola, MC->cmd, MC_CMD_N, m); }
int  mc_resp_poner(const McMensaje *m) { return cola_poner(&MC->resp_cabeza, &MC->resp_cola, MC->resp, MC_RESP_N, m); }
