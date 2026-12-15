/* Prueba en el PC de la fusión del rumbo (cpu0/fusion_cpu0.c) con un UGV simulado:
 *   gcc -std=gnu89 -Wall -Wextra -Wno-address-of-packed-member -I../src/cpu0 -I../src/comun \
 *       -I../../mavlink test_fusion_cpu0.c ../src/cpu0/fusion_cpu0.c -lm -o t && ./t
 * Giróscopo con sesgo de 0,5 °/s y ruido; GPS a 5 Hz con cog ruidoso (±3°) y vacío parado. */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "fusion_cpu0.h"

EstadoUgv g_ugv;
static int err = 0;
#define CHK(c, m) do { if (!(c)) { printf("FALLO: %s\n", m); err++; } else printf("  ok: %s\n", m); } while (0)

static double ruido(double s)          /* gaussiano (Box-Muller) */
{
    double a = (rand() + 1.0) / (RAND_MAX + 2.0), b = (rand() + 1.0) / (RAND_MAX + 2.0);
    return s * sqrt(-2.0 * log(a)) * cos(6.283185307 * b);
}
static double e180(double a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }

static FusionRumbo f;
static unsigned tick = 1000;
static double psi_real = 37.0;          /* el UGV arranca mirando a 37° */
static const double SESGO = 0.5;        /* °/s */

/* Un paso de 10 ms: v (m/s, + adelante), r (°/s real) */
static void paso(double v, double r, int con_imu)
{
    tick++;
    psi_real = fmod(psi_real + r * 0.01 + 360.0, 360.0);
    g_ugv.estado.tick = tick;
    g_ugv.motores.v = (float)v;
    g_ugv.motores.wr = g_ugv.motores.wl = (float)(v / 0.055);
    if (con_imu) {
        g_ugv.imu.r_dps = (float)(r + SESGO + ruido(0.3));
        g_ugv.imu.tick_medida = tick;
        g_ugv.imu.medida_nueva = 1;
    }
    if (tick % 20u == 0u) {                                     /* GPS a 5 Hz */
        g_ugv.gps.tick_epoca = tick;
        g_ugv.gps.gps_fix = 3;
        g_ugv.gps.vel_suelo_ms = (float)fabs(v);
        if (fabs(v) > 0.15) {
            double cog = v > 0 ? psi_real : psi_real + 180.0;   /* en reversa el cog va al revés */
            g_ugv.gps.cog_deg = (float)fmod(cog + ruido(3.0) + 360.0, 360.0);
        } else g_ugv.gps.cog_deg = -1.0f;                       /* parado: sin rumbo */
    }
    fus_tick(&f, &g_ugv, tick);
}
static double error_rumbo(void) { return e180(g_ugv.fusion.rumbo_fusionado - psi_real); }

int main(void)
{
    int i; double emax;
    srand(7);
    fus_iniciar(&f);

    printf("1. Parado 30 s: sin rumbo válido; el sesgo se estima con el giróscopo quieto\n");
    for (i = 0; i < 3000; i++) paso(0, 0, 1);
    printf("     sesgo estimado %.3f °/s (real %.1f)\n", g_ugv.fusion.sesgo_gyro_dps, SESGO);
    CHK(!g_ugv.fusion.rumbo_valido, "sin rumbo hasta avanzar");
    CHK(fabs(g_ugv.fusion.sesgo_gyro_dps - SESGO) < 0.05, "sesgo parado ≈ 0,5 °/s");

    printf("2. Arranca recto a 1 m/s: se inicializa con el cog en < 1 s\n");
    for (i = 0; i < 100 && !g_ugv.fusion.rumbo_valido; i++) paso(1.0, 0, 1);
    printf("     válido tras %d ticks, error %.2f°\n", i, error_rumbo());
    CHK(g_ugv.fusion.rumbo_valido && i <= 70, "rumbo válido tras 3 épocas");
    CHK(fabs(error_rumbo()) < 8.0, "error inicial < 8° (ruido del cog)");

    printf("3. Circuito 120 s: rectas y curvas a 20 °/s\n");
    emax = 0;
    for (i = 0; i < 12000; i++) {
        double r = ((i / 1000) % 2) ? 20.0 : 0.0;
        paso(1.2, r, 1);
        if (i > 1500 && fabs(error_rumbo()) > emax) emax = fabs(error_rumbo());
    }
    printf("     error máx. %.2f°, final %.2f°, sesgo %.3f\n", emax, error_rumbo(), g_ugv.fusion.sesgo_gyro_dps);
    CHK(emax < 5.0, "error < 5° en todo el circuito");
    CHK(fabs(g_ugv.fusion.sesgo_gyro_dps - SESGO) < 0.15, "sesgo se mantiene ≈ 0,5 °/s");

    printf("4. Marcha atrás 10 s: no corrige con el cog (iría al revés)\n");
    for (i = 0; i < 1000; i++) paso(-0.8, 0, 1);
    printf("     error %.2f°\n", error_rumbo());
    CHK(fabs(error_rumbo()) < 5.0, "marcha atrás: el rumbo no salta 180°");

    printf("5. Parado 60 s: el rumbo casi no deriva\n");
    {
        double e0 = error_rumbo();
        for (i = 0; i < 6000; i++) paso(0, 0, 1);
        printf("     deriva %.2f° en 60 s\n", error_rumbo() - e0);
        CHK(fabs(error_rumbo() - e0) < 2.0, "deriva < 2° en 60 s");
    }

    printf("6. Sesgo mal inicializado (2 °/s): el GPS lo corrige avanzando\n");
    f.sesgo = 2.0f;
    for (i = 0; i < 18000; i++) paso(1.0, ((i / 1500) % 2) ? -10.0 : 0.0, 1);
    printf("     sesgo %.3f, error %.2f°\n", g_ugv.fusion.sesgo_gyro_dps, error_rumbo());
    CHK(fabs(g_ugv.fusion.sesgo_gyro_dps - SESGO) < 0.2, "sesgo corregido en 3 min");
    CHK(fabs(error_rumbo()) < 5.0, "rumbo correcto");

    printf("7. IMU perdida 2 s: rumbo no válido; vuelve sola\n");
    for (i = 0; i < 200; i++) paso(1.0, 0, 0);
    CHK(!g_ugv.fusion.rumbo_valido, "sin IMU: no válido");
    for (i = 0; i < 10; i++) paso(1.0, 0, 1);
    CHK(g_ugv.fusion.rumbo_valido, "vuelve la IMU: válido");

    printf(err ? "HAY %d FALLOS\n" : "TODO CORRECTO\n", err);
    return err != 0;
}
