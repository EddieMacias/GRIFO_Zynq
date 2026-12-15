/* fusion_cpu0.c · Fusión del rumbo IMU + GPS (ver fusion_cpu0.h e ICD 10.2). C89. */
#include <string.h>
#include "fusion_cpu0.h"

static float a180(float a) { while (a > 180.0f) a -= 360.0f; while (a <= -180.0f) a += 360.0f; return a; }
static float a360(float a) { while (a >= 360.0f) a -= 360.0f; while (a < 0.0f) a += 360.0f; return a; }
static float absf(float a) { return a < 0.0f ? -a : a; }

void fus_iniciar(FusionRumbo *f)
{
    memset(f, 0, sizeof(*f));
    f->tau = 8.0f; f->vmin = 0.5f; f->kbias = 0.01f;    /* defectos del ICD 10.2 */
}

static int epoca_fiable(const FusionRumbo *f, const EstadoUgv *u)
{
    return u->gps.gps_fix >= 3u && u->gps.cog_deg >= 0.0f &&
           u->gps.vel_suelo_ms > f->vmin &&
           u->motores.v > 0.1f &&                        /* hacia adelante (en reversa, cog + 180°) */
           absf(u->imu.r_dps - f->sesgo) < FUS_R_MAX;
}

static void epoca_gps(FusionRumbo *f, EstadoUgv *u)
{
    float dt, e, cog = u->gps.cog_deg;

    dt = (float)(u->gps.tick_epoca - f->epoca_ant) * 0.01f;
    if (f->epoca_ant == 0u || dt <= 0.0f || dt > 1.0f) dt = 0.2f;   /* primera o tras un hueco: 5 Hz */
    f->epoca_ant = u->gps.tick_epoca;
    f->corrigio = 0u;

    if (!epoca_fiable(f, u)) { f->n_coinciden = 0u; return; }

    if (!f->inicializado) {                                         /* arranque con el cog */
        if (f->n_coinciden && absf(a180(cog - f->cog_ant)) > 10.0f) f->n_coinciden = 0u;
        f->cog_ant = cog;
        if (++f->n_coinciden >= 3u) { f->psi = cog; f->inicializado = 1u; f->corrigio = 1u; }
        return;
    }
    e = a180(cog - f->psi);
    f->psi = a360(f->psi + dt / f->tau * e);
    f->sesgo -= f->kbias * e * dt;
    if (f->sesgo >  FUS_SESGO_MAX) f->sesgo =  FUS_SESGO_MAX;
    if (f->sesgo < -FUS_SESGO_MAX) f->sesgo = -FUS_SESGO_MAX;
    f->ultimo_error = e;
    f->corrigio = 1u;
}

void fus_tick(FusionRumbo *f, EstadoUgv *u, uint32_t tick)
{
    if (u->imu.medida_nueva) {
        float dt = (float)(u->imu.tick_medida - f->tick_imu) * 0.01f;
        if (f->tick_imu == 0u || dt <= 0.0f || dt > 0.1f) dt = 0.01f;
        f->tick_imu = u->imu.tick_medida;
        u->imu.medida_nueva = 0u;

        f->psi = a360(f->psi + (u->imu.r_dps - f->sesgo) * dt);

        /* parado: el giro real es 0 → el giróscopo mide su sesgo */
        if (absf(u->motores.v) < 0.01f && absf(u->motores.wr) < 0.05f && absf(u->motores.wl) < 0.05f
            && absf(u->imu.r_dps) < FUS_SESGO_MAX) {
            if (f->ticks_parado < 0xFFFFu) f->ticks_parado++;
            if (f->ticks_parado > 100u) f->sesgo += (u->imu.r_dps - f->sesgo) * dt / FUS_TAU_PARADO;
        } else f->ticks_parado = 0u;
    }

    if (u->gps.tick_epoca != f->epoca_ant && u->gps.tick_epoca != 0u) epoca_gps(f, u);

    u->fusion.rumbo_fusionado = f->psi;
    u->fusion.sesgo_gyro_dps  = f->sesgo;
    u->fusion.rumbo_valido    = (uint8_t)(f->inicializado && f->tick_imu != 0u &&
                                          tick - f->tick_imu <= FUS_IMU_TIMEOUT);
}
