/* =============================================================================
 * config_cpu0.c · Parámetros, bloques UGV_CONFIG_* y bloqueo de ganancias (CPU0)
 * Ver config_cpu0.h e ICD 4.1, 4.3, 4.11 y 7.
 * =========================================================================== */
#include <stddef.h>
#include <string.h>
#include "config_cpu0.h"
#include "eventos_cpu0.h"
#include "memoria_compartida.h"
#include "amp_config.h"

#define MODO_HOLD_       1u
#define MSG_CFG_RECHAZO  18u                 /* evento 18: petición rechazada (con el motivo) */

/* Tipos de almacenamiento */
enum { T_F, T_U8, T_U16, T_U32, T_FLAG, T_LOCAL };
/* Grupos: quién puede cambiarlo y cuándo */
enum { G_GAN, G_PLAT, G_LIBRE };

typedef struct {
    const char *nombre;     /* param_id (≤ 16) */
    uint16_t    off;        /* offsetof en EstadoUgv; bit para T_FLAG; índice para T_LOCAL */
    uint8_t     tipo, grupo;
    float       min, max, def;
} ParamDef;

#define OFF(c) ((uint16_t)offsetof(EstadoUgv, c))

/* Las 16 ganancias van PRIMERO y en orden alfabético: el CRC (ICD 4.3) se calcula en este orden. */
#define N_GANANCIAS 16
static const ParamDef P[] = {
    { "DIRIMAX",     OFF(ganancias.direccion.imax), T_F,  G_GAN, 0.0f,   60.0f,   3.0f  },
    { "DIRKD",       OFF(ganancias.direccion.kd),   T_F,  G_GAN, 0.0f,   10.0f,   0.1f  },
    { "DIRKI",       OFF(ganancias.direccion.ki),   T_F,  G_GAN, 0.0f,   50.0f,   0.5f  },
    { "DIRKP",       OFF(ganancias.direccion.kp),   T_F,  G_GAN, 0.0f,   50.0f,   1.5f  },
    { "DIROMAX",     OFF(ganancias.direccion.omax), T_F,  G_GAN, 1.0f,   60.0f,   30.0f },
    { "DIRVARIABLE", OFF(ganancias.dir_variable),   T_U8, G_GAN, 0.0f,   2.0f,    0.0f  },
    { "PIDLIMAX",    OFF(ganancias.rueda_l.imax),   T_F,  G_GAN, 0.0f,   100.0f,  100.0f },
    { "PIDLKD",      OFF(ganancias.rueda_l.kd),     T_F,  G_GAN, 0.0f,   100.0f,  0.0f  },
    { "PIDLKI",      OFF(ganancias.rueda_l.ki),     T_F,  G_GAN, 0.0f,   5000.0f, 300.0f },
    { "PIDLKP",      OFF(ganancias.rueda_l.kp),     T_F,  G_GAN, 0.0f,   1000.0f, 60.0f },
    { "PIDLOMAX",    OFF(ganancias.rueda_l.omax),   T_F,  G_GAN, 0.0f,   100.0f,  100.0f },
    { "PIDRIMAX",    OFF(ganancias.rueda_r.imax),   T_F,  G_GAN, 0.0f,   100.0f,  100.0f },
    { "PIDRKD",      OFF(ganancias.rueda_r.kd),     T_F,  G_GAN, 0.0f,   100.0f,  0.0f  },
    { "PIDRKI",      OFF(ganancias.rueda_r.ki),     T_F,  G_GAN, 0.0f,   5000.0f, 300.0f },
    { "PIDRKP",      OFF(ganancias.rueda_r.kp),     T_F,  G_GAN, 0.0f,   1000.0f, 60.0f },
    { "PIDROMAX",    OFF(ganancias.rueda_r.omax),   T_F,  G_GAN, 0.0f,   100.0f,  100.0f },
    /* --- Plataforma (UGV_CONFIG_GEOMETRY) --- */
    { "LARGO",       OFF(config.largo_mm),     T_U16, G_PLAT, 50.0f,  2000.0f,   450.0f },
    { "ANCHO",       OFF(config.ancho_mm),     T_U16, G_PLAT, 50.0f,  2000.0f,   285.0f },
    { "ALTO",        OFF(config.alto_mm),      T_U16, G_PLAT, 50.0f,  2000.0f,   160.0f },
    { "RADIORUEDA",  OFF(config.radio_rueda),  T_F,   G_PLAT, 0.01f,  1.0f,      0.055f },
    { "BATALLA",     OFF(config.batalla),      T_F,   G_PLAT, 0.05f,  3.0f,      0.34f  },
    { "VIA",         OFF(config.via),          T_F,   G_PLAT, 0.05f,  3.0f,      0.233f },
    { "ENCODERCPR",  OFF(config.encoder_cpr),  T_U32, G_PLAT, 1.0f,   100000.0f, 2048.0f },
    { "REDUCCION",   OFF(config.reduccion),    T_F,   G_PLAT, 1.0f,   1000.0f,   30.0f  },
    /* --- Dirección (UGV_CONFIG_STEERING) --- */
    { "ANGULOMAX",   OFF(config.angulo_max),   T_F,   G_PLAT, 1.0f,   60.0f,     30.0f  },
    { "ANGULOIZQ",   OFF(config.angulo_izq),   T_F,   G_PLAT, 1.0f,   60.0f,     30.0f  },
    { "ANGULODER",   OFF(config.angulo_der),   T_F,   G_PLAT, 1.0f,   60.0f,     30.0f  },
    { "BIAS",        OFF(config.bias),         T_F,   G_PLAT, -15.0f, 15.0f,     0.0f   },
    { "VELSERVO",    OFF(config.vel_servo),    T_F,   G_PLAT, 10.0f,  1000.0f,   180.0f },
    { "PWMMIN",      OFF(config.pwm_min),      T_U16, G_PLAT, 500.0f, 2500.0f,   1000.0f },
    { "PWMCENTRO",   OFF(config.pwm_centro),   T_U16, G_PLAT, 500.0f, 2500.0f,   1500.0f },
    { "PWMMAX",      OFF(config.pwm_max),      T_U16, G_PLAT, 500.0f, 2500.0f,   2000.0f },
    { "INVERTIRSERVO",    1u,  T_FLAG, G_PLAT, 0.0f, 1.0f, 0.0f },
    /* --- Tracción y guiado (UGV_CONFIG_DRIVE) --- */
    { "INVERTIRMOTORIZQ", 2u,  T_FLAG, G_PLAT, 0.0f, 1.0f, 0.0f },
    { "INVERTIRMOTORDER", 4u,  T_FLAG, G_PLAT, 0.0f, 1.0f, 0.0f },
    { "DIFERENCIAL",      8u,  T_FLAG, G_PLAT, 0.0f, 1.0f, 0.0f },
    { "MANUALPID",        16u, T_FLAG, G_PLAT, 0.0f, 1.0f, 0.0f },
    { "VELMAX",      OFF(config.vel_max),      T_F,   G_PLAT, 0.1f,   20.0f,     2.0f   },
    { "ACELMAX",     OFF(config.acel_max),     T_F,   G_PLAT, 0.1f,   20.0f,     1.0f   },
    { "FRENADOMAX",  OFF(config.frenado_max),  T_F,   G_PLAT, 0.1f,   20.0f,     2.0f   },
    { "VELCRUCERO",  OFF(config.vel_crucero),  T_F,   G_PLAT, 0.1f,   20.0f,     1.0f   },
    { "RADIOWP",     OFF(config.radio_wp),     T_F,   G_PLAT, 0.2f,   50.0f,     2.0f   },
    { "LOOKAHEAD",   OFF(config.lookahead),    T_F,   G_PLAT, 0.2f,   50.0f,     2.0f   },
    { "DECLINACION", OFF(config.declinacion),  T_F,   G_PLAT, -30.0f, 30.0f,     -7.5f  },
    { "MANUALMAX",   OFF(config.manual_max),   T_U8,  G_PLAT, 0.0f,   100.0f,    100.0f },
    /* --- Seguridad (UGV_CONFIG_SAFETY) --- */
    { "FSDATALINK",  OFF(config.fs_datalink),  T_F,   G_PLAT, 0.5f,   30.0f,     2.0f   },
    { "FSRC",        OFF(config.fs_rc),        T_F,   G_PLAT, 0.2f,   30.0f,     1.0f   },
    { "CELDAS",      OFF(config.celdas),       T_U8,  G_PLAT, 0.0f,   6.0f,      0.0f   },
    { "CAPACIDAD",   OFF(config.capacidad_mah),T_U16, G_PLAT, 500.0f, 30000.0f,  5000.0f },
    { "VCELDAAVISO", OFF(config.vcelda_aviso), T_F,   G_PLAT, 3.0f,   4.0f,      3.50f  },
    { "VCELDACRIT",  OFF(config.vcelda_crit),  T_F,   G_PLAT, 3.0f,   4.0f,      3.30f  },
    { "VCELDAHOLD",  OFF(config.vcelda_hold),  T_F,   G_PLAT, 3.0f,   4.0f,      3.20f  },
    /* 0 = sin compensación de voltaje del PWM (motores por el LM2596 de 12 V) */
    { "MOTORVNOM",   OFF(config.motor_vnom),   T_F,   G_PLAT, 0.0f,   48.0f,     0.0f   },
    /* --- Libres: se pueden cambiar en cualquier momento --- */
    { "LOG_HZ",      0u, T_LOCAL, G_LIBRE, 10.0f, 100.0f, 20.0f },
    { "VOLTMIN",     1u, T_LOCAL, G_PLAT,  3.0f,  60.0f,  10.5f }   /* heredado: ya no se usa */
};
#define N_PARAM ((uint16_t)(sizeof(P) / sizeof(P[0])))

static float    g_local[2];
static char     g_plataforma[16];         /* platform_id guardado al bloquear */
static uint16_t g_lista_sig = 0xFFFFu;    /* siguiente índice de PARAM_REQUEST_LIST (0xFFFF = nada) */
static uint8_t  g_gcs_sys, g_gcs_comp;

/* ------------------------------------------------------------------ utilidades */
static int poner(const mavlink_message_t *m)
{
    McMensaje r;
    r.msgid = m->msgid; r.len = m->len; r.sysid = 0; r.compid = 0; r.reservado = 0;
    memcpy(r.payload, _MAV_PAYLOAD(m), m->len);
    return mc_resp_poner(&r);
}

static void rechazo(const char *motivo) { ev_enviar(MSG_CFG_RECHAZO, SEV_AVISO, motivo); }

static float leer(const EstadoUgv *u, const ParamDef *d)
{
    const uint8_t *b = (const uint8_t *)u;
    float f; uint8_t v8; uint16_t v16; uint32_t v32;
    switch (d->tipo) {
    case T_F:    memcpy(&f, b + d->off, 4); return f;
    case T_U8:   v8 = b[d->off]; return (float)v8;
    case T_U16:  memcpy(&v16, b + d->off, 2); return (float)v16;
    case T_U32:  memcpy(&v32, b + d->off, 4); return (float)v32;
    case T_FLAG: return (u->config.flags & d->off) ? 1.0f : 0.0f;
    default:     return g_local[d->off];
    }
}

static void escribir(EstadoUgv *u, const ParamDef *d, float v)
{
    uint8_t *b = (uint8_t *)u;
    uint8_t v8; uint16_t v16; uint32_t v32;
    float r = (v >= 0.0f) ? v + 0.5f : v - 0.5f;      /* redondeo para los enteros */
    switch (d->tipo) {
    case T_F:    memcpy(b + d->off, &v, 4); break;
    case T_U8:   v8 = (uint8_t)r; b[d->off] = v8; break;
    case T_U16:  v16 = (uint16_t)r; memcpy(b + d->off, &v16, 2); break;
    case T_U32:  v32 = (uint32_t)r; memcpy(b + d->off, &v32, 4); break;
    case T_FLAG:
        if (v >= 0.5f) u->config.flags = (uint8_t)(u->config.flags | d->off);
        else           u->config.flags = (uint8_t)(u->config.flags & ~d->off);
        break;
    default:     g_local[d->off] = (d->off == 0u) ? (float)(int)r : v; break;
    }
}

static int buscar(const char *id)
{
    char n[17];
    uint16_t i;
    memcpy(n, id, 16); n[16] = 0;
    for (i = 0; i < N_PARAM; i++) if (strcmp(n, P[i].nombre) == 0) return (int)i;
    return -1;
}

/* Reglas que unen varios campos. NULL si la config es coherente. */
static const char *incoherente(const ConfigUgv *c)
{
    if (!(c->pwm_min < c->pwm_centro && c->pwm_centro < c->pwm_max))
        return "Config: PWMMIN < PWMCENTRO < PWMMAX";
    if (!(c->vcelda_aviso > c->vcelda_crit && c->vcelda_crit > c->vcelda_hold))
        return "Config: VCELDAAVISO > VCELDACRIT > VCELDAHOLD";
    if (c->celdas != 0u && c->celdas != 3u && c->celdas != 6u) return "Config: CELDAS debe ser 0, 3 o 6";
    if (c->motor_vnom != 0.0f && c->motor_vnom < 3.0f) return "Config: MOTORVNOM debe ser 0 o de 3 a 48";
    if (c->angulo_izq > c->angulo_max || c->angulo_der > c->angulo_max)
        return "Config: ANGULOIZQ/DER no pueden pasar de ANGULOMAX";
    return 0;
}

static int en_rango(const ParamDef *d, float v)
{
    if (!(v >= d->min && v <= d->max)) return 0;        /* también descarta NaN */
    if (d->tipo == T_LOCAL && d->off == 0u)
        return v == 10.0f || v == 20.0f || v == 50.0f || v == 100.0f;
    return 1;
}

/* ------------------------------------------------------------------ CRC (ICD 4.3) */
static uint32_t crc_paso(uint32_t c, const uint8_t *d, uint32_t n)
{
    uint32_t i; int k;
    for (i = 0; i < n; i++) {
        c ^= d[i];
        for (k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return c;
}

uint32_t cfg_crc_ganancias(const EstadoUgv *u)
{
    uint32_t c = 0xFFFFFFFFu;
    uint8_t  bloque[20];
    int i;
    for (i = 0; i < N_GANANCIAS; i++) {
        float v = leer(u, &P[i]);
        uint32_t w;
        memset(bloque, 0, 16);
        memcpy(bloque, P[i].nombre, strlen(P[i].nombre));
        memcpy(&w, &v, 4);                              /* float32 little-endian */
        bloque[16] = (uint8_t)w; bloque[17] = (uint8_t)(w >> 8);
        bloque[18] = (uint8_t)(w >> 16); bloque[19] = (uint8_t)(w >> 24);
        c = crc_paso(c, bloque, 20u);
    }
    return c ^ 0xFFFFFFFFu;
}

static void actualizar_crc(EstadoUgv *u)
{
    u->estado.crc_ganancias_actual = cfg_crc_ganancias(u);
    if (u->estado.bloqueo_ganancias != BLOQ_DESBLOQUEADO)
        u->estado.bloqueo_ganancias = (u->estado.crc_ganancias_actual == u->estado.crc_ganancias)
                                      ? BLOQ_BLOQUEADO : BLOQ_CRC_DISTINTO;
}

/* ------------------------------------------------------------------ parámetros (ICD 4.1) */
static int enviar_param(const EstadoUgv *u, uint16_t i)
{
    mavlink_message_t m;
    char id[16];
    memset(id, 0, sizeof(id));
    memcpy(id, P[i].nombre, strlen(P[i].nombre));
    mavlink_msg_param_value_pack(UGV_SYSID, UGV_COMPID, &m, id, leer(u, &P[i]),
                                 MAV_PARAM_TYPE_REAL32, N_PARAM, i);
    return poner(&m);
}

static void param_set(EstadoUgv *u, const mavlink_param_set_t *ps)
{
    int i = buscar(ps->param_id);
    const ParamDef *d;
    char txt[48];
    if (i < 0) {
        char n[17]; memcpy(n, ps->param_id, 16); n[16] = 0;
        strcpy(txt, "Parametro desconocido: "); strncat(txt, n, sizeof(txt) - strlen(txt) - 1);
        rechazo(txt);
        return;                                          /* sin valor guardado: no hay eco */
    }
    d = &P[i];
    if (!en_rango(d, ps->param_value)) {
        strcpy(txt, d->nombre); strcat(txt, " fuera de rango");
        rechazo(txt);
    } else if (d->grupo == G_GAN && u->estado.bloqueo_ganancias != BLOQ_DESBLOQUEADO) {
        rechazo("Ganancias bloqueadas: desbloquea antes");
    } else if (d->grupo == G_PLAT && (u->estado.armado || u->estado.modo != MODO_HOLD_)) {
        rechazo("Config solo en HOLD y desarmado");
    } else {
        ConfigUgv antes = u->config;
        const char *mal;
        escribir(u, d, ps->param_value);
        mal = incoherente(&u->config);
        if (d->grupo == G_PLAT && mal != 0) {
            u->config = antes;                           /* todo o nada */
            rechazo(mal);
        } else if (d->grupo == G_GAN) {
            actualizar_crc(u);
        }
    }
    (void)enviar_param(u, (uint16_t)i);                  /* eco: el valor que QUEDÓ guardado */
}

/* ------------------------------------------------------------------ bloqueo (ICD 4.3) */
static void enviar_bloqueo(const EstadoUgv *u)
{
    mavlink_message_t m;
    mavlink_msg_grifo_gain_lock_status_pack(UGV_SYSID, UGV_COMPID, &m, u->estado.tick * 10u,
        u->estado.bloqueo_ganancias, u->estado.crc_ganancias, u->estado.crc_ganancias_actual,
        g_plataforma);
    (void)poner(&m);
}

static void bloqueo(EstadoUgv *u, const mavlink_grifo_gain_lock_t *g)
{
    actualizar_crc(u);
    if (g->action != 0u && u->estado.armado) {
        rechazo("Bloqueo de ganancias solo desarmado");
    } else if (g->action == 1u) {                        /* LOCK */
        if (g->crc32 == u->estado.crc_ganancias_actual) {
            u->estado.crc_ganancias = u->estado.crc_ganancias_actual;
            u->estado.bloqueo_ganancias = BLOQ_BLOQUEADO;
            memcpy(g_plataforma, g->platform_id, 16);
            /* TODO: guardar ganancias + CRC en la flash / SD */
        } else {
            u->estado.bloqueo_ganancias = BLOQ_DESBLOQUEADO;
            rechazo("CRC de ganancias distinto: no se bloquea");
        }
    } else if (g->action == 2u) {                        /* UNLOCK */
        u->estado.bloqueo_ganancias = BLOQ_DESBLOQUEADO;
    }
    enviar_bloqueo(u);                                   /* QUERY y siempre: el estado actual */
}

/* ------------------------------------------------------------------ bloques (ICD 4.11) */
static void enviar_bloque(const EstadoUgv *u, uint32_t id, uint8_t res)
{
    mavlink_message_t m;
    const ConfigUgv *c = &u->config;
    switch (id) {
    case MAVLINK_MSG_ID_UGV_CONFIG_GEOMETRY:
        mavlink_msg_ugv_config_geometry_pack(UGV_SYSID, UGV_COMPID, &m, g_gcs_sys, g_gcs_comp, res,
            c->largo_mm, c->ancho_mm, c->alto_mm, c->radio_rueda, c->batalla, c->via,
            c->encoder_cpr, c->reduccion);
        break;
    case MAVLINK_MSG_ID_UGV_CONFIG_STEERING:
        mavlink_msg_ugv_config_steering_pack(UGV_SYSID, UGV_COMPID, &m, g_gcs_sys, g_gcs_comp, res,
            c->angulo_max, c->angulo_izq, c->angulo_der, c->bias, c->vel_servo,
            c->pwm_min, c->pwm_centro, c->pwm_max, (uint8_t)(c->flags & 0x01u));
        break;
    case MAVLINK_MSG_ID_UGV_CONFIG_DRIVE:
        mavlink_msg_ugv_config_drive_pack(UGV_SYSID, UGV_COMPID, &m, g_gcs_sys, g_gcs_comp, res,
            c->vel_max, c->acel_max, c->frenado_max, c->vel_crucero, c->radio_wp, c->lookahead,
            c->declinacion, c->manual_max, (uint8_t)(c->flags & 0x1Eu));
        break;
    case MAVLINK_MSG_ID_UGV_CONFIG_SAFETY:
        mavlink_msg_ugv_config_safety_pack(UGV_SYSID, UGV_COMPID, &m, g_gcs_sys, g_gcs_comp, res,
            c->fs_datalink, c->fs_rc, c->celdas, c->capacidad_mah,
            c->vcelda_aviso, c->vcelda_crit, c->vcelda_hold, c->motor_vnom);
        break;
    default:
        return;
    }
    (void)poner(&m);
}

#define RANGO(v, a, b, nombre) do { if (!((v) >= (a) && (v) <= (b))) { mal = "Config: " nombre " fuera de rango"; } } while (0)

static void bloque(EstadoUgv *u, const mavlink_message_t *msg)
{
    ConfigUgv n = u->config;
    const char *mal = 0;
    uint8_t res = CFG_ACEPTADO;

    switch (msg->msgid) {
    case MAVLINK_MSG_ID_UGV_CONFIG_GEOMETRY: {
        mavlink_ugv_config_geometry_t g;
        mavlink_msg_ugv_config_geometry_decode(msg, &g);
        RANGO(g.largo, 50, 2000, "LARGO"); RANGO(g.ancho, 50, 2000, "ANCHO"); RANGO(g.alto, 50, 2000, "ALTO");
        RANGO(g.radio_rueda, 0.01f, 1.0f, "RADIORUEDA"); RANGO(g.batalla, 0.05f, 3.0f, "BATALLA");
        RANGO(g.via, 0.05f, 3.0f, "VIA"); RANGO(g.encoder_cpr, 1u, 100000u, "ENCODERCPR");
        RANGO(g.reduccion, 1.0f, 1000.0f, "REDUCCION");
        n.largo_mm = g.largo; n.ancho_mm = g.ancho; n.alto_mm = g.alto;
        n.radio_rueda = g.radio_rueda; n.batalla = g.batalla; n.via = g.via;
        n.encoder_cpr = g.encoder_cpr; n.reduccion = g.reduccion;
        break;
    }
    case MAVLINK_MSG_ID_UGV_CONFIG_STEERING: {
        mavlink_ugv_config_steering_t s;
        mavlink_msg_ugv_config_steering_decode(msg, &s);
        RANGO(s.angulo_max, 1.0f, 60.0f, "ANGULOMAX"); RANGO(s.angulo_izq, 1.0f, 60.0f, "ANGULOIZQ");
        RANGO(s.angulo_der, 1.0f, 60.0f, "ANGULODER"); RANGO(s.bias, -15.0f, 15.0f, "BIAS");
        RANGO(s.vel_servo, 10.0f, 1000.0f, "VELSERVO"); RANGO(s.pwm_min, 500, 2500, "PWMMIN");
        RANGO(s.pwm_centro, 500, 2500, "PWMCENTRO"); RANGO(s.pwm_max, 500, 2500, "PWMMAX");
        n.angulo_max = s.angulo_max; n.angulo_izq = s.angulo_izq; n.angulo_der = s.angulo_der;
        n.bias = s.bias; n.vel_servo = s.vel_servo;
        n.pwm_min = s.pwm_min; n.pwm_centro = s.pwm_centro; n.pwm_max = s.pwm_max;
        n.flags = (uint8_t)((n.flags & ~0x01u) | (s.flags & 0x01u));
        break;
    }
    case MAVLINK_MSG_ID_UGV_CONFIG_DRIVE: {
        mavlink_ugv_config_drive_t d;
        mavlink_msg_ugv_config_drive_decode(msg, &d);
        RANGO(d.vel_max, 0.1f, 20.0f, "VELMAX"); RANGO(d.acel_max, 0.1f, 20.0f, "ACELMAX");
        RANGO(d.frenado_max, 0.1f, 20.0f, "FRENADOMAX"); RANGO(d.vel_crucero, 0.1f, 20.0f, "VELCRUCERO");
        RANGO(d.radio_wp, 0.2f, 50.0f, "RADIOWP"); RANGO(d.lookahead, 0.2f, 50.0f, "LOOKAHEAD");
        RANGO(d.declinacion, -30.0f, 30.0f, "DECLINACION"); RANGO(d.manual_max, 0, 100, "MANUALMAX");
        if (mal == 0 && d.vel_crucero > d.vel_max) mal = "Config: VELCRUCERO no puede pasar de VELMAX";
        n.vel_max = d.vel_max; n.acel_max = d.acel_max; n.frenado_max = d.frenado_max;
        n.vel_crucero = d.vel_crucero; n.radio_wp = d.radio_wp; n.lookahead = d.lookahead;
        n.declinacion = d.declinacion; n.manual_max = d.manual_max;
        n.flags = (uint8_t)((n.flags & 0x01u) | (d.flags & 0x1Eu));
        break;
    }
    case MAVLINK_MSG_ID_UGV_CONFIG_SAFETY: {
        mavlink_ugv_config_safety_t s;
        mavlink_msg_ugv_config_safety_decode(msg, &s);
        RANGO(s.fs_datalink, 0.5f, 30.0f, "FSDATALINK"); RANGO(s.fs_rc, 0.2f, 30.0f, "FSRC");
        RANGO(s.capacidad, 500, 30000, "CAPACIDAD");
        RANGO(s.vcelda_aviso, 3.0f, 4.0f, "VCELDAAVISO"); RANGO(s.vcelda_crit, 3.0f, 4.0f, "VCELDACRIT");
        RANGO(s.vcelda_hold, 3.0f, 4.0f, "VCELDAHOLD"); RANGO(s.motor_vnom, 0.0f, 48.0f, "MOTORVNOM");
        n.fs_datalink = s.fs_datalink; n.fs_rc = s.fs_rc; n.celdas = s.celdas; n.capacidad_mah = s.capacidad;
        n.vcelda_aviso = s.vcelda_aviso; n.vcelda_crit = s.vcelda_crit; n.vcelda_hold = s.vcelda_hold;
        n.motor_vnom = s.motor_vnom;
        break;
    }
    default:
        return;
    }

    if (u->estado.armado || u->estado.modo != MODO_HOLD_) {
        res = CFG_ESTADO;
        rechazo("Config solo en HOLD y desarmado");
    } else {
        if (mal == 0) mal = incoherente(&n);
        if (mal != 0) { res = CFG_RANGO; rechazo(mal); }
        else          { u->config = n; /* TODO: guardar en la flash / SD con su CRC */ }
    }
    enviar_bloque(u, msg->msgid, res);                   /* eco: lo que QUEDÓ guardado */
}

/* ------------------------------------------------------------------ API */
void cfg_defectos(EstadoUgv *u)
{
    uint16_t i;
    memset(&u->config, 0, sizeof(u->config));
    memset(&u->ganancias, 0, sizeof(u->ganancias));
    for (i = 0; i < N_PARAM; i++) escribir(u, &P[i], P[i].def);
    memset(g_plataforma, 0, sizeof(g_plataforma));
    u->estado.bloqueo_ganancias = BLOQ_DESBLOQUEADO;
    u->estado.crc_ganancias = 0u;
    u->estado.crc_ganancias_actual = cfg_crc_ganancias(u);
    g_lista_sig = 0xFFFFu;
}

uint16_t cfg_num_parametros(void) { return N_PARAM; }
uint8_t  cfg_log_hz(void) { return (uint8_t)g_local[0]; }

int cfg_mensaje(EstadoUgv *u, const mavlink_message_t *msg)
{
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_PARAM_SET: {
        mavlink_param_set_t ps;
        mavlink_msg_param_set_decode(msg, &ps);
        param_set(u, &ps);
        return 1;
    }
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
        g_lista_sig = 0u;                                /* cfg_tick los va enviando */
        return 1;
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ: {
        mavlink_param_request_read_t pr;
        int i;
        mavlink_msg_param_request_read_decode(msg, &pr);
        i = (pr.param_index >= 0) ? pr.param_index : buscar(pr.param_id);
        if (i >= 0 && i < (int)N_PARAM) (void)enviar_param(u, (uint16_t)i);
        else rechazo("Parametro desconocido");
        return 1;
    }
    case MAVLINK_MSG_ID_GRIFO_GAIN_LOCK: {
        mavlink_grifo_gain_lock_t g;
        mavlink_msg_grifo_gain_lock_decode(msg, &g);
        bloqueo(u, &g);
        return 1;
    }
    case MAVLINK_MSG_ID_UGV_CONFIG_GEOMETRY:
    case MAVLINK_MSG_ID_UGV_CONFIG_STEERING:
    case MAVLINK_MSG_ID_UGV_CONFIG_DRIVE:
    case MAVLINK_MSG_ID_UGV_CONFIG_SAFETY:
        g_gcs_sys = msg->sysid; g_gcs_comp = msg->compid;
        bloque(u, msg);
        return 1;
    case MAVLINK_MSG_ID_COMMAND_LONG: {
        mavlink_command_long_t c;
        mavlink_message_t ack;
        uint32_t id;
        mavlink_msg_command_long_decode(msg, &c);
        if (c.command != MAV_CMD_REQUEST_MESSAGE) return 0;
        id = (uint32_t)(c.param1 + 0.5f);
        if (id == MAVLINK_MSG_ID_UGV_CONFIG_GEOMETRY || id == MAVLINK_MSG_ID_UGV_CONFIG_STEERING ||
            id == MAVLINK_MSG_ID_UGV_CONFIG_DRIVE    || id == MAVLINK_MSG_ID_UGV_CONFIG_SAFETY) {
            g_gcs_sys = msg->sysid; g_gcs_comp = msg->compid;
            enviar_bloque(u, id, CFG_INFORME);
        } else if (id == MAVLINK_MSG_ID_GRIFO_GAIN_LOCK_STATUS) {
            actualizar_crc(u);
            enviar_bloqueo(u);
        } else {
            return 0;                                    /* otros mensajes: la FSM contesta */
        }
        mavlink_msg_command_ack_pack(UGV_SYSID, UGV_COMPID, &ack, c.command, MAV_RESULT_ACCEPTED,
                                     0, 0, msg->sysid, msg->compid);
        (void)poner(&ack);
        return 1;
    }
    default:
        return 0;
    }
}

void cfg_tick(EstadoUgv *u)
{
    int k;
    for (k = 0; k < 2 && g_lista_sig < N_PARAM; k++) {   /* 2 por tick: no satura la cola ni el XBee */
        if (enviar_param(u, g_lista_sig) != 0) break;     /* cola llena: se reintenta en el siguiente tick */
        g_lista_sig++;
    }
    if (g_lista_sig >= N_PARAM) g_lista_sig = 0xFFFFu;
}

