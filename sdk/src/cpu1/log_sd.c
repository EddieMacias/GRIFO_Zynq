/* =============================================================================
 * log_sd.c · CPU1: log de la micro SD en tramas $GU (ICD 4.12)
 * Sin printf de coma flotante: los números se escriben con un formateador propio
 * (más rápido y sin la newlib completa en la CPU1).
 * ============================================================================= */
#include <string.h>
#include "log_sd.h"

#ifdef LOG_SD_PC
#include <stdio.h>
static FILE *g_f;
#else
#include "ff.h"                   /* xilffs (FatFs) del BSP de la CPU1 */
static FATFS g_fs;
static FIL   g_fil;
#endif

/* ---------------- estado del log ---------------- */
static LogSdEstado g_est;
static char     g_buf[2u * LOG_SECTOR + LOG_LINEA_MAX];   /* se vacía al llegar a 512 B */
static uint32_t g_n;
static uint32_t g_tick;              /* tick de la última foto (para las asíncronas) */
static uint8_t  g_log_hz = 20u;
static uint8_t  g_hay_foto;

/* para detectar eventos y decidir ritmos */
static uint8_t  g_modo_ant, g_armado_ant, g_tuning;
static uint16_t g_wp_ant, g_test_ant;
static uint32_t g_epoca_ant, g_tick_ctl;
/* media de la IMU entre grabaciones */
static float    g_s[9];
static uint16_t g_n_imu;
/* última consigna de sintonización grabada */
static uint16_t g_ref_test;
static uint8_t  g_ref_lazo = 0xFFu, g_ref_hay;
static float    g_ref_val, g_ref_aux;

/* ---------------- salida al archivo ---------------- */
static void escribir(const char *p, uint32_t n)
{
    if (!g_est.abierto || n == 0u) return;
#ifdef LOG_SD_PC
    if (fwrite(p, 1, n, g_f) != n) g_est.errores_sd++;
#else
    {
        UINT hechos = 0;
        if (f_write(&g_fil, p, (UINT)n, &hechos) != FR_OK || hechos != n) g_est.errores_sd++;
    }
#endif
    g_est.bytes += n;
}

/* Escribe los sectores completos del búfer y deja el resto */
static void vaciar(int todo)
{
    uint32_t n = todo ? g_n : (g_n / LOG_SECTOR) * LOG_SECTOR;
    if (n == 0u) return;
    escribir(g_buf, n);
    memmove(g_buf, g_buf + n, g_n - n);
    g_n -= n;
}

void log_sd_sync(void)
{
    vaciar(1);
    if (!g_est.abierto) return;
#ifdef LOG_SD_PC
    fflush(g_f);
#else
    if (f_sync(&g_fil) != FR_OK) g_est.errores_sd++;
#endif
}

/* ---------------- formateo de una línea ---------------- */
typedef struct { char b[LOG_LINEA_MAX]; uint32_t n; } Linea;

uint8_t log_sd_checksum(const char *texto, uint32_t n)
{
    uint8_t x = 0;
    uint32_t i;
    for (i = 0; i < n; i++) x ^= (uint8_t)texto[i];
    return x;
}

static void l_car(Linea *l, char c) { if (l->n < LOG_LINEA_MAX - 6u) l->b[l->n++] = c; }

static void l_dig(Linea *l, uint32_t v)
{
    char t[10];
    int k = 0;
    do { t[k++] = (char)('0' + v % 10u); v /= 10u; } while (v && k < 10);
    while (k) l_car(l, t[--k]);
}

static void l_u32(Linea *l, uint32_t v) { l_car(l, ','); l_dig(l, v); }

static void l_i32(Linea *l, int32_t v)
{
    l_car(l, ',');
    if (v < 0) {
        l_car(l, '-');
        l_dig(l, (uint32_t)(-(v + 1)) + 1u);
    } else {
        l_dig(l, (uint32_t)v);
    }
}

/* Número con 'dec' decimales (0..7), redondeado */
static void l_fix(Linea *l, double v, int dec)
{
    static const double p10[] = {1, 10, 100, 1e3, 1e4, 1e5, 1e6, 1e7};
    uint64_t e, ent, fr, div;
    int neg = 0, i;
    char t[24];
    int k = 0;
    l_car(l, ',');
    if (v != v) { l_car(l, 'n'); l_car(l, 'a'); l_car(l, 'n'); return; }   /* NaN */
    if (v < 0) { neg = 1; v = -v; }
    if (v > 9e11) v = 9e11;
    e = (uint64_t)(v * p10[dec] + 0.5);
    div = (uint64_t)p10[dec];
    ent = e / div;
    fr = e % div;
    if (neg && e != 0u) l_car(l, '-');
    do { t[k++] = (char)('0' + ent % 10u); ent /= 10u; } while (ent && k < 20);
    while (k) l_car(l, t[--k]);
    if (dec > 0) {
        l_car(l, '.');
        for (i = dec - 1; i >= 0; i--) { t[i] = (char)('0' + fr % 10u); fr /= 10u; }
        for (i = 0; i < dec; i++) l_car(l, t[i]);
    }
}

static void l_hex(Linea *l, uint32_t v, int cifras)
{
    static const char h[] = "0123456789ABCDEF";
    int i;
    l_car(l, ',');
    l_car(l, '0');
    l_car(l, 'x');
    for (i = cifras - 1; i >= 0; i--) l_car(l, h[(v >> (4 * i)) & 0xFu]);
}

/* Texto ASCII sin comas, '*', '$' ni saltos (lo demás se cambia por '_'), hasta 40 caracteres */
static void l_txt(Linea *l, const char *s)
{
    int k = 0;
    l_car(l, ',');
    for (; s && *s && k < 40; s++, k++) {
        char c = *s;
        if ((unsigned char)c < 32u || (unsigned char)c > 126u || c == ',' || c == '*' || c == '$') c = '_';
        l_car(l, c);
    }
}

static void l_ini(Linea *l, const char *etiqueta, uint32_t tick)
{
    l->n = 0;
    l_car(l, '$');
    while (*etiqueta) l_car(l, *etiqueta++);
    l_u32(l, tick);
}

/* Cierra la línea (*hh CRLF) y la pasa al búfer; vacía los sectores completos */
static void l_fin(Linea *l)
{
    static const char h[] = "0123456789ABCDEF";
    uint8_t x = log_sd_checksum(l->b + 1, l->n - 1u);
    l->b[l->n++] = '*';
    l->b[l->n++] = h[x >> 4];
    l->b[l->n++] = h[x & 0xFu];
    l->b[l->n++] = '\r';
    l->b[l->n++] = '\n';
    if (g_n + l->n > sizeof(g_buf)) vaciar(1);
    memcpy(g_buf + g_n, l->b, l->n);
    g_n += l->n;
    g_est.tramas++;
    if (g_n >= LOG_SECTOR) vaciar(0);
}

/* ---------------- apertura ---------------- */
static void nombre_archivo(char *s, uint16_t n)
{
    memcpy(s, "LOG_0000.TXT", 13);
    s[4] = (char)('0' + n / 1000u % 10u);
    s[5] = (char)('0' + n / 100u % 10u);
    s[6] = (char)('0' + n / 10u % 10u);
    s[7] = (char)('0' + n % 10u);
}

int log_sd_abrir(const char *fw, const char *vehiculo, uint8_t log_hz, uint32_t tick)
{
    char nombre[16];
    uint16_t n;
    Linea l;

    memset(&g_est, 0, sizeof(g_est));
    g_n = 0;
    g_tick = tick;
    log_sd_set_hz(log_hz);
#ifdef LOG_SD_PC
    for (n = 0; n < 10000u; n++) {
        FILE *p;
        nombre_archivo(nombre, n);
        p = fopen(nombre, "rb");
        if (!p) break;
        fclose(p);
    }
    g_f = fopen(nombre, "wb");
    if (!g_f) return -1;
#else
    if (f_mount(&g_fs, "0:/", 1) != FR_OK) return -1;
    for (n = 0; n < 10000u; n++) {           /* primer LOG_nnnn.TXT libre */
        FILINFO fi;
        nombre_archivo(nombre, n);
        if (f_stat(nombre, &fi) != FR_OK) break;
    }
    if (f_open(&g_fil, nombre, FA_CREATE_NEW | FA_WRITE) != FR_OK) return -2;
#endif
    g_est.abierto = 1;
    g_est.numero = n;
    l_ini(&l, "GUHDR", g_tick);
    l_txt(&l, fw);
    l_u32(&l, g_log_hz);
    l_txt(&l, vehiculo);
    l_fin(&l);
    log_sd_evento(LOG_EVT_ARRANQUE, "Arranque");
    log_sd_sync();
    return 0;
}

void log_sd_set_hz(uint8_t log_hz)
{
    g_log_hz = (log_hz == 10u || log_hz == 50u || log_hz == 100u) ? log_hz : 20u;
}

const LogSdEstado *log_sd_estado(void) { return &g_est; }

/* ---------------- asíncronas ---------------- */
void log_sd_evento(uint8_t codigo, const char *texto)
{
    Linea l;
    l_ini(&l, "GUEVT", g_tick);
    l_u32(&l, codigo);
    l_txt(&l, texto);
    l_fin(&l);
}

void log_sd_par(const char *nombre, float valor, uint8_t resultado)
{
    Linea l;
    char n[17];
    int k;
    strncpy(n, nombre, 16);            /* param_id de MAVLink: hasta 16 caracteres, sin el 0 final si los ocupa todos */
    n[16] = '\0';
    for (k = 15; k >= 0 && (n[k] == ' ' || n[k] == '\0'); k--) n[k] = '\0';   /* sin relleno al final */
    l_ini(&l, "GUPAR", g_tick);
    l_txt(&l, n);
    l_fix(&l, valor, 4);
    l_u32(&l, resultado);
    l_fin(&l);
}

void log_sd_cmd(uint16_t comando, float p1, float p2, uint8_t resultado)
{
    Linea l;
    l_ini(&l, "GUCMD", g_tick);
    l_u32(&l, comando);
    l_fix(&l, p1, 2);
    l_fix(&l, p2, 2);
    l_u32(&l, resultado);
    l_fin(&l);
}

/* CRC-32 (IEEE) de lat, lon y radio de cada ítem: identifica la misión en el log */
static uint32_t crc_mision(const Mision *m)
{
    uint32_t c = 0xFFFFFFFFu, i;
    int b, k;
    for (i = 0; i < m->n && i < UGV_MAX_WP; i++) {
        const uint8_t *p = (const uint8_t *)&m->wp[i];
        for (k = 0; k < (int)sizeof(Waypoint); k++) {
            c ^= p[k];
            for (b = 0; b < 8; b++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
        }
    }
    return ~c;
}

void log_sd_mision(const Mision *m, uint8_t resultado)
{
    Linea l;
    uint16_t i;
    l_ini(&l, "GUMIS", g_tick);
    l_u32(&l, m->n);
    l_hex(&l, crc_mision(m), 8);
    l_u32(&l, resultado);
    l_fin(&l);
    for (i = 0; i < m->n && i < UGV_MAX_WP; i++) {
        l_ini(&l, "GUWPT", g_tick);
        l_u32(&l, i);
        l_fix(&l, m->wp[i].lat_e7 / 1e7, 7);
        l_fix(&l, m->wp[i].lon_e7 / 1e7, 7);
        l_fix(&l, m->wp[i].radio_llegada_m, 1);
        l_fin(&l);
    }
}

void log_sd_ref(uint16_t test_id, uint16_t seq, uint8_t lazo, float referencia, float aux)
{
    Linea l;
    /* La consigna se repite a 5 Hz: solo se graba cuando cambia */
    if (g_ref_hay && test_id == g_ref_test && lazo == g_ref_lazo && referencia == g_ref_val && aux == g_ref_aux)
        return;
    g_ref_hay = 1; g_ref_test = test_id; g_ref_lazo = lazo; g_ref_val = referencia; g_ref_aux = aux;
    l_ini(&l, "GUREF", g_tick);
    l_u32(&l, test_id);
    l_u32(&l, seq);
    l_u32(&l, lazo);
    l_fix(&l, referencia, 3);
    l_fix(&l, aux, 2);
    l_fin(&l);
}

/* ---------------- periódicas ---------------- */
static const char *nombre_modo(uint8_t m)
{
    static const char *n[] = {"MANUAL", "HOLD", "AUTO", "RTL", "TUNING"};
    return m < 5u ? n[m] : "?";
}

static void eventos_del_estado(const EstadoUgv *e)
{
    char t[24];
    uint32_t k = 0;
    const char *a, *b;
    if (e->estado.modo != g_modo_ant) {
        a = nombre_modo(g_modo_ant); b = nombre_modo(e->estado.modo);
        while (*a && k < 10u) t[k++] = *a++;
        t[k++] = '>';
        while (*b && k < 21u) t[k++] = *b++;
        t[k] = '\0';
        log_sd_evento(LOG_EVT_MODO, t);
        if (e->estado.modo == 2u) log_sd_evento(LOG_EVT_INICIO_MISION, "Inicio de mision");
    }
    if (e->estado.armado != g_armado_ant) {
        log_sd_evento(e->estado.armado ? LOG_EVT_ARMADO : LOG_EVT_DESARMADO, e->estado.armado ? "Armado" : "Desarmado");
        if (!e->estado.armado) log_sd_sync();          /* al desarmar, todo a la SD */
    }
    if (e->estado.modo == 2u && e->guiado.wp_actual != g_wp_ant && g_wp_ant != 0u) {
        uint16_t w = g_wp_ant;
        memcpy(t, "WP", 2); k = 2;
        if (w >= 100u) t[k++] = (char)('0' + w / 100u % 10u);
        if (w >= 10u)  t[k++] = (char)('0' + w / 10u % 10u);
        t[k++] = (char)('0' + w % 10u);
        memcpy(t + k, " alcanzado", 11);
        log_sd_evento(LOG_EVT_WP, t);
    }
    if (e->estado.test_id != g_test_ant) {
        if (g_test_ant) log_sd_evento(LOG_EVT_FIN_PRUEBA, "Fin de prueba");
        if (e->estado.test_id) log_sd_evento(LOG_EVT_INICIO_PRUEBA, "Inicio de prueba");
    }
}

void log_sd_tick(const EstadoUgv *e, const Enlace *enl)
{
    Linea l;
    uint32_t paso;
    uint8_t tuning;
    int i;
    float imu[9];

    g_tick = e->estado.tick;
    if (!g_hay_foto) {                  /* primera foto: no hay "antes" con que comparar */
        g_hay_foto = 1;
        g_modo_ant = e->estado.modo; g_armado_ant = e->estado.armado;
        g_wp_ant = e->guiado.wp_actual; g_test_ant = e->estado.test_id;
        g_tick_ctl = g_tick - 1000u;
    }
    eventos_del_estado(e);

    /* Ritmo: LOG_HZ, o 100 Hz mientras dura una prueba de sintonización */
    tuning = (uint8_t)(e->estado.modo == 4u);
    if (tuning != g_tuning) {
        log_sd_evento(tuning ? LOG_EVT_LOG_100HZ : LOG_EVT_LOG_NORMAL, tuning ? "Log a 100 Hz" : "Log a LOG_HZ");
        g_tuning = tuning;
    }
    paso = tuning ? 1u : 100u / g_log_hz;

    imu[0] = e->imu.yaw;   imu[1] = e->imu.pitch; imu[2] = e->imu.roll;
    imu[3] = e->imu.p_dps; imu[4] = e->imu.q_dps; imu[5] = e->imu.r_dps;
    imu[6] = (float)e->imu.ax_mg; imu[7] = (float)e->imu.ay_mg; imu[8] = (float)e->imu.az_mg;
    for (i = 0; i < 9; i++) g_s[i] += imu[i];
    g_n_imu++;

    if (g_tick - g_tick_ctl >= paso) {
        g_tick_ctl = g_tick;
        l_ini(&l, "GUCTL", g_tick);
        l_u32(&l, e->estado.modo);
        l_u32(&l, e->guiado.fuente_ref);
        l_u32(&l, e->estado.test_id);
        l_fix(&l, e->guiado.guiado_vel_ref_out, 3);
        l_fix(&l, e->motores.v, 3);
        l_fix(&l, e->guiado.guiado_heading_ref_out, 1);
        l_fix(&l, e->fusion.rumbo_fusionado, 1);
        l_fix(&l, e->guiado.guiado_r_ref_out, 1);
        l_fix(&l, e->imu.r_dps, 1);
        l_fix(&l, e->control.delta_ref, 1);
        l_u32(&l, e->control.control_heading_pwm_out);
        l_fin(&l);

        l_ini(&l, "GURUE", g_tick);
        l_fix(&l, e->guiado.guiado_ruedaR_ref_out, 2);
        l_fix(&l, e->motores.wr, 2);
        l_fix(&l, e->guiado.guiado_ruedaL_ref_out, 2);
        l_fix(&l, e->motores.wl, 2);
        l_fix(&l, e->control.control_ruedaR_pwm_out, 1);
        l_fix(&l, e->control.control_ruedaL_pwm_out, 1);
        l_i32(&l, e->motores.cuentas_r);
        l_i32(&l, e->motores.cuentas_l);
        l_fin(&l);

        /* IMU: media desde la última grabación (el yaw del módulo no se promedia: puede cruzar 0/360) */
        l_ini(&l, "GUIMU", g_tick);
        l_fix(&l, e->imu.yaw, 2);
        for (i = 1; i < 6; i++) l_fix(&l, g_s[i] / g_n_imu, 2);
        for (i = 6; i < 9; i++) l_i32(&l, (int32_t)(g_s[i] / g_n_imu + (g_s[i] >= 0 ? 0.5f : -0.5f)));
        l_fin(&l);
        for (i = 0; i < 9; i++) g_s[i] = 0;
        g_n_imu = 0;
    }

    if (g_tick % 10u == 0u) {
        l_ini(&l, "GUNAV", g_tick);
        l_u32(&l, e->guiado.wp_actual);
        l_fix(&l, e->guiado.dist_wp_m, 2);
        l_fix(&l, e->guiado.rumbo_wp_deg, 1);
        l_fix(&l, e->guiado.xte_m, 2);
        l_fix(&l, e->fusion.rumbo_fusionado, 1);
        l_fix(&l, e->fusion.sesgo_gyro_dps, 3);
        l_u32(&l, e->fusion.rumbo_valido);
        l_fin(&l);

        l_ini(&l, "GURCI", g_tick);
        l_u32(&l, e->rc.pwm_ch[0]);
        l_u32(&l, e->rc.pwm_ch[2]);
        l_u32(&l, e->rc.pwm_ch[4]);
        l_u32(&l, e->rc.pwm_ch[5]);
        l_u32(&l, e->rc.modo_pedido);
        l_i32(&l, e->rc.sentido);
        l_u32(&l, e->rc.radio_perdida);
        l_fin(&l);
    }

    if (e->gps.tick_epoca != g_epoca_ant && e->gps.tick_epoca != 0u) {
        g_epoca_ant = e->gps.tick_epoca;
        l_ini(&l, "GUGPS", g_tick);
        l_car(&l, ',');                                     /* utc hhmmss.ss */
        l_car(&l, (char)('0' + e->gps.hora_gps / 10u)); l_car(&l, (char)('0' + e->gps.hora_gps % 10u));
        l_car(&l, (char)('0' + e->gps.min_gps / 10u));  l_car(&l, (char)('0' + e->gps.min_gps % 10u));
        {
            Linea s;                                        /* segundos con 2 decimales y cero delante */
            s.n = 0;
            l_fix(&s, e->gps.seg_gps, 2);
            if (e->gps.seg_gps < 10.0f) l_car(&l, '0');
            for (i = 1; i < (int)s.n; i++) l_car(&l, s.b[i]);
        }
        l_fix(&l, e->gps.latitude_e7 / 1e7, 7);
        l_fix(&l, e->gps.longitude_e7 / 1e7, 7);
        l_fix(&l, e->gps.altitude_m, 2);
        l_fix(&l, e->gps.vel_suelo_ms, 2);
        l_fix(&l, e->gps.cog_deg, 1);
        l_u32(&l, e->gps.satelites);
        l_u32(&l, e->gps.gps_fix);
        l_fix(&l, e->gps.h_acc_m, 2);
        l_fin(&l);
    }

    if (g_tick % 100u == 0u) {
        l_ini(&l, "GUBAT", g_tick);
        l_u32(&l, e->bateria.v_filtrada_mv ? e->bateria.v_filtrada_mv : e->bateria.v_mv);
        l_i32(&l, e->bateria.i_ca < 0 ? -1 : (int32_t)e->bateria.i_ca * 10);
        l_u32(&l, (uint32_t)(e->bateria.consumido_mah + 0.5f));
        l_i32(&l, e->bateria.restante_pct);
        l_u32(&l, e->bateria.celdas);
        l_u32(&l, e->bateria.estado);
        l_fin(&l);

        l_ini(&l, "GUSYS", g_tick);
        l_hex(&l, e->salud.sensor_status, 4);
        l_u32(&l, e->estado.armado);
        l_u32(&l, e->estado.bloqueo_ganancias);
        l_u32(&l, enl->rx_paquetes);
        l_u32(&l, enl->rx_perdidos);
        l_u32(&l, enl->rx_errores_crc);
        l_u32(&l, enl->uart_desbordes);
        l_fin(&l);
        log_sd_sync();                                      /* cada segundo */
    }

    g_modo_ant = e->estado.modo;
    g_armado_ant = e->estado.armado;
    g_wp_ant = e->guiado.wp_actual;
    g_test_ant = e->estado.test_id;
}
