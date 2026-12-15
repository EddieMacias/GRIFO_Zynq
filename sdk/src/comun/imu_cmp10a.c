/* imu_cmp10a.c · ver imu_cmp10a.h (C89) */
#include <string.h>
#include "imu_cmp10a.h"

#define K_ACC_MG   (16000.0f / 32768.0f)      /* mg por cuenta */
#define K_GIRO     (2000.0f / 32768.0f)       /* °/s por cuenta */
#define K_ANG      (180.0f / 32768.0f)        /* ° por cuenta */

static int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

void imu_iniciar(ImuRx *r)
{
    memset(r, 0, sizeof(*r));
}

/* Procesa una trama de 11 bytes con checksum ya comprobado. */
static int trama(ImuRx *r)
{
    const uint8_t *d = &r->buf[2];

    switch (r->buf[1]) {
    case 0x51:                                  /* empieza un conjunto */
        r->tick_conj = r->tick_trama;
        r->t_ax = (int16_t)(le16(d)     * K_ACC_MG);
        r->t_ay = (int16_t)(le16(d + 2) * K_ACC_MG);
        r->t_az = (int16_t)(le16(d + 4) * K_ACC_MG);
        r->t_temp = le16(d + 6);
        r->tiene = 1u;
        return 0;
    case 0x52:
        r->t_p = IMU_SIGNO_P * le16(d)     * K_GIRO;
        r->t_q = IMU_SIGNO_Q * le16(d + 2) * K_GIRO;
        r->t_r = IMU_SIGNO_R * le16(d + 4) * K_GIRO;
        r->tiene |= 2u;
        return 0;
    case 0x53:                                  /* cierra el conjunto */
        if (r->tiene != 3u) {                   /* faltó la 0x51 o la 0x52 */
            r->tiene = 0;
            return 0;
        }
        r->roll  = IMU_SIGNO_ROLL  * le16(d)     * K_ANG;
        r->pitch = IMU_SIGNO_PITCH * le16(d + 2) * K_ANG;
        r->yaw   = IMU_SIGNO_YAW   * le16(d + 4) * K_ANG;
        r->p_dps = r->t_p; r->q_dps = r->t_q; r->r_dps = r->t_r;
        r->ax_mg = r->t_ax; r->ay_mg = r->t_ay; r->az_mg = r->t_az;
        r->temp_cc = r->t_temp;
        r->tick = r->tick_conj;
        r->tiene = 0;
        r->medidas++;
        r->nueva = 1;
        return 1;
    case 0x54:
        r->mag[0] = le16(d); r->mag[1] = le16(d + 2); r->mag[2] = le16(d + 4);
        return 0;
    default:                                    /* otros tipos (0x50, 0x56, 0x59…): se ignoran */
        return 0;
    }
}

int imu_byte(ImuRx *r, uint8_t b, uint32_t tick)
{
    uint8_t suma, i;

    if (r->n == 0) {
        if (b != 0x55) return 0;                /* esperando cabecera */
        r->tick_trama = tick;
    }
    r->buf[r->n++] = b;
    if (r->n < IMU_TRAMA_LEN) return 0;

    suma = 0;
    for (i = 0; i < IMU_TRAMA_LEN - 1u; i++) suma = (uint8_t)(suma + r->buf[i]);
    if (suma == r->buf[IMU_TRAMA_LEN - 1u]) {
        r->n = 0;
        r->tramas_ok++;
        return trama(r);
    }

    /* Checksum mal: contar y volver a sincronizar buscando otro 0x55 dentro de lo recibido. */
    r->tramas_err++;
    r->tiene = 0;
    for (i = 1; i < IMU_TRAMA_LEN; i++) {
        if (r->buf[i] == 0x55) {
            uint8_t k, m = (uint8_t)(IMU_TRAMA_LEN - i);
            for (k = 0; k < m; k++) r->buf[k] = r->buf[i + k];
            r->n = m;
            r->tick_trama = tick;               /* aproximado: llegó hace menos de 1 ms */
            return 0;
        }
    }
    r->n = 0;
    return 0;
}

void imu_cmd_escribir(uint8_t cmd[5], uint8_t reg, uint16_t valor)
{
    cmd[0] = 0xFF; cmd[1] = 0xAA; cmd[2] = reg;
    cmd[3] = (uint8_t)(valor & 0xFFu);
    cmd[4] = (uint8_t)(valor >> 8);
}

void imu_cmd_desbloquear(uint8_t cmd[5]) { imu_cmd_escribir(cmd, 0x69u, 0xB588u); }
void imu_cmd_guardar(uint8_t cmd[5])     { imu_cmd_escribir(cmd, 0x00u, 0x0000u); }
