# =============================================================================
# main.py · Raspberry Pi Pico: INA226 -> trama $BAT por UART (ICD GRIFO 10.7)
# MicroPython. Cópialo a la Pico con Thonny como "main.py" (arranca solo).
#
#   INA226 SDA -> GP4   SCL -> GP5   (I2C0, 400 kHz, dirección 0x40)
#   Pico  GP0 (TX UART0) -> RX de la AXI UART Lite · BAT de la Zybo (115200)
#   GND común: batería, INA226, Pico y Zybo.
#
# Trama (10 Hz):  $BAT,<seq>,<mV>,<mA>,<mAh>,<estado>*hh\r\n
#   hh = XOR de los caracteres entre '$' y '*', en hexadecimal (como NMEA)
#   estado: 0 ok · 1 el INA226 no responde · 2 shunt saturado
# =============================================================================
from machine import I2C, UART, Pin
import time

R_SHUNT_OHM = 0.0015      # <-- shunt externo (1,5 mΩ = 75 mV / 50 A). ¡Mídelo y ajústalo!
DIR_INA     = 0x40
PERIODO_MS  = 100         # 10 Hz hacia la Zynq
N_MEDIA     = 32          # media móvil (32 muestras ≈ 0,3 s a ~110 Hz)

i2c  = I2C(0, sda=Pin(4), scl=Pin(5), freq=400_000)
uart = UART(0, baudrate=115200, tx=Pin(0), rx=Pin(1))
led  = Pin("LED", Pin.OUT)

def escribir(reg, valor):
    i2c.writeto_mem(DIR_INA, reg, bytes([valor >> 8, valor & 0xFF]))

def leer_s16(reg):
    b = i2c.readfrom_mem(DIR_INA, reg, 2)
    v = (b[0] << 8) | b[1]
    return v - 65536 if v & 0x8000 else v

def configurar():
    # CONFIG (0x00): promedio 4, conversión 1,1 ms en bus y shunt, modo continuo
    escribir(0x00, (0b001 << 9) | (0b100 << 6) | (0b100 << 3) | 0b111)

def mediana5(v):
    return sorted(v)[2]

def main():
    seq = 0; mah = 0.0; estado = 0
    buf_v = [0] * N_MEDIA; buf_i = [0] * N_MEDIA; k = 0
    ult_v = [0] * 5; ult_i = [0] * 5; j = 0
    t_ant = time.ticks_us(); t_envio = time.ticks_ms()
    try:
        configurar()
    except OSError:
        estado = 1
    while True:
        try:
            mv  = leer_s16(0x02) * 1.25                     # bus: 1,25 mV/LSB
            vsh = leer_s16(0x01) * 2.5e-6                   # shunt: 2,5 µV/LSB
            ma  = vsh / R_SHUNT_OHM * 1000.0
            estado = 2 if abs(vsh) > 0.0815 else 0
        except OSError:
            estado = 1; mv = 0; ma = 0
            time.sleep_ms(50)
            try: configurar()
            except OSError: pass
        # mAh: se integra con la corriente SIN filtrar (no pierde los picos)
        t = time.ticks_us(); dt = time.ticks_diff(t, t_ant) / 3.6e9; t_ant = t
        if estado == 0:
            mah += ma * dt
        # mediana de 5 (quita picos) + media móvil de 32
        ult_v[j] = mv; ult_i[j] = ma; j = (j + 1) % 5
        buf_v[k] = mediana5(ult_v); buf_i[k] = mediana5(ult_i); k = (k + 1) % N_MEDIA
        if time.ticks_diff(time.ticks_ms(), t_envio) >= PERIODO_MS:
            t_envio = time.ticks_ms()
            cuerpo = "BAT,%d,%d,%d,%d,%d" % (seq, sum(buf_v) // N_MEDIA,
                     int(sum(buf_i) / N_MEDIA), int(mah), estado)
            cs = 0
            for c in cuerpo: cs ^= ord(c)
            uart.write("$%s*%02X\r\n" % (cuerpo, cs))
            seq = (seq + 1) & 0xFFFF
            led.toggle()
        time.sleep_ms(8)                                     # ~110 lecturas/s

main()
