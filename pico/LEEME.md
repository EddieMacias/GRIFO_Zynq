# Raspberry Pi Pico · medida de batería (ICD 10.7)

`main.py` (MicroPython) lee el **INA226** por I²C, filtra (mediana de 5 + media de 32),
integra los mAh y envía a la Zynq la trama `$BAT` a **10 Hz** por la UART0 (GP0, 115200).

1. Instala MicroPython en la Pico (arrastra el `.uf2` oficial manteniendo BOOTSEL).
2. Abre `main.py` con **Thonny** y guárdalo en la Pico como `main.py`.
3. Ajusta `R_SHUNT_OHM` al shunt que montes (**externo de 1,5–2 mΩ**; el R100 del módulo no sirve para los motores).
4. Comprueba la trama con un adaptador USB-serie antes de conectarla a la Zybo:
   `$BAT,12,11873,2350,418,0*4D`

En la Zynq la lee `sdk/src/comun/bateria_pico.c` (UART Lite · BAT, entrada 3 del AXI INTC de la CPU1).
**GND común** entre batería, INA226, Pico y Zybo. No probado en hardware.
