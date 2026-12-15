# hdl/ · Código VHDL / Verilog de la PL

Un archivo por módulo, por ejemplo:

- `encoder_cuadratura.vhd`: FSM de los encoders R y L (contador ×4 de 32 bits, copia en cada tick).
- `pwm_motores.vhd`: PWM a 20 kHz para el MDD10A (PWM + DIR por canal).
- `pwm_servo.vhd`: pulso de 50 Hz y 1000–2000 µs para el servo, desde un registro del PS.
- `lector_rc.vhd`: medida del ancho de pulso de CH1–CH6 de la R7008SB.
- **`ticks_grifo.vhd`** (hecho y simulado): base de tiempo a 100 Hz y 8 canales de interrupción
  (100, 50, 10, 5 y 1 Hz por defecto) con periodo y fase programables. Driver en `vitis/src/ticks_grifo.c`.

Los testbench van en `hdl/tb/`.

## Simular sin Vivado (GHDL)

    ghdl -a --std=93c ticks_grifo.vhd tb/tb_ticks_grifo.vhd
    ghdl -e --std=93c tb_ticks_grifo
    ghdl -r --std=93c tb_ticks_grifo

Debe terminar con `RESULTADO: TODO CORRECTO`. En Vivado: añade los dos archivos, marca el testbench
como *Simulation Source* y pulsa *Run Simulation*.

## Añadir ticks_grifo al block design

1. *Add Sources* → `ticks_grifo.vhd`.
2. En el block design: clic derecho → *Add Module…* → `ticks_grifo`.
3. *Run Connection Automation*: conecta `s_axi` al bus del PS (M_AXI_GP0), el reloj y el reset.
4. `irq` → una entrada del `xlconcat` → `IRQ_F2P` del PS (activa *Fabric Interrupts* en el PS).
   IRQ_F2P[0] es el ID 61 en el GIC.
5. `tick_o` → la entrada de latch de los encoders.
6. En el *Address Editor*, anota la dirección (por ejemplo `0x43C0_0000`) y ponla en `TG_BASE`.
