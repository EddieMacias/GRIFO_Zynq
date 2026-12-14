# hdl/ · Código VHDL / Verilog de la PL

Un archivo por módulo, por ejemplo:

- `encoder_cuadratura.vhd`: FSM de los encoders R y L (contador ×4 de 32 bits, copia en cada tick).
- `pwm_motores.vhd`: PWM a 20 kHz para el MDD10A (PWM + DIR por canal).
- `pwm_servo.vhd`: pulso de 50 Hz y 1000–2000 µs para el servo, desde un registro del PS.
- `lector_rc.vhd`: medida del ancho de pulso de CH1–CH6 de la R7008SB.
- `ticks_100hz.vhd`: contador de ticks a 100 Hz (base de tiempo del ICD).

Los testbench van en `hdl/tb/`.
