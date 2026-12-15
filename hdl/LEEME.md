# hdl/ · Código VHDL / Verilog de la PL

Un archivo por módulo, por ejemplo:

- `encoder_cuadratura.vhd`: FSM de los encoders R y L (contador ×4 de 32 bits, copia en cada tick).
- `pwm_motores.vhd`: PWM a 20 kHz para el MDD10A (PWM + DIR por canal).
- `pwm_servo.vhd`: pulso de 50 Hz y 1000–2000 µs para el servo, desde un registro del PS.
- `lector_rc.vhd`: medida del ancho de pulso de CH1–CH6 de la R7008SB.
- **`ticks_grifo.vhd`** (hecho y simulado): base de tiempo a 100 Hz y 8 canales de interrupción
  (100, 50, 10, 5 y 1 Hz por defecto) con periodo y fase programables. Driver en `sdk/src/ticks_grifo.c`.

Los testbench van en `hdl/tb/`.

## Simular sin Vivado (GHDL)

    ghdl -a --std=93c ticks_grifo.vhd tb/tb_ticks_grifo.vhd
    ghdl -e --std=93c tb_ticks_grifo
    ghdl -r --std=93c tb_ticks_grifo

Debe terminar con `RESULTADO: TODO CORRECTO`. En Vivado: añade los dos archivos, marca el testbench
como *Simulation Source* y pulsa *Run Simulation*.

## Añadir ticks_grifo al block design (Vivado 2014.4)

Vivado 2014.4 no tiene *Add Module* en el block design: un bloque propio con AXI se mete
**empaquetándolo como IP** una vez.

1. *Tools → Create and Package IP…* → *Package a specified directory* → elige una carpeta
   que contenga solo `ticks_grifo.vhd` (por ejemplo `ip/ticks_grifo/`, copiando el archivo allí).
2. En el *IP Packager*, pestaña *Ports and Interfaces*: Vivado reconoce solo `s_axi` como
   AXI4-Lite y `s_axi_aclk` / `s_axi_aresetn` como reloj y reset (por eso se llaman así).
   Si `irq` o `irq1` no salen como interrupción: clic derecho en el puerto → *Add Bus Interface…* →
   tipo `interrupt`, en *Port Mapping* asocia `INTERRUPT` con el puerto y en *Parameters*
   pon `SENSITIVITY` = `LEVEL_HIGH` (las dos son de nivel alto).
3. Pestaña *Addressing and Memory*: si está vacía, *IP Addressing and Memory Wizard* → `s_axi`, rango 4K.
4. *Review and Package → Package IP*.
5. En tu proyecto: *Project Settings → IP → Repository Manager* → añade la carpeta `ip/` del repositorio.
6. En el block design: *Add IP* → `ticks_grifo` → *Run Connection Automation* (bus `M_AXI_GP0`, reloj y reset).
7. Interrupciones (esquema AMP de tu ASM_TEST1):
   - `irq` (CPU0) → entrada 0 de `xlconcat_0` → `IRQ_F2P` del PS (ID 61 en el GIC).
     En el PS: *Interrupts → Fabric Interrupts → PL-PS Interrupt Ports → IRQ_F2P*.
   - `irq1` (CPU1) → entrada 0 de `xlconcat_1` → `intr` del **AXI INTC** → su salida `irq` →
     **`Core1_nIRQ`** del PS (*PL-PS Interrupt Ports → Core1_nIRQ*).
   - Qué canal va a cada CPU lo decide el software (registros `IRQ_EN` e `IRQ_EN1`).
8. `tick_o` → la entrada de latch de los encoders.
9. *Address Editor*: anota la dirección (por ejemplo `0x43C0_0000`). Al exportar al SDK,
   `xparameters.h` la trae como `XPAR_TICKS_GRIFO_0_BASEADDR` (el driver la usa sola).

Si cambias el VHDL: en el IP Packager, *Re-Package IP*, y en el proyecto *Report IP Status → Upgrade Selected*.
