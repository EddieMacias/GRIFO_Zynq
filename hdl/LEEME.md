# hdl/ · Código VHDL / Verilog de la PL

Un archivo por módulo, por ejemplo:

- `encoder_cuadratura.vhd`: FSM de los encoders R y L (contador ×4 de 32 bits, copia en cada tick).
- `pwm_motores.vhd`: PWM a 20 kHz para el MDD10A (PWM + DIR por canal).
- `pwm_servo.vhd`: pulso de 50 Hz y 1000–2000 µs para el servo, desde un registro del PS.
- `lector_rc.vhd`: medida del ancho de pulso de CH1–CH6 de la R7008SB.

Las interrupciones periódicas **no van en VHDL propio**: son IP **`fit_timer`** de Xilinx, uno por
CPU y ritmo, como en tu ASM_TEST1 (ver abajo). `alternativas/` guarda `ticks_grifo.vhd`, un bloque
propio con fases programables que probé en simulación; ya no se usa.

Los testbench van en `hdl/tb/`.

## Timers de cada CPU: `fit_timer` (Vivado 2014.4)

Un **Fixed Interval Timer** (*Add IP* → «Fixed Interval Timer», `fit_timer` v2.0) es un contador
que, al desbordarse cada `C_NO_CLOCKS` ciclos, da un pulso de un ciclo en su salida `Interrupt`.
No tiene registros ni bus AXI: no hay que configurarlo ni limpiarlo desde C.

**1. Reloj de 1 MHz para los FIT** (igual que ASM_TEST1). En el PS:
*Clock Configuration → PL Fabric Clocks* → activa **FCLK_CLK1 = 1 MHz**. Añade un
**Processor System Reset** con `slowest_sync_clk` = FCLK_CLK1 y `ext_reset_in` = `FCLK_RESET0_N`.

**2. Seis `fit_timer`**, todos con `Clk` = FCLK_CLK1, `Rst` = `peripheral_aresetn` de ese reset,
*External Reset Active High* = 0 y *Inaccuracy* = 0:

| Instancia | Number of Clocks (`C_NO_CLOCKS`) | Ritmo | `Interrupt` va a |
|---|---|---|---|
| `fit_cpu0_100hz` | 10 000 | 100 Hz | `xlconcat_0` In0 → GIC ID 61 (y latch de los encoders) |
| `fit_cpu0_50hz` | 20 000 | 50 Hz | `xlconcat_0` In1 → GIC ID 62 |
| `fit_cpu0_10hz` | 100 000 | 10 Hz | `xlconcat_0` In2 → GIC ID 63 |
| `fit_cpu1_100hz` | 10 000 | 100 Hz | `xlconcat_1` In0 → `axi_intc_0` bit 0 |
| `fit_cpu1_5hz` | 200 000 | 5 Hz | `xlconcat_1` In1 → `axi_intc_0` bit 1 |
| `fit_cpu1_1hz` | 1 000 000 | 1 Hz | `xlconcat_1` In2 → `axi_intc_0` bit 2 |

Fórmula: `C_NO_CLOCKS` = 1 000 000 / ritmo (con FCLK_CLK1 = 1 MHz). Si en vez de 1 MHz usas los
100 MHz de FCLK_CLK0, multiplica por 100. Si Vivado no acepta 1 000 000 en el de 1 Hz, deja ese FIT
a 10 Hz y cuenta 10 en la ISR.

**3. Controladores de interrupción:**
- **CPU0 · GIC:** `xlconcat_0` con **6 entradas**: los 3 FIT de la CPU0 [0–2], UART GPS [3],
  UART IMU [4], UART F9P [5] (futuro). Su salida → `IRQ_F2P` del PS
  (*Interrupts → Fabric Interrupts → PL-PS Interrupt Ports → IRQ_F2P*). IDs 61–66.
  En C se configuran como **flanco de subida** (`0x3`), igual que tu ARM0 de ASM_TEST1.
- **CPU1 · AXI INTC:** `axi_intc_0` con *Number of Interrupt Inputs* = **6**, entradas por
  `xlconcat_1`: los 3 FIT de la CPU1 [0–2], UART XBee [3], UART RPi4 [4], UART BAT [5].
  Deja el tipo de cada entrada en **Auto**: Vivado lo toma de cada IP (FIT y UART Lite son de
  flanco de subida). Su salida `irq` → **`Core1_nIRQ`** del PS. En C, `XIntc_Start(XIN_REAL_MODE)`.

**4. Latch de los encoders:** el pulso de `fit_cpu0_100hz` (1 µs, dominio de 1 MHz) entra al bloque
de encoders, que corre a 100 MHz: pásalo por **2 flip-flops** y detecta el flanco de subida antes de
copiar los contadores.

**Por qué van en fase:** los seis FIT usan el mismo reloj y salen del mismo reset, así que el 100 Hz
de la CPU0 y el de la CPU1 caen en el mismo instante, y los de 5 y 1 Hz coinciden con un 100 Hz.

**La hora** (para marcar los datos y los timeouts) no sale de los FIT: es el **Global Timer** del PS,
común a las dos CPU (`sdk/src/comun/reloj.h`, en ticks de 10 ms).

## Simular sin Vivado (GHDL) · `ticks_grifo` (alternativa, sin uso)

    cd alternativas
    ghdl -a --std=93c ticks_grifo.vhd tb_ticks_grifo.vhd
    ghdl -e --std=93c tb_ticks_grifo
    ghdl -r --std=93c tb_ticks_grifo

Debe terminar con `RESULTADO: TODO CORRECTO`. En Vivado: añade los dos archivos, marca el testbench
como *Simulation Source* y pulsa *Run Simulation*.

## Empaquetar un bloque propio con AXI como IP (ejemplo: ticks_grifo)

Vivado 2014.4 no tiene *Add Module* en el block design: un bloque propio con AXI se mete
**empaquetándolo como IP** una vez.

1. *Tools → Create and Package IP…* → *Package a specified directory* → elige una carpeta
   que contenga solo el `.vhd` del bloque (por ejemplo `ip/encoders/`).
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
