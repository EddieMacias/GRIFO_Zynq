# AMP: CPU0 control, CPU1 comunicaciones (Vivado / SDK 2014.4)

Los dos ARM de la Zynq corren **cada uno su programa bare-metal** y se hablan por una
**memoria compartida en la OCM** (`0xFFFF0000`, sin caché). Basado en la nota de aplicación
de Xilinx **XAPP1079** (AMP bare-metal en Zynq), que es de la época de 2014.4.

| Núcleo | Programa | Hace | Interrupciones |
|---|---|---|---|
| **CPU0 (ARM 1)** | `cpu0/main_cpu0.c` | Sensores, fusión, FSM de modo, guiado, PID, PWM. Despierta a la CPU1 | `ticks_grifo`, UART GPS, UART IMU |
| **CPU1 (ARM 2)** | `cpu1/main_cpu1.c` | MAVLink por el XBee, RPi4, log en la SD | SGI 1 (de la CPU0), UART XBee, UART RPi4 |

## Cómo se hablan (`comun/memoria_compartida.h`)

**Regla: cada dato lo escribe un solo núcleo.** Así no hace falta ningún cerrojo:

| Qué | Escribe | Lee | Cómo |
|---|---|---|---|
| **Despertar** (`ritmo_cnt[]`) | CPU0 | CPU1 | La CPU0 suma 1 al ritmo que tocó (100/50/10/5/1 Hz) y lanza la **SGI 1**. La CPU1 compara con lo último que vio: no pierde avisos y sabe si se saltó alguno |
| **Estado del UGV** (`EstadoUgv`, 100 Hz) | CPU0 | CPU1 | Contador de secuencia: impar mientras se escribe. La CPU1 repite la copia si cambió a mitad |
| **Log** (8 fotos) | CPU0 | CPU1 | Cola de un productor y un consumidor; si la SD va lenta, se cuentan las perdidas |
| **Subida** (PARAM_SET, misión, comandos) | CPU1 | CPU0 | Cola: la CPU1 mete el mensaje MAVLink ya validado; la CPU0 lo aplica |
| **Ecos** (PARAM_VALUE, COMMAND_ACK…) | CPU0 | CPU1 | Cola: la CPU0 prepara el mensaje; la CPU1 le pone cabecera y CRC y lo envía |
| **HEARTBEAT de GRIFO** (`hb_gcs_tick`) | CPU1 | CPU0 | La CPU0 pasa a HOLD si lleva 2 s sin cambiar (en AUTO o TUNING) |

Mapa de memoria:

| Zona | Uso |
|---|---|
| DDR `0x0010_0000` – `0x01FF_FFFF` | Programa de la CPU0 (31 MB) |
| DDR `0x0200_0000` – `0x03FF_FFFF` | Programa de la CPU1 (32 MB) |
| OCM `0xFFFF_0000` – `0xFFFF_BFFF` | Memoria compartida (`MemCompartida`, ~20 KB de 48 KB) |
| OCM `0xFFFF_C000` – `0xFFFF_FFFF` | **No tocar**: la Boot ROM tiene ahí a la CPU1 esperando (`0xFFFF_FFF0` = dirección de arranque) |

## Pasos en el SDK 2014.4

1. **Exportar el hardware** desde Vivado (*File → Export → Export Hardware*, con bitstream) y *Launch SDK*.
1b. **Repositorio AMP (XAPP1079):** si el BSP no acepta `-DUSE_AMP=1` o la CPU1 no arranca,
   añade tu carpeta `Repositorios AMP/sdk_repo` en *Xilinx Tools → Repositories → New…* y
   crea los BSP con ese *standalone* modificado. (Está en tu Drive, carpeta «Repositorios AMP».)
2. **BSP de la CPU0:** *File → New → Board Support Package* → procesador `ps7_cortexa9_0`, *standalone*.
3. **BSP de la CPU1:** otro BSP → procesador **`ps7_cortexa9_1`**. En *Board Support Package Settings →
   drivers → cpu_cortexa9 → extra_compiler_flags* añade **`-DUSE_AMP=1`** (no borres lo que ya hay).
   Así la CPU1 no reinicia la caché L2 ni el distribuidor del GIC.
4. **Aplicación de la CPU0:** *Application Project* → `ps7_cortexa9_0`, BSP del paso 2, *Empty Application*.
   Importa `cpu0/` y `comun/`. Añade las rutas `mavlink` y `mavlink/c` (ver `src/LEEME.md`).
5. **Aplicación de la CPU1:** igual con `ps7_cortexa9_1`, BSP del paso 3. Importa `cpu1/` y `comun/`.
6. **Linker scripts** (clic derecho en cada aplicación → *Generate Linker Script*):
   - CPU0: región `ps7_ddr_0` con base **`0x00100000`** y tamaño **`0x01F00000`**.
   - CPU1: región `ps7_ddr_0` con base **`0x02000000`** y tamaño **`0x02000000`**.
   La base de la CPU1 debe coincidir con `CPU1_INICIO` en `comun/amp_config.h`.
7. **Arrancar desde la SD:** *Xilinx Tools → Create Boot Image* con, en este orden:
   FSBL (*bootloader*), el bitstream, `cpu0.elf` y `cpu1.elf`. Copia `BOOT.bin` a la SD.
   El FSBL carga los dos programas y salta a la CPU0; la CPU0 despierta a la CPU1.
8. **Depurar con JTAG:** *Run → Debug Configurations → Xilinx C/C++ application (System Debugger)*,
   y en la pestaña *Application* marca las dos CPU con su `.elf`. Se pueden parar por separado.

## En Vivado

- PS: activa *Fabric Interrupts → IRQ_F2P* y conecta al bloque **Concat**, en este orden:
  `ticks_grifo` [0], UART GPS [1], UART IMU [2], UART XBee [3], UART RPi4 [4]
  (IDs 61..65; si cambias el orden, cambia `comun/amp_config.h`).
- Nombra las UART `axi_uartlite_gps`, `axi_uartlite_imu`, `axi_uartlite_xbee`, `axi_uartlite_rpi`
  y `xparameters.h` dará las direcciones con esos nombres.

## Qué está hecho y qué falta

Hecho (compila en C89; **no probado aún en la Zybo**): memoria compartida, arranque de la CPU1,
reparto de interrupciones, despertar por SGI, colas, failsafe de enlace, HEARTBEAT, SYS_STATUS,
ATTITUDE y el eco de PARAM_SET.

Falta: el resto de mensajes de telemetría (ICD 2b), misión, comandos y configs en la CPU0,
la UART de la RPi4 y el log con FatFs (`xilffs`) en la CPU1.
