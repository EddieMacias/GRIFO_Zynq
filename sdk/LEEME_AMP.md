# AMP: CPU0 entradas y comunicaciones, CPU1 control (Vivado / SDK 2014.4)

Los dos ARM de la Zynq corren **cada uno su programa bare-metal** y se hablan por una
**memoria compartida en la OCM** (`0xFFFF0000`, sin caché). Basado en la nota de aplicación
de Xilinx **XAPP1079** (AMP bare-metal en Zynq) y, sobre todo, en **tu prueba ASM_TEST1**, que ya
funcionó en la Zybo: el arranque de la CPU1, las direcciones, el BSP y las interrupciones de la CPU1
se hacen igual | Núcleo | Programa | Hace | Interrupciones |
|---|---|---|---|
| **CPU0 (ARM0)** | `cpu0/main_cpu0.c` | **Lee todos los sensores** (IMU, GPS, radio, encoders, batería), **MAVLink con GRIFO** por el XBee y la RPi4 (y el lidar en el futuro). Arranca a la CPU1 | **GIC**: `ticks_grifo/irq` (100, 50, 10, 5 y 1 Hz), UART GPS, IMU, BAT, XBee y RPi4 |
| **CPU1 (ARM1)** | `cpu1/main_cpu1.c` | Fusión, FSM de modo, guiado, PID, **PWM de motores y servo** y **log en la SD** | **AXI INTC → `Core1_nIRQ`**: solo `ticks_grifo/irq1` (su 100 Hz) |

En tus notas la CPU1 aparece como «ARM2»; aquí se llama **ARM1**, como el proyecto de ASM_TEST1.
Los dos ritmos salen del **mismo contador** de `ticks_grifo`: los dos núcleos se despiertan en el mismo
instante, la CPU0 publica los sensores y la CPU1 espera ese semáforo (≤ 1 ms) antes de calcular.

## Cómo se hablan (`comun/memoria_compartida.h`)

**Regla: cada dato lo escribe un solo núcleo.** Así no hace falta ningún cerrojo:

| Qué | Escribe | Lee | Cómo |
|---|---|---|---|
| **Sensores** (`SensoresUgv`, 100 Hz) | CPU0 | CPU1 | Contador de secuencia: impar mientras se escribe; quien lee repite si cambió a mitad. Incluye el último HEARTBEAT de GRIFO (failsafe de enlace) |
| **Semáforo** (`tick`) | CPU0 | CPU1 | Tras publicar los sensores, la CPU0 escribe su tick. La CPU1 espera a que coincida con el suyo; si no llega en 1 ms, usa los del tick anterior y lo cuenta (`cpu1_sin_sensores`) |
| **Estado completo** (`EstadoUgv`) | CPU1 | CPU0 | Con referencias, salidas de los PID y modo, para la telemetría. Mismo contador de secuencia |
| **Subida** (PARAM_SET, misión, comandos) | CPU0 | CPU1 | Cola: la CPU0 mete el mensaje MAVLink ya validado; la CPU1 lo aplica |
| **Ecos** (PARAM_VALUE, COMMAND_ACK…) | CPU1 | CPU0 | Cola: la CPU1 prepara el mensaje; la CPU0 le pone cabecera y CRC y lo envía por el XBee |

El **log de la SD** ya no pasa por la OCM: lo escribe la CPU1 en su tiempo libre desde un búfer de 16 fotos (160 ms).
Si la SD se atasca más que eso, se cuentan las fotos perdidas (`sd_perdidos`).

TUNING) |

Mapa de memoria:

| Zona | Uso |
|---|---|
| DDR `0x0000_0024` | Dirección de arranque de la CPU1 (`cpu1_catch`, la escribe la CPU0) |
| DDR `0x0100_0000` – `0x02FF_FFFF` | Programa de la CPU0 (32 MB, como ARM0 de ASM_TEST1) |
| DDR `0x0400_0000` – `0x05FF_FFFF` | Programa de la CPU1 (32 MB, como ARM1 de ASM_TEST1) |
| OCM `0xFFFF_0000` – `0xFFFF_BFFF` | Memoria compartida (`MemCompartida`, ~20 KB de 48 KB) |

## Pasos en el SDK 2014.4

1. **Exportar el hardware** desde Vivado (*File → Export → Export Hardware*, con bitstream) y *Launch SDK*.
2. **Repositorio AMP:** *Xilinx Tools → Repositories → New…* → tu carpeta `sdk_repo`
   (la de ASM_TEST1, también en tu Drive, «Repositorios AMP»). Trae el *standalone_v4_91*
   modificado cuyo `boot.S` manda a la CPU1 a `cpu1_catch` (dirección guardada en `0x24`).
3. **FSBL:** *Application Project* → `ps7_cortexa9_0` → plantilla *Zynq FSBL*, con ese repositorio.
4. **BSP de la CPU0:** *Board Support Package* → `ps7_cortexa9_0`, *standalone_v4_91*.
5. **BSP de la CPU1:** otro BSP → **`ps7_cortexa9_1`**, *standalone_v4_91*, *stdout* en una UART Lite
   (como `axi_uartlite_ARM_1` en ASM_TEST1). En ASM_TEST1 no pusiste `-DUSE_AMP=1` y funcionó;
   si la CPU0 se cuelga cuando arranca la CPU1, añádelo en *drivers → cpu_cortexa9 → extra_compiler_flags*.
6. **Aplicación de la CPU0:** *Application Project* → `ps7_cortexa9_0`, BSP del paso 4, *Empty Application*.
   Importa `cpu0/` y `comun/`. Añade las rutas `mavlink` y `mavlink/c` (ver `src/LEEME.md`).
7. **Aplicación de la CPU1:** igual con `ps7_cortexa9_1`, BSP del paso 5. Importa `cpu1/` y `comun/`.
8. **Linker scripts** (clic derecho en cada aplicación → *Generate Linker Script*), como en ASM_TEST1:
   - CPU0: `ps7_ddr_0` base **`0x01000000`**, tamaño **`0x02000000`**.
   - CPU1: `ps7_ddr_0` base **`0x04000000`**, tamaño **`0x02000000`**.
   La base de la CPU1 debe coincidir con `CPU1_INICIO` en `comun/amp_config.h`.
9. **Arrancar desde la SD:** *Xilinx Tools → Create Boot Image*, en este orden (igual que `main_fsbl.bif`):
   FSBL (*bootloader*), el bitstream, `cpu0.elf`, `cpu1.elf`. Copia `BOOT.bin` a la SD.
10. **Depurar con JTAG:** *Run → Debug Configurations → Xilinx C/C++ application (System Debugger)*,
    marca las dos CPU con su `.elf`.

## En Vivado (como el block design de ASM_TEST1)

- **CPU0:** *Fabric Interrupts → IRQ_F2P* ← `xlconcat_0` (6 entradas): `ticks_grifo/irq` [0], UART GPS [1],
  UART IMU [2], UART BAT (Pico) [3], UART XBee [4], UART RPi4 [5] → IDs 61–66.
- **CPU1:** añade un **AXI Interrupt Controller** (`axi_intc_0`), como en ASM_TEST1. Su salida `irq` →
  **`Core1_nIRQ`** del PS (*PL-PS Interrupt Ports → Core1_nIRQ*). Una sola entrada: `ticks_grifo/irq1`
  (nivel alto). Ya no hace falta `xlconcat_1`.
- La SD (SD0 del PS) la usa solo la CPU1: en el BSP de la CPU1 activa **xilffs**; en el de la CPU0, no.
- Nombra las UART `axi_uartlite_gps`, `axi_uartlite_imu`, `axi_uartlite_bat`, `axi_uartlite_xbee`, `axi_uartlite_rpi`
  y ponlas a **115200** (ver `constraints/LEEME.md`).

## Qué está hecho y qué falta

Hecho (compila en C89; **no probado aún en la Zybo**): memoria compartida, arranque de la CPU1 (copiado de tu ASM_TEST1),
GIC en la CPU0 y AXI INTC en la CPU1, semáforo de sensores, colas, failsafe de enlace, lectores de la IMU y de la
batería, HEARTBEAT, SYS_STATUS, ATTITUDE y el eco de PARAM_SET.

Falta: GPS, encoders y radio en la CPU0; el resto de telemetría (ICD 2b) y la UART de la RPi4 en la CPU0;
misión, comandos, configs, control, PWM y el log con FatFs (`xilffs`) en la CPU1.
