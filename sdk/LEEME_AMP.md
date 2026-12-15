# AMP: CPU0 control, CPU1 comunicaciones (Vivado / SDK 2014.4)

En tus notas: **ARM0 = CPU0** y **ARM1 = CPU1** (como los proyectos de ASM_TEST1).

Los dos ARM de la Zynq corren **cada uno su programa bare-metal** y se hablan por una
**memoria compartida en la OCM** (`0xFFFF0000`, sin caché). Basado en la nota de aplicación
de Xilinx **XAPP1079** (AMP bare-metal en Zynq) y, sobre todo, en **tu prueba ASM_TEST1**, que ya
funcionó en la Zybo: el arranque de la CPU1, las direcciones, el BSP y las interrupciones de la CPU1
se hacen igual que allí.

| Núcleo | Programa | Hace | Interrupciones |
|---|---|---|---|
| **CPU0 (ARM0)** | `cpu0/main_cpu0.c` | **IMU, GPS M9N, DGPS ZED-F9P (futuro), encoders, radio Futaba**, fusión, FSM de modo, **guiado y control**, **PWM de motores y del servo S3102**. Arranca a la CPU1 | **GIC**: `ticks_grifo/irq` (100/50/10 Hz), UART GPS, UART IMU, UART F9P (futuro) |
| **CPU1 (ARM1)** | `cpu1/main_cpu1.c` | **MAVLink por el XBee**, RPi4 (y el lidar en el futuro), **log en la SD** y **lectura de la batería** (Pico + INA226) | **AXI INTC → `Core1_nIRQ`**: `ticks_grifo/irq1` (5 Hz, 1 Hz y su 100 Hz), UART XBee, UART RPi4, UART BAT |

Los dos ritmos salen del **mismo contador** de `ticks_grifo`, así que las dos CPU van sincronizadas
sin interrupciones entre ellas.

## Cómo se hablan (`comun/memoria_compartida.h`)

**Regla: cada dato lo escribe un solo núcleo.** Así no hace falta ningún cerrojo:

| Qué | Escribe | Lee | Cómo |
|---|---|---|---|
| **Semáforo** (`tick`) | CPU0 | CPU1 | Al terminar cada ciclo de 10 ms, la CPU0 escribe el tick que publicó. La CPU1, en su 100 Hz, ve si cambió y entonces copia el estado |
| **Estado del UGV** (`EstadoUgv`, 100 Hz) | CPU0 | CPU1 | Contador de secuencia: impar mientras se escribe. La CPU1 repite la copia si cambió a mitad |
| **Log** (8 fotos) | CPU0 | CPU1 | Cola de un productor y un consumidor; si la SD va lenta, se cuentan las perdidas |
| **Subida** (PARAM_SET, misión, comandos) | CPU1 | CPU0 | Cola: la CPU1 mete el mensaje MAVLink ya validado; la CPU0 lo aplica |
| **Ecos** (PARAM_VALUE, COMMAND_ACK…) | CPU0 | CPU1 | Cola: la CPU0 prepara el mensaje; la CPU1 le pone cabecera y CRC y lo envía |
| **Batería** (`Bateria`) | CPU1 | CPU0 | La CPU1 lee la trama `$BAT` y la publica con contador de secuencia; la CPU0 la copia a 10 Hz para sus failsafes (aviso, volver a Home, HOLD) y el System Health |
| **HEARTBEAT de GRIFO** (`hb_gcs_tick`) | CPU1 | CPU0 | La CPU1 apunta `TICKS` al recibirlo. La CPU0 pasa a HOLD si pasan 2 s (en AUTO o TUNING) |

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

- **CPU0:** *Fabric Interrupts → IRQ_F2P* ← `xlconcat_0`: `ticks_grifo/irq` [0], UART GPS [1], UART IMU [2] → IDs 61, 62, 63; UART F9P [3] → ID 64 cuando lo compres.
- **CPU1:** añade un **AXI Interrupt Controller** (`axi_intc_0`). Su salida `irq` → **`Core1_nIRQ`**
  del PS (*PL-PS Interrupt Ports → Core1_nIRQ*). Sus entradas por `xlconcat_1`:
  `ticks_grifo/irq1` [0], UART XBee [1], UART RPi4 [2], UART BAT (Pico) [3]. Las cuatro de nivel alto.
- La SD (SD0 del PS) la usa solo la CPU1: activa **xilffs** en el BSP de la CPU1.
- Nombra las UART `axi_uartlite_gps`, `axi_uartlite_imu`, `axi_uartlite_bat`, `axi_uartlite_xbee`, `axi_uartlite_rpi`
  y ponlas a **115200** (ver `constraints/LEEME.md`).

## Qué está hecho y qué falta

Hecho (compila en C89; **no probado aún en la Zybo**): memoria compartida, arranque de la CPU1 (copiado de tu ASM_TEST1),
GIC en la CPU0 y AXI INTC en la CPU1, semáforo de estado, colas, failsafe de enlace, HEARTBEAT, SYS_STATUS,
ATTITUDE y el eco de PARAM_SET.

Falta: el resto de mensajes de telemetría (ICD 2b), misión, comandos y configs en la CPU0,
la UART de la RPi4 y el log con FatFs (`xilffs`) en la CPU1.
