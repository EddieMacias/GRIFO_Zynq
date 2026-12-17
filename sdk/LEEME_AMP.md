# AMP: CPU0 control, CPU1 comunicaciones (Vivado / SDK 2014.4)

En tus notas: **ARM0 = CPU0** y **ARM1 = CPU1** (como los proyectos de ASM_TEST1).

Los dos ARM de la Zynq corren **cada uno su programa bare-metal** y se hablan por una
**memoria compartida en la OCM** (`0xFFFF0000`, sin caché). Basado en la nota de aplicación
de Xilinx **XAPP1079** (AMP bare-metal en Zynq) y, sobre todo, en **tu prueba ASM_TEST1**, que ya
funcionó en la Zybo: el arranque de la CPU1, las direcciones, el BSP y las interrupciones de la CPU1
se hacen igual que allí.

| Núcleo | Programa | Hace | Interrupciones |
|---|---|---|---|
| **CPU0 (ARM0)** | `cpu0/main_cpu0.c` | **IMU, GPS M9N, DGPS ZED-F9P (futuro), encoders, radio Futaba**, fusión, FSM de modo, **guiado y control**, **PWM de motores y del servo S3102**. Arranca a la CPU1 | **GIC**: `fit_cpu0_100hz`, `_50hz`, `_10hz` (IDs 61–63), UART GPS (64), UART IMU (65), UART F9P (66, futuro) |
| **CPU1 (ARM1)** | `cpu1/main_cpu1.c` | **MAVLink por el XBee**, RPi4 (y el lidar en el futuro), **log en la SD** y **lectura de la batería** (Pico + INA226) | **AXI INTC → `Core1_nIRQ`**: `fit_cpu1_100hz`, `_5hz`, `_1hz` (bits 0–2), UART XBee (3), UART RPi4 (4), UART BAT (5) |

Cada CPU tiene **sus propios timers**: IP `fit_timer` de Xilinx en la PL, uno por ritmo, como en
ASM_TEST1 (parámetros en `hdl/LEEME.md` y `comun/timers_fit.h`). Los seis usan FCLK_CLK1 = 1 MHz y el
mismo reset, así que las dos CPU van en fase sin interrupciones entre ellas. La **hora** común
(`reloj_ticks()`, ticks de 10 ms) es tu IP MAINLOOP_COUNTER, que las dos CPU leen por AXI (`comun/reloj.h`).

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
| **HEARTBEAT de GRIFO** (`hb_gcs_tick`) | CPU1 | CPU0 | La CPU1 apunta `reloj_ticks()` al recibirlo. La CPU0 pasa a HOLD si pasan 2 s (en AUTO o TUNING) |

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
   Importa `cpu0/` (incluye `perifericos_pl.h`, los drivers de tus IP) y `comun/`. Añade las rutas `mavlink` y `mavlink/c` (ver `src/LEEME.md`).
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

- **Timers:** FCLK_CLK1 = 1 MHz y seis `fit_timer` (tabla en `hdl/LEEME.md`).
- **CPU0:** *Fabric Interrupts → IRQ_F2P* ← `xlconcat_0` (6 entradas): `fit_cpu0_100hz` [0], `fit_cpu0_50hz` [1],
  `fit_cpu0_10hz` [2], UART GPS [3], UART IMU [4] → IDs 61–65; UART F9P [5] → ID 66 cuando lo compres.
  Todas de flanco de subida (`0x3` en `XScuGic_SetPriorityTriggerType`).
- **CPU1:** añade un **AXI Interrupt Controller** (`axi_intc_0`). Su salida `irq` → **`Core1_nIRQ`**
  del PS (*PL-PS Interrupt Ports → Core1_nIRQ*). Sus entradas por `xlconcat_1`:
  `fit_cpu1_100hz` [0], `fit_cpu1_5hz` [1], `fit_cpu1_1hz` [2], UART XBee [3], UART RPi4 [4], UART BAT (Pico) [5].
  *Number of Interrupt Inputs* = 6 y el tipo de cada entrada en **Auto** (todas son de flanco de subida).
- La SD (SD0 del PS) la usa solo la CPU1: activa **xilffs** en el BSP de la CPU1 (opciones por defecto;
  nombres 8.3 `LOG_nnnn.TXT`, no hace falta LFN). El log va en tramas `$GU` (`cpu1/log_sd.c`, ICD 4.12).
- Nombra las UART `axi_uartlite_gps`, `axi_uartlite_imu`, `axi_uartlite_bat`, `axi_uartlite_xbee`, `axi_uartlite_rpi`
  y ponlas a **115200** (ver `constraints/LEEME.md`).

## Qué está hecho y qué falta

Hecho (compila en C89; **no probado aún en la Zybo**): memoria compartida, arranque de la CPU1 (copiado de tu ASM_TEST1),
GIC en la CPU0 y AXI INTC en la CPU1, semáforo de estado, colas, HEARTBEAT, SYS_STATUS,
ATTITUDE, el eco de PARAM_SET y el **log de la SD en tramas `$GU`** (`cpu1/log_sd.c`; probado en el PC con
`sdk/test/test_log_sd.c`, que escribe un `LOG_0000.TXT` que GRIFO abre sin tramas descartadas).
**Eventos de la CPU0** (`cpu0/eventos_cpu0.c`, probado en el PC con `sdk/test/test_eventos_cpu0.c`):
failsafes de enlace y de radio con su evento, pruebas de sintonización (`test_id`, consigna aplicada a
las referencias, watchdog de 3 periodos, fin con el lazo 255), consignas rechazadas y la respuesta
`GRIFO_TUNING_STATUS` (la rellena la CPU0 en `ugv.sint`, la envía la CPU1).
**FSM de modo** (`cpu0/modos_cpu0.c`, probada con `sdk/test/test_modos_cpu0.c`): interruptor CH5 y sentido CH6
con histéresis, comandos de modo y armado de GRIFO con `COMMAND_ACK`, y el evento 18 con el motivo del rechazo.
**Misión** (`cpu0/mision_cpu0.c`, probada con `sdk/test/test_mision_cpu0.c`): subida todo o nada con
reintentos, relectura, borrado y rechazos (ICD 4.2).
**Guiado** (`cpu0/guiado_cpu0.c`, probado en lazo cerrado con `sdk/test/test_guiado_cpu0.c`): persecución
pura por waypoints, RTL a Home, MANUAL desde la radio, rampa y diferencial. Usa `math.h`: en el SDK,
*C/C++ Build Settings → ARM gcc linker → Libraries* añade `m`.
**GPS M9N** (`comun/gps_nmea.c`, probado con `sdk/test/test_gps_nmea.c`): la interrupción de la UART GPS (ID 64)
solo guarda los bytes y el tick de cada `$`; el bucle analiza GGA, RMC, GST y GSA con checksum, arma la época
(GGA + RMC con la misma hora), la copia a `g_ugv.gps` y lleva el bit 1 de SENSOR STATUS (timeout 1.5 s).
La CPU1 envía `GPS_RAW_INT` a 1 Hz. El F9P usa el mismo lector: define `DGPS_BASE` (o llama "DGPS" a su
UART Lite en Vivado) y se conecta solo, con la ID 66.
**Fusión del rumbo** (`cpu0/fusion_cpu0.c`, probada con `sdk/test/test_fusion_cpu0.c`): filtro complementario
giróscopo + rumbo de avance del GPS (ICD 10.2), arranque con 3 épocas coincidentes, sesgo estimado parado y
avanzando. AUTO y RTL exigen `rumbo_valido`: tras encender, avanza unos metros en MANUAL.
**Origen WP0** (`cpu0/origen_cpu0.c`, probado con `sdk/test/test_origen_cpu0.c`): el UGV fija WP0, el origen de
la tierra plana, con la media de las primeras 10 épocas seguidas con fix 3D, 6 satélites y HDOP ≤ 2 (2 s a 5 Hz).
No cambia hasta reiniciar. Avisa con el evento 21 (`E21 Origen WP0 lat lon`), la CPU1 lo envía a GRIFO con
`GPS_GLOBAL_ORIGIN` (al fijarse y cada 5 s) y AUTO y RTL lo exigen (ICD 4.2b).
**Batería** (`cpu0/bateria_cpu0.c`, probada con `sdk/test/test_bateria_cpu0.c`): filtro de 2 s, celdas 3S/6S,
aviso, crítica (AUTO → RTL) y protección (HOLD) tras 3 s seguidos, evento 7, % restante y compensación
de voltaje del PWM con `MOTORVNOM`.
**Telemetría** (`cpu1/main_cpu1.c`, probada con `sdk/test/test_telemetria_cpu1.c`, que captura y decodifica
lo que sale por el XBee): a 5 Hz ATTITUDE, GLOBAL_POSITION_INT, UGV_CONTROL_STATUS y GRIFO_SENSOR_HEALTH; a 1 Hz
HEARTBEAT, SYS_STATUS, GPS_RAW_INT, SERVO_OUTPUT_RAW, MISSION_CURRENT, NAV_CONTROLLER_OUTPUT, RC_CHANNELS, VFR_HUD,
GRIFO_TIME_SYNC, GRIFO_LINK_STATS, GRIFO_GAIN_LOCK_STATUS y GRIFO_GNSS_SELECT; cada 5 s GPS_GLOBAL_ORIGIN; responde TIMESYNC. Unos 1,3 kB/s
(12 % de la UART). La salida va por un anillo de 4 KB que vacía la interrupción del XBee: la CPU1 no espera
a la UART. La CPU1 también usa `math.h`: añade `m` a sus librerías del enlazador, como en la CPU0.

**Configuración y ganancias** (`cpu0/config_cpu0.c`, probada con `sdk/test/test_config_cpu0.c`): 55 parámetros
con eco y rango (ICD 4.1), bloqueo de ganancias con CRC (4.3), bloques UGV_CONFIG_* todo o nada (4.11) y
`MAV_CMD_REQUEST_MESSAGE`.

Falta: guardar la configuración y las ganancias en la flash / SD, el PID (`control()`, desde Simulink)
en la CPU0 y la UART de la RPi4 en la CPU1.
