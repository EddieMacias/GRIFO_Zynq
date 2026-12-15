# sdk/src/ · Código C del PS (Xilinx SDK 2014.4)

Solo las fuentes (`.c` y `.h`), no el espacio de trabajo del SDK (`.metadata`, el BSP ni la plataforma de hardware).

**Dos núcleos (AMP):** ver `../LEEME_AMP.md`.

- `comun/`: lo que usan los dos programas: `memoria_compartida.h/.c`, `amp_config.h`, `timers_fit.h` (ritmos de cada CPU), `reloj.h` (hora común).
- `cpu0/main_cpu0.c`: ARM0: IMU, GPS, encoders, Futaba, guiado, control y PWM de motores y servo. Arranca a la CPU1.
- `cpu1/main_cpu1.c`: ARM1: MAVLink por el XBee, RPi4, log en la SD y lectura de la batería.

Archivos que irás añadiendo:

- `parser_gps.c`: NMEA del M9N (UART, 115200).
- `comun/imu_cmp10a.c`: tramas 0x55 de la IMU Yahboom CMP10A (ICD 10.2). Ya hecho y probado en el PC.
- `comun/bateria_pico.c`: trama `$BAT` de la Pico con el INA226 (ICD 10.7), en la CPU1. Probado en el PC (`sdk/test/test_bateria_pico.c`).
- `fsm_modo.c`: MANUAL / HOLD / AUTO según CH5.
- `mavlink_enlace.c`: envío y recepción de MAVLink por el XBee.

Para usar MAVLink, añade a las rutas de inclusión del proyecto: `../../mavlink/c` y `../../mavlink`.

Contraseñas, claves Wi-Fi o tokens: en `secretos.h`, que **no** se sube (está en `.gitignore`).

## Usar estos archivos en el SDK 2014.4

1. En Vivado: *File → Export → Export Hardware* (marca *Include bitstream*) y *File → Launch SDK*.
2. En el SDK: *File → New → Application Project*, plantilla *Empty Application* (crea también el BSP *standalone*).
3. Clic derecho en `src` → *Import → General → File System* y elige `sdk/src` de este repositorio
   (o arrástralos). Si importas como enlace (*Advanced → Create links*), lo que cambies se guarda aquí.
4. Rutas de MAVLink: clic derecho en el proyecto → *C/C++ Build Settings → ARM gcc compiler → Directories*
   y añade la carpeta `mavlink/c` y la carpeta `mavlink` de este repositorio.

El código está escrito para el compilador del SDK 2014.4 (GCC 4.8, C89): variables declaradas al inicio
de cada función y nada de `for (int i …)`.
