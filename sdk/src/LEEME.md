# sdk/src/ · Código C del PS (Xilinx SDK 2014.4)

Solo las fuentes (`.c` y `.h`), no el espacio de trabajo del SDK (`.metadata`, el BSP ni la plataforma de hardware). Por ejemplo:

- **`ticks_grifo.h/.c`** (hecho): driver del planificador de interrupciones.
- **`ejemplo_planificador.c`** (hecho): configura el GIC y reparte el trabajo por canal (100 Hz control, 10 Hz batería, 5 Hz y 1 Hz MAVLink).
- `main.c`: bucle principal a 100 Hz.
- `parser_gps.c`: NMEA del M9N (UART, 115200).
- `parser_imu.c`: tramas UART-RVC de la BNO085.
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
