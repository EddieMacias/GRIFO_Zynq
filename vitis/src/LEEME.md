# vitis/src/ · Código C del PS

Solo las fuentes (`.c` y `.h`), no el espacio de trabajo de Vitis. Por ejemplo:

- `main.c`: bucle principal a 100 Hz.
- `parser_gps.c`: NMEA del M9N (UART, 115200).
- `parser_imu.c`: tramas UART-RVC de la BNO085.
- `fsm_modo.c`: MANUAL / HOLD / AUTO según CH5.
- `mavlink_enlace.c`: envío y recepción de MAVLink por el XBee.

Para usar MAVLink, añade a las rutas de inclusión del proyecto: `../../mavlink/c` y `../../mavlink`.

Contraseñas, claves Wi-Fi o tokens: en `secretos.h`, que **no** se sube (está en `.gitignore`).

Al compilar, la librería MAVLink da avisos *taking address of packed member*: son normales en MAVLink con GCC.
Para ocultarlos, añade `-Wno-address-of-packed-member` en las opciones del compilador de Vitis.
