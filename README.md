# GRIFO_Zynq

Firmware de la **Zybo Zynq** del UGV del proyecto GRIFO: la lógica programable (PL) y el código C del procesador (PS).

**Herramientas:** Vivado 2014.4 y Xilinx SDK 2014.4 (bare-metal, *standalone*).

**Placa:** Digilent Zybo, **xc7z010-1clg400** (board part `digilentinc.com:zybo:part0:1.0`), FCLK0 = 100 MHz.
Es el mismo punto de partida que tu proyecto `Mavlink` (diseño `System_Comms`).

La estación de tierra GRIFO está en otro repositorio (`GCS_prototipo`). Los dos hablan **MAVLink 2** con el dialecto `grifo.xml`, por el XBee.

## Carpetas

| Carpeta | Qué va |
|---|---|
| `hdl/` | VHDL / Verilog de la PL (encoders, PWM, servo, radio, ticks). Testbench en `hdl/tb/` |
| `constraints/` | `.xdc` de la Zybo |
| `bd/` | Diseño de bloques exportado como `.tcl` |
| `ip/` | IP cores propios empaquetados |
| `sdk/src/` | Código C del PS para el Xilinx SDK: `cpu0/` control y guiado, `cpu1/` comunicaciones, `comun/` memoria compartida (AMP, ver `sdk/LEEME_AMP.md`) |
| `matlab/` | Modelos de Simulink y el código generado |
| `scripts/` | Scripts Tcl para recrear el proyecto |
| `docs/` | Diagrama de bloques propuesto (`diagrama_bloques.html`, se abre con doble clic) |
| `mavlink/` | Copia de la librería MAVLink, `grifo.xml` y `estado_ugv.h` (no editar aquí) |

**Solo se suben fuentes.** Los temporales de Vivado y del SDK (`.runs`, `.cache`, `.Xil`, logs, compilados…) los excluye `.gitignore`: pesan mucho y se regeneran al compilar.

## Primera vez en Windows 11

1. Instala **Git for Windows** (git-scm.com) con las opciones por defecto.
2. Abre **PowerShell** y clona en una ruta corta, sin espacios ni tildes (Vivado falla con rutas largas):

   ```
   mkdir C:\proyectos
   cd C:\proyectos
   git clone https://github.com/EddieMacias/GRIFO_Zynq.git
   ```

   Como el repositorio es privado, se abrirá el navegador para iniciar sesión en GitHub. Hazlo ahí; Git lo recuerda.
3. Copia tus fuentes a las carpetas de arriba (HDL, `.xdc`, código C, modelos).
4. Exporta el diseño de bloques a `bd/` (ver `bd/LEEME.md`).

## Rutina diaria

Al empezar, trae lo último (por ejemplo, la librería MAVLink actualizada):

```
cd C:\proyectos\GRIFO_Zynq
git pull
```

Al terminar, sube tus cambios:

```
git add -A
git commit -m "Zynq: lo que cambiaste"
git push
```

Antes de hacer `commit`, `git status` muestra qué se va a subir: revisa que no vaya nada que no quieras.

## Nunca subir

Contraseñas, claves Wi-Fi de la RPi o tokens. Ponlos en un archivo `secretos.h`, que `.gitignore` deja fuera.
