# bd/ · Diseño de bloques (Block Design)

El diseño de bloques **no** se sube como carpeta: se exporta como script y desde él se reconstruye.

**Exportar** (en Vivado, con el diseño de bloques abierto):
File → Export → Export Block Design… → guardar como `bd/grifo_bd.tcl`

O en la consola Tcl de Vivado:

    write_bd_tcl -force bd/grifo_bd.tcl

**Reconstruir** en un proyecto nuevo (consola Tcl):

    source bd/grifo_bd.tcl
