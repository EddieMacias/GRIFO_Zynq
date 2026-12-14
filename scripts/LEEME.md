# scripts/ · Scripts de Vivado y utilidades

Ejemplo: guardar el proyecto entero como script para reconstruirlo en otro PC
(consola Tcl de Vivado, con el proyecto abierto):

    write_project_tcl -force -no_copy_sources scripts/crear_proyecto.tcl

Y para recrearlo:

    vivado -mode batch -source scripts/crear_proyecto.tcl
