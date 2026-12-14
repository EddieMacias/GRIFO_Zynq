# mavlink/ · Copia de lo que comparte con GRIFO

**No edites estos archivos aquí.** Vienen del repositorio de GRIFO (`GCS_prototipo/mavlink`)
y se actualizan juntos cada vez que cambia el ICD.

- `c/`: librería C de MAVLink 2 generada con el dialecto `grifo.xml` (solo cabeceras).
  En el código: `#include "grifo/mavlink.h"`.
- `grifo.xml`: el dialecto (mensajes propios 42500–42514).
- `estado_ugv.h`: la "pizarra" `EstadoUgv` con todas las variables del UGV.

La documentación completa (ICD, Excel de mensajes) está en `GCS_prototipo/mavlink/`.
