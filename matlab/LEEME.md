# matlab/ · Modelos de Simulink y código generado

- Los modelos `.slx` y los scripts `.m` que los inicializan.
- El código C generado (por ejemplo `VELOCITY_CONTROLLER_STEP`) que se copia a `vitis/src/`.

Recuerda: `Kp`, `Ki`, `Kd` y los límites deben ser **parámetros ajustables** (`ExportedGlobal`)
para que GRIFO pueda cambiarlos sin recompilar (ICD, ficha 10.4).
