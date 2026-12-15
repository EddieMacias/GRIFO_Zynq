# hdl/alternativas/ · Bloques que ya no se usan

- `ticks_grifo.vhd` (+ `tb_ticks_grifo.vhd`, `ip_ticks_grifo/`, y su driver en `sdk/alternativas/`):
  un solo bloque AXI con 8 canales de interrupción con periodo y fase programables y el contador
  `TICKS`. Funcionó en simulación (GHDL), pero se sustituyó por **`fit_timer` de Xilinx por CPU**
  (como en ASM_TEST1) y por el **Global Timer del PS** como hora común. Se guarda por si algún día
  hacen falta fases distintas entre ritmos.
