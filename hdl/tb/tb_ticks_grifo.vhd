-- Testbench de ticks_grifo: reloj de 2 MHz y tick de 1000 Hz para que la simulación sea corta
-- (las proporciones entre canales son las mismas que con 100 MHz y 100 Hz).
-- Comprueba: ID, número de disparos por canal en 100 ticks, que las fases no coinciden,
-- W1C de PENDING, un canal programado desde el PS y la lectura de TICKS/SUBTICKS.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity tb_ticks_grifo is end entity;

architecture sim of tb_ticks_grifo is
  constant T : time := 500 ns;  -- 2 MHz
  signal clk : std_logic := '0';
  signal rstn : std_logic := '0';
  signal awaddr, araddr : std_logic_vector(5 downto 0) := (others => '0');
  signal awvalid, wvalid, bready, arvalid, rready : std_logic := '0';
  signal awready, wready, bvalid, arready, rvalid : std_logic;
  signal wdata, rdata : std_logic_vector(31 downto 0) := (others => '0');
  signal bresp, rresp : std_logic_vector(1 downto 0);
  signal irq_vec : std_logic_vector(7 downto 0);
  signal irq, irq1, tick : std_logic;
  type t_cuenta is array (0 to 7) of integer;
  signal cuenta : t_cuenta := (others => 0);
  signal contar : boolean := false;
  signal choque : integer := 0;
  signal fin : boolean := false;
begin
  clk <= not clk after T / 2 when not fin;

  dut : entity work.ticks_grifo
    generic map (C_CLK_HZ => 2000000, C_TICK_HZ => 1000)
    port map (s_axi_aclk => clk, s_axi_aresetn => rstn,
              s_axi_awaddr => awaddr, s_axi_awprot => "000", s_axi_awvalid => awvalid, s_axi_awready => awready,
              s_axi_wdata => wdata, s_axi_wstrb => "1111", s_axi_wvalid => wvalid, s_axi_wready => wready,
              s_axi_bresp => bresp, s_axi_bvalid => bvalid, s_axi_bready => bready,
              s_axi_araddr => araddr, s_axi_arprot => "000", s_axi_arvalid => arvalid, s_axi_arready => arready,
              s_axi_rdata => rdata, s_axi_rresp => rresp, s_axi_rvalid => rvalid, s_axi_rready => rready,
              irq_vec => irq_vec, irq => irq, irq1 => irq1, tick_o => tick);

  -- Cuenta flancos de subida de cada línea de interrupción y vigila que 10, 5 y 1 Hz no coincidan.
  monitor : process (clk)
    variable prev : std_logic_vector(7 downto 0) := (others => '0');
    variable sube : std_logic_vector(7 downto 0);
  begin
    if rising_edge(clk) then
      sube := irq_vec and not prev;
      if contar then
        for i in 0 to 7 loop
          if sube(i) = '1' then cuenta(i) <= cuenta(i) + 1; end if;
        end loop;
        if (sube(2) = '1' and sube(3) = '1') or (sube(2) = '1' and sube(4) = '1') or
           (sube(3) = '1' and sube(4) = '1') or (sube(1) = '1' and (sube(2) or sube(3) or sube(4)) = '1') then
          choque <= choque + 1;
        end if;
      end if;
      prev := irq_vec;
    end if;
  end process;

  estimulo : process
    procedure escribir(a : integer; d : std_logic_vector(31 downto 0)) is
    begin
      awaddr <= std_logic_vector(to_unsigned(a, 6)); wdata <= d;
      awvalid <= '1'; wvalid <= '1'; bready <= '1';
      loop wait until rising_edge(clk); if awready = '1' then awvalid <= '0'; end if;
           if wready = '1' then wvalid <= '0'; end if;
           exit when bvalid = '1'; end loop;
      wait until rising_edge(clk); bready <= '0';
    end procedure;
    procedure leer(a : integer; d : out std_logic_vector(31 downto 0)) is
    begin
      araddr <= std_logic_vector(to_unsigned(a, 6)); arvalid <= '1'; rready <= '1';
      loop wait until rising_edge(clk); if arready = '1' then arvalid <= '0'; end if;
           exit when rvalid = '1'; end loop;
      d := rdata; wait until rising_edge(clk); rready <= '0';
    end procedure;
    variable v, t1, t2, s1 : std_logic_vector(31 downto 0);
    variable errores : integer := 0;
    type t_esp is array (0 to 4) of integer;
    constant ESP : t_esp := (100, 50, 10, 5, 1);
  begin
    wait for 5 * T; rstn <= '1'; wait until rising_edge(clk);

    leer(16#14#, v);
    if v /= x"47524946" then report "ID incorrecto" severity error; errores := errores + 1; end if;

    -- Reinicia, habilita los 5 canales y cuenta disparos durante 100 ticks.
    escribir(16#00#, x"00000003");
    escribir(16#10#, x"0000001F");
    contar <= true;
    for k in 1 to 100 loop
      wait until rising_edge(clk) and tick = '1';
      wait for 20 * T;
      escribir(16#0C#, x"000000FF");          -- el PS limpia todo (W1C)
    end loop;
    contar <= false;
    wait until rising_edge(clk);
    for i in 0 to 4 loop
      report "canal " & integer'image(i) & ": " & integer'image(cuenta(i)) & " disparos en 100 ticks (esperado " & integer'image(ESP(i)) & ")";
      if cuenta(i) /= ESP(i) then errores := errores + 1; end if;
    end loop;
    if choque /= 0 then report "50/10/5/1 Hz coincidieron en un tick" severity error; errores := errores + 1; end if;

    -- PENDING queda a 1 sin limpieza; IRQ_EN = 0 apaga irq.
    escribir(16#10#, x"00000000");
    wait until rising_edge(clk) and tick = '1'; wait for 4 * T;
    leer(16#0C#, v);
    if v(0) /= '1' then report "PENDING(0) no se marcó" severity error; errores := errores + 1; end if;
    if irq /= '0' then report "irq activa con IRQ_EN = 0" severity error; errores := errores + 1; end if;
    escribir(16#0C#, x"00000001"); leer(16#0C#, v);
    if v(0) /= '0' then report "W1C no limpió PENDING(0)" severity error; errores := errores + 1; end if;

    -- Canal 5 programado por el PS: DIV 4, FASE 1 → 5 disparos en 20 ticks.
    escribir(16#34#, x"00010004");
    leer(16#34#, v);
    if v /= x"00010004" then report "CANAL5 no se leyó igual" severity error; errores := errores + 1; end if;
    escribir(16#10#, x"00000020");
    contar <= true;                          -- cuenta(5) vale 0: el canal no se usó antes
    for k in 1 to 20 loop
      wait until rising_edge(clk) and tick = '1'; wait for 20 * T;
      escribir(16#0C#, x"000000FF");
    end loop;
    contar <= false; wait until rising_edge(clk);
    report "canal 5 (DIV 4): " & integer'image(cuenta(5)) & " disparos en 20 ticks (esperado 5)";
    if cuenta(5) /= 5 then errores := errores + 1; end if;

    -- IRQ_EN1: el canal 0 va solo a la CPU1 (irq1), no a la CPU0 (irq).
    escribir(16#10#, x"00000000");
    escribir(16#18#, x"00000001");
    leer(16#18#, v);
    if v /= x"00000001" then report "IRQ_EN1 no se leyó igual" severity error; errores := errores + 1; end if;
    escribir(16#0C#, x"000000FF");
    wait until rising_edge(clk) and tick = '1'; wait for 4 * T;
    if irq1 /= '1' then report "irq1 no se activó" severity error; errores := errores + 1; end if;
    if irq /= '0' then report "irq activa con un canal solo de la CPU1" severity error; errores := errores + 1; end if;
    escribir(16#0C#, x"00000001");
    if irq1 /= '0' then report "irq1 no bajó tras el W1C" severity error; errores := errores + 1; end if;
    report "irq1 (CPU1) independiente de irq (CPU0): comprobado";
    escribir(16#18#, x"00000000");

    -- TICKS avanza y SUBTICKS está dentro del tick.
    leer(16#04#, t1); leer(16#08#, s1);
    wait for 3000 * T;
    leer(16#04#, t2);
    report "TICKS " & integer'image(to_integer(unsigned(t1))) & " -> " & integer'image(to_integer(unsigned(t2))) &
           ", SUBTICKS " & integer'image(to_integer(unsigned(s1))) & " us";
    if unsigned(t2) <= unsigned(t1) or unsigned(s1) >= 1000 then errores := errores + 1; end if;

    if errores = 0 then report "RESULTADO: TODO CORRECTO"; else report "RESULTADO: " & integer'image(errores) & " ERRORES" severity error; end if;
    fin <= true; wait;
  end process;
end architecture;
