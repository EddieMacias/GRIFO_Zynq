-- =============================================================================
-- ticks_grifo.vhd · Base de tiempo y planificador de interrupciones de GRIFO
-- =============================================================================
-- Genera:
--   * TICKS    : contador a 100 Hz (la base de tiempo del ICD: time_boot_ms = TICKS × 10).
--   * SUBTICKS : microsegundos desde el último tick (0..9999), para marcas finas.
--   * 8 canales de interrupción, cada uno con su periodo en ticks y su fase:
--       canal n dispara cuando  (ticks desde que se programó) mod DIV(n) = FASE(n)
--     Valores por defecto (se pueden cambiar desde el PS):
--       ch0 100 Hz (DIV 1)   bucle de control
--       ch1  50 Hz (DIV 2,   fase 0)
--       ch2  10 Hz (DIV 10,  fase 3)
--       ch3   5 Hz (DIV 20,  fase 5)   telemetría NORMAL
--       ch4   1 Hz (DIV 100, fase 7)   telemetría lenta y HEARTBEAT
--       ch5..ch7 apagados (DIV 0)
--     Las fases distintas evitan que 50/10/5/1 Hz caigan en el mismo tick.
--   * tick_o : pulso de 1 ciclo en cada tick, para copiar (latch) los encoders.
--
-- Interrupciones: PENDING(n) se pone a 1 cuando el canal n dispara y se queda así
-- hasta que el PS escribe un 1 en ese bit (W1C). irq_vec(n) = PENDING(n) and IRQ_EN(n)
-- (nivel alto). irq = OR de irq_vec: la línea de la CPU0 (IRQ_F2P del GIC).
-- irq1 = OR de (PENDING and IRQ_EN1): la línea de la CPU1 (AXI INTC → Core1_nIRQ).
-- Cada CPU limpia (W1C) solo los bits de sus canales, así no se pisan.
--
-- Mapa de registros (AXI4-Lite, 32 bits):
--   0x00 CTRL     RW  bit0 = marcha (1 cuenta), bit1 = reinicio (autolimpia)
--   0x04 TICKS    RO  ticks desde la marcha; al leerlo se congela SUBTICKS
--   0x08 SUBTICKS RO  µs dentro del tick, congelados en la última lectura de TICKS
--   0x0C PENDING  R/W1C  bits 7..0
--   0x10 IRQ_EN   RW  bits 7..0
--   0x14 ID       RO  0x47524946 ("GRIF")
--   0x18 IRQ_EN1  RW  bits 7..0 (canales que van a la CPU1 por irq1)
--   0x20+4n CANAL n  RW  bits 15..0 = DIV (0 = apagado), bits 31..16 = FASE
--
-- VHDL-93 (sin VHDL-2008) para que Vivado lo acepte con la configuración por defecto.
-- =============================================================================
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity ticks_grifo is
  generic (
    C_CLK_HZ  : integer := 100000000;  -- reloj del bus AXI (FCLK_CLK0)
    C_TICK_HZ : integer := 100         -- frecuencia del tick
  );
  port (
    s_axi_aclk    : in  std_logic;
    s_axi_aresetn : in  std_logic;
    -- escritura
    s_axi_awaddr  : in  std_logic_vector(5 downto 0);
    s_axi_awprot  : in  std_logic_vector(2 downto 0);
    s_axi_awvalid : in  std_logic;
    s_axi_awready : out std_logic;
    s_axi_wdata   : in  std_logic_vector(31 downto 0);
    s_axi_wstrb   : in  std_logic_vector(3 downto 0);
    s_axi_wvalid  : in  std_logic;
    s_axi_wready  : out std_logic;
    s_axi_bresp   : out std_logic_vector(1 downto 0);
    s_axi_bvalid  : out std_logic;
    s_axi_bready  : in  std_logic;
    -- lectura
    s_axi_araddr  : in  std_logic_vector(5 downto 0);
    s_axi_arprot  : in  std_logic_vector(2 downto 0);
    s_axi_arvalid : in  std_logic;
    s_axi_arready : out std_logic;
    s_axi_rdata   : out std_logic_vector(31 downto 0);
    s_axi_rresp   : out std_logic_vector(1 downto 0);
    s_axi_rvalid  : out std_logic;
    s_axi_rready  : in  std_logic;
    -- salidas
    irq_vec       : out std_logic_vector(7 downto 0);
    irq           : out std_logic;   -- CPU0
    irq1          : out std_logic;   -- CPU1
    tick_o        : out std_logic
  );
end entity;

architecture rtl of ticks_grifo is
  constant C_US_DIV   : integer := C_CLK_HZ / 1000000;       -- ciclos por µs
  constant C_US_TICK  : integer := 1000000 / C_TICK_HZ;      -- µs por tick
  constant C_ID       : std_logic_vector(31 downto 0) := x"47524946";

  type t_u16 is array (0 to 7) of unsigned(15 downto 0);
  constant C_DIV_DEF  : t_u16 := (to_unsigned(1,16), to_unsigned(2,16), to_unsigned(10,16),
                                  to_unsigned(20,16), to_unsigned(100,16), others => (others => '0'));
  constant C_FASE_DEF : t_u16 := (to_unsigned(0,16), to_unsigned(0,16), to_unsigned(3,16),
                                  to_unsigned(5,16), to_unsigned(7,16), others => (others => '0'));

  signal div, fase, cnt : t_u16;

  signal marcha    : std_logic;
  signal pre_us    : integer range 0 to C_US_DIV - 1;
  signal us        : integer range 0 to C_US_TICK - 1;
  signal ticks     : unsigned(31 downto 0);
  signal sub_cong  : unsigned(31 downto 0);
  signal tick      : std_logic;
  signal pending   : std_logic_vector(7 downto 0);
  signal irq_en    : std_logic_vector(7 downto 0);
  signal irq_en1   : std_logic_vector(7 downto 0);

  -- AXI
  signal awready, wready, bvalid, arready, rvalid : std_logic;
  signal awaddr_q  : std_logic_vector(5 downto 0);
  signal aw_ok, w_ok : std_logic;
  signal wdata_q   : std_logic_vector(31 downto 0);
  signal rdata     : std_logic_vector(31 downto 0);
begin
  s_axi_awready <= awready;
  s_axi_wready  <= wready;
  s_axi_bvalid  <= bvalid;
  s_axi_bresp   <= "00";
  s_axi_arready <= arready;
  s_axi_rvalid  <= rvalid;
  s_axi_rresp   <= "00";
  s_axi_rdata   <= rdata;
  tick_o        <= tick;

  -- ---------------------------------------------------------------------------
  -- Todo en un solo proceso: base de tiempo, canales y registros AXI.
  -- ---------------------------------------------------------------------------
  process (s_axi_aclk)
    variable n       : integer;
    variable hacer_w : boolean;
    variable dispara : std_logic_vector(7 downto 0);
    variable limpia  : std_logic_vector(7 downto 0);
    variable reinicio: boolean;
  begin
    if rising_edge(s_axi_aclk) then
      if s_axi_aresetn = '0' then
        marcha <= '1';                       -- arranca contando tras el reset
        pre_us <= 0; us <= 0; ticks <= (others => '0'); sub_cong <= (others => '0');
        tick <= '0'; pending <= (others => '0'); irq_en <= (others => '0'); irq_en1 <= (others => '0');
        div <= C_DIV_DEF; fase <= C_FASE_DEF; cnt <= (others => (others => '0'));
        awready <= '0'; wready <= '0'; bvalid <= '0'; arready <= '0'; rvalid <= '0';
        aw_ok <= '0'; w_ok <= '0'; awaddr_q <= (others => '0'); wdata_q <= (others => '0');
        rdata <= (others => '0');
      else
        dispara  := (others => '0');
        limpia   := (others => '0');
        reinicio := false;
        tick     <= '0';

        -- ---------------- base de tiempo -----------------
        if marcha = '1' then
          if pre_us = C_US_DIV - 1 then
            pre_us <= 0;
            if us = C_US_TICK - 1 then
              us    <= 0;
              ticks <= ticks + 1;
              tick  <= '1';
              for i in 0 to 7 loop
                if div(i) /= 0 then
                  if cnt(i) = fase(i) then
                    dispara(i) := '1';
                  end if;
                  if cnt(i) >= div(i) - 1 then
                    cnt(i) <= (others => '0');
                  else
                    cnt(i) <= cnt(i) + 1;
                  end if;
                end if;
              end loop;
            else
              us <= us + 1;
            end if;
          else
            pre_us <= pre_us + 1;
          end if;
        end if;

        -- ---------------- AXI escritura -----------------
        -- Acepta dirección y dato (en el mismo ciclo o por separado) y luego responde.
        if awready = '0' and aw_ok = '0' and s_axi_awvalid = '1' and bvalid = '0' then
          awready <= '1'; awaddr_q <= s_axi_awaddr; aw_ok <= '1';
        else
          awready <= '0';
        end if;
        if wready = '0' and w_ok = '0' and s_axi_wvalid = '1' and bvalid = '0' then
          wready <= '1'; wdata_q <= s_axi_wdata; w_ok <= '1';
        else
          wready <= '0';
        end if;

        hacer_w := (aw_ok = '1' and w_ok = '1');
        if hacer_w then
          aw_ok <= '0'; w_ok <= '0'; bvalid <= '1';
          n := to_integer(unsigned(awaddr_q(5 downto 2)));
          case n is
            when 0 =>                                     -- CTRL
              marcha <= wdata_q(0);
              reinicio := (wdata_q(1) = '1');
            when 3 => limpia := wdata_q(7 downto 0);      -- PENDING (W1C)
            when 4 => irq_en <= wdata_q(7 downto 0);      -- IRQ_EN
            when 6 => irq_en1 <= wdata_q(7 downto 0);     -- IRQ_EN1
            when 8 to 15 =>                               -- CANAL n
              div(n - 8)  <= unsigned(wdata_q(15 downto 0));
              fase(n - 8) <= unsigned(wdata_q(31 downto 16));
              cnt(n - 8)  <= (others => '0');
            when others => null;
          end case;
        elsif bvalid = '1' and s_axi_bready = '1' then
          bvalid <= '0';
        end if;

        -- ---------------- AXI lectura -----------------
        if arready = '0' and rvalid = '0' and s_axi_arvalid = '1' then
          arready <= '1';
          n := to_integer(unsigned(s_axi_araddr(5 downto 2)));
          case n is
            when 0 => rdata <= (0 => marcha, others => '0');
            when 1 => rdata <= std_logic_vector(ticks);
                      sub_cong <= to_unsigned(us, 32);   -- congela SUBTICKS con TICKS
            when 2 => rdata <= std_logic_vector(sub_cong);
            when 3 => rdata <= x"000000" & pending;
            when 4 => rdata <= x"000000" & irq_en;
            when 5 => rdata <= C_ID;
            when 6 => rdata <= x"000000" & irq_en1;
            when 8 to 15 => rdata <= std_logic_vector(fase(n - 8)) & std_logic_vector(div(n - 8));
            when others => rdata <= (others => '0');
          end case;
          rvalid <= '1';
        else
          arready <= '0';
          if rvalid = '1' and s_axi_rready = '1' then
            rvalid <= '0';
          end if;
        end if;

        -- ---------------- interrupciones -----------------
        -- Un disparo nuevo gana a una limpieza en el mismo ciclo (no se pierde).
        pending <= (pending and not limpia) or dispara;

        if reinicio then
          pre_us <= 0; us <= 0; ticks <= (others => '0');
          cnt <= (others => (others => '0')); pending <= (others => '0');
        end if;
      end if;
    end if;
  end process;

  irq_vec <= pending and irq_en;
  irq     <= '1' when (pending and irq_en) /= "00000000" else '0';
  irq1    <= '1' when (pending and irq_en1) /= "00000000" else '0';
end architecture;
