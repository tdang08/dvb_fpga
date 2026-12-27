-- vim: set foldmethod=marker foldmarker=--\ {{,--\ }} :
--
-- DVB FPGA
--
-- Copyright 2019-2022 by suoto <andre820@gmail.com>
--
-- This source describes Open Hardware and is licensed under the CERN-OHL-W v2.
--
-- You may redistribute and modify this source and make products using it under
-- the terms of the CERN-OHL-W v2 (https://ohwr.org/cern_ohl_w_v2.txt).
--
-- This source is distributed WITHOUT ANY EXPRESS OR IMPLIED WARRANTY, INCLUDING
-- OF MERCHANTABILITY, SATISFACTORY QUALITY AND FITNESS FOR A PARTICULAR PURPOSE.
-- Please see the CERN-OHL-W v2 for applicable conditions.
--
-- Source location: https://github.com/phase4ground/dvb_fpga
--
-- As per CERN-OHL-W v2 section 4.1, should You produce hardware based on this
-- source, You must maintain the Source Location visible on the external case of
-- the DVB Encoder or other products you make using this source.
---------------------------------
-- Block name and description --
--------------------------------

---------------
-- Libraries --
---------------
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.MATH_PI;
use ieee.math_real.MATH_SQRT_2;

library fpga_cores;
use fpga_cores.axi_pkg.all;
use fpga_cores.common_pkg.all;

use work.dvb_utils_pkg.all;
use work.plframe_header_pkg.all;
------------------------
-- Entity declaration --
------------------------
entity dummy_frame_generator is
  generic ( TDATA_WIDTH : natural := 32 );
  port (
    -- Usual ports
    clk            : in  std_logic;
    rst            : in  std_logic;
    -- Pulse to trigger generating a dummy frame
    generate_frame : in  std_logic;
    cfg_shift_reg_init      : in  std_logic_vector(17 downto 0) := (0 => '1', others => '0');
    -- AXI output
    m_tready       : in  std_logic;
    m_tvalid       : out std_logic;
    m_tlast        : out std_logic;
    m_tdata        : out std_logic_vector(TDATA_WIDTH - 1 downto 0));
end dummy_frame_generator;

architecture dummy_frame_generator of dummy_frame_generator is

  ---------------
  -- Constants --
  ---------------
  constant MOD_8PSK_MAP : std_logic_array_t(0 to 7)(TDATA_WIDTH - 1 downto 0) := (
    0 => std_logic_vector(sin(      MATH_PI / 4.0, TDATA_WIDTH/2) & cos(      MATH_PI / 4.0, TDATA_WIDTH/2)),
    1 => std_logic_vector(sin(5.0 * MATH_PI / 4.0, TDATA_WIDTH/2) & cos(5.0 * MATH_PI / 4.0, TDATA_WIDTH/2)),
    2 => std_logic_vector(sin(      MATH_PI / 4.0, TDATA_WIDTH/2) & cos(5.0 * MATH_PI / 4.0, TDATA_WIDTH/2)),
    3 => std_logic_vector(sin(5.0 * MATH_PI / 4.0, TDATA_WIDTH/2) & cos(      MATH_PI / 4.0, TDATA_WIDTH/2)),
    4 => std_logic_vector(sin(      MATH_PI / 4.0, TDATA_WIDTH/2) & cos(5.0 * MATH_PI / 4.0, TDATA_WIDTH/2)),
    5 => std_logic_vector(sin(5.0 * MATH_PI / 4.0, TDATA_WIDTH/2) & cos(      MATH_PI / 4.0, TDATA_WIDTH/2)),
    6 => std_logic_vector(sin(5.0 * MATH_PI / 4.0, TDATA_WIDTH/2) & cos(5.0 * MATH_PI / 4.0, TDATA_WIDTH/2)),
    7 => std_logic_vector(sin(      MATH_PI / 4.0, TDATA_WIDTH/2) & cos(      MATH_PI / 4.0, TDATA_WIDTH/2))
  );

  function get_encoded_header return std_logic_array_t is
    constant HEADER   : std_logic_vector := SOF & DUMMY_FRAME_PLS_CODE;
    variable result   : std_logic_array_t(0 to HEADER'length - 1)(TDATA_WIDTH - 1 downto 0);
    variable map_addr : integer;
  begin
    for i in HEADER'length - 1 downto 0 loop
      map_addr  := 2*(i mod 2) + to_integer(unsigned'((0 to 0 => HEADER(i))));
      result(i) := MOD_8PSK_MAP(map_addr);
    end loop;
    return result;
  end function;

  constant ENCODED_HEADER_ROM : std_logic_array_t := get_encoded_header;
  -- Payload length as defined in 5.5.1
  constant PAYLOAD_LENGTH     : integer := 36*90;
  constant DUMMY_FRAME_LENGTH : integer := ENCODED_HEADER_ROM'length + PAYLOAD_LENGTH;
  constant PAYLOAD_DATA       : std_logic_vector(TDATA_WIDTH - 1 downto 0) := std_logic_vector(
    to_signed_fixed_point(1.0 / MATH_SQRT_2, TDATA_WIDTH/2) &
    to_signed_fixed_point(1.0 / MATH_SQRT_2, TDATA_WIDTH/2)
  );

  -------------
  -- Signals --
  -------------
  -- Symbol counter, points at the symbol being read
  signal word_count   : unsigned(numbits(DUMMY_FRAME_LENGTH) - 1 downto 0);
  signal active       : std_logic;
  signal last_word    : std_logic;
  signal read_en      : std_logic;
  signal rom_addr     : std_logic_vector(numbits(ENCODED_HEADER_ROM'length) - 1 downto 0);

  -- Symbol read, aligned with the ROM output
  signal sym_tvalid   : std_logic;
  signal sym_tready   : std_logic;
  signal sym_tlast    : std_logic;
  signal sym_header   : std_logic;
  signal header_tdata : std_logic_vector(TDATA_WIDTH - 1 downto 0);

  signal scrambler_s  : axi_stream_data_bus_t(tdata(TDATA_WIDTH - 1 downto 0));
  signal scrambler_m  : axi_stream_data_bus_t(tdata(TDATA_WIDTH - 1 downto 0));

  -- Output comes from the header ROM until the header is complete, then from the scrambler until its tlast
  signal send_payload : std_logic;
  signal header_count : unsigned(numbits(ENCODED_HEADER_ROM'length) - 1 downto 0);
  signal m_tvalid_i   : std_logic;
  signal m_tlast_i    : std_logic;

begin

  -------------------
  -- Port mappings --
  -------------------
  header_rom_u : entity fpga_cores.rom_inference
  generic map (
    ROM_DATA     => ENCODED_HEADER_ROM,
    ROM_TYPE     => auto,
    OUTPUT_DELAY => 1)
  port map (
    clk    => clk,
    clken  => read_en,
    addr   => rom_addr,
    rddata => header_tdata);

  -- Everything but the header is scrambled, EN 302 307-1 section 5.5.4
  physical_layer_scrambler_u : entity work.axi_physical_layer_scrambler
    generic map (
      TDATA_WIDTH => TDATA_WIDTH,
      TID_WIDTH   => 1)
    port map (
      clk                => clk,
      rst                => rst,
      cfg_shift_reg_init => cfg_shift_reg_init,
      -- AXI input
      s_tvalid           => scrambler_s.tvalid,
      s_tready           => scrambler_s.tready,
      s_tlast            => scrambler_s.tlast,
      s_tdata            => scrambler_s.tdata,
      s_tid              => "0",
      -- AXI output
      m_tready           => scrambler_m.tready,
      m_tvalid           => scrambler_m.tvalid,
      m_tlast            => scrambler_m.tlast,
      m_tdata            => scrambler_m.tdata,
      m_tid              => open);

  ------------------------------
  -- Asynchronous assignments --
  ------------------------------
  last_word <= '1' when word_count = DUMMY_FRAME_LENGTH - 1 else '0';

  -- Move on only when the symbol already read has been taken
  read_en   <= sym_tready or not sym_tvalid;

  -- Keep ROM addr constant when not reading from it to reduce power
  rom_addr  <= std_logic_vector(word_count(rom_addr'range)) when word_count < ENCODED_HEADER_ROM'length else
               (others => '0');

  scrambler_s.tvalid <= sym_tvalid and not sym_header;
  scrambler_s.tlast  <= sym_tlast;
  scrambler_s.tdata  <= PAYLOAD_DATA;

  sym_tready         <= m_tready and not send_payload when sym_header = '1' else scrambler_s.tready;
  scrambler_m.tready <= m_tready and send_payload;

  m_tvalid_i <= scrambler_m.tvalid when send_payload = '1' else sym_tvalid and sym_header;
  m_tlast_i  <= scrambler_m.tvalid and scrambler_m.tlast and send_payload;

  m_tvalid   <= m_tvalid_i;
  m_tlast    <= m_tlast_i;
  m_tdata    <= (others => 'U') when m_tvalid_i = '0' else
                scrambler_m.tdata when send_payload = '1' else
                header_tdata;

  ---------------
  -- Processes --
  ---------------
  read_p : process(clk, rst)
  begin
    if rst = '1' then
      word_count <= (others => '0');
      active     <= '0';
      sym_tvalid <= '0';
      sym_tlast  <= '0';
      sym_header <= '0';
    elsif rising_edge(clk) then
      if active = '0' then
        active <= generate_frame;
      end if;

      if read_en = '1' then
        sym_tvalid <= active;
        sym_tlast  <= active and last_word;
        sym_header <= '0';

        if word_count < ENCODED_HEADER_ROM'length then
          sym_header <= active;
        end if;

        if active = '1' then
          word_count <= word_count + 1;
          if last_word = '1' then
            word_count <= (others => '0');
            active     <= generate_frame;
          end if;
        end if;
      end if;
    end if;
  end process;

  output_select_p : process(clk, rst)
  begin
    if rst = '1' then
      send_payload <= '0';
      header_count <= (others => '0');
    elsif rising_edge(clk) then
      if m_tvalid_i = '1' and m_tready = '1' then
        if send_payload = '1' then
          send_payload <= not m_tlast_i;
        elsif header_count = ENCODED_HEADER_ROM'length - 1 then
          header_count <= (others => '0');
          send_payload <= '1';
        else
          header_count <= header_count + 1;
        end if;
      end if;
    end if;
  end process;

end dummy_frame_generator;
