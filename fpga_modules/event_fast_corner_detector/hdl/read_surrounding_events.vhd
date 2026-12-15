----------------------------------------------------------------------------------
--! @file        read_surrounding_events.vhd
--! @brief       Reads circular neighborhood timestamps from BRAM for event-based vision
--! @details     For each new event, the module writes its timestamp and then sequentially
--!              reads pixel timestamps from a circular neighborhood using dual-port BRAMs.
--!              Outputs timestamp batches and read status signals for downstream processing.
--! 
--! @author      Rodrigo Gordillo Durán    
----------------------------------------------------------------------------------

library IEEE;
use IEEE.STD_LOGIC_1164.ALL;

use IEEE.NUMERIC_STD.ALL;

library work;
use work.pkg_types.all;

----------------------------------------------------------------------------------
--! @brief       Accesses timestamp data from a circular pixel neighborhood for FAST feature extraction.
--! @details
--!              **Generics:**
--!               - sensor_width / sensor_height : Camera resolution.
--!               - inner_circle_length / outer_circle_length: Total points in each circle.
--!
--!              **Inputs:**
--!               - clk: Clock input signal.
--!               - rst: Synchronous active-low reset input.
--!               - x, y: Event pixel coordinates.
--!               - pol: Event polarity (2 bits).
--!               - timestamp: Event timestamp (32-bit).
--!               - new_event: Triggers the start of a new detection cycle.
--!               - m_dina_*, m_dinb_*: 32-bit data output for read operations for each port and memory.
--!
--!              **Outputs:**
--!               - m_wea_*, m_web_*: Write enable signals (active-high) for each port.
--!               - m_addra_*, m_addrb_*: 16-bit addresses specifying read/write locations for each port.
--!               - m_douta_*, m_doutb_*: 32-bit data inputs for write operations for each port.
--!               - sel_circle: Selects which circle to analyze (1 = inner, 0 = outer).
--!               - valid_read: Pulses high when a new batch of timestamps is available.
--!               - read_data_array: Array of 4 timestamps read from BRAM.
--!               - ready: Indicates module is idle and ready to accept a new event.
----------------------------------------------------------------------------------

entity read_surrounding_events is
  Generic (
    sensor_width        : integer := 240;
    sensor_height       : integer := 180;
    inner_circle_length : INTEGER := 16;
    outer_circle_length : INTEGER := 20
    );
  Port (clk : in STD_LOGIC;
        rst : in STD_LOGIC;

        new_event : in STD_LOGIC;
        x         : in STD_LOGIC_VECTOR (8 downto 0);
        y         : in STD_LOGIC_VECTOR (8 downto 0);
        pol       : in STD_LOGIC_VECTOR (1 downto 0);
        timestamp : in STD_LOGIC_VECTOR (31 downto 0);

        m_wea_1   : out STD_LOGIC_VECTOR(0 DOWNTO 0);
        m_addra_1 : out STD_LOGIC_VECTOR(15 DOWNTO 0);
        m_douta_1 : out STD_LOGIC_VECTOR(31 DOWNTO 0);
        m_dina_1  : in  STD_LOGIC_VECTOR(31 DOWNTO 0);
        m_web_1   : out STD_LOGIC_VECTOR(0 DOWNTO 0);
        m_addrb_1 : out STD_LOGIC_VECTOR(15 DOWNTO 0);
        m_doutb_1 : out STD_LOGIC_VECTOR(31 DOWNTO 0);
        m_dinb_1  : in  STD_LOGIC_VECTOR(31 DOWNTO 0);

        m_wea_2   : out STD_LOGIC_VECTOR(0 DOWNTO 0);
        m_addra_2 : out STD_LOGIC_VECTOR(15 DOWNTO 0);
        m_douta_2 : out STD_LOGIC_VECTOR(31 DOWNTO 0);
        m_dina_2  : in  STD_LOGIC_VECTOR(31 DOWNTO 0);
        m_web_2   : out STD_LOGIC_VECTOR(0 DOWNTO 0);
        m_addrb_2 : out STD_LOGIC_VECTOR(15 DOWNTO 0);
        m_doutb_2 : out STD_LOGIC_VECTOR(31 DOWNTO 0);
        m_dinb_2  : in  STD_LOGIC_VECTOR(31 DOWNTO 0);

        sel_circle      : out std_logic;
        valid_read      : out std_logic;
        read_data_array : out unsigned32_4el_array;
        ready           : out std_logic
        );
end read_surrounding_events;

----------------------------------------------------------------------------------
--! @brief       Architecture definition of the module
--! @details
--!              This architecture manages the retrieval of timestamp data from a circular neighborhood
--!              around an incoming event. It operates in two key processes:
--!
--!              1. **addr_prep_proc**: Computes memory addresses for reading and writing timestamps.
--!                  Begins with writing the current event’s timestamp and then iterates over circle points.
--!              2. **state_update_proc**: Loads 4-timestamp batches into the output array and asserts
--!                  `valid_read` when data is ready.
--!
--!              The module coordinates two BRAM interfaces, outputs batched timestamp data, and manages
--!              control signals indicating when it's ready for new events or valid data is available.
----------------------------------------------------------------------------------
architecture Behavioral of read_surrounding_events is

  --------------------------------------------------------------------------------
  -- @types: Types definition: Inner/Outer Circle Offset Coordinates 
  --------------------------------------------------------------------------------

  type coordinate is record  -- Point type
    x_off : signed(3 downto 0);
    y_off : signed(3 downto 0);
  end record;

  type circle3_type is array (0 to 15) of coordinate;
  type circle4_type is array (0 to 19) of coordinate;

  -- Predefined 16-point inner circle (radius ~3)
  constant circle3 : circle3_type := (
    (x_off => to_signed(0, 4), y_off => to_signed(3, 4)), (x_off => to_signed(1, 4), y_off => to_signed(3, 4)), (x_off => to_signed(2, 4), y_off => to_signed(2, 4)), (x_off => to_signed(3, 4), y_off => to_signed(1, 4)),
    (x_off => to_signed(3, 4), y_off => to_signed(0, 4)), (x_off => to_signed(3, 4), y_off => to_signed(-1, 4)), (x_off => to_signed(2, 4), y_off => to_signed(-2, 4)), (x_off => to_signed(1, 4), y_off => to_signed(-3, 4)),
    (x_off => to_signed(0, 4), y_off => to_signed(-3, 4)), (x_off => to_signed(-1, 4), y_off => to_signed(-3, 4)), (x_off => to_signed(-2, 4), y_off => to_signed(-2, 4)), (x_off => to_signed(-3, 4), y_off => to_signed(-1, 4)),
    (x_off => to_signed(-3, 4), y_off => to_signed(0, 4)), (x_off => to_signed(-3, 4), y_off => to_signed(1, 4)), (x_off => to_signed(-2, 4), y_off => to_signed(2, 4)), (x_off => to_signed(-1, 4), y_off => to_signed(3, 4))
    );

  -- Predefined 20-point outer circle (radius ~4)
  constant circle4 : circle4_type := (
    (x_off => to_signed(0, 4), y_off => to_signed(4, 4)), (x_off => to_signed(1, 4), y_off => to_signed(4, 4)), (x_off => to_signed(2, 4), y_off => to_signed(3, 4)), (x_off => to_signed(3, 4), y_off => to_signed(2, 4)),
    (x_off => to_signed(4, 4), y_off => to_signed(1, 4)), (x_off => to_signed(4, 4), y_off => to_signed(0, 4)), (x_off => to_signed(4, 4), y_off => to_signed(-1, 4)), (x_off => to_signed(3, 4), y_off => to_signed(-2, 4)),
    (x_off => to_signed(2, 4), y_off => to_signed(-3, 4)), (x_off => to_signed(1, 4), y_off => to_signed(-4, 4)), (x_off => to_signed(0, 4), y_off => to_signed(-4, 4)), (x_off => to_signed(-1, 4), y_off => to_signed(-4, 4)),
    (x_off => to_signed(-2, 4), y_off => to_signed(-3, 4)), (x_off => to_signed(-3, 4), y_off => to_signed(-2, 4)), (x_off => to_signed(-4, 4), y_off => to_signed(-1, 4)), (x_off => to_signed(-4, 4), y_off => to_signed(0, 4)),
    (x_off => to_signed(-4, 4), y_off => to_signed(1, 4)), (x_off => to_signed(-3, 4), y_off => to_signed(2, 4)), (x_off => to_signed(-2, 4), y_off => to_signed(3, 4)), (x_off => to_signed(-1, 4), y_off => to_signed(4, 4))
    );


  --------------------------------------------------------------------------------
  -- @signals: Signals definition
  --------------------------------------------------------------------------------

  -- Control flags
  signal c_read_flag, n_read_flag     : std_logic;
  signal c_write_flag, n_write_flag   : std_logic;
  signal c_enable_data, n_enable_data : std_logic;
  signal c_ready, n_ready             : std_logic;
  signal c_sel_circle, n_sel_circle   : std_logic;
  signal c_valid_read, n_valid_read   : std_logic;

  -- Event location & tracking indices
  signal c_addr_index, n_addr_index : integer := 0;
  signal c_data_index, n_data_index : integer := 0;
  signal c_x, n_x, c_y, n_y         : std_logic_vector (8 downto 0);  -- Event position
  -- BRAM addressing
  signal c_addra_1, n_addra_1,
    c_addrb_1, n_addrb_1,
    c_addra_2, n_addra_2,
    c_addrb_2, n_addrb_2 : std_logic_vector(15 downto 0);
  -- BRAM data interface
  signal c_dout, n_dout             : std_logic_vector (31 downto 0);  -- Data written to BRAM
  signal c_wea, n_wea, c_web, n_web : std_logic_vector (0 downto 0);  -- Enable writing/reading

  -- Timestamp batch for sorting
  signal c_read_data_array, n_read_data_array : unsigned32_4el_array;

begin

  --------------------------------------------------------------------------------
  -- @outputs: Output signals assignment
  --------------------------------------------------------------------------------
  read_data_array <= c_read_data_array;

  sel_circle <= c_sel_circle;
  valid_read <= c_valid_read;
  ready      <= c_ready;

  m_wea_1   <= c_wea;
  m_addra_1 <= c_addra_1;
  m_douta_1 <= c_dout;
  m_web_1   <= c_web;
  m_addrb_1 <= c_addrb_1;
  m_doutb_1 <= (others => '0');

  m_wea_2   <= c_wea;
  m_addra_2 <= c_addra_2;
  m_douta_2 <= c_dout;
  m_web_2   <= c_web;
  m_addrb_2 <= c_addrb_2;
  m_doutb_2 <= (others => '0');

  --------------------------------------------------------------------------------
  -- @process sinc: Registers update
  --! @brief  Registers update.
  --------------------------------------------------------------------------------
  sinc : process(clk)
  begin
    if (rising_edge (clk)) then
      if(rst = '0') then
        c_read_flag   <= '0';
        c_write_flag  <= '0';
        c_enable_data <= '0';
        c_ready       <= '1';
        c_sel_circle  <= '0';
        c_valid_read  <= '0';
        c_x           <= (others => '0');
        c_y           <= (others => '0');
        c_addr_index  <= 0;
        c_data_index  <= 0;
        c_addra_1     <= (others => '0');
        c_addrb_1     <= (others => '0');
        c_addra_2     <= (others => '0');
        c_addrb_2     <= (others => '0');
        c_dout        <= (others => '0');
        c_wea         <= "0";
        c_web         <= "0";

        for i in 0 to 3 loop
          c_read_data_array(i) <= (others => '0');
        end loop;

      else
        c_read_flag   <= n_read_flag;
        c_write_flag  <= n_write_flag;
        c_enable_data <= n_enable_data;
        c_ready       <= n_ready;
        c_sel_circle  <= n_sel_circle;
        c_valid_read  <= n_valid_read;
        c_x           <= n_x;
        c_y           <= n_y;
        c_addr_index  <= n_addr_index;
        c_data_index  <= n_data_index;
        c_addra_1     <= n_addra_1;
        c_addrb_1     <= n_addrb_1;
        c_addra_2     <= n_addra_2;
        c_addrb_2     <= n_addrb_2;
        c_dout        <= n_dout;
        c_wea         <= n_wea;
        c_web         <= n_web;

        c_read_data_array <= n_read_data_array;

      end if;
    end if;
  end process;

  --------------------------------------------------------------------------------
  -- @process addr_prep_proc: Calculates addresses to write new event and fetch circle data
  --! @brief  Calculates addresses to write new event and fetch circle data.
  --------------------------------------------------------------------------------
  addr_prep_proc : process(new_event, x, y, timestamp,
                           c_addra_1, c_addrb_1, c_addra_2, c_addrb_2, c_read_flag, c_addr_index, c_x, c_y, c_dout, c_ready)
  begin
    n_addra_1     <= c_addra_1;
    n_addrb_1     <= c_addrb_1;
    n_addra_2     <= c_addra_2;
    n_addrb_2     <= c_addrb_2;
    n_read_flag   <= c_read_flag;
    n_addr_index  <= c_addr_index;
    n_x           <= c_x;
    n_y           <= c_y;
    n_dout        <= c_dout;
    n_wea         <= "0";
    n_web         <= "0";
    n_ready       <= c_ready;
    n_enable_data <= '0';

    if (new_event = '1') then
      -- Write the timestamp to BRAM (x,y)
      n_addra_1 <= std_logic_vector(to_unsigned(to_integer(unsigned(y)) * sensor_width + to_integer(unsigned(x)), 16));
      n_addra_2 <= std_logic_vector(to_unsigned(to_integer(unsigned(y)) * sensor_width + to_integer(unsigned(x)), 16));
      n_dout    <= timestamp;
      n_wea     <= "1";
      if (to_integer(unsigned(x)) >= 4 and to_integer(unsigned(x)) <= sensor_width - 5 and
          to_integer(unsigned(y)) >= 4 and to_integer(unsigned(y)) <= sensor_height - 5) then
        n_x         <= x;
        n_y         <= y;
        n_read_flag <= '1';
        n_ready     <= '0';
      end if;
    end if;

    if (c_read_flag = '1') then
      n_addr_index <= c_addr_index + 4;

      if (c_addr_index < inner_circle_length) then
        n_addra_1 <= std_logic_vector(to_unsigned((to_integer(unsigned(c_y)) + to_integer(circle3(c_addr_index).y_off)) * sensor_width +
                                                  to_integer(unsigned(c_x)) + to_integer(circle3(c_addr_index).x_off), 16));
        n_addrb_1 <= std_logic_vector(to_unsigned((to_integer(unsigned(c_y)) + to_integer(circle3(c_addr_index + 1).y_off)) * sensor_width +
                                                  to_integer(unsigned(c_x)) + to_integer(circle3(c_addr_index + 1).x_off), 16));
        n_addra_2 <= std_logic_vector(to_unsigned((to_integer(unsigned(c_y)) + to_integer(circle3(c_addr_index + 2).y_off)) * sensor_width +
                                                  to_integer(unsigned(c_x)) + to_integer(circle3(c_addr_index + 2).x_off), 16));
        n_addrb_2 <= std_logic_vector(to_unsigned((to_integer(unsigned(c_y)) + to_integer(circle3(c_addr_index + 3).y_off)) * sensor_width +
                                                  to_integer(unsigned(c_x)) + to_integer(circle3(c_addr_index + 3).x_off), 16));
      elsif (c_addr_index < inner_circle_length + outer_circle_length) then
        n_addra_1 <= std_logic_vector(to_unsigned((to_integer(unsigned(c_y)) + to_integer(circle4(c_addr_index - inner_circle_length).y_off)) * sensor_width +
                                                  to_integer(unsigned(c_x)) + to_integer(circle4(c_addr_index - inner_circle_length).x_off), 16));
        n_addrb_1 <= std_logic_vector(to_unsigned((to_integer(unsigned(c_y)) + to_integer(circle4(c_addr_index - inner_circle_length + 1).y_off)) * sensor_width +
                                                  to_integer(unsigned(c_x)) + to_integer(circle4(c_addr_index - inner_circle_length + 1).x_off), 16));
        n_addra_2 <= std_logic_vector(to_unsigned((to_integer(unsigned(c_y)) + to_integer(circle4(c_addr_index - inner_circle_length + 2).y_off)) * sensor_width +
                                                  to_integer(unsigned(c_x)) + to_integer(circle4(c_addr_index - inner_circle_length + 2).x_off), 16));
        n_addrb_2 <= std_logic_vector(to_unsigned((to_integer(unsigned(c_y)) + to_integer(circle4(c_addr_index - inner_circle_length + 3).y_off)) * sensor_width +
                                                  to_integer(unsigned(c_x)) + to_integer(circle4(c_addr_index - inner_circle_length + 3).x_off), 16));
      end if;

      if (c_addr_index = 4) then
        n_enable_data <= '1';
      end if;

      if (c_addr_index = inner_circle_length + outer_circle_length - 4
          ) then
        n_addr_index <= 0;
        n_read_flag  <= '0';
        n_ready      <= '1';
      end if;
    end if;
  end process;

  --------------------------------------------------------------------------------
  -- @process state_update_proc: Loads read timestamps into output batch (4 at a time)
  --! @brief  Loads read timestamps into output batch (4 at a time).
  --------------------------------------------------------------------------------
  state_update_proc : process(m_dina_1, m_dinb_1, m_dina_2, m_dinb_2,
                              c_enable_data, c_valid_read, c_sel_circle, c_read_data_array, c_data_index, c_write_flag)
  begin
    -- Default assignments
    n_sel_circle      <= c_sel_circle;
    n_valid_read      <= c_valid_read;
    n_read_data_array <= c_read_data_array;
    n_data_index      <= c_data_index;
    n_write_flag      <= c_write_flag;

    if (c_enable_data = '1') then
      n_write_flag <= '1';
    end if;

    if (c_write_flag = '1') then
      n_valid_read <= '1';
      n_data_index <= c_data_index + 4;

      n_read_data_array(0) <= unsigned(m_dina_1);
      n_read_data_array(1) <= unsigned(m_dinb_1);
      n_read_data_array(2) <= unsigned(m_dina_2);
      n_read_data_array(3) <= unsigned(m_dinb_2);
    end if;

    if (c_data_index = 0) then
      n_sel_circle <= '0';
    elsif (c_data_index = inner_circle_length + 4) then
      n_sel_circle <= '1';
    elsif (c_data_index = inner_circle_length + outer_circle_length - 4) then
      n_write_flag <= '0';
    elsif (c_data_index = inner_circle_length + outer_circle_length) then
      n_valid_read <= '0';
      n_data_index <= 0;
    end if;

  end process;

end Behavioral;




