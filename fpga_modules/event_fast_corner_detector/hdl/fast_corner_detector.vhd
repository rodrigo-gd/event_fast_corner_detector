----------------------------------------------------------------------------------
--! @file        fast_corner_detector.vhd
--! @brief       Core processing pipeline for FAST corner detection
--! @details     
--!              This top-level module orchestrates the full FAST detection pipeline,
--!              integrating five dedicated submodules to process one event at a time:
--!
--!              1. **read_surrounding_events** – Fetches surrounding timestamps from BRAM.
--!              2. **sort_surrounding_events** – Sorts the neighborhood events by recency.
--!              3. **detect_arcs_events** – Identifies valid contiguous arc streaks.
--!              4. **eval_streaks** – Evaluates the arc pattern to validate a corner.
--!              5. **update_corner_data** – Formats final corner information for output.
--!
--!              The pipeline is event-triggered and signals when it's ready for new input.
--!              Results include a 64-bit corner descriptor and a corner detection flag.
--!
--! @author      Rodrigo Gordillo Durán    
----------------------------------------------------------------------------------


library IEEE;
use IEEE.STD_LOGIC_1164.all;

use IEEE.NUMERIC_STD.all;

library work;
use work.pkg_types.all;

----------------------------------------------------------------------------------
--! @brief       Top-level FAST event processing core
--! @details
--!              **Generics:**
--!               - sensor_width / sensor_height : Camera resolution.
--!               - inner_circle_length / outer_circle_length: Total points in each circle.
--!               - min_* / max_*_streak_length: Min/max arc lengths for each circle.
--!
--!              **Inputs:**
--!               - clk: Clock input signal.
--!               - rst: Synchronous active-low reset input.
--!               - reg_0 to reg_3: Configuration registers (currently unused).
--!               - x, y: Event pixel coordinates.
--!               - pol: Event polarity (2 bits).
--!               - timestamp: Event timestamp (32-bit).
--!               - new_event: Triggers the start of a new detection cycle.
--!               - m_dina_*, m_dinb_*: 32-bit data output for read operations for each port and memory.
--!
--!              **Outputs:**
--!               - ready: Indicates module is idle and ready to accept a new event.
--!               - m_wea_*, m_web_*: Write enable signals (active-high) for each port.
--!               - m_addra_*, m_addrb_*: 16-bit addresses specifying read/write locations for each port.
--!               - m_douta_*, m_doutb_*: 32-bit data inputs for write operations for each port.
--!               - corner_data: Formatted 64-bit corner result (includes coordinates, polarity, and timestamp).
--!               - found_corner: Asserted when the current event qualifies as a corner.
----------------------------------------------------------------------------------

entity fast_corner_detector is

  generic (sensor_width            : integer := 240;
           sensor_height           : integer := 180;
           inner_circle_length     : integer := 16;
           outer_circle_length     : integer := 20;
           min_inner_streak_length : integer := 3;
           max_inner_streak_length : integer := 6;
           min_outer_streak_length : integer := 4;
           max_outer_streak_length : integer := 8
           );

  port (clk : in std_logic;
        rst : in std_logic;

        reg_0 : in std_logic_vector (31 downto 0);
        reg_1 : in std_logic_vector (31 downto 0);
        reg_2 : in std_logic_vector (31 downto 0);
        reg_3 : in std_logic_vector (31 downto 0);

        x         : in std_logic_vector (8 downto 0);
        y         : in std_logic_vector (8 downto 0);
        pol       : in std_logic_vector (1 downto 0);
        timestamp : in std_logic_vector (31 downto 0);

        new_event : in  std_logic;
        ready     : out std_logic;

        m_wea_1   : out std_logic_vector(0 downto 0);
        m_addra_1 : out std_logic_vector(15 downto 0);
        m_douta_1 : out std_logic_vector(31 downto 0);
        m_dina_1  : in  std_logic_vector(31 downto 0);
        m_web_1   : out std_logic_vector(0 downto 0);
        m_addrb_1 : out std_logic_vector(15 downto 0);
        m_doutb_1 : out std_logic_vector(31 downto 0);
        m_dinb_1  : in  std_logic_vector(31 downto 0);

        m_wea_2   : out std_logic_vector(0 downto 0);
        m_addra_2 : out std_logic_vector(15 downto 0);
        m_douta_2 : out std_logic_vector(31 downto 0);
        m_dina_2  : in  std_logic_vector(31 downto 0);
        m_web_2   : out std_logic_vector(0 downto 0);
        m_addrb_2 : out std_logic_vector(15 downto 0);
        m_doutb_2 : out std_logic_vector(31 downto 0);
        m_dinb_2  : in  std_logic_vector(31 downto 0);

        corner_data  : out std_logic_vector (63 downto 0);
        found_corner : out std_logic);

end fast_corner_detector;

----------------------------------------------------------------------------------
--! @brief       Architecture definition of the module
--! @details
--!              This architecture forms a five-stage pipelined system to detect corners in
--!              event-based vision data using the FAST algorithm. Each submodule operates on
--!              discrete tasks, and their outputs are passed forward stage-by-stage.
--!
--!              Pipeline Stages:
--!
--!              1. **read_surrounding_events:**
--!                  - Writes the new event timestamp to memory.
--!                  - Reads surrounding pixel timestamps from inner/outer circle masks.
--!                  - Asserts `valid_read` and outputs a batch of 4 timestamps.
--!
--!              2. **sort_surrounding_events:**
--!                  - Receives timestamp batches and inserts them into a descending-sorted vector.
--!                  - After all relevant timestamps are collected, outputs a sorted index vector.
--!
--!              3. **detect_arcs_events:**
--!                  - Analyzes sorted indices to detect whether a valid arc streak is present.
--!                  - Produces `found_streak` and `valid` indicators for streak validity.
--!
--!              4. **eval_streaks:**
--!                  - Uses the arc detection result and circle selection to finalize corner detection.
--!                  - Asserts `found_corner` when the arc meets configured criteria.
--!
--!              5. **update_corner_data:**
--!                  - Waits 10 cycles after `new_event` and outputs a formatted 64-bit `corner_data` word.
--!                  - This delay aligns output timing with `found_corner`.
--!
--!              Overall, the architecture is modular, clock-synchronized, and ready to interface
--!              with dual-port BRAMs and downstream processing blocks.
----------------------------------------------------------------------------------

architecture Behavioral of fast_corner_detector is

  component read_surrounding_events is
    generic (
      sensor_width        : integer := 346;
      sensor_height       : integer := 260;
      inner_circle_length : integer := 16;
      outer_circle_length : integer := 20
      );
    port (clk : in std_logic;
          rst : in std_logic;

          new_event : in std_logic;
          x         : in std_logic_vector (8 downto 0);
          y         : in std_logic_vector (8 downto 0);
          pol       : in std_logic_vector (1 downto 0);
          timestamp : in std_logic_vector (31 downto 0);

          m_wea_1   : out std_logic_vector(0 downto 0);
          m_addra_1 : out std_logic_vector(15 downto 0);
          m_douta_1 : out std_logic_vector(31 downto 0);
          m_dina_1  : in  std_logic_vector(31 downto 0);
          m_web_1   : out std_logic_vector(0 downto 0);
          m_addrb_1 : out std_logic_vector(15 downto 0);
          m_doutb_1 : out std_logic_vector(31 downto 0);
          m_dinb_1  : in  std_logic_vector(31 downto 0);

          m_wea_2   : out std_logic_vector(0 downto 0);
          m_addra_2 : out std_logic_vector(15 downto 0);
          m_douta_2 : out std_logic_vector(31 downto 0);
          m_dina_2  : in  std_logic_vector(31 downto 0);
          m_web_2   : out std_logic_vector(0 downto 0);
          m_addrb_2 : out std_logic_vector(15 downto 0);
          m_doutb_2 : out std_logic_vector(31 downto 0);
          m_dinb_2  : in  std_logic_vector(31 downto 0);

          sel_circle      : out std_logic;
          valid_read      : out std_logic;
          read_data_array : out unsigned32_4el_array;

          ready : out std_logic
          );
  end component;

  component sort_surrounding_events is
    generic (
      inner_circle_length     : integer := 16;
      outer_circle_length     : integer := 20;
      min_inner_streak_length : integer := 3;
      max_inner_streak_length : integer := 6;
      min_outer_streak_length : integer := 4;
      max_outer_streak_length : integer := 8
      );
    port (
      clk : in std_logic;
      rst : in std_logic;

      sel_circle      : in std_logic;
      valid_read      : in std_logic;
      read_data_array : in unsigned32_4el_array;

      valid_sort : out std_logic;
      idx_vector : out int_array(max_outer_streak_length - 1 downto 0)
      );
  end component;

  component detect_arcs_events is
    generic (
      inner_circle_length     : integer := 16;
      outer_circle_length     : integer := 20;
      min_inner_streak_length : integer := 3;
      max_inner_streak_length : integer := 6;
      min_outer_streak_length : integer := 4;
      max_outer_streak_length : integer := 8
      );
    port (clk : in std_logic;
          rst : in std_logic;

          valid_sort : in std_logic;
          sel_circle : in std_logic;
          idx_vector : in int_array(max_outer_streak_length - 1 downto 0);

          found_streak : out std_logic;
          valid        : out std_logic
          );
  end component;

  component update_corner_data is

    port (
      clk : in std_logic;
      rst : in std_logic;

      new_event : in std_logic;
      x         : in std_logic_vector (8 downto 0);
      y         : in std_logic_vector (8 downto 0);
      pol       : in std_logic_vector (1 downto 0);
      timestamp : in std_logic_vector (31 downto 0);

      corner_data : out std_logic_vector (63 downto 0)
      );
  end component;


  component eval_streaks is

    port (
      clk : in std_logic;
      rst : in std_logic;

      sel_circle : in std_logic;
      valid      : in std_logic;

      found_streak : in  std_logic;
      found_corner : out std_logic
      );
  end component;

--------------------------------------------------------------------------------
  -- @signals: Signals definition
  --------------------------------------------------------------------------------

  signal found_streak, sel_circle, first_element, last_element, valid_read, valid_sort, valid_streak : std_logic;
  signal read_data_array                                                                             : unsigned32_4el_array;
  signal idx_vector                                                                                  : int_array(max_outer_streak_length - 1 downto 0);
  constant zeros_6                                                                                   : std_logic_vector(5 downto 0) := (others => '0');

begin
----------------------------------------------------------------------------
  -- STAGE 1: Read Events From BRAM
  ----------------------------------------------------------------------------
  read_surrounding_events_inst : read_surrounding_events

    generic map (
      sensor_width        => sensor_width,
      sensor_height       => sensor_height,
      inner_circle_length => inner_circle_length,
      outer_circle_length => outer_circle_length
      )

    port map (
      clk => clk,
      rst => rst,

      new_event => new_event,
      x         => x,
      y         => y,
      pol       => pol,
      timestamp => timestamp,

      m_wea_1   => m_wea_1,
      m_addra_1 => m_addra_1,
      m_douta_1 => m_douta_1,
      m_dina_1  => m_dina_1,
      m_web_1   => m_web_1,
      m_addrb_1 => m_addrb_1,
      m_doutb_1 => m_doutb_1,
      m_dinb_1  => m_dinb_1,

      m_wea_2   => m_wea_2,
      m_addra_2 => m_addra_2,
      m_douta_2 => m_douta_2,
      m_dina_2  => m_dina_2,
      m_web_2   => m_web_2,
      m_addrb_2 => m_addrb_2,
      m_doutb_2 => m_doutb_2,
      m_dinb_2  => m_dinb_2,

      sel_circle => sel_circle,
      valid_read => valid_read,

      read_data_array => read_data_array,

      ready => ready
      );

  ----------------------------------------------------------------------------
  -- STAGE 2: Sort Events by Timestamp
  ----------------------------------------------------------------------------
  sort_surrounding_events_inst : sort_surrounding_events

    generic map (
      inner_circle_length     => inner_circle_length,
      outer_circle_length     => outer_circle_length,
      min_inner_streak_length => min_inner_streak_length,
      max_inner_streak_length => max_inner_streak_length,
      min_outer_streak_length => min_outer_streak_length,
      max_outer_streak_length => max_outer_streak_length
      )

    port map (
      clk => clk,
      rst => rst,

      sel_circle      => sel_circle,
      valid_read      => valid_read,
      read_data_array => read_data_array,

      valid_sort => valid_sort,
      idx_vector => idx_vector
      );

  ----------------------------------------------------------------------------
  -- STAGE 3: Detect Streaks in Sorted Indices
  ----------------------------------------------------------------------------

  detect_arcs_events_inst : detect_arcs_events
    generic map (
      inner_circle_length     => inner_circle_length,
      outer_circle_length     => outer_circle_length,
      min_inner_streak_length => min_inner_streak_length,
      max_inner_streak_length => max_inner_streak_length,
      min_outer_streak_length => min_outer_streak_length,
      max_outer_streak_length => max_outer_streak_length
      )
    port map (
      clk => clk,
      rst => rst,

      valid_sort => valid_sort,
      sel_circle => sel_circle,
      idx_vector => idx_vector,

      found_streak => found_streak,
      valid        => valid_streak
      );

  ----------------------------------------------------------------------------
  -- STAGE 4: Validate Streak as Corner
  ----------------------------------------------------------------------------
  eval_streaks_inst : eval_streaks

    port map (
      clk => clk,
      rst => rst,

      sel_circle   => sel_circle,
      found_streak => found_streak,
      valid        => valid_streak,

      found_corner => found_corner
      );
  ----------------------------------------------------------------------------
  -- STAGE 5: Prepare Corner Data Output
  ----------------------------------------------------------------------------
  update_corner_data_inst : update_corner_data

    port map (
      clk => clk,
      rst => rst,

      new_event => new_event,
      x         => x,
      y         => y,
      pol       => pol,
      timestamp => timestamp,

      corner_data => corner_data
      );



end Behavioral;









