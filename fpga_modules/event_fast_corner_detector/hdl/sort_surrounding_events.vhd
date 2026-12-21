----------------------------------------------------------------------------------
--! @file        sort_surrounding_events.vhd
--! @brief       Sorts surrounding events by timestamp to form an index vector
--! @details     
--!              This module reads 4 event timestamps at a time and incrementally
--!              inserts them into a descending sorted list based on timestamp values.
--!              Once all timestamps from either the inner or outer circle are processed,
--!              the module outputs a vector of indices (`idx_vector`) representing
--!              the order of the timestamps.
--!
--!              The sorting logic adapts to different circle lengths based on the
--!              `sel_circle` signal, and supports flexible streak limits via generics.
--!
--! @author      Rodrigo Gordillo Durán    
----------------------------------------------------------------------------------

library IEEE;
use IEEE.STD_LOGIC_1164.all;

use IEEE.NUMERIC_STD.all;

library work;
use work.pkg_types.all;

----------------------------------------------------------------------------------
--! @brief       Collects and sorts timestamped events from circular masks
--! @details
--!              **Generics:**
--!               - inner_circle_length / outer_circle_length: Total points in each circle.
--!               - min_* / max_*_streak_length: Min/max arc lengths for each circle.
--!
--!              **Inputs:**
--!               - clk: Clock input signal.
--!               - rst: Synchronous active-low reset input.
--!               - sel_circle: Selects which circle to analyze (1 = inner, 0 = outer).
--!               - valid_read: Pulses high when a new batch of timestamps is available.
--!               - read_data_array: Array of 4 timestamps read from BRAM.
--!
--!              **Outputs:**
--!               - valid_sort: Asserted when the full set of timestamps has been sorted.
--!               - idx_vector: Output vector of indices (within the circle) sorted by timestamp (descending).
----------------------------------------------------------------------------------
entity sort_surrounding_events is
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
end sort_surrounding_events;

----------------------------------------------------------------------------------
--! @brief       Architecture definition of the module
--! @details
--!              This architecture implements a sorting mechanism tailored for event-based vision processing.
--!              It uses a shift-insertion method to keep a running list of timestamps sorted in descending order. It triggers 
--!              `valid_sort` when all relevant timestamps for a circle have been processed.
--!
--!              **Helper Functions:**
--!              - `insert_sorted`: Takes the current sorted timestamp-index vector and inserts a new batch of 4 timestamps.
--!              Ensures the output remains sorted in descending order, updating indices accordingly.
--!
--!              This design supports both 16-point (inner) and 20-point (outer) circle masks through generic parameters,
--!              and produces an index vector indicating temporal order, which is used in downstream feature detection logic.
----------------------------------------------------------------------------------
architecture Behavioral of sort_surrounding_events is

  --------------------------------------------------------------------------------
  --! @function    insert_sorted
  --! @brief       Inserts new timestamps into existing sorted vector (descending)
  --! @param       vec              Current sorted list of timestamp-index pairs
  --! @param       read_data_array  New 4 timestamps to insert
  --! @param       idx              Starting index offset
  --! @return      Updated sorted list of ts_idx_pair
  --------------------------------------------------------------------------------

  function insert_sorted(
    vec             : ts_idx_pair_vector;
    read_data_array : unsigned32_4el_array;
    idx             : integer
    ) return ts_idx_pair_vector is
    variable temp_vec : ts_idx_pair_vector(vec'range);
    variable n        : integer := vec'length;
  begin
    temp_vec := vec;
    for i in 3 downto 0 loop
      for j in n - 1 downto 0 loop
        if read_data_array(i) > temp_vec(j).ts and j > 0 then
          for k in 1 to j loop
            temp_vec(k-1) := temp_vec(k);
          end loop;
          temp_vec(j).ts  := read_data_array(i);
          temp_vec(j).idx := idx + i;
          exit;
        elsif read_data_array(i) > temp_vec(j).ts and j = 0 then
          temp_vec(j).ts  := read_data_array(i);
          temp_vec(j).idx := idx + i;
        end if;
      end loop;
    end loop;

    return temp_vec;
  end function;


  --------------------------------------------------------------------------------
  --! @signals: Signals definition
  --------------------------------------------------------------------------------

  signal c_ts_idx_pair_vector, n_ts_idx_pair_vector : ts_idx_pair_vector(max_outer_streak_length - 1 downto 0);

  signal c_idx, n_idx : integer := 0;

  signal c_valid_sort, n_valid_sort : std_logic;
  constant ts_idx_pair_zero : ts_idx_pair := (
    ts  => (others => '0'),
    idx => 0
    );
  constant zero_ts_idx_pair_vector : ts_idx_pair_vector(max_outer_streak_length - 1 downto 0) :=
    (others => ts_idx_pair_zero);


begin

  --------------------------------------------------------------------------------
  --! @outputs: Output signals assignment
  --------------------------------------------------------------------------------
  valid_sort <= c_valid_sort;

  gen_idx_map_inner : for i in 0 to max_outer_streak_length - 1 generate
  begin
    idx_vector(i) <= c_ts_idx_pair_vector(i).idx;
  end generate;

  --------------------------------------------------------------------------------
  -- @process sinc: Registers update
  --! @brief  Registers update.
  --------------------------------------------------------------------------------
  sinc : process(clk)
  begin
    if (rising_edge (clk)) then
      if(rst = '0') then

        c_idx        <= 0;
        c_valid_sort <= '0';

        for i in 0 to max_outer_streak_length - 1 loop
          c_ts_idx_pair_vector(i).ts  <= (others => '0');
          c_ts_idx_pair_vector(i).idx <= 0;
        end loop;

      else
        c_idx                <= n_idx;
        c_valid_sort         <= n_valid_sort;
        c_ts_idx_pair_vector <= n_ts_idx_pair_vector;

      end if;
    end if;
  end process;

  --------------------------------------------------------------------------------
  -- @process comb: Combinational logic
  --! @brief  Combinational logic.
  --------------------------------------------------------------------------------
  comb : process(valid_read, sel_circle, read_data_array,
                 c_idx, c_ts_idx_pair_vector)
  begin

    n_valid_sort         <= '0';
    n_ts_idx_pair_vector <= c_ts_idx_pair_vector;
    n_idx                <= 0;

    if (valid_read = '1') then
      n_idx <= c_idx + 4;

      n_ts_idx_pair_vector <=
        insert_sorted(c_ts_idx_pair_vector, read_data_array, c_idx);
      if (c_idx = 0) then
        n_ts_idx_pair_vector <=
          insert_sorted(zero_ts_idx_pair_vector, read_data_array, c_idx);
      end if;

      if (
        (c_idx = inner_circle_length - 4 and sel_circle = '0') or
        (c_idx = outer_circle_length - 4 and sel_circle = '1')
        ) then
        n_valid_sort <= '1';
        n_idx        <= 0;
      end if;
    end if;

  end process;

end Behavioral;











  --------------------------------------------------------------------------------
  -- @process addr_prep_proc: Calculates addresses to write new event and fetch circle data
  --------------------------------------------------------------------------------



















