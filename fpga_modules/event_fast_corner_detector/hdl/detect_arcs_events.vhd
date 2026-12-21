----------------------------------------------------------------------------------
--! @file        detect_arcs_events.vhd
--! @brief       Streak Detection Logic for Circular Arc Events
--! @details     
--!              This module analyzes timestamp index sequences from either an inner
--!              or outer circle to detect temporal arcs (streaks) in event-based
--!              vision systems. It receives a sorted vector of indices, identifies candidate arcs 
--!              using a circular window, and evaluates them against configurable 
--!              minimum and maximum streak lengths. The detection logic supports 
--!              wrap-around conditions in the circular mask.
--!
--! @author      Rodrigo Gordillo Durán    
----------------------------------------------------------------------------------


library IEEE;
use IEEE.STD_LOGIC_1164.all;

use IEEE.NUMERIC_STD.all;

--! Use custom type package
library work;
use work.pkg_types.all;

----------------------------------------------------------------------------------
--! @brief       Evaluates sorted event indices to detect valid temporal arcs
--! @details
--!              **Generics:**
--!               - inner_circle_length / outer_circle_length: Total points in each circle.
--!               - min_* / max_*_streak_length: Min/max arc lengths for each circle.
--!
--!              **Inputs:**
--!               - clk: Clock input signal.
--!               - rst: Synchronous active-low reset input.
--!               - valid_sort: Asserted when the full set of timestamps has been sorted.
--!               - sel_circle: Selects which circle to analyze (1 = inner, 0 = outer).
--!              - idx_vector: Input vector of indices (within the circle) sorted by timestamp (descending).
--!
--!              **Outputs:**
--!               - found_streak: Pulses high when a valid arc is detected.
--!               - valid: Indicates output data (`found_streak`) is synchronized and stable.
----------------------------------------------------------------------------------
entity detect_arcs_events is
  generic (
    inner_circle_length     : integer := 16;
    outer_circle_length     : integer := 20;
    min_inner_streak_length : integer := 3;
    max_inner_streak_length : integer := 6;
    min_outer_streak_length : integer := 4;
    max_outer_streak_length : integer := 8
    );
  port (
    clk          : in  std_logic;
    rst          : in  std_logic;
    valid_sort   : in  std_logic;
    sel_circle   : in  std_logic;
    idx_vector   : in  int_array(max_outer_streak_length - 1 downto 0);
    found_streak : out std_logic;
    valid        : out std_logic
    );

end detect_arcs_events;

----------------------------------------------------------------------------------
--! @brief       Architecture definition of the module
--! @details
--!              This architecture uses a 5-stage FSM to analyze a sorted index vector
--!              and determine whether a valid temporal arc (streak) exists. It is
--!              configurable for inner or outer circular masks and handles wrap-around logic.
--!
--!              **FSM States:**
--!              1. **IDLE**: Waits for a new input vector (`valid_sort`).
--!              2. **STEP_1**: Calculates minimum index arrays.
--!              3. **STEP_2**: Calculates maximum index arrays.
--!              4. **STEP_3**: Extracts upper/lower candidate indices near the circle midpoint.
--!              5. **EVAL_STREAK**: Validates the candidate arc using strict bounds checking.
--!
--!              **Helper Functions:**
--!              - `min_idx_vector`, `max_idx_vector`: Track index range over sliding windows.
--!              - `min_upper_idx_vector`, `max_lower_idx_vector`: Special-case logic for arcs crossing the midpoint.
--!              - `detect_streak`: Final check that confirms whether a valid arc exists based on:
--!              - Sequential spread of indices
--!              - Wrap-around constraints
--!
--!              If a valid arc is detected, `found_streak` pulses high and `valid` is asserted.
--!              This result is then passed to the final evaluation stage of the pipeline.
----------------------------------------------------------------------------------
architecture Behavioral of detect_arcs_events is

  --------------------------------------------------------------------------------
  -- @function    min_idx_vector
  -- @brief       Computes the minimum value over sliding windows of the input vector
  -- @param       input_vec   Input vector of integers
  -- @param       max_length  Maximum window size
  -- @param       min_length  Minimum window size
  -- @return      Vector of minimum values for each window size from max_length to min_length
  --------------------------------------------------------------------------------
  function min_idx_vector(input_vec : int_array; max_length : integer; min_length : integer) return int_array is
    variable min_idx_array : int_array(max_length - min_length downto 0) := (others => 0);
    variable start_idx     : integer                                     := input_vec'length - 1;
    variable end_idx       : integer;
  begin

    for i in 0 to max_length - min_length loop
      min_idx_array(i) := input_vec(start_idx);
      end_idx          := input_vec'length - i - min_length;
      for j in start_idx - 1 downto end_idx loop
        if input_vec(j) < min_idx_array(i) then
          min_idx_array(i) := input_vec(j);
        end if;
      end loop;
    end loop;

    return min_idx_array;
  end function;

  --------------------------------------------------------------------------------
  -- @function    max_idx_vector
  -- @brief       Computes the maximum value over sliding windows of the input vector
  -- @param       input_vec   Input vector of integers
  -- @param       max_length  Maximum window size
  -- @param       min_length  Minimum window size
  -- @return      Vector of maximum values for each window size from max_length to min_length
  --------------------------------------------------------------------------------
  function max_idx_vector(input_vec : int_array; max_length : integer; min_length : integer) return int_array is
    variable max_idx_array : int_array(max_length - min_length downto 0) := (others => 0);
    variable start_idx     : integer                                     := input_vec'length - 1;
    variable end_idx       : integer;
  begin

    for i in 0 to max_length - min_length loop
      max_idx_array(i) := input_vec(start_idx);
      end_idx          := input_vec'length - i - min_length;
      for j in start_idx - 1 downto end_idx loop
        if input_vec(j) > max_idx_array(i) then
          max_idx_array(i) := input_vec(j);
        end if;
      end loop;
    end loop;

    return max_idx_array;
  end function;

  --------------------------------------------------------------------------------
  -- @function    min_upper_idx_vector_candidates
  -- @brief       Filters values above a midpoint; replaces others with circular limit
  -- @param       input_vec     Input vector of integers
  -- @param       max_length    Maximum streak length
  -- @param       min_length    Minimum streak length
  -- @param       circ_length   Circular limit value
  -- @param       mid_point     Threshold above which values are preserved
  -- @return      Filtered vector with values > mid_point or circ_length otherwise
  --------------------------------------------------------------------------------
  function min_upper_idx_vector_candidates(
    input_vec   : int_array;
    max_length  : integer;
    min_length  : integer;
    circ_length : integer;
    mid_point   : integer
    ) return int_array is
    variable min_upper_idx_vector_candidates_array : int_array(max_outer_streak_length - 1 downto 0) := (others => 0);
    variable end_idx                               : integer                                         := input_vec'length - max_length;
    variable start_idx                             : integer                                         := input_vec'length - 1;
  begin

    for i in start_idx downto end_idx loop
      if input_vec(i) > mid_point then
        min_upper_idx_vector_candidates_array(i) := input_vec(i);
      else
        min_upper_idx_vector_candidates_array(i) := circ_length;
      end if;
    end loop;
    return min_upper_idx_vector_candidates_array;
  end function;

  --------------------------------------------------------------------------------
  -- @function    min_upper_idx_vector
  -- @brief       Computes minimum values above a circular boundary over variable-length windows
  -- @param       input_vec     Input vector of integers
  -- @param       max_length    Maximum window size
  -- @param       min_length    Minimum window size
  -- @param       circ_length   Circular limit value (used as initial max)
  -- @return      Vector of minimum values for each window size using circular wrap-around
  --------------------------------------------------------------------------------
  function min_upper_idx_vector(input_vec : int_array; max_length : integer; min_length : integer; circ_length : integer) return int_array is
    variable min_upper_idx_array : int_array(max_length - min_length downto 0) := (others => 0);
    variable start_idx           : integer                                     := input_vec'length - 1;
    variable end_idx             : integer;
    constant end_idx_aux         : integer                                     := input_vec'length - min_length;
  begin

    for i in 0 to max_length - min_length loop
      min_upper_idx_array(i) := circ_length - 1;
      end_idx                := end_idx_aux - i;
      for j in start_idx downto end_idx loop
        if input_vec(j) < min_upper_idx_array(i) then
          min_upper_idx_array(i) := input_vec(j);
        end if;
      end loop;
    end loop;

    return min_upper_idx_array;
  end function;

  --------------------------------------------------------------------------------
  -- @function    max_lower_idx_vector_candidates
  -- @brief       Filters values below a midpoint; replaces others with 0
  -- @param       input_vec     Input vector of integers
  -- @param       max_length    Maximum streak length
  -- @param       min_length    Minimum streak length
  -- @param       circ_length   Circular limit value
  -- @param       mid_point     Threshold below which values are preserved
  -- @return      Filtered vector with values < mid_point or 0 otherwise
  --------------------------------------------------------------------------------
  function max_lower_idx_vector_candidates(
    input_vec   : int_array;
    max_length  : integer;
    min_length  : integer;
    circ_length : integer;
    mid_point   : integer
    ) return int_array is
    variable min_upper_idx_vector_candidates_array : int_array(max_outer_streak_length - 1 downto 0) := (others => 0);
    variable end_idx                               : integer                                         := input_vec'length - max_length;
    variable start_idx                             : integer                                         := input_vec'length - 1;
  begin

    for i in start_idx downto end_idx loop
      if input_vec(i) <= mid_point then
        min_upper_idx_vector_candidates_array(i) := input_vec(i);
      else
        min_upper_idx_vector_candidates_array(i) := 0;
      end if;
    end loop;
    return min_upper_idx_vector_candidates_array;
  end function;

  --------------------------------------------------------------------------------
  -- @function    max_lower_idx_vector
  -- @brief       Computes maximum values below a circular boundary over variable-length windows
  -- @param       input_vec     Input vector of integers
  -- @param       max_length    Maximum window size
  -- @param       min_length    Minimum window size
  -- @param       circ_length   Circular limit value (used as max bound)
  -- @return      Vector of maximum values for each window size using circular wrap-around
  --------------------------------------------------------------------------------
  function max_lower_idx_vector(input_vec : int_array; max_length : integer; min_length : integer; circ_length : integer) return int_array is
    variable max_lower_idx_array : int_array(max_length - min_length downto 0) := (others => 0);
    variable start_idx           : integer                                     := input_vec'length - 1;
    variable end_idx             : integer;
    constant end_idx_aux         : integer                                     := input_vec'length - min_length;
  begin

    for i in 0 to max_length - min_length loop
      max_lower_idx_array(i) := 0;
      end_idx                := end_idx_aux - i;
      for j in start_idx downto end_idx loop
        if input_vec(j) > max_lower_idx_array(i) then
          max_lower_idx_array(i) := input_vec(j);
        end if;
      end loop;
    end loop;

    return max_lower_idx_array;
  end function;

  --------------------------------------------------------------------------------
  -- @function    detect_streak
  -- @brief       Detects if any sliding window contains a full consecutive streak or wrap-around
  -- @param       min_idx_array        Minimum values vector
  -- @param       max_idx_array        Maximum values vector
  -- @param       min_upper_idx_array  Minimum upper bound values vector
  -- @param       max_lower_idx_array  Maximum lower bound values vector
  -- @param       max_length           Maximum streak length
  -- @param       min_length           Minimum streak length
  -- @param       circ_length          Circular boundary size
  -- @return      '1' if valid streak is found, else '0'
  --------------------------------------------------------------------------------
  function detect_streak(min_idx_array : int_array; max_idx_array : int_array; min_upper_idx_array : int_array; max_lower_idx_array : int_array;
                         max_length    : integer; min_length : integer; circ_length : integer) return std_logic is
  begin
    for i in min_length to max_length loop
      if(max_idx_array(i - min_length) - min_idx_array(i - min_length) = i - 1 or
         (max_lower_idx_array(i - min_length) + circ_length - min_upper_idx_array(i - min_length) = i - 1 and min_idx_array(i - min_length) = 0 and max_idx_array(i - min_length) = circ_length - 1)
         ) then
        return '1';
      end if;
    end loop;

    return '0';
  end function;





  --------------------------------------------------------------------------------
  -- @types: Types definition: Possible tates 
  --------------------------------------------------------------------------------
  type state_type is (IDLE, STEP_1, STEP_2, STEP_3, EVAL_STREAK);

  --------------------------------------------------------------------------------
  -- @signals: Signals definition
  --------------------------------------------------------------------------------

  -- Control and data signals
  signal c_state, n_state               : state_type;
  signal c_found_streak, n_found_streak : std_logic;
  signal c_valid, n_valid               : std_logic;

  -- Various intermediate arrays for storing min/max, upper/lower candidate indices for streak detection
  signal c_idx_vector_inner, n_idx_vector_inner : int_array(max_outer_streak_length - 1 downto 0);
  signal c_idx_vector_outer, n_idx_vector_outer : int_array(max_outer_streak_length - 1 downto 0);

  signal c_min_upper_idx_array_candidates_inner, n_min_upper_idx_array_candidates_inner : int_array(max_outer_streak_length - 1 downto 0);
  signal c_max_lower_idx_array_candidates_inner, n_max_lower_idx_array_candidates_inner : int_array(max_outer_streak_length - 1 downto 0);
  signal c_min_upper_idx_array_candidates_outer, n_min_upper_idx_array_candidates_outer : int_array(max_outer_streak_length - 1 downto 0);
  signal c_max_lower_idx_array_candidates_outer, n_max_lower_idx_array_candidates_outer : int_array(max_outer_streak_length - 1 downto 0);

  signal c_min_idx_vector_inner, n_min_idx_vector_inner             : int_array(max_inner_streak_length - min_inner_streak_length downto 0);
  signal c_min_upper_idx_vector_inner, n_min_upper_idx_vector_inner : int_array(max_inner_streak_length - min_inner_streak_length downto 0);
  signal c_max_idx_vector_inner, n_max_idx_vector_inner             : int_array(max_inner_streak_length - min_inner_streak_length downto 0);
  signal c_max_lower_idx_vector_inner, n_max_lower_idx_vector_inner : int_array(max_inner_streak_length - min_inner_streak_length downto 0);

  signal c_min_idx_vector_outer, n_min_idx_vector_outer             : int_array(max_outer_streak_length - min_outer_streak_length downto 0);
  signal c_min_upper_idx_vector_outer, n_min_upper_idx_vector_outer : int_array(max_outer_streak_length - min_outer_streak_length downto 0);
  signal c_max_idx_vector_outer, n_max_idx_vector_outer             : int_array(max_outer_streak_length - min_outer_streak_length downto 0);
  signal c_max_lower_idx_vector_outer, n_max_lower_idx_vector_outer : int_array(max_outer_streak_length - min_outer_streak_length downto 0);

  constant mid_point_inner : integer := inner_circle_length / 2 - 1;
  constant mid_point_outer : integer := outer_circle_length / 2 - 1;

begin

  --------------------------------------------------------------------------------
  -- @outputs: Output signals assignment
  --! @brief   Updates the AXI read data bus with the selected register content.
  --------------------------------------------------------------------------------
  found_streak <= c_found_streak;
  valid        <= c_valid;

  --------------------------------------------------------------------------------
  -- @process sinc: Registers update
  --! @brief  Registers update.
  --------------------------------------------------------------------------------
  sinc : process(clk)
  begin
    if (rising_edge (clk)) then
      if(rst = '0') then
        c_found_streak <= '0';
        c_valid        <= '0';
        c_state        <= IDLE;
        for i in 0 to max_outer_streak_length - 1 loop
          c_idx_vector_inner(i) <= 0;
          c_idx_vector_outer(i) <= 0;

          c_min_upper_idx_array_candidates_inner(i) <= 0;
          c_max_lower_idx_array_candidates_inner(i) <= 0;
          c_min_upper_idx_array_candidates_outer(i) <= 0;
          c_max_lower_idx_array_candidates_outer(i) <= 0;
        end loop;

        for i in 0 to max_inner_streak_length - min_inner_streak_length loop
          c_min_idx_vector_inner(i)       <= 0;
          c_min_upper_idx_vector_inner(i) <= 0;
          c_max_idx_vector_inner(i)       <= 0;
          c_max_lower_idx_vector_inner(i) <= 0;
        end loop;

        for i in 0 to max_outer_streak_length - min_outer_streak_length loop
          c_min_idx_vector_outer(i)       <= 0;
          c_min_upper_idx_vector_outer(i) <= 0;
          c_max_idx_vector_outer(i)       <= 0;
          c_max_lower_idx_vector_outer(i) <= 0;
        end loop;
      else
        c_found_streak <= n_found_streak;
        c_valid        <= n_valid;
        c_state        <= n_state;

        c_idx_vector_inner <= n_idx_vector_inner;
        c_idx_vector_outer <= n_idx_vector_outer;

        c_min_upper_idx_array_candidates_inner <= n_min_upper_idx_array_candidates_inner;
        c_max_lower_idx_array_candidates_inner <= n_max_lower_idx_array_candidates_inner;
        c_min_upper_idx_array_candidates_outer <= n_min_upper_idx_array_candidates_outer;
        c_max_lower_idx_array_candidates_outer <= n_max_lower_idx_array_candidates_outer;

        c_min_idx_vector_inner       <= n_min_idx_vector_inner;
        c_min_upper_idx_vector_inner <= n_min_upper_idx_vector_inner;
        c_max_idx_vector_inner       <= n_max_idx_vector_inner;
        c_max_lower_idx_vector_inner <= n_max_lower_idx_vector_inner;

        c_min_idx_vector_outer       <= n_min_idx_vector_outer;
        c_min_upper_idx_vector_outer <= n_min_upper_idx_vector_outer;
        c_max_idx_vector_outer       <= n_max_idx_vector_outer;
        c_max_lower_idx_vector_outer <= n_max_lower_idx_vector_outer;
      end if;
    end if;
  end process;

  --------------------------------------------------------------------------------
  -- @process comb: Combinational logic
  --! @brief  Combinational logic.
  --------------------------------------------------------------------------------
  comb : process(valid_sort, sel_circle, idx_vector,
                 c_state,
                 c_idx_vector_inner, c_idx_vector_outer,
                 c_min_upper_idx_array_candidates_inner, c_max_lower_idx_array_candidates_inner,
                 c_min_upper_idx_array_candidates_outer, c_max_lower_idx_array_candidates_outer,
                 c_min_idx_vector_inner, c_min_upper_idx_vector_inner, c_max_idx_vector_inner, c_max_lower_idx_vector_inner,
                 c_min_idx_vector_outer, c_min_upper_idx_vector_outer, c_max_idx_vector_outer, c_max_lower_idx_vector_outer)

  begin

    n_found_streak <= '0';
    n_valid        <= '0';
    n_state        <= c_state;

    n_idx_vector_inner <= c_idx_vector_inner;
    n_idx_vector_outer <= c_idx_vector_outer;

    n_min_upper_idx_array_candidates_inner <= c_min_upper_idx_array_candidates_inner;
    n_max_lower_idx_array_candidates_inner <= c_max_lower_idx_array_candidates_inner;
    n_min_upper_idx_array_candidates_outer <= c_min_upper_idx_array_candidates_outer;
    n_max_lower_idx_array_candidates_outer <= c_max_lower_idx_array_candidates_outer;

    n_min_idx_vector_inner       <= c_min_idx_vector_inner;
    n_min_upper_idx_vector_inner <= c_min_upper_idx_vector_inner;
    n_max_idx_vector_inner       <= c_max_idx_vector_inner;
    n_max_lower_idx_vector_inner <= c_max_lower_idx_vector_inner;

    n_min_idx_vector_outer       <= c_min_idx_vector_outer;
    n_min_upper_idx_vector_outer <= c_min_upper_idx_vector_outer;
    n_max_idx_vector_outer       <= c_max_idx_vector_outer;
    n_max_lower_idx_vector_outer <= c_max_lower_idx_vector_outer;

    case c_state is
      when IDLE =>
        if valid_sort = '1' then

          n_state <= STEP_1;

          if (sel_circle = '0') then
            n_idx_vector_inner     <= idx_vector;
            n_min_idx_vector_inner <= min_idx_vector(idx_vector, max_inner_streak_length, min_inner_streak_length);
          else
            n_idx_vector_outer     <= idx_vector;
            n_min_idx_vector_outer <= min_idx_vector(idx_vector, max_outer_streak_length, min_outer_streak_length);
          end if;

        end if;

      when STEP_1 =>

        n_state <= STEP_2;

        if (sel_circle = '1') then
          n_max_idx_vector_inner <= max_idx_vector(c_idx_vector_inner, max_inner_streak_length, min_inner_streak_length);
        else
          n_max_idx_vector_outer <= max_idx_vector(c_idx_vector_outer, max_outer_streak_length, min_outer_streak_length);
        end if;

      when STEP_2 =>

        n_state <= STEP_3;

        if (sel_circle = '1') then
          n_min_upper_idx_array_candidates_inner <= min_upper_idx_vector_candidates(c_idx_vector_inner, max_inner_streak_length, min_inner_streak_length, inner_circle_length, mid_point_inner);
          n_max_lower_idx_array_candidates_inner <= max_lower_idx_vector_candidates(c_idx_vector_inner, max_inner_streak_length, min_inner_streak_length, inner_circle_length, mid_point_inner);
        else
          n_min_upper_idx_array_candidates_outer <= min_upper_idx_vector_candidates(c_idx_vector_outer, max_outer_streak_length, min_outer_streak_length, outer_circle_length, mid_point_outer);
          n_max_lower_idx_array_candidates_outer <= max_lower_idx_vector_candidates(c_idx_vector_outer, max_outer_streak_length, min_outer_streak_length, outer_circle_length, mid_point_outer);
        end if;


      when STEP_3 =>

        n_state <= EVAL_STREAK;

        if (sel_circle = '1') then
          n_min_upper_idx_vector_inner <= min_upper_idx_vector(c_min_upper_idx_array_candidates_inner, max_inner_streak_length, min_inner_streak_length, inner_circle_length);
          n_max_lower_idx_vector_inner <= max_lower_idx_vector(c_max_lower_idx_array_candidates_inner, max_inner_streak_length, min_inner_streak_length, inner_circle_length);

        else
          n_min_upper_idx_vector_outer <= min_upper_idx_vector(c_min_upper_idx_array_candidates_outer, max_outer_streak_length, min_outer_streak_length, outer_circle_length);
          n_max_lower_idx_vector_outer <= max_lower_idx_vector(c_max_lower_idx_array_candidates_outer, max_outer_streak_length, min_outer_streak_length, outer_circle_length);
        end if;


      when EVAL_STREAK =>

        n_state <= IDLE;
        n_valid <= '1';
        if (
          (sel_circle = '1' and
           detect_streak(c_min_idx_vector_inner, c_max_idx_vector_inner, c_min_upper_idx_vector_inner, c_max_lower_idx_vector_inner, max_inner_streak_length, min_inner_streak_length, inner_circle_length) = '1')
          or
          (sel_circle = '0' and
           detect_streak(c_min_idx_vector_outer, c_max_idx_vector_outer, c_min_upper_idx_vector_outer, c_max_lower_idx_vector_outer, max_outer_streak_length, min_outer_streak_length, outer_circle_length) = '1')
          ) then

          n_found_streak <= '1';
        end if;

      when others =>
        n_state <= IDLE;
    end case;


  end process;

end Behavioral;








