----------------------------------------------------------------------------------
--! @file        eval_streaks.vhd
--! @brief       Final stage in the FAST corner detection pipeline
--! @details     
--!              This module validates a corner candidate by enforcing a detection
--!              sequence: an arc streak must first be detected on the outer circle,
--!              followed by a second arc on the inner circle.
--!
--!              It operates using a simple 2-state finite state machine (FSM):
--!              - Waits in `IDLE` state until a valid outer arc is found.
--!              - Transitions to `DETECTED_INNER_STREAK` and waits for a valid inner arc.
--!              - When both conditions are met in sequence, a one-cycle `found_corner` pulse is issued.
--!
--!              This module is the final logic gatekeeper to confirm a true FAST corner event.
--!
--! @author      Rodrigo Gordillo Durán    
----------------------------------------------------------------------------------


library IEEE;
use IEEE.STD_LOGIC_1164.all;

----------------------------------------------------------------------------------
--! @brief       Evaluate streaks produced for different circles
--! @details
--!              **Inputs:**
--!               - clk: Clock input signal.
--!               - rst: Synchronous active-low reset input.
--!               - sel_circle: Selects which circle to analyze (1 = inner, 0 = outer).
--!               - found_streak: Asserted when a valid arc streak is detected.
--!               - valid: Indicates that input signals are synchronized and should be processed.
--!
--!              **Outputs:**
--!               - found_corner: Pulses high for 1 cycle when a valid outer + inner arc sequence is found.
----------------------------------------------------------------------------------
entity eval_streaks is

  port (
    clk : in std_logic;
    rst : in std_logic;

    sel_circle   : in std_logic;
    found_streak : in std_logic;
    valid        : in std_logic;

    found_corner : out std_logic
    );
end eval_streaks;

----------------------------------------------------------------------------------
--! @brief       Architecture definition of the module
--! @details
--!              Implements a two-state FSM to monitor streak detection sequence:
--!              
--!              **FSM States:**
--!              1. **IDLE**:
--!                  - Default state.
--!                  - Waits for a `valid` and `found_streak` event with `sel_circle = '1'` (outer circle).
--!                  - Transitions to `DETECTED_INNER_STREAK` when outer streak is detected.
--!
--!              2. **DETECTED_INNER_STREAK**:
--!                  - Waits for a second `valid` and `found_streak` event with `sel_circle = '0'` (inner circle).
--!                  - When both outer and inner streaks are detected in sequence, asserts `found_corner` for 1 cycle.
--!                  - Resets to `IDLE` after evaluating the inner streak.
--!
--!              This behavior ensures that only properly ordered corner candidates are promoted to actual detections,
--!              guarding against partial or spurious arc streaks.
----------------------------------------------------------------------------------
architecture Behavioral of eval_streaks is

  --------------------------------------------------------------------------------
  -- @types: Types definition: Possible tates 
  --------------------------------------------------------------------------------

  type state_type is (IDLE, DETECTED_INNER_STREAK);

  --------------------------------------------------------------------------------
  -- @signals: Signals definition
  --------------------------------------------------------------------------------

  signal c_state, n_state               : state_type;
  signal c_found_corner, n_found_corner : std_logic;

begin

  --------------------------------------------------------------------------------
  -- @outputs: Output signals assignment
  --------------------------------------------------------------------------------

  found_corner <= c_found_corner;

  --------------------------------------------------------------------------------
  -- @process sinc: Registers update
  --! @brief  Registers update.
  --------------------------------------------------------------------------------
  sinc : process(clk)
  begin
    if (rising_edge (clk)) then
      if(rst = '0') then
        c_state        <= IDLE;
        c_found_corner <= '0';
      else
        c_state        <= n_state;
        c_found_corner <= n_found_corner;
      end if;
    end if;
  end process;

  --------------------------------------------------------------------------------
  -- @process comb: Combinational logic
  --! @brief  Combinational logic.
  --------------------------------------------------------------------------------
  comb : process(sel_circle, found_streak, valid,
                 c_state)

  begin

    n_found_corner <= '0';
    n_state        <= c_state;

    case c_state is

      when IDLE =>
        n_state <= IDLE;
        if valid = '1' and found_streak = '1' and sel_circle = '1' then
          n_state <= DETECTED_INNER_STREAK;
        end if;

      when DETECTED_INNER_STREAK =>
        n_state <= DETECTED_INNER_STREAK;
        if valid = '1' then
          n_state <= IDLE;
          if found_streak = '1' and sel_circle = '0' then
            n_found_corner <= '1';
          end if;
        end if;

      when others =>
        n_state <= IDLE;
    end case;

  end process;

end Behavioral;











