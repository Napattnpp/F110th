from __future__ import annotations

from typing import TYPE_CHECKING

from state_machine.state_types import StateType, TopLevelMode

if TYPE_CHECKING:
    from state_machine.state_machine import StateMachine


def hierarchical_transition(state_machine: StateMachine) -> StateType:
    """Top-Level Hierarchical State Transition Dispatcher."""
    p = state_machine.params

    # 1. Top-Level Mode Safety Check
    if state_machine._low_bat:
        state_machine.top_level_mode = TopLevelMode.SAFETY
        return StateType.LOW_BAT

    # 1b. Force FTG manual override (from joy_combo_node or operator)
    if getattr(state_machine, "force_ftg", False):
        return StateType.FTGONLY

    # 2. Check for Recovery Trigger
    if p.enable_recovery and state_machine.top_level_mode != TopLevelMode.RECOVERY:
        if state_machine._check_stuck:
            state_machine.get_logger().warn("[HSM] Crash / Stuck condition detected! Switching to RECOVERY mode.")
            state_machine.top_level_mode = TopLevelMode.RECOVERY
            state_machine.recovery_start_time = state_machine.get_clock().now().nanoseconds * 1e-9
            state_machine.recovery_substate_start = state_machine.recovery_start_time
            state_machine.recovery_attempt_count = 1
            state_machine._evaluate_recovery_steer_dir()
            return StateType.RECOVERY_STUCK

    # 3. Handle Active Top-Level Mode
    if state_machine.top_level_mode == TopLevelMode.RECOVERY:
        return recovery_transition(state_machine)
    elif state_machine.top_level_mode == TopLevelMode.SAFETY:
        return StateType.LOW_BAT
    else:
        # TopLevelMode.NORMAL_RACING
        if p.mode == 'dummy':
            return dummy_transition(state_machine)
        elif p.mode == 'timetrials':
            return timetrials_transition(state_machine)
        elif p.mode == 'head_to_head':
            return head_to_head_transition(state_machine)
        elif p.mode == 'qualifying':
            return qualifying_transition(state_machine)
        else:
            return StateType.GB_TRACK


def recovery_transition(state_machine: StateMachine) -> StateType:
    """Sub-state transitions within RECOVERY mode."""
    p = state_machine.params
    now_sec = state_machine.get_clock().now().nanoseconds * 1e-9
    substate_elapsed = now_sec - state_machine.recovery_substate_start

    front_clear, rear_clear = state_machine._evaluate_scan_clearance()

    if state_machine.state == StateType.RECOVERY_STUCK:
        # 1. Bring car to a complete stop and settle before initiating reverse
        stop_time = getattr(p, "recovery_stop_time", 0.5)
        if substate_elapsed >= stop_time:
            state_machine._evaluate_recovery_steer_dir()
            state_machine.recovery_substate_start = now_sec
            state_machine.get_logger().info(f"[RECOVERY] Car stopped and settled ({substate_elapsed:.2f}s). Beginning reverse maneuver.")
            return StateType.RECOVERY_REVERSE
        return StateType.RECOVERY_STUCK

    elif state_machine.state == StateType.RECOVERY_REVERSE:
        # Exit conditions to RECOVERY_ALIGN:
        # 1. Front distance is clear (after at least min_rev_time of reversing for Ackermann turning clearance)
        # 2. Rear distance is blocked (avoid crashing into opposite wall)
        # 3. Reverse timeout reached
        min_rev_time = getattr(p, "recovery_min_reverse_time", 1.8)
        if front_clear > p.recovery_front_safe_dist and substate_elapsed >= min_rev_time:
            state_machine.get_logger().info(f"[RECOVERY] Front clearance restored ({front_clear:.2f}m). Moving to ALIGN.")
            state_machine.recovery_substate_start = now_sec
            return StateType.RECOVERY_ALIGN

        if substate_elapsed >= 0.5 and rear_clear < p.recovery_rear_min_dist:
            state_machine.get_logger().warn(f"[RECOVERY] Rear obstruction detected ({rear_clear:.2f}m). Stopping reverse, moving to ALIGN.")
            state_machine.recovery_substate_start = now_sec
            return StateType.RECOVERY_ALIGN

        if substate_elapsed >= p.recovery_max_reverse_time:
            state_machine.get_logger().info(f"[RECOVERY] Reverse timer expired ({substate_elapsed:.2f}s). Moving to ALIGN.")
            state_machine.recovery_substate_start = now_sec
            return StateType.RECOVERY_ALIGN

        return StateType.RECOVERY_REVERSE

    elif state_machine.state == StateType.RECOVERY_ALIGN:
        # Stay in ALIGN (FTG mode stabilization) until recovery_align_time AND vehicle heading
        # is aligned with the track direction AND front clearance is restored.
        heading_ok = state_machine._check_heading_aligned
        front_safe = front_clear >= getattr(p, 'recovery_front_safe_dist', 0.70)

        # If front remains trapped against the barrier during ALIGN after 2.0s, re-engage reverse
        if substate_elapsed >= 2.0 and front_clear < 0.40:
            state_machine.recovery_attempt_count = getattr(state_machine, 'recovery_attempt_count', 1) + 1
            state_machine.get_logger().warn(
                f"[RECOVERY] Front still obstructed ({front_clear:.2f}m < 0.40m). Re-engaging REVERSE (Attempt #{state_machine.recovery_attempt_count})."
            )
            state_machine.recovery_substate_start = now_sec
            state_machine._evaluate_recovery_steer_dir()
            return StateType.RECOVERY_REVERSE

        # The time fallback may relax heading alignment, but it must never bypass
        # the front-clearance safety gate when returning to normal racing.
        if substate_elapsed >= p.recovery_align_time and front_safe and (heading_ok or substate_elapsed >= 3.0):
            # Localization Health Gate: verify particle filter covariance has converged
            if state_machine._check_localization_healthy:
                state_machine.get_logger().info("[RECOVERY] Recovery sequence complete, front clear and vehicle aligned! Resuming NORMAL_RACING.")
                state_machine.top_level_mode = TopLevelMode.NORMAL_RACING
                state_machine.recovery_attempt_count = 0
                state_machine.stuck_counter = 0
                if getattr(state_machine, '_check_enemy_in_front', False):
                    if getattr(state_machine, '_check_availability_splini_wpts', False) and getattr(state_machine, '_check_ot_sector', False):
                        return StateType.OVERTAKE
                    return StateType.FTGONLY
                return StateType.GB_TRACK
            else:
                state_machine.get_logger().warn(
                    f"[RECOVERY] Localization trace ({state_machine.loc_cov_trace:.3f} m^2) exceeds safe limit ({p.max_loc_cov_trace} m^2). Maintaining reactive FTG alignment...",
                    throttle_duration_sec=1.0
                )
                if substate_elapsed >= getattr(p, "relocalization_timeout", 3.0):
                    state_machine.trigger_relocalization()
                return StateType.RECOVERY_ALIGN

        return StateType.RECOVERY_ALIGN

    else:
        # Default fallback
        state_machine.top_level_mode = TopLevelMode.NORMAL_RACING
        return StateType.GB_TRACK



def dummy_transition(state_machine: StateMachine)->str:
    match state_machine.state:
        case StateType.GB_TRACK:
            if state_machine._low_bat:
                return StateType.LOW_BAT
            else:
                return StateType.GB_TRACK
        case StateType.LOW_BAT:
            return StateType.LOW_BAT
        case default:
            return StateType.GB_TRACK
        
        
def timetrials_transition(state_machine: StateMachine)->str:
    return StateType.GB_TRACK


def qualifying_transition(state_machine: StateMachine) -> str:
    """Transition for qualifying mode.

    Divides the run into 5 phases based on lap count:
      Q1        : laps 1..q1_laps                   → GB_TRACK, full speed
      Buffer 1  : laps q1_laps+1..q1_laps+buf_laps  → GB_TRACK, slow speed
      Q2        : next q2_laps laps                 → head_to_head logic, full speed
      Buffer 2  : next buf_laps laps                → GB_TRACK, slow speed
      Q3        : remaining laps                    → GB_TRACK, full speed
    """
    phase = get_qualifying_phase(state_machine)
    p = state_machine.params

    if phase == "Q1":
        # Q1 — full speed, no avoidance
        state_machine.qual_speed_scale = 1.0
        return StateType.GB_TRACK
    elif phase == "Buffer 1":
        # Buffer 1 — slow down, no avoidance
        state_machine.qual_speed_scale = p.buffer_speed_scale
        return StateType.GB_TRACK
    elif phase == "Q2":
        # Q2 — obstacle avoidance active at q2_speed_scale
        state_machine.qual_speed_scale = getattr(p, 'q2_speed_scale', 1.0)
        return head_to_head_transition(state_machine)
    elif phase == "Buffer 2":
        # Buffer 2 — slow down, no avoidance
        state_machine.qual_speed_scale = p.buffer_speed_scale
        return StateType.GB_TRACK
    else:
        # Q3 — full speed, no avoidance
        state_machine.qual_speed_scale = 1.0
        return StateType.GB_TRACK


def get_qualifying_phase(state_machine: StateMachine) -> str:
    """Helper function to return the active qualifying phase string."""
    p = state_machine.params
    lap = state_machine.lap_count

    q1_end    = p.q1_laps
    buf1_end  = q1_end + p.buf_laps
    q2_end    = buf1_end + p.q2_laps
    buf2_end  = q2_end + p.buf_laps

    if lap <= q1_end:
        return "Q1"
    elif lap <= buf1_end:
        return "Buffer 1"
    elif lap <= q2_end:
        return "Q2"
    elif lap <= buf2_end:
        return "Buffer 2"
    else:
        return "Q3"


def head_to_head_transition(state_machine: StateMachine)->str:
    match state_machine.state:
        case StateType.GB_TRACK:
            return SpliniGlobalTrackingTransition(state_machine)
        case StateType.TRAILING:
            return SpliniTrailingTransition(state_machine)
        case StateType.OVERTAKE:
            return SpliniOvertakingTransition(state_machine)
        case StateType.FTGONLY:
            return SpliniFTGOnlyTransition(state_machine)
        case default:
            raise ValueError(f"Invalid state {state_machine.state}")


def SpliniGlobalTrackingTransition(state_machine: StateMachine) -> StateType:
    """Transitions for being in `StateType.GB_TRACK`"""
    if not state_machine._check_only_ftg_zone:
        if state_machine._check_gbfree:
            return StateType.GB_TRACK
        elif state_machine._check_can_initiate_overtake:
            # Immediate evasion bypass: seamlessly launch evasion without settling in TRAILING (matches Aug 17 behavior)
            return StateType.OVERTAKE
        else:
            return StateType.TRAILING
    else:
        return StateType.FTGONLY


def SpliniTrailingTransition(state_machine: StateMachine) -> StateType:
    """Transitions for being in `StateType.TRAILING`"""
    gb_free = state_machine._check_gbfree

    if not state_machine._check_only_ftg_zone:
        # If we have been sitting around in TRAILING for a while then FTG
        if state_machine._check_ftg:
            return StateType.FTGONLY
        if gb_free and not state_machine._check_enemy_in_front:
            return StateType.GB_TRACK
        elif state_machine._check_can_initiate_overtake:
            return StateType.OVERTAKE
        else:
            return StateType.TRAILING
    else:
        return StateType.FTGONLY


def SpliniOvertakingTransition(state_machine: StateMachine) -> StateType:
    """Transitions for being in `StateType.OVERTAKE`"""
    if not state_machine._check_only_ftg_zone:
        in_ot_sector = state_machine._check_ot_sector
        spline_valid = state_machine._check_availability_splini_wpts
        o_free = state_machine._check_ofree
        dwell_time = getattr(state_machine, 'state_dwell_time', 1.0)
        is_alongside = state_machine._check_alongside_obstacle

        # Check if avoidance waypoints are actually ahead of ego (not stale/behind)
        has_avoid_ahead = False
        if state_machine.last_valid_avoidance_wpnts is not None and len(state_machine.last_valid_avoidance_wpnts) > 0:
            cur_s = (state_machine.cur_s % state_machine.track_length) if (state_machine.cur_s is not None and state_machine.track_length > 0) else 0.0
            end_s = state_machine.last_valid_avoidance_wpnts[-1].s_m
            half_t = (state_machine.track_length / 2.0) if state_machine.track_length else 500.0
            s_diff_end = (cur_s - end_s + half_t) % state_machine.track_length - half_t
            if s_diff_end < 0.20:
                has_avoid_ahead = True

        # 1. Minimum dwell time hysteresis: prevent high-frequency chatter during first 0.40s
        # Hold OVERTAKE for at least 0.40s once committed to allow avoidance trajectory to take effect.
        if dwell_time < 0.40 and (spline_valid or has_avoid_ahead or is_alongside):
            return StateType.OVERTAKE

        # 2. Primary Success Exit: Opponent is passed cleanly behind ego and path ahead is clear
        if state_machine._check_opponent_behind and not is_alongside and state_machine._check_gbfree and not state_machine._check_enemy_in_front:
            state_machine.last_valid_avoidance_wpnts = None
            return StateType.GB_TRACK

        # 3. Traversed Spline Completion Exit:
        # If ego has driven cleanly past the end of the avoidance spline, is not alongside an obstacle,
        # and has reconverged close to the raceline (|cur_d| < 0.20m or s_diff_end >= 0.50m).
        if state_machine.last_valid_avoidance_wpnts is not None and len(state_machine.last_valid_avoidance_wpnts) > 0 and not is_alongside:
            end_s = state_machine.last_valid_avoidance_wpnts[-1].s_m
            cur_s = (state_machine.cur_s % state_machine.track_length) if (state_machine.cur_s is not None and state_machine.track_length > 0) else 0.0
            half_t = (state_machine.track_length / 2.0) if state_machine.track_length else 500.0
            s_diff_end = (cur_s - end_s + half_t) % state_machine.track_length - half_t
            cur_d = getattr(state_machine, 'cur_d', 0.0) or 0.0
            reconverged = (abs(cur_d) < 0.20) or (s_diff_end >= 0.50)
            if s_diff_end >= 0.20 and reconverged:
                state_machine.last_valid_avoidance_wpnts = None
                if state_machine._check_gbfree and not state_machine._check_enemy_in_front:
                    state_machine.get_logger().info("[OVERTAKE] Avoidance spline complete & raceline clear. Resuming GB_TRACK.")
                    return StateType.GB_TRACK
                else:
                    state_machine.get_logger().info("[OVERTAKE] Avoidance spline complete, obstacle ahead. Transitioning to TRAILING.")
                    return StateType.TRAILING

        # 4. Secondary Success Exit: Raceline ahead is completely clear of obstacles
        # Only exit when no active avoidance path is ahead, not physically alongside/passing,
        # and ego has actually rejoined near the raceline (|cur_d| < 0.20).
        if not has_avoid_ahead and not is_alongside and state_machine._check_gbfree and not state_machine._check_enemy_in_front:
            cur_d = getattr(state_machine, 'cur_d', 0.0) or 0.0
            if abs(cur_d) < 0.20:
                has_active_pass = False
                half_t = (state_machine.track_length / 2.0) if state_machine.track_length else 500.0
                for o in (state_machine.obstacles or []):
                    r_s = (o.s_center - state_machine.cur_s + half_t) % state_machine.track_length - half_t
                    if -2.5 <= r_s <= 0.0:
                        has_active_pass = True
                        break
                if not has_active_pass:
                    state_machine.last_valid_avoidance_wpnts = None
                    return StateType.GB_TRACK

        # 5. Sector Boundary Abort: Approaching corner/chicane without completing pass
        # Rejoin raceline immediately rather than carrying an offline spline into a narrow turn!
        # CRITICAL: Never abort while physically alongside an obstacle OR executing a collision-free avoidance spline!
        if not in_ot_sector and not is_alongside and not spline_valid and not has_avoid_ahead:
            state_machine.last_valid_avoidance_wpnts = None
            return StateType.GB_TRACK if (state_machine._check_gbfree and not state_machine._check_enemy_in_front) else StateType.TRAILING

        # 6. Timeout / Stalled Maneuver Abort: Pass taking longer than allowable window
        # Allow extra time if attacking a moving opponent (4.5 - 6.0s) or navigating from low speed.
        # CRITICAL: Never abort while physically alongside an obstacle!
        is_dynamic_opp = any(
            getattr(o, 'vs', 0.0) >= 0.5 for o in (state_machine.obstacles or [])
        )
        if is_dynamic_opp:
            max_ot_time = 6.0
        else:
            max_ot_time = 4.5 if (getattr(state_machine, 'cur_vs', 0.0) or 0.0) < 1.5 else 3.5

        if dwell_time > max_ot_time and not is_alongside:
            state_machine.last_valid_avoidance_wpnts = None
            if (state_machine._check_opponent_behind or state_machine._check_gbfree) and not state_machine._check_enemy_in_front:
                return StateType.GB_TRACK
            return StateType.TRAILING

        # 7. Clearance Abort: Opponent encroaching onto corridor / safe clearance compromised
        # Never abort to TRAILING while physically alongside an obstacle
        if not o_free and not is_alongside:
            state_machine.last_valid_avoidance_wpnts = None
            if (state_machine._check_opponent_behind or state_machine._check_gbfree) and not state_machine._check_enemy_in_front:
                return StateType.GB_TRACK
            return StateType.TRAILING

        # Continue overtaking if corridor is valid, avoidance path is ahead, or ego is alongside
        if (spline_valid and has_avoid_ahead) or is_alongside:
            return StateType.OVERTAKE
        else:
            state_machine.last_valid_avoidance_wpnts = None
            if (state_machine._check_opponent_behind or state_machine._check_gbfree) and not state_machine._check_enemy_in_front:
                return StateType.GB_TRACK
            return StateType.TRAILING
    else:
        return StateType.FTGONLY


def SpliniFTGOnlyTransition(state_machine: StateMachine) -> StateType:
    if state_machine._check_only_ftg_zone:
        return StateType.FTGONLY
    else:
        if state_machine._check_close_to_raceline and state_machine._check_gbfree:
            return StateType.GB_TRACK
        elif state_machine._check_can_initiate_overtake or (state_machine._check_availability_splini_wpts and state_machine._check_ot_sector):
            return StateType.OVERTAKE
        elif state_machine._check_gbfree and not state_machine._check_enemy_in_front:
            return StateType.GB_TRACK
        elif state_machine.cur_vs is not None and state_machine.cur_vs >= state_machine.params.ftg_threshold_speed and state_machine._check_enemy_in_front:
            # Vehicle has recovered speed; transition to structured TRAILING to allow clean spline planning
            return StateType.TRAILING
        else:
            return StateType.FTGONLY
        
