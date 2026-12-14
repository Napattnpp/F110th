"""Unit tests for qualifying mode phase transitions, speed scaling, and avoidance gating."""
from types import SimpleNamespace

from state_machine.state_types import StateType
from state_machine.transitions import get_qualifying_phase, qualifying_transition


def _make_sm(lap: int, gbfree: bool = True, static_obs: bool = False, can_ot: bool = False):
    params = SimpleNamespace(
        q1_laps=3,
        buf_laps=1,
        q2_laps=3,
        q3_laps=3,
        buffer_speed_scale=0.85,
        q2_speed_scale=0.90,
    )
    return SimpleNamespace(
        params=params,
        lap_count=lap,
        qual_speed_scale=1.0,
        state=StateType.GB_TRACK,
        _check_only_ftg_zone=False,
        _check_gbfree=gbfree,
        _is_primary_obstacle_static=static_obs,
        _check_can_initiate_overtake=can_ot,
    )


def test_qualifying_phase_boundaries():
    expected = [
        (0, "Q1"),
        (1, "Q1"),
        (3, "Q1"),
        (4, "Buffer 1"),
        (5, "Q2"),
        (7, "Q2"),
        (8, "Buffer 2"),
        (9, "Q3"),
        (12, "Q3"),
    ]
    for lap, phase in expected:
        sm = _make_sm(lap=lap)
        assert get_qualifying_phase(sm) == phase, f"lap={lap} expected {phase}"


def test_qualifying_speed_scales_and_avoidance_gating():
    # Q1: full speed (1.0), avoidance OFF even when obstacle blocks raceline
    sm_q1 = _make_sm(lap=2, gbfree=False, static_obs=True, can_ot=True)
    assert qualifying_transition(sm_q1) == StateType.GB_TRACK
    assert sm_q1.qual_speed_scale == 1.0

    # Buffer 1: slow speed (0.85), avoidance ON (static obstacle triggers OVERTAKE)
    sm_b1 = _make_sm(lap=4, gbfree=False, static_obs=True, can_ot=True)
    assert qualifying_transition(sm_b1) == StateType.OVERTAKE
    assert sm_b1.qual_speed_scale == 0.85

    # Q2: q2_speed_scale (0.90), avoidance ON (moving obstacle triggers TRAILING)
    sm_q2 = _make_sm(lap=6, gbfree=False, static_obs=False, can_ot=False)
    assert qualifying_transition(sm_q2) == StateType.TRAILING
    assert sm_q2.qual_speed_scale == 0.90

    # Buffer 2: slow speed (0.85), avoidance ON
    sm_b2 = _make_sm(lap=8, gbfree=False, static_obs=True, can_ot=True)
    assert qualifying_transition(sm_b2) == StateType.OVERTAKE
    assert sm_b2.qual_speed_scale == 0.85

    # Q3: full speed (1.0), avoidance OFF even if obstacle still present
    sm_q3 = _make_sm(lap=9, gbfree=False, static_obs=True, can_ot=True)
    assert qualifying_transition(sm_q3) == StateType.GB_TRACK
    assert sm_q3.qual_speed_scale == 1.0
