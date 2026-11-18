from types import SimpleNamespace

from state_machine.state_types import StateType, TopLevelMode
from state_machine.transitions import recovery_transition


class MockClock:
    def now(self):
        return SimpleNamespace(nanoseconds=10_000_000_000)


class MockLogger:
    def info(self, *_args, **_kwargs):
        pass

    def warn(self, *_args, **_kwargs):
        pass


def test_recovery_timeout_does_not_waive_front_clearance():
    state_machine = SimpleNamespace(
        params=SimpleNamespace(
            recovery_front_safe_dist=0.70,
            recovery_align_time=0.80,
            recovery_rear_min_dist=0.35,
            recovery_max_reverse_time=1.50,
            max_loc_cov_trace=0.15,
        ),
        state=StateType.RECOVERY_ALIGN,
        top_level_mode=TopLevelMode.RECOVERY,
        recovery_substate_start=6.50,
        recovery_attempt_count=1,
        _check_heading_aligned=False,
        _check_localization_healthy=True,
        loc_cov_trace=0.02,
        _evaluate_scan_clearance=lambda: (0.50, 1.0),
        get_clock=lambda: MockClock(),
        get_logger=lambda: MockLogger(),
    )

    next_state = recovery_transition(state_machine)

    assert next_state == StateType.RECOVERY_ALIGN
    assert state_machine.top_level_mode == TopLevelMode.RECOVERY
