import pytest
import numpy as np
from types import SimpleNamespace
from controller.pp import PP_Controller
from controller.map import MAP_Controller

def create_mock_controller(cls):
    """Creates a mock controller instance for testing trailing_controller logic."""
    ctrl = object.__new__(cls)
    ctrl.trajectory = SimpleNamespace(lookup_profile=lambda x, y: 3.5)
    ctrl.trailing_gap = 2.0
    ctrl.trailing_p_gain = 1.0
    ctrl.trailing_d_gain = 0.1
    ctrl.trailing_i_gain = 0.0
    ctrl.i_gap = 0.0
    ctrl.loop_rate = 40.0
    ctrl.track_length = 20.0
    ctrl.position_in_map_frenet = np.array([5.0, 0.0, 2.0])
    ctrl.blind_trailing_speed = 1.0
    ctrl.cur_s = 5.0
    ctrl.cur_d = 0.0
    return ctrl

@pytest.mark.parametrize("ctrl_cls", [PP_Controller, MAP_Controller])
def test_static_obstacle_standoff_emergency_halt(ctrl_cls):
    ctrl = create_mock_controller(ctrl_cls)
    
    # 1. At safe approach distance (gap = 2.5m, s_opp = 7.5m)
    ctrl.opponent = [7.5, 0.0, 0.0, True, True]  # static obstacle at s=7.5m, opp_speed=0.0
    v_cmd_far = ctrl.trailing_controller(global_speed=3.5, local_curv=0.0)
    assert v_cmd_far >= 0.60, f"Expected approach momentum >= 0.60 m/s at 2.5m, got {v_cmd_far}"

    # 2. At tapering buffer distance (gap = 1.80m, s_opp = 6.80m)
    ctrl.opponent = [6.80, 0.0, 0.0, True, True]
    v_cmd_taper = ctrl.trailing_controller(global_speed=3.5, local_curv=0.0)
    assert 0.0 < v_cmd_taper < v_cmd_far, f"Expected tapered speed between 0.0 and {v_cmd_far}, got {v_cmd_taper}"

    # 3. At emergency standoff boundary (gap = 1.40m, s_opp = 6.40m)
    ctrl.opponent = [6.40, 0.0, 0.0, True, True]
    v_cmd_halt = ctrl.trailing_controller(global_speed=3.5, local_curv=0.0)
    assert v_cmd_halt == 0.0, f"Expected zero velocity halt at 1.40m, got {v_cmd_halt}"

    # 4. Deep inside standoff zone (gap = 0.30m, s_opp = 5.30m)
    ctrl.opponent = [5.30, 0.0, 0.0, True, True]
    v_cmd_close = ctrl.trailing_controller(global_speed=3.5, local_curv=0.0)
    assert v_cmd_close == 0.0, f"Expected zero velocity halt at 0.30m, got {v_cmd_close}"

    # 5. At physical collision boundary (gap = 0.0m, s_opp = 5.00m)
    ctrl.opponent = [5.00, 0.0, 0.0, True, True]
    v_cmd_zero = ctrl.trailing_controller(global_speed=3.5, local_curv=0.0)
    assert v_cmd_zero == 0.0, f"Expected zero velocity halt at 0.0m, got {v_cmd_zero}"


@pytest.mark.parametrize("ctrl_cls", [PP_Controller, MAP_Controller])
def test_dynamic_opponent_standoff_cushion(ctrl_cls):
    ctrl = create_mock_controller(ctrl_cls)
    # Dynamic opponent moving at 2.0 m/s at s=6.10m (gap = 1.10m <= 1.15m safe buffer)
    ctrl.opponent = [6.10, 0.0, 2.0, False, True]
    v_cmd_halt = ctrl.trailing_controller(global_speed=3.5, local_curv=0.0)
    assert v_cmd_halt == 0.0, f"Expected 0.0 m/s when closing inside 1.15m buffer, got {v_cmd_halt}"
