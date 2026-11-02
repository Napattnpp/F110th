import os
import sys
import json
import numpy as np
from types import SimpleNamespace

repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
sys.path.append(os.path.join(repo_root, "src/planning/spline_planner/test"))
from state_machine.state_machine import StateMachine
from state_machine.state_types import StateType, TopLevelMode
from spline_planner.spline_planner import ObstacleSpliner
from frenet_conversion.frenet_converter import FrenetConverter
from test_overtake_robustness import MockRobustSpliner
from f110_msgs.msg import Obstacle, ObstacleArray, Wpnt

class MockParams:
    def __init__(self):
        self.enable_recovery = True
        self.mode = 'head_to_head'
        self.overtake_mode = 'spliner'
        self.gb_horizon_m = 4.5
        self.lateral_width_gb_m = 0.35
        self.lateral_width_ot_m = 0.18
        self.overtaking_horizon_m = 3.5
        self.splini_hyst_timer_sec = 0.75
        self.n_loc_wpnts = 80
        self.rate_hz = 40.0

class StandaloneSM:
    def __init__(self, wpnts):
        self.params = MockParams()
        self.state = StateType.GB_TRACK
        self.top_level_mode = TopLevelMode.NORMAL_RACING
        self.glb_wpnts = wpnts
        self.num_glb_wpnts = len(wpnts)
        self.track_length = wpnts[-1].s_m
        self.ot_sectors = [{'start': 0, 'end': len(wpnts), 'ot_flag': True}]
        self.last_valid_avoidance_wpnts = None
        self.avoidance_wpnts = None
        self.splini_ttl_counter = 10
        self.last_ot_exit_time = None
        self.state_dwell_time = 1.0

    _check_dynamic_track_feasibility = StateMachine._check_dynamic_track_feasibility
    _check_can_initiate_overtake = StateMachine._check_can_initiate_overtake
    _is_primary_obstacle_static = StateMachine._is_primary_obstacle_static
    _check_ot_sector = StateMachine._check_ot_sector
    _check_availability_splini_wpts = StateMachine._check_availability_splini_wpts
    _check_ofree = StateMachine._check_ofree
    get_closest_glb_wpnt_idx = StateMachine.get_closest_glb_wpnt_idx

    def get_logger(self):
        class MockLogger:
            def debug(self, msg): pass
            def info(self, msg, **kwargs): pass
            def warn(self, msg, **kwargs): pass
            def error(self, msg, **kwargs): pass
        return MockLogger()

    def get_clock(self):
        class MockClock:
            def now(self):
                class MockTime:
                    sec = 100
                    nanosec = 0
                    def to_msg(self): return self
                return MockTime()
        return MockClock()

def run_diagnostic():
    map_path = os.path.join(repo_root, "assets/maps/iamdone/waypoints/global_waypoints.json")
    with open(map_path) as f:
        d = json.load(f)
    sp_wpnts = d["global_traj_wpnts_sp"]["wpnts"]
    cl_wpnts = d["centerline_waypoints"]["wpnts"]
    
    cl_xy = np.array([[w["x_m"], w["y_m"]] for w in cl_wpnts])
    cl_psi = np.array([w["psi_rad"] for w in cl_wpnts])
    cl_dl = np.array([w["d_left"] for w in cl_wpnts])
    cl_dr = np.array([w["d_right"] for w in cl_wpnts])
    
    normals = np.column_stack([-np.sin(cl_psi), np.cos(cl_psi)])
    bound_l = cl_xy + normals * cl_dl[:, None]
    bound_r = cl_xy - normals * cl_dr[:, None]
    
    from scipy.spatial import cKDTree
    tree_l = cKDTree(bound_l)
    tree_r = cKDTree(bound_r)
    
    traj_xy = np.array([[w["x_m"], w["y_m"]] for w in sp_wpnts])
    dists_l, _ = tree_l.query(traj_xy)
    dists_r, _ = tree_r.query(traj_xy)
    
    wpnts = []
    for i, pt in enumerate(sp_wpnts):
        w = Wpnt()
        w.s_m = float(pt["s_m"])
        w.x_m = float(pt["x_m"])
        w.y_m = float(pt["y_m"])
        w.psi_rad = float(pt["psi_rad"])
        w.kappa_radpm = float(pt["kappa_radpm"])
        w.vx_mps = float(pt["vx_mps"])
        w.d_left = float(dists_l[i])
        w.d_right = -float(dists_r[i])
        wpnts.append(w)
        
    spliner = MockRobustSpliner()
    spliner.gb_wpnts = wpnts
    spliner.gb_max_idx = len(wpnts)
    spliner.gb_max_s = wpnts[-1].s_m
    spliner.gb_s_arr = np.array([w.s_m for w in wpnts])
    spliner.converter = FrenetConverter(
        np.array([w.x_m for w in wpnts]),
        np.array([w.y_m for w in wpnts]),
        np.array([w.psi_rad for w in wpnts])
    )
    
    sm = StandaloneSM(wpnts)
    
    test_positions = [7.5, 8.5, 9.5]
    print("\n--- End-to-End Pipeline Check: Obstacle Before / At Turn ---")
    for s_obs in test_positions:
        obs = Obstacle()
        obs.s_center = s_obs
        obs.s_start = s_obs - 0.15
        obs.s_end = s_obs + 0.15
        obs.d_center = 0.0
        obs.d_left = 0.15
        obs.d_right = -0.15
        obs.size = 0.30
        obs.vs = 0.0
        obs.is_static = True
        
        obs_arr = ObstacleArray()
        obs_arr.obstacles = [obs]
        
        car_s = (s_obs - 2.5) % spliner.gb_max_s
        spliner.cur_s = car_s
        spliner.cur_d = 0.0
        spliner.cur_vs = 4.5
        
        wpnts_out, mrks_out = spliner.do_spline(obs_arr, spliner.gb_wpnts)
        
        # Connect to State Machine
        sm.cur_s = car_s
        sm.cur_vs = 4.5
        sm.cur_d = 0.0
        sm.obstacles = [obs]
        
        if len(wpnts_out.wpnts) > 0:
            sm.last_valid_avoidance_wpnts = wpnts_out.wpnts
            class MockStamp:
                sec = 10
                nanosec = 0
            class MockSwitchTime:
                sec = 8
                nanosec = 0
            class MockHeader:
                stamp = MockStamp()
            sm.avoidance_wpnts = SimpleNamespace(
                wpnts=wpnts_out.wpnts,
                header=MockHeader(),
                last_switch_time=MockSwitchTime()
            )
        else:
            sm.last_valid_avoidance_wpnts = None
            sm.avoidance_wpnts = None
            
        cur_idx = sm.get_closest_glb_wpnt_idx(car_s)
        ot_sector = sm._check_ot_sector
        dyn_feas = sm._check_dynamic_track_feasibility(cur_idx, runway_wpnts=8, max_curv=0.65)
        can_ot = sm._check_can_initiate_overtake
        
        print(f"Obstacle at s={s_obs:4.1f}m (Car at s={car_s:4.1f}m, idx={cur_idx:3d}):")
        print(f"  Spline Generated: {len(wpnts_out.wpnts)} wpnts, side='{getattr(wpnts_out, 'ot_side', '')}'")
        print(f"  _check_availability_splini_wpts: {sm._check_availability_splini_wpts}")
        print(f"  _check_ofree: {sm._check_ofree}")
        print(f"  _check_ot_sector: {ot_sector}")
        print(f"  _check_dynamic_track_feasibility: {dyn_feas}")
        print(f"  _check_can_initiate_overtake: {can_ot}")
        print("  --------------------------------------------------")

        assert sm._check_availability_splini_wpts is True, f"Expected valid spline at s={s_obs}"
        assert sm._check_ofree is True, f"Expected corridor free at s={s_obs}"
        assert can_ot is True, f"Expected overtake initiation authorized at s={s_obs}, but was False"

def test_turn_entry_overtake_authorization():
    run_diagnostic()

if __name__ == '__main__':
    run_diagnostic()
