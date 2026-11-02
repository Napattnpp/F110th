import os
import json
import pytest
import numpy as np
from types import SimpleNamespace
from f110_msgs.msg import Wpnt, Obstacle, ObstacleArray
from spline_planner.spline_planner import ObstacleSpliner
from frenet_conversion.frenet_converter import FrenetConverter
from test_overtake_robustness import MockRobustSpliner

def test_turn_entry_obstacle_diagnostics():
    """Diagnose what happens when an obstacle is placed right before or at a sharp turn."""
    spliner = MockRobustSpliner()
    
    # Load iamdone waypoints
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
    map_path = os.path.join(repo_root, "assets/maps/iamdone/waypoints/global_waypoints.json")
    assert os.path.exists(map_path), f"Map not found at {map_path}"
    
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
        
    spliner.gb_wpnts = wpnts
    spliner.gb_max_idx = len(wpnts)
    spliner.gb_max_s = wpnts[-1].s_m
    spliner.gb_s_arr = np.array([w.s_m for w in wpnts])
    spliner.converter = FrenetConverter(
        np.array([w.x_m for w in wpnts]),
        np.array([w.y_m for w in wpnts]),
        np.array([w.psi_rad for w in wpnts])
    )
    
    # Test obstacle positions:
    # 1. s = 7.5m (2m before turn-in)
    # 2. s = 8.5m (1m before turn-in)
    # 3. s = 9.5m (at turn entry / hairpin)
    test_positions = [7.5, 8.5, 9.5]
    print("\n--- Diagnostic Test for Obstacle Before / At Turn ---")
    for s_obs in test_positions:
        obs = Obstacle()
        obs.s_center = s_obs
        obs.s_start = s_obs - 0.15
        obs.s_end = s_obs + 0.15
        obs.d_center = 0.0  # Directly on raceline
        obs.d_left = 0.15
        obs.d_right = -0.15
        obs.size = 0.30
        obs.vs = 0.0
        obs.is_static = True
        
        obs_arr = ObstacleArray()
        obs_arr.obstacles = [obs]
        
        # Car approaching from 2.5m behind
        spliner.cur_s = (s_obs - 2.5) % spliner.gb_max_s
        spliner.cur_d = 0.0
        spliner.cur_vs = 3.0
        
        # Check what _more_space says
        apex_idx = spliner.get_closest_glb_wpnt_idx(s_obs)
        gb_idxs = [(apex_idx + i) % spliner.gb_max_idx for i in range(20)]
        more_space, pref_d = spliner._more_space(obs, spliner.gb_wpnts, gb_idxs)
        
        wpnts_out, mrks_out = spliner.do_spline(obs_arr, spliner.gb_wpnts)
        n_wpnts = len(wpnts_out.wpnts)
        side = getattr(wpnts_out, 'ot_side', '')
        
        print(f"Obstacle at s={s_obs:4.1f}m: _more_space='{more_space}', pref_d={pref_d:+.2f}m | Result: {n_wpnts} wpnts, side='{side}'")
        if n_wpnts == 0:
            print(f"  [FAILURE] Obstacle at s={s_obs:.1f}m REJECTED (empty waypoints returned)!")
        else:
            print(f"  [SUCCESS] Spline generated with {n_wpnts} points, side='{side}'")

if __name__ == '__main__':
    test_turn_entry_obstacle_diagnostics()

