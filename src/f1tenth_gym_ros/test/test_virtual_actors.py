import unittest

import gymnasium as gym
import numpy as np

from f1tenth_gym.envs.env_config import EnvConfig


class TestVirtualActors(unittest.TestCase):
    """Verify OBB actor collision, source attribution, and smooth propagation."""

    def setUp(self):
        self.env = gym.make("f1tenth_gym:f1tenth-v0", config=EnvConfig())
        self.env.reset(options={"poses": np.array([[0.0, 0.0, 0.0]])})
        self.sim = self.env.unwrapped.sim

    def tearDown(self):
        self.env.close()

    def test_obb_actor_collision_and_source_attribution(self):
        # Place actor 1.5m ahead: should shorten front LiDAR scan without collision.
        self.sim.set_virtual_obstacles(
            np.array([[1.5, 0.0, 0.0, 0.4, 0.4]], dtype=np.float64),
            actor_ids=["7"],
        )
        self.sim.step(np.array([[0.0, 0.0]], dtype=np.float64))
        self.assertEqual(self.sim.collisions[0], 0.0)
        self.assertEqual(self.sim.collision_sources[0], "none")
        mid_beam = self.sim.agent_scans[0][len(self.sim.agent_scans[0]) // 2]
        self.assertLess(mid_beam, 1.5)

        # Overlap ego footprint at origin: must trigger exact OBB collision with actor:7.
        self.sim.set_virtual_obstacles(
            np.array([[0.15, 0.0, 0.0, 0.4, 0.4]], dtype=np.float64),
            actor_ids=["7"],
        )
        self.sim.step(np.array([[0.0, 1.0]], dtype=np.float64))
        self.assertEqual(self.sim.collisions[0], 1.0)
        self.assertEqual(self.sim.collision_sources[0], "actor:7")

        # Clearing actors restores clean state.
        self.sim.set_virtual_obstacles(np.empty((0, 5), dtype=np.float64))
        self.sim.step(np.array([[0.0, 0.0]], dtype=np.float64))
        self.assertEqual(self.sim.collisions[0], 0.0)
        self.assertEqual(self.sim.collision_sources[0], "none")

    def test_reverse_wall_collision_stops_vehicle_in_rear_blind_spot(self):
        # Force a rear wall hit by placing a wall cell in the occupancy map behind ego.
        sim_2d = self.sim.scan_sims[0]
        from f1tenth_gym.envs.lidar.laser_models import xy_2_rc
        r, c = xy_2_rc(
            -0.30, 0.0,
            sim_2d.orig_x, sim_2d.orig_y, sim_2d.orig_c, sim_2d.orig_s,
            sim_2d.map_height, sim_2d.map_width, sim_2d.map_resolution,
        )
        self.assertGreaterEqual(r, 0)
        self.assertGreaterEqual(c, 0)
        orig_patch = sim_2d.map_img[max(0, r - 2):r + 3, max(0, c - 2):c + 3].copy()
        try:
            sim_2d.map_img[max(0, r - 2):r + 3, max(0, c - 2):c + 3] = 0.0
            # Command reverse velocity; footprint check must catch rear contact and zero speed.
            self.sim.state.state[0, 3] = -1.0
            self.sim.step(np.array([[0.0, -1.0]], dtype=np.float64))
            self.assertEqual(self.sim.collisions[0], 1.0)
            self.assertEqual(self.sim.collision_sources[0], "wall")
            self.assertEqual(float(self.sim.state.state[0, 3]), 0.0)
        finally:
            sim_2d.map_img[max(0, r - 2):r + 3, max(0, c - 2):c + 3] = orig_patch


if __name__ == "__main__":
    unittest.main()
