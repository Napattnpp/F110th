import os
import json
import math
import yaml
import rclpy
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.node import Node
from rclpy.client import Client
from rcl_interfaces.srv import GetParameters

from ament_index_python import get_package_share_directory
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import (CarStateStamped, GapData, ObstacleArray, PidData, Wpnt, WpntArray)
from geometry_msgs.msg import Point, PointStamped, Pose, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float64, String
from steering_lookup.lookup_steer_angle import LookupSteerAngle
from visualization_msgs.msg import Marker, MarkerArray
from frenet_conversion.frenet_converter import FrenetConverter

from controller.map import MAP_Controller
from controller.pp import PP_Controller
from controller.ftg import FTG_Controller
from controller.mppi import MPPI_Controller
from controller.frenet_lattice import FrenetLatticePlanner
from controller.cbf_shield import LiDARCBFShield
from rcl_interfaces.msg import ParameterValue, ParameterType, ParameterDescriptor, FloatingPointRange, IntegerRange
from tf_transformations import quaternion_from_euler
from race_bringup.parameter_event_handler import ParameterEventHandler

from typing import List, Dict, Union

# This could be external utils functions
def return_param_value(p: ParameterValue) -> Union[None, bool, int, str, float, List]:
    """Returns the value of the parameter based on the parameter type.

    Args:
        p (ParameterValue): Input ParameterValue object

    Raises:
        TypeError: If p.type is not in the enumerated values defined by ParameterType

    Returns:
        Union[None, bool, int, str, float, List]: The relevant value of the parameter.
    """
    if p.type == ParameterType.PARAMETER_NOT_SET:
        return None
    elif p.type == ParameterType.PARAMETER_BOOL:
        return p.bool_value
    elif p.type == ParameterType.PARAMETER_INTEGER:
        return p.integer_value
    elif p.type == ParameterType.PARAMETER_DOUBLE:
        return p.double_value
    elif p.type == ParameterType.PARAMETER_STRING:
        return p.string_value
    elif p.type == ParameterType.PARAMETER_BYTE_ARRAY:
        return p.byte_array_value
    elif p.type == ParameterType.PARAMETER_BOOL_ARRAY:
        return p.bool_array_value
    elif p.type == ParameterType.PARAMETER_INTEGER_ARRAY:
        return p.integer_array_value
    elif p.type == ParameterType.PARAMETER_DOUBLE_ARRAY:
        return p.double_array_value
    elif p.type == ParameterType.PARAMETER_STRING_ARRAY:
        return p.string_array_value
    else:
        raise TypeError(
            f"Parameter has unexpected {p.type=}, the highest expected number is 9. Check rclpy docs.")

class Controller(Node):
    def __init__(self):
        super().__init__('controller_manager',
                         allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)

        # Declare FTG parameters locally
        self.declare_parameter('debug', False)
        self.declare_parameter('safety_radius', 40)
        self.declare_parameter('max_lidar_dist', 9.0)
        self.declare_parameter('max_speed', 3.2)
        self.declare_parameter('range_offset', 180)
        self.declare_parameter('track_width', 2.6)


        self.type_arr = ["not_set", "bool_value", "integer_value", "double_value", "string_value",
                         "byte_array_value", "bool_array_value", "integer_array_value",
                         "double_array_value", "string_array_value"]


        # remote parameters
        self.map_path = self.get_remote_parameter('global_parameters', 'map_path')
        self.racecar_version = self.get_remote_parameter('global_parameters', 'racecar_version')
        self.sim = self.get_remote_parameter('global_parameters', 'sim')
        self.state_machine_rate = self.get_remote_parameter('state_machine', 'rate_hz')

        # variables
        self.rate = 40
        self.state = "GB_TRACK"

        if self.has_parameter('LU_table') and self.get_parameter('LU_table').value is not None:
            self.LUT_name = self.get_parameter('LU_table').value
        elif self.has_parameter('LUT_name') and self.get_parameter('LUT_name').value is not None:
            self.LUT_name = self.get_parameter('LUT_name').value
        else:
            self.LUT_name = "NUC1_hangar_pacejka"
        self.get_logger().info(f"Using {self.LUT_name}")
        
        self.mode = self.get_parameter('mode').value if self.has_parameter('mode') and self.get_parameter('mode').value is not None else "MAP"
        if not self.mode or self.mode == "None":
            self.get_logger().warn("Parameter 'mode' not specified. Defaulting to 'MAP'.")
            self.mode = "MAP"

        self.mapping = self.get_parameter('mapping').value if self.has_parameter('mapping') and self.get_parameter('mapping').value is not None else False

        # Publishers
        self.publish_topic = '/drive' # TODO adapt car topic name here
        self.drive_pub = self.create_publisher(AckermannDriveStamped, self.publish_topic, 10)
        self.steering_pub = self.create_publisher(Marker, 'steering', 10)
        self.lookahead_pub = self.create_publisher(Marker, 'lookahead_point', 10)
        self.trailing_pub = self.create_publisher(Marker, 'trailing_opponent_marker', 10)
        self.waypoint_pub = self.create_publisher(MarkerArray, 'my_waypoints', 10)
        self.l1_pub = self.create_publisher(Point, 'l1_distance', 10)
        self.gap_data = self.create_publisher(PidData, '/trailing/gap_data', 10)
        # Publisher for steering and speed command
        self.publish_topic = '/vesc/high_level/ackermann_cmd_mux/input/nav_1'

        self.track_length = None
        self.opponent = None
        self.global_wpnts_mppi = None
        self.global_wpnts_lattice = None
        self.mppi_obstacles = np.empty((0, 5), dtype=np.float64)
        self.lattice_obstacles = np.empty((0, 5), dtype=np.float64)
        self.scan = None
        self.qual_speed_scale = 1.0
        self._last_recovery_exit_sec = None
        self._prev_state = "GB_TRACK"
        self._prev_cmd_speed = 0.0
        self._prev_cmd_time = None
        self.traction_max_accel = 0.0
        self.traction_launch_accel = 1.5
        self.traction_launch_speed = 1.0
        self.traction_corner_min_frac = 0.40
        self.waypoint_array_in_map = None
        self.speed_now = None
        self.yaw_rate_now = 0.0
        self.position_in_map = None
        self.position_in_map_frenet = None
        self.waypoint_safety_counter = 0
        
        # buffers for improved computation
        self.waypoint_array_buf = MarkerArray()
        self.markers_buf = [Marker() for _ in range(1000)]

        # Always initialize FTG controller as reactive fallback for recovery and FTG states
        self.ftg_controller = None
        self.init_ftg_controller()

        # controller choice
        # TODO having to set prioritize_dyn like this is really ugly.
        if self.mode == "MAP":
            self.get_logger().info("Initializing MAP  controller")
            self.init_map_controller()
            self.prioritize_dyn = self.l1_params["prioritize_dyn"]
        elif self.mode == "PP":
            self.get_logger().info("Initializing PP controller")
            self.init_pp_controller()
            self.prioritize_dyn = self.l1_params["prioritize_dyn"]
        elif self.mode == "FTG":
            self.get_logger().info("Initializing FTG controller mode")
            self.prioritize_dyn = False
        elif self.mode == "MPPI":
            self.get_logger().info("Initializing LP-MPPI controller mode")
            self.init_mppi_controller()
            self.prioritize_dyn = True
        elif self.mode == "LATTICE":
            self.get_logger().info("Initializing Frenet Lattice + CBF Shield controller mode")
            self.init_lattice_controller()
            self.prioritize_dyn = True
        else:
            self.get_logger().error(f"Invalid mode: {self.mode}")
            return

        self.init_traction_limiter()

        # Subscribers
        #self.create_subscription(Config, '/l1_param_tuner/parameter_updates',self.l1_params_cb) #l1 param tuning/updating
        self.create_subscription(String,'/state',  self.state_cb, 10)
        self.create_subscription(String,'/qualifying/info', self.qual_info_cb, 10)
        self.create_subscription(WpntArray,'/global_waypoints',  self.track_length_cb, 10)
        self.create_subscription(ObstacleArray,'/perception/obstacles',  self.obstacle_cb, 10)
        self.create_subscription(WpntArray,'/local_waypoints', self.local_waypoint_cb, 10) # waypoints (x, y, v, norm trackbound, s, kappa)
        self.create_subscription(Odometry,'/car_state/odom',  self.odom_cb, 10) # car speed
        self.create_subscription(PoseStamped,'/car_state/pose',  self.car_state_cb, 10) # car position (x, y, theta)
        self.create_subscription(Odometry, '/car_state/frenet/odom',self.car_state_frenet_cb, 10) # car frenet coordinates
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10) # lidar scan

        # Block until relevant data is here
        self.wait_for_messages()
        
        #Init converter
        self.converter = FrenetConverter(self.waypoints[:, 0], self.waypoints[:, 1], self.waypoints[:, 2])
            
        # dyn params
        self.param_handler = ParameterEventHandler(self)
        self.callback_handle = self.param_handler.add_parameter_event_callback(
            callback=self.l1_param_cb, 
        )
        param_dicts = [{'name' : 't_clip_min',
                        'default' : self.l1_params["t_clip_min"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.5, step=0.01)])},
                       {'name' : 't_clip_max',
                        'default' : self.l1_params["t_clip_max"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=10.0, step=0.01)])},
                       {'name' : 'm_l1',
                        'default' : self.l1_params["m_l1"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.001)])},
                       {'name' : 'q_l1',
                        'default' : self.l1_params["q_l1"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=-1.0, to_value=1.0, step=0.001)])},
                       {'name' : 'speed_lookahead',
                        'default' : self.l1_params["speed_lookahead"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.01)])},
                       {'name' : 'lat_err_coeff',
                        'default' : self.l1_params["lat_err_coeff"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.01)])},
                       {'name' : 'acc_scaler_for_steer',
                        'default' : self.l1_params["acc_scaler_for_steer"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.5, step=0.01)])},
                       {'name' : 'dec_scaler_for_steer',
                        'default' : self.l1_params["dec_scaler_for_steer"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.5, step=0.01)])},
                       {'name' : 'start_scale_speed',
                        'default' : self.l1_params["start_scale_speed"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=10.0, step=0.01)])},
                       {'name' : 'end_scale_speed',
                        'default' : self.l1_params["end_scale_speed"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=10.0, step=0.01)])},
                       {'name' : 'downscale_factor',
                        'default' : self.l1_params["downscale_factor"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=0.5, step=0.01)])},
                       {'name' : 'speed_lookahead_for_steer',
                        'default' : self.l1_params["speed_lookahead_for_steer"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.01)])},
                       {'name' : 'prioritize_dyn',
                        'default' : self.prioritize_dyn,
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_BOOL)},
                       {'name' : 'trailing_gap',
                        'default' : self.l1_params["trailing_gap"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=3.0, step=0.1)])},
                       {'name' : 'trailing_p_gain',
                        'default' : self.l1_params["trailing_p_gain"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=3.0, step=0.01)])},
                       {'name' : 'trailing_i_gain',
                        'default' : self.l1_params["trailing_i_gain"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=0.5, step=0.001)])},
                       {'name' : 'trailing_d_gain',
                        'default' : self.l1_params["trailing_d_gain"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.01)])},
                       {'name' : 'blind_trailing_speed',
                        'default' : self.l1_params["blind_trailing_speed"],
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=3.0, step=0.01)])}]
        params = self.delcare_dyn_parameters(param_dicts)
        self.set_parameters(params)

        # main loop
        self.create_timer(1/self.rate, self.control_loop)

        self.get_logger().info("Controller ready")

    def wait_for_messages(self):
        self.get_logger().info('Controller Manager waiting for messages...')
        track_length_print = False
        waypoint_array_print = False
        state_print = False

        while not track_length_print or not waypoint_array_print or not state_print:
            rclpy.spin_once(self)
            if self.track_length is not None and not track_length_print:
                self.get_logger().info('Received track length')
                track_length_print = True
            if self.waypoint_array_in_map is not None and not waypoint_array_print:
                self.get_logger().info('Received waypoint array')
                waypoint_array_print = True
            if self.speed_now is not None and self.position_in_map is not None and self.position_in_map_frenet is not None and not state_print:
                self.get_logger().info('Received car state messages')
                state_print = True

        self.get_logger().info('All required messages received. Continuing...')
        
    def delcare_dyn_parameters(self, param_dicts):
        params = []
        for param_dict in param_dicts:
            param = self.declare_parameter(param_dict['name'], param_dict['default'], param_dict['descriptor'])
            params.append(param)
        return params

    def init_map_controller(self):

        # get l1 parameres
        bringup_path = get_package_share_directory('race_bringup')
        if self.sim:
            config_path = os.path.join(bringup_path, 'config', 'SIM', 'l1_params.yaml')
        else:
            config_path = os.path.join(bringup_path, 'config', self.racecar_version, 'l1_params.yaml')
            if not os.path.exists(config_path):
                config_path = os.path.join(bringup_path, 'config', 'SIM', 'l1_params.yaml')
        with open(config_path, 'r') as f:
            self.l1_params = yaml.safe_load(f)
            self.l1_params = self.l1_params['controller']['ros__parameters']

        self.imu_topic = str(self.l1_params.get("imu_topic", "/vesc/sensors/imu/raw"))
        self.imu_long_accel_axis = str(self.l1_params.get("imu_long_accel_axis", "-y")).strip().lower()
        self.create_subscription(Imu, self.imu_topic, self.imu_cb, 10) # acceleration subscriber for steer change
        self.acc_now = np.zeros(10) # rolling buffer for acceleration

        self.map_controller = MAP_Controller(
                self.l1_params["t_clip_min"],
                self.l1_params["t_clip_max"],
                self.l1_params["m_l1"],
                self.l1_params["q_l1"],
                self.l1_params["speed_lookahead"],
                self.l1_params["lat_err_coeff"],
                self.l1_params["acc_scaler_for_steer"],
                self.l1_params["dec_scaler_for_steer"],
                self.l1_params["start_scale_speed"],
                self.l1_params["end_scale_speed"],
                self.l1_params["downscale_factor"],
                self.l1_params["speed_lookahead_for_steer"],
                self.l1_params["prioritize_dyn"],
                self.l1_params["trailing_gap"],
                self.l1_params["trailing_p_gain"],
                self.l1_params["trailing_i_gain"],
                self.l1_params["trailing_d_gain"],
                self.l1_params["blind_trailing_speed"],
                self.rate,
                self.LUT_name)
        
    def init_mppi_controller(self):
        # Load l1_params so existing controller_manager parameter declarations stay valid
        bringup_path = get_package_share_directory('race_bringup')
        if self.sim:
            config_path = os.path.join(bringup_path, 'config', 'SIM', 'l1_params.yaml')
        else:
            config_path = os.path.join(bringup_path, 'config', self.racecar_version, 'l1_params.yaml')
            if not os.path.exists(config_path):
                config_path = os.path.join(bringup_path, 'config', 'SIM', 'l1_params.yaml')
        with open(config_path, 'r') as f:
            self.l1_params = yaml.safe_load(f)['controller']['ros__parameters']

        self.wheelbase = 0.33
        profile_loaded = False
        try:
            from race_bringup.profile_loader import load_profile
            profile = load_profile()
            self.wheelbase = float(profile['geometry_mass']['wheelbase'])
            profile_loaded = True
        except Exception:
            pass
        if not profile_loaded:
            try:
                if not self.sim:
                    vesc_cfg = os.path.join(bringup_path, 'config', self.racecar_version, 'vesc.yaml')
                    if os.path.exists(vesc_cfg):
                        with open(vesc_cfg, 'r') as f:
                            self.wheelbase = float(yaml.safe_load(f)['vesc_to_odom_node']['ros__parameters']['wheelbase'])
                else:
                    sim_cfg = os.path.join(bringup_path, 'config', 'SIM', 'sim_params.yaml')
                    if os.path.exists(sim_cfg):
                        with open(sim_cfg, 'r') as f:
                            cp = yaml.safe_load(f)
                            self.wheelbase = float(cp['lr'] + cp['lf'])
            except Exception:
                pass

        mppi_t_delay = float(self.get_parameter('mppi_t_delay').value) if self.has_parameter('mppi_t_delay') else float(self.l1_params.get('mppi_t_delay', 0.045))
        mppi_mu_eff = float(self.get_parameter('mppi_mu_eff').value) if self.has_parameter('mppi_mu_eff') else float(self.l1_params.get('mppi_mu_eff', 0.72))
        mppi_max_steer_rate = float(self.get_parameter('mppi_max_steer_rate').value) if self.has_parameter('mppi_max_steer_rate') else float(self.l1_params.get('mppi_max_steer_rate', 2.8))
        self.get_logger().info(
            f"[MPPI] Loaded mu_eff={mppi_mu_eff:.3f}, t_delay={mppi_t_delay * 1e3:.1f}ms, "
            f"max_steer_rate={mppi_max_steer_rate:.2f} rad/s, wheelbase={self.wheelbase:.3f}m"
        )

        self.mppi_controller = MPPI_Controller(
            wheelbase=self.wheelbase,
            max_steer_rate=mppi_max_steer_rate,
            mu_eff=mppi_mu_eff,
            t_delay=mppi_t_delay,
            ctrl_dt=1.0 / float(self.rate),
        )
        self.mppi_controller.warmup()

    def init_lattice_controller(self):
        # Reuse MAP tracker (with calibrated Pacejka LUT) on the winning Frenet lattice trajectory
        self.init_map_controller()

        bringup_path = get_package_share_directory('race_bringup')
        self.wheelbase = 0.33
        profile_loaded = False
        try:
            from race_bringup.profile_loader import load_profile
            profile = load_profile()
            self.wheelbase = float(profile['geometry_mass']['wheelbase'])
            profile_loaded = True
        except Exception:
            pass
        if not profile_loaded:
            try:
                if not self.sim:
                    vesc_cfg = os.path.join(bringup_path, 'config', self.racecar_version, 'vesc.yaml')
                    if os.path.exists(vesc_cfg):
                        with open(vesc_cfg, 'r') as f:
                            self.wheelbase = float(yaml.safe_load(f)['vesc_to_odom_node']['ros__parameters']['wheelbase'])
                else:
                    sim_cfg = os.path.join(bringup_path, 'config', 'SIM', 'sim_params.yaml')
                    if os.path.exists(sim_cfg):
                        with open(sim_cfg, 'r') as f:
                            cp = yaml.safe_load(f)
                            self.wheelbase = float(cp['lr'] + cp['lf'])
            except Exception:
                pass

        l1_p = getattr(self, 'l1_params', None) or {}
        t_delay = float(self.get_parameter('lattice_t_delay').value) if self.has_parameter('lattice_t_delay') else float(l1_p.get('lattice_t_delay', 0.045))
        mu_eff = float(self.get_parameter('lattice_mu_eff').value) if self.has_parameter('lattice_mu_eff') else float(l1_p.get('lattice_mu_eff', 0.72))
        max_steer_rate = float(self.get_parameter('lattice_max_steer_rate').value) if self.has_parameter('lattice_max_steer_rate') else float(l1_p.get('lattice_max_steer_rate', 2.8))
        self.get_logger().info(
            f"[LATTICE] Loaded mu_eff={mu_eff:.3f}, t_delay={t_delay * 1e3:.1f}ms, "
            f"max_steer_rate={max_steer_rate:.2f} rad/s, wheelbase={self.wheelbase:.3f}m"
        )

        self.lattice_planner = FrenetLatticePlanner(
            wheelbase=self.wheelbase,
            max_steer_rate=max_steer_rate,
            mu_eff=mu_eff,
            t_delay=t_delay,
            ctrl_dt=1.0 / float(self.rate),
        )
        self.lattice_planner.warmup()
        self.cbf_shield = LiDARCBFShield(
            wheelbase=self.wheelbase,
            t_delay=t_delay,
        )

    def init_pp_controller(self):

        # get l1 parameres
        bringup_path = get_package_share_directory('race_bringup')
        if self.sim:
            config_path = os.path.join(bringup_path, 'config', 'SIM', 'l1_params.yaml')
        else:
            config_path = os.path.join(bringup_path, 'config', self.racecar_version, 'l1_params.yaml')
            if not os.path.exists(config_path):
                # Fall back to the generic 'SIM' directory
                config_path = os.path.join(bringup_path, 'config', 'SIM', 'l1_params.yaml')
            
        with open(config_path, 'r') as f:
            self.l1_params = yaml.safe_load(f)
            self.l1_params = self.l1_params['controller']['ros__parameters']
            
        # get wheelbase from unified vehicle profile or fallback legacy configs
        self.wheelbase = 0.33  # default fallback
        profile_loaded = False
        try:
            from race_bringup.profile_loader import load_profile
            profile = load_profile()
            self.wheelbase = float(profile['geometry_mass']['wheelbase'])
            profile_name = profile.get('metadata', {}).get('name', 'active')
            self.get_logger().info(f"[Vehicle Profile] Loaded wheelbase {self.wheelbase:.4f}m from active profile '{profile_name}'")
            profile_loaded = True
        except Exception:
            pass

        if not profile_loaded:
            try:
                if self.sim:
                    config_path = os.path.join(bringup_path, 'config', self.racecar_version, 'sim_params.yaml')
                    if not os.path.exists(config_path):
                        config_path = os.path.join(bringup_path, 'config', 'SIM', 'sim_params.yaml')
                    
                    with open(config_path, 'r') as f:
                        car_params = yaml.safe_load(f)
                        self.wheelbase = car_params['lr'] + car_params['lf']
                else:
                    config_path = os.path.join(bringup_path, 'config', self.racecar_version, 'vesc.yaml')
                    with open(config_path, 'r') as f:
                        car_params = yaml.safe_load(f)
                        self.wheelbase = car_params['vesc_to_odom_node']['ros__parameters']['wheelbase']
            except Exception as e:
                self.get_logger().warn(f"Failed to load wheelbase parameter from file: {e}. Using default wheelbase: 0.33m")
        

        self.imu_topic = str(self.l1_params.get("imu_topic", "/vesc/sensors/imu/raw"))
        self.imu_long_accel_axis = str(self.l1_params.get("imu_long_accel_axis", "-y")).strip().lower()
        self.create_subscription(Imu, self.imu_topic, self.imu_cb, 10) # acceleration subscriber for steer change
        self.acc_now = np.zeros(10) # rolling buffer for acceleration

        self.pp_controller = PP_Controller(
                self.l1_params["t_clip_min"],
                self.l1_params["t_clip_max"],
                self.l1_params["m_l1"],
                self.l1_params["q_l1"],
                self.l1_params["speed_lookahead"],
                self.l1_params["lat_err_coeff"],
                self.l1_params["acc_scaler_for_steer"],
                self.l1_params["dec_scaler_for_steer"],
                self.l1_params["start_scale_speed"],
                self.l1_params["end_scale_speed"],
                self.l1_params["downscale_factor"],
                self.l1_params["speed_lookahead_for_steer"],
                self.l1_params["prioritize_dyn"],
                self.l1_params["trailing_gap"],
                self.l1_params["trailing_p_gain"],
                self.l1_params["trailing_i_gain"],
                self.l1_params["trailing_d_gain"],
                self.l1_params["blind_trailing_speed"],
                self.rate,
                self.wheelbase)

    def init_ftg_controller(self):

        # Get FTG parameters locally
        self.state_machine_debug = self.get_parameter('debug').value
        self.state_machine_safety_radius = self.get_parameter('safety_radius').value
        self.state_machine_max_lidar_dist = self.get_parameter('max_lidar_dist').value
        self.state_machine_max_speed = self.get_parameter('max_speed').value
        self.state_machine_range_offset = self.get_parameter('range_offset').value
        self.state_machine_track_width = self.get_parameter('track_width').value

        self.get_logger().info(f"FTG Controller parameters: {self.state_machine_debug}, {self.state_machine_safety_radius}, {self.state_machine_max_lidar_dist}, {self.state_machine_max_speed}, {self.state_machine_range_offset}, {self.state_machine_track_width}")

        self.ftg_controller = FTG_Controller(
            mapping=self.mapping,
            debug=self.state_machine_debug,
            safety_radius=self.state_machine_safety_radius,
            max_lidar_dist=self.state_machine_max_lidar_dist,
            max_speed=self.state_machine_max_speed,
            range_offset=self.state_machine_range_offset,
            track_width=self.state_machine_track_width)



    def get_remote_parameter(self, remote_node_name, param_name):
        cli = self.create_client(GetParameters, remote_node_name + '/get_parameters')
        while not cli.wait_for_service(timeout_sec=1):
            self.get_logger().info('service not available, waiting again...')
        req = GetParameters.Request()
        req.names = [param_name]
        future = cli.call_async(req)

        while rclpy.ok():
            rclpy.spin_once(self)
            if future.done():
                try:
                    res = future.result()
                    return getattr(res.values[0], self.type_arr[res.values[0].type])
                except Exception as e:
                    self.get_logger().warn('Service call failed %r' % (e,))
                break


    #############
    # CALLBACKS #
    #############
    def l1_param_cb(self, parameter_event):
        """
        Notices the change in the parameters and alters the spline params accordingly
        """

        if parameter_event.node != "/controller" or self.mode == "FTG":
            return
        
        if self.mode == "MAP":
            self.map_controller.t_clip_min = self.get_parameter('t_clip_min').value
            self.map_controller.t_clip_max = self.get_parameter('t_clip_max').value
            self.map_controller.m_l1 = self.get_parameter('m_l1').value
            self.map_controller.q_l1 = self.get_parameter('q_l1').value
            self.map_controller.speed_lookahead = self.get_parameter('speed_lookahead').value
            self.map_controller.lat_err_coeff = self.get_parameter('lat_err_coeff').value
            self.map_controller.acc_scaler_for_steer = self.get_parameter('acc_scaler_for_steer').value
            self.map_controller.dec_scaler_for_steer = self.get_parameter('dec_scaler_for_steer').value
            self.map_controller.start_scale_speed = self.get_parameter('start_scale_speed').value
            self.map_controller.end_scale_speed = self.get_parameter('end_scale_speed').value
            self.map_controller.downscale_factor = self.get_parameter('downscale_factor').value
            self.map_controller.speed_lookahead_for_steer = self.get_parameter('speed_lookahead_for_steer').value
            self.map_controller.prioritize_dyn = self.get_parameter('prioritize_dyn').value
            self.map_controller.trailing_gap = self.get_parameter('trailing_gap').value
            self.map_controller.trailing_p_gain = self.get_parameter('trailing_p_gain').value
            self.map_controller.trailing_i_gain = self.get_parameter('trailing_i_gain').value
            self.map_controller.trailing_d_gain = self.get_parameter('trailing_d_gain').value
            self.map_controller.blind_trailing_speed = self.get_parameter('blind_trailing_speed').value
        elif self.mode == "PP":
            self.pp_controller.t_clip_min = self.get_parameter('t_clip_min').value
            self.pp_controller.t_clip_max = self.get_parameter('t_clip_max').value
            self.pp_controller.m_l1 = self.get_parameter('m_l1').value
            self.pp_controller.q_l1 = self.get_parameter('q_l1').value
            self.pp_controller.speed_lookahead = self.get_parameter('speed_lookahead').value
            self.pp_controller.lat_err_coeff = self.get_parameter('lat_err_coeff').value
            self.pp_controller.acc_scaler_for_steer = self.get_parameter('acc_scaler_for_steer').value
            self.pp_controller.dec_scaler_for_steer = self.get_parameter('dec_scaler_for_steer').value
            self.pp_controller.start_scale_speed = self.get_parameter('start_scale_speed').value
            self.pp_controller.end_scale_speed = self.get_parameter('end_scale_speed').value
            self.pp_controller.downscale_factor = self.get_parameter('downscale_factor').value
            self.pp_controller.speed_lookahead_for_steer = self.get_parameter('speed_lookahead_for_steer').value
            self.pp_controller.prioritize_dyn = self.get_parameter('prioritize_dyn').value
            self.pp_controller.trailing_gap = self.get_parameter('trailing_gap').value
            self.pp_controller.trailing_p_gain = self.get_parameter('trailing_p_gain').value
            self.pp_controller.trailing_i_gain = self.get_parameter('trailing_i_gain').value
            self.pp_controller.trailing_d_gain = self.get_parameter('trailing_d_gain').value
            self.pp_controller.blind_trailing_speed = self.get_parameter('blind_trailing_speed').value
        self.get_logger().info("Updated parameters")
            
    def scan_cb(self, data: LaserScan):
        self.scan = data

    def track_length_cb(self, data:WpntArray):
        self.track_length = data.wpnts[-1].s_m
        self.waypoints = np.array([[wpnt.x_m, wpnt.y_m, wpnt.psi_rad] for wpnt in data.wpnts])
        self.global_wpnts_mppi = np.array([
            [wpnt.x_m, wpnt.y_m, wpnt.psi_rad, wpnt.vx_mps, wpnt.d_left, wpnt.d_right, wpnt.kappa_radpm]
            for wpnt in data.wpnts
        ], dtype=np.float64)
        self.global_wpnts_lattice = np.array([
            [wpnt.x_m, wpnt.y_m, wpnt.psi_rad, wpnt.vx_mps, wpnt.d_left, wpnt.d_right, wpnt.kappa_radpm, wpnt.s_m]
            for wpnt in data.wpnts
        ], dtype=np.float64)

    def obstacle_cb(self, data:ObstacleArray):
        if len(data.obstacles) > 0 and \
            self.position_in_map_frenet is not None and len(self.position_in_map_frenet) and \
            self.track_length is not None:

            self.opponent_s = None
            static_flag = False # If we have a Static and a Dynamic obstacle we prefer the dynamic
            closest_opp = self.track_length
            for obstacle in data.obstacles:
                opponent_dist = (obstacle.s_start - self.position_in_map_frenet[0]) % self.track_length
                if opponent_dist < closest_opp or (static_flag and not obstacle.is_static):
                    closest_opp = opponent_dist
                    opponent_static = obstacle.is_static
                    opponent_s = obstacle.s_center
                    opponent_d = obstacle.d_center
                    opponent_vs = obstacle.vs
                    opponent_visible = obstacle.is_visible
                    if opponent_static:
                        static_flag = self.prioritize_dyn # Chosen Obstacle is static
                    else:
                        static_flag = False # Chosen obstacle is dynamic
                    self.opponent = [opponent_s, opponent_d, opponent_vs, opponent_static, opponent_visible]
        else:
            self.opponent = None

        # Populate Frenet obstacle array for Lattice [s_center, d_center, vs, radius, is_static]
        if len(data.obstacles) > 0:
            self.lattice_obstacles = np.array([
                [
                    float(o.s_center),
                    float(o.d_center),
                    0.0 if o.is_static else float(o.vs),
                    max(0.18, 0.5 * float(o.size)),
                    1.0 if o.is_static else 0.0,
                ]
                for o in data.obstacles
            ], dtype=np.float64)
        else:
            self.lattice_obstacles = np.empty((0, 5), dtype=np.float64)

        # Populate full Cartesian obstacle list for MPPI [x, y, vx, vy, radius]
        if len(data.obstacles) > 0 and hasattr(self, 'converter') and self.global_wpnts_mppi is not None:
            obs_rows = []
            s_arr = np.array([o.s_center for o in data.obstacles], dtype=np.float64)
            d_arr = np.array([o.d_center for o in data.obstacles], dtype=np.float64)
            xy = self.converter.get_cartesian(s_arr, d_arr)
            for i, obstacle in enumerate(data.obstacles):
                ox, oy = float(xy[0, i]), float(xy[1, i])
                d2 = (self.global_wpnts_mppi[:, 0] - ox) ** 2 + (self.global_wpnts_mppi[:, 1] - oy) ** 2
                wpsi = float(self.global_wpnts_mppi[int(np.argmin(d2)), 2])
                vs = 0.0 if obstacle.is_static else float(obstacle.vs)
                vx = vs * math.cos(wpsi)
                vy = vs * math.sin(wpsi)
                rad = max(0.18, 0.5 * float(obstacle.size))
                obs_rows.append([ox, oy, vx, vy, rad])
            self.mppi_obstacles = np.array(obs_rows, dtype=np.float64)
        else:
            self.mppi_obstacles = np.empty((0, 5), dtype=np.float64)

    def odom_cb(self, data: Odometry):
        self.speed_now = data.twist.twist.linear.x
        self.yaw_rate_now = float(data.twist.twist.angular.z)

    def car_state_cb(self, data: PoseStamped):
        x = data.pose.position.x
        y = data.pose.position.y
        rot = Rotation.from_quat([data.pose.orientation.x, data.pose.orientation.y,
                                       data.pose.orientation.z, data.pose.orientation.w])
        rot_euler = rot.as_euler('xyz', degrees=False)
        theta = rot_euler[2]
        self.position_in_map = np.array([x, y, theta])[np.newaxis]

    def local_waypoint_cb(self, data: WpntArray):
        self.waypoint_list_in_map = []
        for waypoint in data.wpnts:
            waypoint_in_map = [waypoint.x_m, waypoint.y_m]
            speed = waypoint.vx_mps
            if waypoint.d_right + waypoint.d_left != 0:
                self.waypoint_list_in_map.append([waypoint_in_map[0],
                                                  waypoint_in_map[1],
                                                  speed,
                                                  min(waypoint.d_left, waypoint.d_right)/(waypoint.d_right + waypoint.d_left),
                                                  waypoint.s_m, waypoint.kappa_radpm, waypoint.psi_rad, waypoint.ax_mps2]
                                                )
            else:
                self.waypoint_list_in_map.append([waypoint_in_map[0], waypoint_in_map[1], speed, 0, waypoint.s_m, waypoint.kappa_radpm, waypoint.psi_rad, waypoint.ax_mps2])
        self.waypoint_array_in_map = np.array(self.waypoint_list_in_map)
        self.waypoint_safety_counter = 0

    def imu_cb(self, data):
        # save longitudinal acceleration in a rolling buffer using configured IMU axis
        # ("-y" = legacy 90-deg rotated VESC IMU; "x" = standard base_link-aligned ICM-20948 on ORIN1)
        self.acc_now[1:] = self.acc_now[:-1]
        axis = getattr(self, "imu_long_accel_axis", "-y")
        if axis == "x":
            self.acc_now[0] = float(data.linear_acceleration.x)
        elif axis == "-x":
            self.acc_now[0] = -float(data.linear_acceleration.x)
        elif axis == "y":
            self.acc_now[0] = float(data.linear_acceleration.y)
        else:
            self.acc_now[0] = -float(data.linear_acceleration.y)

    def car_state_frenet_cb(self, data: Odometry):
        s = data.pose.pose.position.x
        d = data.pose.pose.position.y
        vs = data.twist.twist.linear.x
        vd = data.twist.twist.linear.y
        self.position_in_map_frenet = np.array([s,d,vs,vd])

    def l1_params_cb(self):
        pass

    def state_cb(self, data):
        new_state = data.data
        if self._prev_state in ("RECOVERY_STUCK", "RECOVERY_REVERSE", "RECOVERY_ALIGN") and new_state not in ("RECOVERY_STUCK", "RECOVERY_REVERSE", "RECOVERY_ALIGN"):
            self._last_recovery_exit_sec = self.get_clock().now().nanoseconds * 1e-9
        self._prev_state = new_state
        self.state = new_state

    def qual_info_cb(self, data: String):
        try:
            info = json.loads(data.data)
            if "speed_scale" in info:
                self.qual_speed_scale = max(0.1, min(1.0, float(info["speed_scale"])))
        except Exception:
            pass

    def mppi_cycle(self):
        speed_cap = None
        if self._last_recovery_exit_sec is not None:
            dt_rec = self.get_clock().now().nanoseconds * 1e-9 - self._last_recovery_exit_sec
            if 0.0 <= dt_rec < 1.5:
                speed_cap = 2.2
        speed, steering_angle, idx_nearest = self.mppi_controller.main_loop(
            self.position_in_map,
            self.speed_now,
            self.global_wpnts_mppi,
            self.mppi_obstacles,
            speed_scale=self.qual_speed_scale,
            speed_cap=speed_cap,
        )
        self.visualize_steering(steering_angle)
        self.l1_pub.publish(Point(x=float(idx_nearest), y=0.0))
        return speed, steering_angle

    def lattice_cycle(self):
        speed_cap = None
        if self._last_recovery_exit_sec is not None:
            dt_rec = self.get_clock().now().nanoseconds * 1e-9 - self._last_recovery_exit_sec
            if 0.0 <= dt_rec < 1.5:
                speed_cap = 2.2

        # Online tire-road friction observer (SRC-237)
        self.lattice_planner.update_friction_estimate(self.speed_now, self.yaw_rate_now)

        traj, delayed_pose, delayed_v, feasible = self.lattice_planner.plan(
            self.position_in_map,
            self.speed_now,
            self.global_wpnts_lattice,
            self.track_length,
            self.lattice_obstacles,
            speed_scale=self.qual_speed_scale,
            speed_cap=speed_cap,
        )
        if len(traj) == 0:
            return 0.0, 0.0

        # Track winning lattice trajectory with MAP (pass GB_TRACK & opponent=None so map.py:258
        # never hard-brakes to 0.0 m/s on a clean lattice pass)
        speed, _, _, steering_angle, L1_point, L1_distance, idx_nearest = self.map_controller.main_loop(
            "GB_TRACK",
            delayed_pose,
            traj,
            delayed_v,
            None,
            self.position_in_map_frenet,
            self.acc_now,
            self.track_length,
        )
        # Analytical raw-/scan CBF safety shield
        speed, steering_angle = self.cbf_shield.filter(speed, steering_angle, self.speed_now, self.scan)
        self.lattice_planner.record_command(steering_angle, speed)

        self.set_lookahead_marker(L1_point, 100)
        self.visualize_steering(steering_angle)
        self.l1_pub.publish(Point(x=float(idx_nearest), y=float(L1_distance)))
        return speed, steering_angle

    def map_cycle(self):
        speed, acceleration, jerk, steering_angle, L1_point, L1_distance, idx_nearest_waypoint = self.map_controller.main_loop(self.state,
                                                                                                                    self.position_in_map,
                                                                                                                    self.waypoint_array_in_map,
                                                                                                                    self.speed_now,
                                                                                                                    self.opponent,
                                                                                                                    self.position_in_map_frenet,
                                                                                                                    self.acc_now,
                                                                                                                    self.track_length)
        self.set_lookahead_marker(L1_point, 100)
        self.visualize_steering(steering_angle)
        self.visualize_trailing_opponent()
        self.l1_pub.publish(Point(x=float(idx_nearest_waypoint), y=L1_distance))
        
        self.waypoint_safety_counter += 1
        if self.waypoint_safety_counter >= self.rate/self.state_machine_rate* 10: #we can use the same waypoints for 5 cycles
            self.get_logger().warning("[controller_manager] Received no local wpnts. STOPPING!!")
            speed = 0.0
            steering_angle = 0.0
        self.map_controller.flag1 = False
        
        # Publish PID data of the Trailing controller for tuning
        if self.map_controller.flag1 == True:
            pid_msg = self.create_pid_msg(self.map_controller.gap_should, 
                                            self.map_controller.gap, 
                                            self.map_controller.gap_error, 
                                            self.map_controller.v_diff, 
                                            self.map_controller.i_gap, 
                                            self.map_controller.trailing_command)
            self.gap_data.publish(pid_msg)
            
        return speed, steering_angle
    
    def pp_cycle(self):
        speed, acceleration, jerk, steering_angle, L1_point, L1_distance, idx_nearest_waypoint = self.pp_controller.main_loop(self.state,
                                                                                                                    self.position_in_map,
                                                                                                                    self.waypoint_array_in_map,
                                                                                                                    self.speed_now,
                                                                                                                    self.opponent,
                                                                                                                    self.position_in_map_frenet,
                                                                                                                    self.acc_now,
                                                                                                                    self.track_length)
        self.set_lookahead_marker(L1_point, 100)
        self.visualize_steering(steering_angle)
        self.visualize_trailing_opponent()
        self.l1_pub.publish(Point(x=float(idx_nearest_waypoint), y=L1_distance))
        
        self.waypoint_safety_counter += 1
        if self.waypoint_safety_counter >= self.rate/self.state_machine_rate* 10: #we can use the same waypoints for 5 cycles
            self.get_logger().warning("[controller_manager] Received no local wpnts. STOPPING!!")
            speed = 0.0
            steering_angle = 0.0
        self.pp_controller.flag1 = False
        
        # Publish PID data of the Trailing controller for tuning
        if self.pp_controller.flag1 == True:
            pid_msg = self.create_pid_msg(self.pp_controller.gap_should, 
                                            self.pp_controller.gap, 
                                            self.pp_controller.gap_error, 
                                            self.pp_controller.v_diff, 
                                            self.pp_controller.i_gap, 
                                            self.pp_controller.trailing_command)
            self.gap_data.publish(pid_msg)
        return speed, steering_angle

    def ftg_cycle(self):
        if self.ftg_controller is None:
            self.get_logger().error("[controller_manager] FTG controller not initialized! Emergency stopping.")
            return 0.0, 0.0
        if self.scan is None or len(self.scan.ranges) == 0:
            return 0.0, 0.0
        speed, steer = self.ftg_controller.process_lidar(self.scan.ranges)
        self.get_logger().warning("[STATE MACHINE] FTG active", throttle_duration_sec=1.0)
        return speed, steer
    
    def create_pid_msg(self, should, actual, error, d_value, i_value, input):
            pid_msg = PidData()
            pid_msg.header.stamp = self.get_clock().now().to_msg()
            pid_msg.should = should
            pid_msg.actual = actual
            pid_msg.error = error
            pid_msg.d_value = d_value
            pid_msg.i_value = i_value
            pid_msg.input = input
            return pid_msg

    def init_traction_limiter(self):
        l1_p = getattr(self, 'l1_params', None) or {}
        def _p(name, default):
            if self.has_parameter(name):
                return float(self.get_parameter(name).value)
            return float(l1_p.get(name, default))

        self.traction_max_accel = _p('traction_max_accel', 0.0)
        self.traction_launch_accel = _p('traction_launch_accel', 1.5)
        self.traction_launch_speed = _p('traction_launch_speed', 1.0)
        self.traction_corner_min_frac = _p('traction_corner_min_frac', 0.40)
        if self.traction_max_accel > 0.0:
            self.get_logger().info(
                f"[TRACTION] Enabled asymmetric limiter: max_accel={self.traction_max_accel:.2f} m/s^2, "
                f"launch_accel={self.traction_launch_accel:.2f} m/s^2 (<{self.traction_launch_speed:.1f} m/s), "
                f"corner_min_frac={self.traction_corner_min_frac:.2f}"
            )

    def apply_traction_limiter(self, speed_cmd: float, steer_cmd: float, now_sec: float) -> float:
        """Asymmetric friction-circle accel limiter: never chokes braking or reverse."""
        speed_cmd = float(speed_cmd)
        if self.traction_max_accel <= 0.0 or speed_cmd <= 0.0:
            self._prev_cmd_speed = max(0.0, speed_cmd)
            self._prev_cmd_time = now_sec
            return speed_cmd

        if speed_cmd <= self._prev_cmd_speed:
            self._prev_cmd_speed = speed_cmd
            self._prev_cmd_time = now_sec
            return speed_cmd

        if self._prev_cmd_time is None:
            dt = 1.0 / max(1.0, float(getattr(self, 'rate', 40)))
        else:
            dt = float(np.clip(now_sec - self._prev_cmd_time, 0.005, 0.10))

        v_now = max(0.0, float(getattr(self, 'speed_now', 0.0) or 0.0))
        lattice = getattr(self, 'lattice_planner', None)
        if lattice is not None and hasattr(lattice, 'mu_hat'):
            mu_now = float(lattice.mu_hat)
        else:
            l1_p = getattr(self, 'l1_params', None) or {}
            mu_now = float(l1_p.get('lattice_mu_eff', 0.72))

        a_max = min(self.traction_max_accel, 0.45 * mu_now * 9.81)
        if v_now < self.traction_launch_speed:
            a_max = min(a_max, self.traction_launch_accel)

        wb = max(0.20, float(getattr(self, 'wheelbase', 0.30)))
        ay_est = (v_now * v_now) * abs(math.tan(float(steer_cmd))) / wb
        lat_frac = min(1.0, ay_est / max(1.0, mu_now * 9.81))
        circle_scale = max(self.traction_corner_min_frac, math.sqrt(max(0.0, 1.0 - lat_frac * lat_frac)))
        a_max *= circle_scale

        # Prevent command runaway if wheels momentarily spin faster than ground
        v_anchor = max(0.0, min(self._prev_cmd_speed, v_now + 0.35))
        limited = min(speed_cmd, v_anchor + a_max * dt)
        self._prev_cmd_speed = limited
        self._prev_cmd_time = now_sec
        return limited

    #############
    # MAIN LOOP #
    #############
    def control_loop(self):
        # Top-Level Mode / Recovery State Handling
        if self.state == "RECOVERY_STUCK":
            # Complete emergency stop when crashed before initiating reverse maneuver
            speed = 0.0
            steer = 0.0
            self.get_logger().info(f"[RECOVERY_STUCK] Car crashed! Coming to a complete stop before recovery", throttle_duration_sec=0.5)
        elif self.state == "RECOVERY_REVERSE":
            # Closed-loop reverse drive command
            speed = -0.7
            if self.scan is not None and len(self.scan.ranges) > 0:
                ranges = np.asarray(self.scan.ranges, dtype=np.float64)
                n = len(ranges)
                # Compute true angles wrapped to [-pi, +pi] so 270 deg sim and 360 deg RPLiDAR S1 behave identically
                a_min = float(getattr(self.scan, 'angle_min', -2.3561945))
                a_max = float(getattr(self.scan, 'angle_max', 2.3561945))
                angles = ((np.linspace(a_min, a_max, n, dtype=np.float64) + math.pi) % (2.0 * math.pi)) - math.pi
                finite_valid = np.isfinite(ranges) & (ranges > 0.05)
                right_fin = ranges[(angles >= -1.18) & (angles <= -0.24) & finite_valid]
                left_fin = ranges[(angles >= 0.24) & (angles <= 1.18) & finite_valid]
                right_mean = float(np.median(right_fin)) if len(right_fin) > 0 else 10.0
                left_mean = float(np.median(left_fin)) if len(left_fin) > 0 else 10.0
                # If left wall is closer (left_mean <= right_mean), reverse-steer left (+0.22)
                # so the rear swings left and the front swings RIGHT into open space away from the left wall
                steer = 0.22 if left_mean <= right_mean else -0.22
            else:
                steer = 0.22 if getattr(self, 'recovery_steer_dir', 1.0) >= 0 else -0.22
            self.get_logger().info(f"[RECOVERY_REVERSE] Executing reverse maneuver (v={speed} m/s, steer={steer:.2f} rad)", throttle_duration_sec=0.5)
        elif self.state == "RECOVERY_ALIGN":
            speed, steer = self.ftg_cycle()
            speed = min(speed, 1.2)  # Cap initial speed during re-alignment phase
            self.get_logger().info(f"[RECOVERY_ALIGN] Executing FTG alignment cycle (v={speed:.2f} m/s)", throttle_duration_sec=0.5)
        elif self.state == "FTGONLY":
            speed, steer = self.ftg_cycle()
            speed = min(speed, 1.30)  # Cap FTG fallback speed to safe crawl to prevent AMCL particle divergence
            self.get_logger().info(f"[FTGONLY] Executing Follow-The-Gap reactive cycle (v={speed:.2f} m/s, steer={steer:.2f} rad)", throttle_duration_sec=0.5)
        elif self.mode == "MAP":
            speed, steer = self.map_cycle()
        elif self.mode == "PP":
            speed, steer = self.pp_cycle()
        elif self.mode == "MPPI":
            speed, steer = self.mppi_cycle()
        elif self.mode == "LATTICE":
            speed, steer = self.lattice_cycle()
        elif self.mode == "FTG":
            speed, steer = self.ftg_cycle()
        else:
            speed, steer = 0.0, 0.0

        now_sec = self.get_clock().now().nanoseconds * 1e-9
        speed = self.apply_traction_limiter(speed, steer, now_sec)

        ack_msg = AckermannDriveStamped()
        ack_msg.header.stamp = self.get_clock().now().to_msg()
        ack_msg.header.frame_id = 'base_link'
        ack_msg.drive.steering_angle = float(steer)
        ack_msg.drive.speed = float(speed)
        self.drive_pub.publish(ack_msg)
        
    ############################################MSG CREATION############################################
    # visualization utilities
    def visualize_steering(self, theta):

        quaternions = quaternion_from_euler(0, 0, theta)

        lookahead_marker = Marker()
        lookahead_marker.header.frame_id = "car_state/base_link"
        lookahead_marker.header.stamp = self.get_clock().now().to_msg()
        lookahead_marker.type = 0
        lookahead_marker.id = 50
        lookahead_marker.scale.x = 0.6
        lookahead_marker.scale.y = 0.05
        lookahead_marker.scale.z = 0.01
        lookahead_marker.color.r = 1.0
        lookahead_marker.color.g = 0.0
        lookahead_marker.color.b = 0.0
        lookahead_marker.color.a = 1.0
        lookahead_marker.pose.position.x = 0.0
        lookahead_marker.pose.position.y = 0.0
        lookahead_marker.pose.position.z = 0.0
        lookahead_marker.pose.orientation.x = quaternions[0]
        lookahead_marker.pose.orientation.y = quaternions[1]
        lookahead_marker.pose.orientation.z = quaternions[2]
        lookahead_marker.pose.orientation.w = quaternions[3]
        self.steering_pub.publish(lookahead_marker)

    def set_waypoint_markers(self, waypoints):
        wpnt_id = 0

        for waypoint in waypoints:
            waypoint_marker = self.markers_buf[wpnt_id]
            waypoint_marker.header.frame_id = "map"
            waypoint_marker.header.stamp = self.get_clock().now().to_msg()
            waypoint_marker.type = 2
            waypoint_marker.scale.x = 0.1
            waypoint_marker.scale.y = 0.1
            waypoint_marker.scale.z = 0.1
            waypoint_marker.color.r = 0.0
            waypoint_marker.color.g = 0.0
            waypoint_marker.color.b = 1.0
            waypoint_marker.color.a = 1.0
            waypoint_marker.pose.position.x = waypoint[0]
            waypoint_marker.pose.position.y = waypoint[1]
            waypoint_marker.pose.position.z = 0.0
            waypoint_marker.pose.orientation.x = 0.0
            waypoint_marker.pose.orientation.y = 0.0
            waypoint_marker.pose.orientation.z = 0.0
            waypoint_marker.pose.orientation.w = 1.0
            waypoint_marker.id = wpnt_id + 1
            wpnt_id += 1
        self.waypoint_array_buf.markers = self.markers_buf[:wpnt_id]
        self.waypoint_pub.publish(self.waypoint_array_buf)

    def set_lookahead_marker(self, lookahead_point, id):
        lookahead_marker = Marker()
        lookahead_marker.header.frame_id = "map"
        lookahead_marker.header.stamp = self.get_clock().now().to_msg()
        lookahead_marker.type = 2
        lookahead_marker.id = id
        lookahead_marker.scale.x = 0.15
        lookahead_marker.scale.y = 0.15
        lookahead_marker.scale.z = 0.15
        lookahead_marker.color.r = 1.0
        lookahead_marker.color.g = 0.0
        lookahead_marker.color.b = 0.0
        lookahead_marker.color.a = 1.0
        lookahead_marker.pose.position.x = lookahead_point[0]
        lookahead_marker.pose.position.y = lookahead_point[1]
        lookahead_marker.pose.position.z = 0.0
        lookahead_marker.pose.orientation.x = 0.0
        lookahead_marker.pose.orientation.y = 0.0
        lookahead_marker.pose.orientation.z = 0.0
        lookahead_marker.pose.orientation.w = 1.0
        self.lookahead_pub.publish(lookahead_marker)

    def visualize_trailing_opponent(self):
        if(self.state == "TRAILING" and (self.opponent is not None)):
            on = True
        else:
            on = False
        opponent_marker = Marker()
        opponent_marker.header.frame_id = "map"
        opponent_marker.header.stamp = self.get_clock().now().to_msg()
        opponent_marker.type = 2
        opponent_marker.scale.x = 0.3
        opponent_marker.scale.y = 0.3
        opponent_marker.scale.z = 0.3
        opponent_marker.lifetime.sec = 0
        opponent_marker.lifetime.nanosec = 300000000
        opponent_marker.color.r = 1.0
        opponent_marker.color.g = 0.0
        opponent_marker.color.b = 0.0
        opponent_marker.color.a = 1.0
        if self.opponent is not None:
            pos = self.converter.get_cartesian([self.opponent[0]], [self.opponent[1]])
            opponent_marker.pose.position.x = pos[0][0]
            opponent_marker.pose.position.y = pos[1][0]
            opponent_marker.pose.position.z = 0.0

        opponent_marker.pose.orientation.x = 0.0
        opponent_marker.pose.orientation.y = 0.0
        opponent_marker.pose.orientation.z = 0.0
        opponent_marker.pose.orientation.w = 1.0
        if on == False:
            opponent_marker.action = Marker.DELETE
        self.trailing_pub.publish(opponent_marker)


def main():
    rclpy.init()
    node = Controller()
    rclpy.spin(node)
    rclpy.shutdown()
