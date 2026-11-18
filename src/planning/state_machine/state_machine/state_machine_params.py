from __future__ import annotations
import os
import yaml
from typing import List, TYPE_CHECKING
from rclpy.node import Node
from dataclasses import dataclass
from state_machine.state_types import StateType
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult, Parameter, ParameterType, FloatingPointRange, IntegerRange, ParameterValue
from ament_index_python import get_package_share_directory

if TYPE_CHECKING:
    from state_machine.state_machine import StateMachine

class StateMachineParams:
    def __init__(self, node: StateMachine) -> None:
        self.node = node
        self.package_name = node.get_name()
        
        # get bringup package path
        bringup_path = get_package_share_directory('race_bringup')
        # get config path of state_machine_params.yaml
        config_path = os.path.join(bringup_path, 'config', 'state_machine_params.yaml')
        with open(config_path, 'r') as f:
            self.param_dict = yaml.safe_load(f)
            self.param_dict = self.param_dict['state_machine']['ros__parameters']

        descriptor = ParameterDescriptor(
            description="Rate at which the state machine should run in Hz\n",
            read_only=False,
            type=ParameterType.PARAMETER_INTEGER,
            integer_range=[IntegerRange(from_value=10, to_value=100, step=1)]
        )
        node.set_descriptor("rate_hz", descriptor=descriptor)
        self.rate_hz: int = node.get_parameter("rate_hz").value
        
        descriptor = ParameterDescriptor(
            description=f"Initial state of the state machine\n One can choose between {[str(state) for state in StateType]}\n",
            type=ParameterType.PARAMETER_STRING,
            read_only=False,
        )
        node.set_descriptor("initial_state", descriptor=descriptor)
        self.initial_state: str = node.get_parameter("initial_state").value
        
        descriptor = ParameterDescriptor(
            description="Flag to enable testing on car\nSet to true also when testing on a rosbag\n",
            type=ParameterType.PARAMETER_BOOL,
            read_only=False,
        )
        node.set_descriptor("test_on_car", descriptor=descriptor)
        self.test_on_car: bool = node.get_parameter("test_on_car").value
        
        descriptor = ParameterDescriptor(
            description="Mode of the state machine\nChoose between dummy, time_trials, and head_to_head\n",
            type=ParameterType.PARAMETER_STRING,
            read_only=False,
        )
        node.set_descriptor("mode", descriptor=descriptor)
        mode_val = node.get_parameter("mode").value
        self.mode: str = mode_val if mode_val is not None else "head_to_head"
        
        descriptor = ParameterDescriptor(
            description="Number of local waypoints\n",
            type=ParameterType.PARAMETER_INTEGER,
            read_only=False,
            integer_range=[IntegerRange(from_value=40, to_value=200, step=5)]
        )
        node.set_descriptor("n_loc_wpnts", descriptor=descriptor)
        self.n_loc_wpnts: int = node.get_parameter("n_loc_wpnts").value
        
        descriptor = ParameterDescriptor(
            description="Active map name for loading track and sector parameters\n",
            type=ParameterType.PARAMETER_STRING,
            read_only=False,
        )
        if not node.has_parameter("map_name"):
            node.declare_parameter("map_name", "ifac_roboracer", descriptor=descriptor)
        else:
            node.set_descriptor("map_name", descriptor=descriptor)
        map_val = node.get_parameter("map_name").value
        self.map_name: str = str(map_val) if map_val is not None else "ifac_roboracer"

        self.overtake_mode = "spliner"
        """Overtake mode\nOnly spliner is supported at the moment"""
        
        descriptor = ParameterDescriptor(
            description="Voltage threshold for the car, below which the car is considered to be low bat.\n",
            type=ParameterType.PARAMETER_DOUBLE,
            read_only=False,
            floating_point_range=[FloatingPointRange(
                from_value=9.0,
                to_value=15.0,
                step=0.5)])
        node.set_descriptor("volt_threshold", descriptor=descriptor)
        self.volt_threshold: float = node.get_parameter("volt_threshold").value

        descriptor = ParameterDescriptor(
            description="Flag to force the state machine to be in a particular state\n",
            type=ParameterType.PARAMETER_BOOL,
            read_only=False,
        )
        node.set_descriptor("force_state", descriptor=descriptor)
        self.force_state: bool = node.get_parameter("force_state").value
        
        # this is actual a parameter not defined in the yaml (no reason for it)
        self.force_state_choice: str = StateType.GB_TRACK
        """State in which the state machine should be forced to be in, in case the force_state parameter is set to True"""
        descriptor = ParameterDescriptor(
            type=ParameterType.PARAMETER_STRING,
            description=f"State in which the state machine should be forced to be in, in case the force_state parameter is set to True\n One can choose between {[str(state) for state in StateType]}\n"
        )
        node.declare_parameter("force_state_choice", self.force_state_choice.value, descriptor=descriptor)

        descriptor = ParameterDescriptor(
            description="Time to live for splini\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.1,
                to_value=5.0,
                step=0.1)])
        node.set_descriptor("splini_ttl", descriptor=descriptor)
        self.splini_ttl: int = node.get_parameter("splini_ttl").value
        
        descriptor = ParameterDescriptor(
            description="Distance from gb path for rejoining in meters\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.0,
                to_value=5.0,
                step=0.01)])
        node.set_descriptor("gb_ego_width_m", descriptor=descriptor)
        self.gb_ego_width_m: float = node.get_parameter("gb_ego_width_m").value

        descriptor = ParameterDescriptor(
            description="lateral width within which we consider obstacles to be on the overtaking line in meters\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.0,
                to_value=5.0,
                step=0.01)]
        )
        node.set_descriptor("lateral_width_gb_m", descriptor=descriptor)
        self.lateral_width_gb_m: float = node.get_parameter("lateral_width_gb_m").value
        
        descriptor = ParameterDescriptor(
            description="horizon considered for the global waypoints to check for obstacles in meters\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=3.0,
                to_value=20.0,
                step=0.1)]
            )
        node.set_descriptor("gb_horizon_m", descriptor=descriptor)
        self.gb_horizon_m: float = node.get_parameter("gb_horizon_m").value
        
        descriptor = ParameterDescriptor(
            description="horizon considered for overtaking in meters\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=3.0,
                to_value=20.0,
                step=0.1)]
        )
        node.set_descriptor("overtaking_horizon_m", descriptor=descriptor)
        self.overtaking_horizon_m: float = node.get_parameter("overtaking_horizon_m").value
        
        descriptor = ParameterDescriptor(
            description="lateral width within which we consider opponents to be on the overtaking line in meters\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.0,
                to_value=5.0,
                step=0.01)]
        )
        node.set_descriptor("lateral_width_ot_m", descriptor=descriptor)
        self.lateral_width_ot_m: float = node.get_parameter("lateral_width_ot_m").value
        
        descriptor = ParameterDescriptor(
            description="time we have to wait between switching from overtaking on one side to the other in seconds\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.0,
                to_value=2.0,
                step=0.01)]
        )
        node.set_descriptor("splini_hyst_timer_sec", descriptor=descriptor)
        self.splini_hyst_timer_sec: float = node.get_parameter("splini_hyst_timer_sec").value
        
        descriptor = ParameterDescriptor(
            description="time we have to stay slower than the ftg_threshold_speed threshold before we activate FTG in seconds\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.1,
                to_value=10.0,
                step=0.01)]
        )
        node.set_descriptor("ftg_timer_sec", descriptor=descriptor)
        self.ftg_timer_sec: float = node.get_parameter("ftg_timer_sec").value
        
        descriptor = ParameterDescriptor(
            description="speed threshold below which we start a timer for activating FTG in m/s\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.0,
                to_value=5.0,
                step=0.01)]
        )
        node.set_descriptor("ftg_threshold_speed", descriptor=descriptor)
        self.ftg_threshold_speed: float = node.get_parameter("ftg_threshold_speed").value

        default_enable_ftg = False
        if node.has_parameter("ftg_disabled"):
            legacy_disabled = bool(node.get_parameter("ftg_disabled").value)
            default_enable_ftg = not legacy_disabled
            if hasattr(node, "get_logger"):
                node.get_logger().warn(
                    f"[state_machine_params] Deprecated parameter 'ftg_disabled' ({legacy_disabled}) detected; "
                    f"mapping to enable_ftg_on_trailing_stall = {default_enable_ftg}."
                )

        ftg_fallback_name = "enable_ftg_on_trailing_stall"
        descriptor = ParameterDescriptor(
            description="Enable automatic FTG after a sustained low-speed stall in TRAILING.\n",
            read_only=False,
            type=ParameterType.PARAMETER_BOOL,
        )
        if node.has_parameter(ftg_fallback_name):
            node.set_descriptor(ftg_fallback_name, descriptor=descriptor)
        else:
            node.declare_parameter(ftg_fallback_name, default_enable_ftg, descriptor=descriptor)
        self.enable_ftg_on_trailing_stall: bool = node.get_parameter(ftg_fallback_name).value

        # --- Qualifying mode parameters ---
        descriptor = ParameterDescriptor(
            description="Number of fast laps in Q1 (no avoidance) for qualifying mode\n",
            read_only=False,
            type=ParameterType.PARAMETER_INTEGER,
            integer_range=[IntegerRange(from_value=1, to_value=30, step=1)]
        )
        if node.has_parameter("q1_laps"):
            node.set_descriptor("q1_laps", descriptor=descriptor)
        else:
            node.declare_parameter("q1_laps", 3, descriptor=descriptor)
        self.q1_laps: int = node.get_parameter("q1_laps").value

        descriptor = ParameterDescriptor(
            description="Number of slow buffer laps on each side of Q2 for qualifying mode\n",
            read_only=False,
            type=ParameterType.PARAMETER_INTEGER,
            integer_range=[IntegerRange(from_value=0, to_value=5, step=1)]
        )
        if node.has_parameter("buf_laps"):
            node.set_descriptor("buf_laps", descriptor=descriptor)
        else:
            node.declare_parameter("buf_laps", 1, descriptor=descriptor)
        self.buf_laps: int = node.get_parameter("buf_laps").value

        descriptor = ParameterDescriptor(
            description="Number of laps with obstacle avoidance ON (Q2) for qualifying mode\n",
            read_only=False,
            type=ParameterType.PARAMETER_INTEGER,
            integer_range=[IntegerRange(from_value=1, to_value=30, step=1)]
        )
        if node.has_parameter("q2_laps"):
            node.set_descriptor("q2_laps", descriptor=descriptor)
        else:
            node.declare_parameter("q2_laps", 3, descriptor=descriptor)
        self.q2_laps: int = node.get_parameter("q2_laps").value

        descriptor = ParameterDescriptor(
            description="Number of fast laps in Q3 (no avoidance) for qualifying mode\n",
            read_only=False,
            type=ParameterType.PARAMETER_INTEGER,
            integer_range=[IntegerRange(from_value=1, to_value=30, step=1)]
        )
        if node.has_parameter("q3_laps"):
            node.set_descriptor("q3_laps", descriptor=descriptor)
        else:
            node.declare_parameter("q3_laps", 3, descriptor=descriptor)
        self.q3_laps: int = node.get_parameter("q3_laps").value

        descriptor = ParameterDescriptor(
            description="Fraction of max speed published during buffer laps in qualifying mode (0.0–1.0)\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.1,
                to_value=1.0,
                step=0.05)]
        )
        if node.has_parameter("buffer_speed_scale"):
            node.set_descriptor("buffer_speed_scale", descriptor=descriptor)
        else:
            node.declare_parameter("buffer_speed_scale", 0.9, descriptor=descriptor)
        self.buffer_speed_scale: float = node.get_parameter("buffer_speed_scale").value

        descriptor = ParameterDescriptor(
            description="Fraction of max speed published during Q2 avoidance laps in qualifying mode (0.0–1.0)\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.1,
                to_value=1.0,
                step=0.05)]
        )
        descriptor = ParameterDescriptor(
            description="Speed boost fraction published during OVERTAKE mode (0.1–1.5)\n",
            read_only=False,
            type=ParameterType.PARAMETER_DOUBLE,
            floating_point_range=[FloatingPointRange(
                from_value=0.1,
                to_value=1.5,
                step=0.01)]
        )
        if node.has_parameter("overtake_speed_scale"):
            node.set_descriptor("overtake_speed_scale", descriptor=descriptor)
        else:
            node.declare_parameter("overtake_speed_scale", 1.08, descriptor=descriptor)
        self.overtake_speed_scale: float = node.get_parameter("overtake_speed_scale").value

        # RECOVERY PARAMETERS
        def _get_or_decl(name, default):
            if not node.has_parameter(name):
                node.declare_parameter(name, default)
            return node.get_parameter(name).value

        self.enable_recovery: bool = bool(_get_or_decl("enable_recovery", True))
        self.crash_dist_threshold: float = float(_get_or_decl("crash_dist_threshold", 0.35))
        self.stuck_speed_threshold: float = float(_get_or_decl("stuck_speed_threshold", 0.1))
        self.stuck_time_threshold: float = float(_get_or_decl("stuck_time_threshold", 0.25))
        self.recovery_stop_time: float = float(_get_or_decl("recovery_stop_time", 0.25))
        self.recovery_reverse_speed: float = float(_get_or_decl("recovery_reverse_speed", -0.7))
        self.recovery_min_reverse_time: float = float(_get_or_decl("recovery_min_reverse_time", 1.8))
        self.recovery_max_reverse_time: float = float(_get_or_decl("recovery_max_reverse_time", 2.5))
        self.recovery_align_time: float = float(_get_or_decl("recovery_align_time", 0.8))
        self.recovery_rear_min_dist: float = float(_get_or_decl("recovery_rear_min_dist", 0.35))
        self.recovery_front_safe_dist: float = float(_get_or_decl("recovery_front_safe_dist", 0.70))
        self.max_loc_cov_trace: float = float(_get_or_decl("max_loc_cov_trace", 0.15))
        self.relocalization_timeout: float = float(_get_or_decl("relocalization_timeout", 3.0))
        self.imu_shock_threshold: float = float(_get_or_decl("imu_shock_threshold", 18.0))
        self.stall_current_threshold: float = float(_get_or_decl("stall_current_threshold", 14.0))
        self.cornering_yaw_rate_thresh: float = float(_get_or_decl("cornering_yaw_rate_thresh", 0.45))



    def parameters_callback(self, parameters: List[Parameter]) -> SetParametersResult:
        for param in parameters:
            if param.name == "rate_hz":
                self.node.main_loop.timer_period_ns = int(1e9 / param.value)
            elif param.name == "initial_state":
                self.node.state = StateType(param.value)
            elif param.name == "force_state_choice":
                try:
                    self.force_state_choice = StateType(param.value)
                except ValueError:
                    self.node.get_logger().error(f"Invalid state '{param.value}'")
                    return SetParametersResult(successful=False)
            else:
                self.__dict__[param.name] = param.value
            
            self.node.get_logger().info(f"Parameter '{param.name}' was set to {param.value}")

        return SetParametersResult(successful=True)
