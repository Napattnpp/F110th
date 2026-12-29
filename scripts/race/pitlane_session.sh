#!/bin/bash
# ==============================================================================
#  F1TENTH Trackside Pitlane Session Orchestrator
#  Launches an interactive, 4-pane tmux session with pre-configured ROS 2 layouts:
#    Pane 1 (Top-Left):     base_launch.py (Sensors, Odometry, EKF, AMCL)
#    Pane 2 (Top-Right):    head_to_head_launch.py (Planner & Controller)
#    Pane 3 (Bottom-Left):  Diagnostics (Topic rates / Teleop override)
#    Pane 4 (Bottom-Right): System Health / Monitor
# ==============================================================================

set -e

# Enforce container-safe CycloneDDS URI if running inside container
if [ -f /.dockerenv ] || [ -f /etc/cyclonedds.xml ]; then
    export CYCLONEDDS_URI="file:///etc/cyclonedds.xml"
fi

SESSION_NAME="f110_pitlane"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

MAP_NAME="${1:-ifac_roboracer}"
if [ -n "$2" ]; then
    SIM_MODE="$2"
elif [ -f /etc/nv_tegra_release ] || [ "${DOCKER_PROFILE:-}" = "jetson" ]; then
    # Physical Jetson onboard compute defaults to real car
    SIM_MODE="false"
else
    # Mac / workstation development defaults to simulation
    SIM_MODE="true"
fi
OPP_ENABLED="${3:-false}"
OPP_TRAJ="${4:-}"
OPP_SPEED="${5:-}"
TRAJ_INPUT="${6:-minimum_curvature}"
ORACLE_MODE="${7:-false}"
RACE_MODE_INPUT="${8:-h2h}"
CTRL_ALGO="${9:-LATTICE}"
if [ -n "${10:-}" ]; then
    REALISTIC_MODE="${10}"
elif [ "${SIM_MODE}" = "true" ]; then
    REALISTIC_MODE="true"
else
    REALISTIC_MODE="false"
fi
SIM_MU="${11:-}"
SIM_PRESET_INPUT="${12:-}"
LOCALIZER="${13:-}"
if [ -n "${SIM_PRESET_INPUT}" ]; then
    SIM_PRESET=$(echo "${SIM_PRESET_INPUT}" | tr '[:upper:]' '[:lower:]')
else
    SIM_PRESET="medium"
fi
case "${SIM_PRESET}" in
    slippery|medium|grippy) ;;
    *)
        echo "[!] Error: Invalid PRESET '${SIM_PRESET_INPUT}'. Expected SLIPPERY, MEDIUM, or GRIPPY." >&2
        exit 1
        ;;
esac
case "$(echo "$RACE_MODE_INPUT" | tr '[:upper:]' '[:lower:]')" in
    qual|qualifying) RACE_LAUNCH="qualifying_launch.py" ;;
    tt|timetrials|time_trials) RACE_LAUNCH="timetrials_launch.py" ;;
    *) RACE_LAUNCH="head_to_head_launch.py" ;;
esac
TRAJ_LOWER=$(echo "$TRAJ_INPUT" | tr '[:upper:]' '[:lower:]')
case "$TRAJ_LOWER" in
    iqp|mincurv|minimum_curvature|raceline) TRAJ_TYPE="minimum_curvature" ;;
    sp|shortest|shortest_path)             TRAJ_TYPE="shortest_path" ;;
    cl|center|centerline|centre)           TRAJ_TYPE="centerline" ;;
    *)                                     TRAJ_TYPE="$TRAJ_INPUT" ;;
esac
if [ "${OPP_ENABLED}" = "true" ] || [ "${OPP_ENABLED}" = "1" ] || [ "${OPP_ENABLED}" = "2" ]; then
    NUM_AGENT="2"
else
    NUM_AGENT="1"
fi

# If already inside tmux, open a new window instead of nesting
if [ -n "$TMUX" ]; then
    echo "[!] Currently inside tmux. Creating new window 'pitlane'..."
    tmux new-window -n "pitlane" -c "${REPO_ROOT}"
    tmux split-window -h -c "${REPO_ROOT}"
    tmux split-window -v -c "${REPO_ROOT}"
    tmux select-pane -t 1
    tmux split-window -v -c "${REPO_ROOT}"
    tmux select-pane -t 1
    exit 0
fi

# If session already exists, attach to it
if tmux has-session -t "$SESSION_NAME" 2>/dev/null; then
    echo "Attaching to existing pitlane session '${SESSION_NAME}'..."
    tmux attach-session -t "$SESSION_NAME"
    exit 0
fi

echo "Creating F1TENTH Pitlane Session: ${SESSION_NAME} (Map: ${MAP_NAME}, Sim: ${SIM_MODE})..."

# Window 1: Racing Dashboard
tmux new-session -d -s "$SESSION_NAME" -n "race" -c "${REPO_ROOT}"

# Enforce clean CycloneDDS environment inside tmux session
if [ -f /.dockerenv ] || [ -f /etc/cyclonedds.xml ]; then
    tmux set-environment -t "$SESSION_NAME" CYCLONEDDS_URI "file:///etc/cyclonedds.xml"
fi

# Split into 4 panes:
# 1. Split vertically into left and right
tmux split-window -h -t "${SESSION_NAME}:1" -c "${REPO_ROOT}"
# 2. Split left half horizontally (top-left & bottom-left)
tmux split-window -v -t "${SESSION_NAME}:1.1" -c "${REPO_ROOT}"
# 3. Split right half horizontally (top-right & bottom-right)
tmux split-window -v -t "${SESSION_NAME}:1.3" -c "${REPO_ROOT}"

# Pre-populate Pane 1 (Top-Left): Base Bringup
if [ "${SIM_MODE}" = "true" ]; then
    BASE_COMMENT="# 1. Base Bringup (Sensors, Localization, ${TRAJ_TYPE}, oracle=${ORACLE_MODE}, realistic=${REALISTIC_MODE}"
    BASE_CMD="ros2 launch race_bringup base_launch.py sim:=true map_name:=${MAP_NAME} trajectory_type:=${TRAJ_TYPE} num_agent:=${NUM_AGENT} oracle:=${ORACLE_MODE}"
    [ -n "${OPP_TRAJ}" ] && BASE_CMD="${BASE_CMD} opp_traj_type:=${OPP_TRAJ}"
    [ -n "${OPP_SPEED}" ] && BASE_CMD="${BASE_CMD} opp_speed_scale:=${OPP_SPEED}"
    if [ "${REALISTIC_MODE}" = "true" ]; then
        BASE_COMMENT="${BASE_COMMENT}, preset=${SIM_PRESET}"
        BASE_CMD="${BASE_CMD} realistic:=true sim_preset:=${SIM_PRESET}"
        if [ -n "${SIM_MU}" ]; then
            BASE_COMMENT="${BASE_COMMENT}, mu=${SIM_MU}"
            BASE_CMD="${BASE_CMD} sim_mu:=${SIM_MU}"
        fi
    else
        BASE_CMD="${BASE_CMD} realistic:=false"
        if [ -n "${SIM_MU}" ]; then
            BASE_COMMENT="${BASE_COMMENT}, mu=${SIM_MU}"
            BASE_CMD="${BASE_CMD} sim_mu:=${SIM_MU}"
        fi
    fi
    BASE_COMMENT="${BASE_COMMENT})"
    tmux send-keys -t "${SESSION_NAME}:1.1" "${BASE_COMMENT}" C-m
    tmux send-keys -t "${SESSION_NAME}:1.1" "${BASE_CMD}"
else
    BASE_CMD="ros2 launch race_bringup base_launch.py sim:=${SIM_MODE} map_name:=${MAP_NAME} trajectory_type:=${TRAJ_TYPE}"
    [ -n "${LOCALIZER}" ] && BASE_CMD="${BASE_CMD} localize_method:=${LOCALIZER}"
    tmux send-keys -t "${SESSION_NAME}:1.1" "# 1. Base Bringup (Sensors, Localization=${LOCALIZER:-pf}, ${TRAJ_TYPE}, oracle=${ORACLE_MODE})" C-m
    tmux send-keys -t "${SESSION_NAME}:1.1" "${BASE_CMD}"
fi

# Pre-populate Pane 3 (Top-Right): Race Mode (head_to_head / qualifying / timetrials)
tmux send-keys -t "${SESSION_NAME}:1.3" "# 2. Race Controller & Planner (${RACE_LAUNCH}, ctrl=${CTRL_ALGO}, oracle=${ORACLE_MODE})" C-m
if [ "${RACE_LAUNCH}" = "timetrials_launch.py" ]; then
    tmux send-keys -t "${SESSION_NAME}:1.3" "ros2 launch race_bringup timetrials_launch.py sim:=${SIM_MODE} ctrl_algo:=${CTRL_ALGO}"
else
    tmux send-keys -t "${SESSION_NAME}:1.3" "ros2 launch race_bringup ${RACE_LAUNCH} sim:=${SIM_MODE} oracle:=${ORACLE_MODE} ctrl_algo:=${CTRL_ALGO}"
fi

# Pre-populate Pane 2 (Bottom-Left): Foxglove Bridge
tmux send-keys -t "${SESSION_NAME}:1.2" "# 3. Foxglove WebSocket Bridge (ws://localhost:8765)" C-m
tmux send-keys -t "${SESSION_NAME}:1.2" "ros2 launch foxglove_bridge foxglove_bridge_launch.xml"

# Pane 4 (Bottom-Right): Clean Interactive Shell (left empty per operator preference)

# Window 2: SLAM & Map Tools
tmux new-window -t "$SESSION_NAME" -n "mapping" -c "${REPO_ROOT}"
tmux split-window -h -t "${SESSION_NAME}:2" -c "${REPO_ROOT}"
tmux send-keys -t "${SESSION_NAME}:2.1" "# SLAM Mapping" C-m
tmux send-keys -t "${SESSION_NAME}:2.1" "make mapping MAP=${MAP_NAME}"
tmux send-keys -t "${SESSION_NAME}:2.2" "# Finish Map & Pipeline" C-m
tmux send-keys -t "${SESSION_NAME}:2.2" "make finish_map MAP=${MAP_NAME}"

# Window 3: Live Benchmarks & Telemetry Recording (4-pane grid)
tmux new-window -t "$SESSION_NAME" -n "benchmark" -c "${REPO_ROOT}"
tmux split-window -h -t "${SESSION_NAME}:3" -c "${REPO_ROOT}"
tmux split-window -v -t "${SESSION_NAME}:3.1" -c "${REPO_ROOT}"
tmux split-window -v -t "${SESSION_NAME}:3.3" -c "${REPO_ROOT}"
tmux send-keys -t "${SESSION_NAME}:3.1" "# 1. Ground-Truth H2H Verifier (PASS/FAIL)" C-m
tmux send-keys -t "${SESSION_NAME}:3.1" "make verify_h2h LAPS=5 TIMEOUT=60"
tmux send-keys -t "${SESSION_NAME}:3.3" "# 2. Racing Performance Evaluator" C-m
tmux send-keys -t "${SESSION_NAME}:3.3" "make evaluate LAPS=4 TIMEOUT=60"
tmux send-keys -t "${SESSION_NAME}:3.2" "# 3. Live Pipeline Latency (/scan -> /pose -> /drive)" C-m
tmux send-keys -t "${SESSION_NAME}:3.2" "make latency_check DURATION=20"
tmux send-keys -t "${SESSION_NAME}:3.4" "# 4. Safe Whitelisted Rosbag Recorder (zstd)" C-m
tmux send-keys -t "${SESSION_NAME}:3.4" "make record NAME=${MAP_NAME}_stint1"

# Select Window 1, Top-Left pane
tmux select-window -t "${SESSION_NAME}:1"
tmux select-pane -t "${SESSION_NAME}:1.1"

echo "Launching tmux dashboard..."
tmux attach-session -t "$SESSION_NAME"

