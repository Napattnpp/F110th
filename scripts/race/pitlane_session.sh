#!/bin/bash
# ==============================================================================
#  F1TENTH Trackside Pitlane Session Orchestrator
#  Launches an interactive, 4-pane tmux session with pre-configured ROS 2 layouts:
#    Window 1: "race" (Racing Stack: Base Bringup, Head-to-Head Planner, Foxglove, Shell)
#    Window 2: "mapping" (SLAM Mapping & Map Pipeline)
#    Window 3: "benchmarks" (Latency Profiler, Racing Evaluator, Safe Telemetry Logger)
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

# Parse $2 (SIM_MODE) and $3 (TRAJ_TYPE) robustly
ARG2="$2"
ARG3="$3"

# If $2 was provided as a trajectory type (common when SIM is omitted in CLI: make pitlane TRAJ=centerline),
# shift it to TRAJ_INPUT so SIM_MODE can default safely.
ARG2_LOWER=$(echo "$ARG2" | tr '[:upper:]' '[:lower:]')
case "$ARG2_LOWER" in
    iqp|mincurv|minimum_curvature|raceline|sp|shortest|shortest_path|cl|center|centerline|centre)
        TRAJ_INPUT="$ARG2"
        ARG2=""
        ;;
    *)
        TRAJ_INPUT="${ARG3:-minimum_curvature}"
        ;;
esac

if [ -n "$ARG2" ]; then
    SIM_MODE="$ARG2"
elif [ -f /etc/nv_tegra_release ] || [ "${DOCKER_PROFILE:-}" = "jetson" ]; then
    # Physical Jetson onboard compute defaults to real car
    SIM_MODE="false"
else
    # Mac / workstation development defaults to simulation
    SIM_MODE="true"
fi

TRAJ_LOWER=$(echo "$TRAJ_INPUT" | tr '[:upper:]' '[:lower:]')
case "$TRAJ_LOWER" in
    iqp|mincurv|minimum_curvature|raceline) TRAJ_TYPE="minimum_curvature" ;;
    sp|shortest|shortest_path)             TRAJ_TYPE="shortest_path" ;;
    cl|center|centerline|centre)           TRAJ_TYPE="centerline" ;;
    *)                                     TRAJ_TYPE="$TRAJ_INPUT" ;;
esac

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

echo "Creating F1TENTH Pitlane Session: ${SESSION_NAME} (Map: ${MAP_NAME}, Sim: ${SIM_MODE}, Trajectory: ${TRAJ_TYPE})..."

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
tmux send-keys -t "${SESSION_NAME}:1.1" "# 1. Base Bringup (Sensors & Localization & ${TRAJ_TYPE})" C-m
tmux send-keys -t "${SESSION_NAME}:1.1" "ros2 launch race_bringup base_launch.py sim:=${SIM_MODE} map_name:=${MAP_NAME} trajectory_type:=${TRAJ_TYPE}"

# Pre-populate Pane 3 (Top-Right): Head to Head
tmux send-keys -t "${SESSION_NAME}:1.3" "# 2. Race Controller & Head-to-Head Planner" C-m
tmux send-keys -t "${SESSION_NAME}:1.3" "ros2 launch race_bringup head_to_head_launch.py sim:=${SIM_MODE}"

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

# Window 3: Live Benchmarks & Diagnostics (Ready-to-run prompts, no auto-execution)
tmux new-window -t "$SESSION_NAME" -n "benchmarks" -c "${REPO_ROOT}"
# Split into top and bottom halves
tmux split-window -v -t "${SESSION_NAME}:3" -c "${REPO_ROOT}"
# Split top half into left and right
tmux split-window -h -t "${SESSION_NAME}:3.1" -c "${REPO_ROOT}"

# Pane 3.1 (Top-Left): System Latency & Loop-Rate Diagnostic
tmux send-keys -t "${SESSION_NAME}:3.1" "# 1. Live Pipeline Latency (/scan -> /pose -> /drive) & Node Hz" C-m
tmux send-keys -t "${SESSION_NAME}:3.1" "make latency_check DURATION=20"

# Pane 3.2 (Top-Right): Autonomous Racing Evaluator & Tracking Accuracy
tmux send-keys -t "${SESSION_NAME}:3.2" "# 2. Lap Times, Collisions & Raceline Tracking Accuracy (RMSE cm)" C-m
tmux send-keys -t "${SESSION_NAME}:3.2" "make evaluate LAPS=4 TIMEOUT=60"

# Pane 3.3 (Bottom): Safe Whitelisted Telemetry Recording
tmux send-keys -t "${SESSION_NAME}:3.3" "# 3. Safe Whitelisted Telemetry (zstd compression + 64MB buffer)" C-m
tmux send-keys -t "${SESSION_NAME}:3.3" "make record NAME=${MAP_NAME}_stint1"

# Select Window 1, Top-Left pane
tmux select-window -t "${SESSION_NAME}:1"
tmux select-pane -t "${SESSION_NAME}:1.1"

echo "Launching tmux dashboard..."
tmux attach-session -t "$SESSION_NAME"

