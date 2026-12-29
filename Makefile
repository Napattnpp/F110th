# ==============================================================================
#  F110th — Makefile
#  Usage: make [target]
# ==============================================================================

ORIGINAL_XAUTHORITY := $(XAUTHORITY)

-include .env
export

.PHONY: help setup bootstrap configure build up attach stop clean push prune tuner optimize start_line benchmark monitor profile init_map finish_map clean_map clean_web map_status map_pipeline hardware_check network_check preflight check_map latency_check record sysid evaluate pf_benchmark diagnose verify_h2h fuzz_h2h fuzz_q2 eval_h2h autodrive_map autodrive_race autodrive_test sim race

ifneq ($(wildcard /.dockerenv),)
    PYTHON := python3
else
    PYTHON := $(if $(wildcard .venv/bin/python),.venv/bin/python,python3)
endif

HOST_OS := $(shell uname)
ifeq ($(HOST_OS),Darwin)
    DISPLAY := host.docker.internal:0
    XAUTHORITY_ENV :=
    LIBGL_ENV := 1
else
    XAUTHORITY_ENV := $(XAUTHORITY)
    LIBGL_ENV :=
endif

ifdef DOCKER_PROFILE
    SERVICE := $(DOCKER_PROFILE)
else
    ifeq ($(wildcard /etc/nv_tegra_release),)
        SERVICE := general
    else
        SERVICE := jetson
    endif
endif

help: ## Show available Makefile targets
	@echo ""
	@echo "  \033[1;36m🏎️ F1TENTH Autonomous Racing Stack\033[0m"
	@echo "  Usage: \033[33mmake\033[0m \033[32m<target>\033[0m"
	@echo ""
	@awk 'BEGIN {FS = ":.*##"; reset = "\033[0m"} \
		/^##@/ { \
			sec = substr($$0, 5); \
			if (sec ~ /Host Setup/) { color = "\033[1;36m"; tcolor = "\033[36m" } \
			else if (sec ~ /Docker/) { color = "\033[1;34m"; tcolor = "\033[34m" } \
			else if (sec ~ /Workspace/) { color = "\033[1;33m"; tcolor = "\033[33m" } \
			else if (sec ~ /Map/) { color = "\033[1;35m"; tcolor = "\033[35m" } \
			else if (sec ~ /Race/) { color = "\033[1;32m"; tcolor = "\033[32m" } \
			else { color = "\033[1;37m"; tcolor = "\033[32m" } \
			printf "\n  %s%s%s\n", color, sec, reset; \
		} \
		/^[a-zA-Z0-9_-]+:.*?##/ { \
			printf "    %s%-18s%s %s\n", tcolor, $$1, reset, $$2; \
		}' Makefile
	@echo ""

##@ 💻 Host Setup & Physical Diagnostics
setup: ## First-time setup: host optimization, bootstrap, and container stack (Docker is last)
	@bash scripts/setup/setup.sh

host_setup: ## Configure host performance, udev rules, network, and groups (No Docker required)
	@if [ -f /etc/nv_tegra_release ]; then \
		bash scripts/setup/setup-jetson.sh; \
	elif [ "$$(uname)" = "Linux" ]; then \
		bash scripts/setup/setup-network-host.sh; \
	else \
		echo "Host is macOS. No kernel tuning needed."; \
	fi

hardware_check: ## Run non-destructive audit of VESC, LiDAR, IMU, joystick, clocks, and buffers
	@echo "=== Physical Hardware & Interface Audit ==="
	@[ -e /dev/sensors/vesc ] && echo "  \033[32m[✓]\033[0m VESC Controller: Found (/dev/sensors/vesc)" || echo "  \033[33m[!]\033[0m VESC Controller: Not detected at /dev/sensors/vesc"
	@[ -c /dev/i2c-7 ] && (i2cget -y 7 0x68 0x00 >/dev/null 2>&1 && echo "  \033[32m[✓]\033[0m ICM-20948 IMU: Detected on /dev/i2c-7 (0x68, WHO_AM_I: 0xEA)" || echo "  \033[33m[!]\033[0m ICM-20948 IMU: Bus /dev/i2c-7 exists but 0x68 not responding") || echo "  \033[33m[!]\033[0m ICM-20948 IMU: /dev/i2c-7 not found"
	@ls /dev/input/js* >/dev/null 2>&1 && echo "  \033[32m[✓]\033[0m Gamepad / Joystick: Found" || echo "  \033[33m[!]\033[0m Gamepad / Joystick: None connected (/dev/input/js*)"
	@[ -e /dev/sensors/rplidar ] && echo "  \033[32m[✓]\033[0m RPLiDAR S1: Found (/dev/sensors/rplidar)" || ([ -e /dev/ttyUSB0 ] && echo "  \033[33m[!]\033[0m LiDAR on /dev/ttyUSB0 (udev rule not active)" || (ping -c 1 -W 1 192.168.0.10 >/dev/null 2>&1 && echo "  \033[32m[✓]\033[0m Hokuyo LiDAR: Reachable at 192.168.0.10" || echo "  \033[33m[!]\033[0m LiDAR: Neither RPLiDAR (/dev/sensors/rplidar) nor Hokuyo (192.168.0.10) detected"))
	@sysctl net.core.rmem_max 2>/dev/null | grep -q "2147483647" && echo "  \033[32m[✓]\033[0m Kernel UDP Buffers: Locked to 2GB" || echo "  \033[33m[!]\033[0m Kernel UDP Buffers: Below 2GB"

network_check: ## Audit Jetson & pitlane network, Wi-Fi latency, sysctl UDP buffers, and DDS isolation
	@bash scripts/setup/check-network.sh $(CAR_HOSTNAME)

preflight: ## Run ORIN1/sim pre-flight hardware, config, Numba JIT, and live ROS 2 check: make preflight [MODE=live|offline] [IMU_TEST=true] [DURATION=5.0]
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash 2>/dev/null || true; python3 scripts/setup/preflight_check.py --mode '$(or $(MODE),live)'$(if $(DURATION), --duration '$(DURATION)',)$(if $(filter true 1 TRUE,$(IMU_TEST)), --imu-sign-test,)"; \
	else \
		docker compose exec -T -e DISPLAY= -u $(USER) $(SERVICE) bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash 2>/dev/null || true; python3 scripts/setup/preflight_check.py --mode '$(or $(MODE),live)'$(if $(DURATION), --duration '$(DURATION)',)$(if $(filter true 1 TRUE,$(IMU_TEST)), --imu-sign-test,)"; \
	fi

check_map: ## Run 4-bucket map drift, AMCL jump, and low-grip diagnostic: make check_map [MAP=ifac_roboracer] [BAG=...] [MODE=live] [DURATION=25] [OUT=...] [JSON_OUT=...]
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash 2>/dev/null || true; python3 scripts/diagnose_map_drift.py --map '$(or $(MAP),ifac_roboracer)' $(if $(BAG),--bag '$(BAG)',--live --duration '$(or $(DURATION),25)')$(if $(OUT), --out '$(OUT)',)$(if $(JSON_OUT), --json-out '$(JSON_OUT)',)"; \
	else \
		docker compose exec -T -e DISPLAY= -u $(USER) $(SERVICE) bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash 2>/dev/null || true; python3 scripts/diagnose_map_drift.py --map '$(or $(MAP),ifac_roboracer)' $(if $(BAG),--bag '$(BAG)',--live --duration '$(or $(DURATION),25)')$(if $(OUT), --out '$(OUT)',)$(if $(JSON_OUT), --json-out '$(JSON_OUT)',)"; \
	fi

bootstrap: ## Validate system dependencies and initialize .env and python virtual environment
	@bash scripts/setup/bootstrap.sh

configure: ## Resolve platform architecture, user IDs, and dynamic docker profiles
	@bash scripts/setup/configure.sh

##@ 🐳 Docker & Container Management
build: ## Build Docker container image for active profile (make build SERVICE=jetson)
	@echo "Building service: $(SERVICE)"
	docker compose build $(SERVICE)

up: ## Launch container stack in background
	@echo "Launching service: $(SERVICE)"
	docker compose --profile $(SERVICE) up -d
	@echo "Container active. Attach with: make attach"

attach: ## Attach interactive bash session inside active container
	@if [ "$(HOST_OS)" != "Darwin" ] && [ -n "$$DISPLAY" ]; then \
		if [ -d /tmp/.docker.xauth ]; then rm -rf /tmp/.docker.xauth; fi; \
		touch /tmp/.docker.xauth 2>/dev/null || true; \
		if command -v xauth >/dev/null 2>&1; then \
			if [ -n "$(ORIGINAL_XAUTHORITY)" ]; then \
				XAUTHORITY="$(ORIGINAL_XAUTHORITY)" xauth nlist "$$DISPLAY" | sed -e 's/^..../ffff/' | xauth -f /tmp/.docker.xauth nmerge - >/dev/null 2>&1 || true; \
			else \
				env -u XAUTHORITY xauth nlist "$$DISPLAY" | sed -e 's/^..../ffff/' | xauth -f /tmp/.docker.xauth nmerge - >/dev/null 2>&1 || true; \
			fi; \
		fi; \
		chmod a+r /tmp/.docker.xauth 2>/dev/null || true; \
	fi
	docker compose exec -e CYCLONEDDS_URI="file:///etc/cyclonedds.xml" -e DISPLAY=$(DISPLAY) -e XAUTHORITY="$(XAUTHORITY_ENV)" -e LIBGL_ALWAYS_INDIRECT="$(LIBGL_ENV)" -u $(USER) $(SERVICE) /bin/bash

stop: ## Stop active container stack
	docker compose --profile $(SERVICE) stop
	@echo "Container stack stopped."

push: ## Build and push image to DockerHub
	@[ -n "$(DOCKERHUB_USER)" ] && [ "$(DOCKERHUB_USER)" != "your_dockerhub_username" ] || (echo "[!] Error: DOCKERHUB_USER is not configured in .env (still set to placeholder 'your_dockerhub_username')"; exit 1)
	@[ -n "$(IMAGE_NAME)"    ] || (echo "[!] Error: IMAGE_NAME not set in .env"; exit 1)
	docker compose build $(SERVICE)
	docker push $(DOCKERHUB_USER)/$(IMAGE_NAME):humble-$(SERVICE)

prune: stop ## Stop containers, remove volumes, and clean generated build outputs
	docker compose --profile $(SERVICE) down --volumes --remove-orphans
	rm -rf out/ .env
	@echo "Workspace fully pruned."

##@ 🔨 Workspace Build & Clean
colcon_build: ## Build workspace into out/ (natively in Docker or delegated from host)
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		echo "Building with colcon to out/ ..."; \
		mkdir -p out/build out/install out/logs; \
		bash -c "source /opt/ros/humble/setup.bash && PYTHONWARNINGS='ignore:::setuptools.command.install,ignore:::setuptools.command.easy_install,ignore:::setuptools.command.develop' colcon --log-base out/logs build --base-paths src --build-base out/build --install-base out/install --symlink-install --packages-up-to vesc_msgs f110_msgs teleop_tools_msgs && colcon --log-base out/logs build --base-paths src --build-base out/build --install-base out/install --symlink-install"; \
	else \
		echo "Host does not have ROS 2 Humble. Delegating colcon_build to $(SERVICE) container..."; \
		docker compose exec -e DISPLAY= -u $(USER) $(SERVICE) bash -c "make colcon_build"; \
	fi

clean: ## Remove colcon build outputs (out/) and Python cache (__pycache__)
	@echo "Removing out/ build contents..."
	@rm -rf out/build out/install out/logs 2>/dev/null || true
	@if [ ! -f /.dockerenv ] && docker compose ps --services --filter "status=running" 2>/dev/null | grep -q "$(SERVICE)"; then \
		docker compose exec -u $(USER) $(SERVICE) rm -rf out/build out/install out/logs 2>/dev/null || true; \
	fi
	@echo "Purging Python __pycache__ and bytecode artifacts..."
	@find . -type d -name "__pycache__" -exec rm -rf {} + 2>/dev/null || true
	@find . -type f -name "*.pyc" -delete 2>/dev/null || true
	@echo "Clean completed."

##@ 🗺️ Map & Raceline Pipeline (Zero X11)
map_status: ## Inspect ADR-004 map compliance across tracks: make map_status [MAP=rectangle1]
	@$(PYTHON) scripts/map/manage_map.py status $(MAP)

init_map: ## Initialize 4-subfolder architecture for a map: make init_map MAP=rectangle1
	@[ -n "$(MAP)" ] || (echo "[!] Error: MAP argument required (e.g. make init_map MAP=rectangle1)"; exit 1)
	@echo "Standardizing Map structure using $(PYTHON)..."
	@$(PYTHON) scripts/map/init_map.py $(MAP)

clean_map: ## Clean occupancy grid & generate binary mask (Headless): make clean_map MAP=rectangle1
	@[ -n "$(MAP)" ] || (echo "[!] Error: MAP argument required (e.g. make clean_map MAP=rectangle1)"; exit 1)
	@$(PYTHON) scripts/map/manage_map.py clean $(MAP)

clean_web: ## Launch Web Map Cleaner (Interactive Studio / Zero X11): make clean_web [MAP=rectangle1] [PORT=8051]
	@$(PYTHON) scripts/map/map_cleaner_web.py $(if $(MAP),--map $(MAP),) --port $(or $(PORT),8051)

optimize: ## Run offline waypoint optimizer on host: make optimize [MAP=rectangle1]
	@echo "Running Waypoint Optimizer using $(PYTHON)..."
	@$(PYTHON) src/planning/global_planner/global_planner/generate_waypoints.py $(if $(MAP),-m $(MAP),)

start_line: ## Set Start/Finish Line & AMCL initial pose on host: make start_line MAP=rectangle1
	@[ -n "$(MAP)" ] || (echo "[!] Error: MAP argument required (e.g. make start_line MAP=rectangle1)"; exit 1)
	@echo "Launching Start Line selector using $(PYTHON)..."
	@$(PYTHON) scripts/map/set_start_line.py $(MAP)

map_pipeline: ## End-to-end automated map build (init -> clean -> optimize): make map_pipeline MAP=rectangle1
	@[ -n "$(MAP)" ] || (echo "[!] Error: MAP argument required (e.g. make map_pipeline MAP=rectangle1)"; exit 1)
	@$(PYTHON) scripts/map/manage_map.py pipeline $(MAP)

mapping: ## Launch real-time SLAM mapping: make mapping [MAP=rectangle1] [METHOD=cartographer|slam_toolbox] [FTG=false|true]
	@if command -v ros2 >/dev/null 2>&1 && [ -f /opt/ros/humble/setup.bash ]; then \
		bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash 2>/dev/null || true; ros2 launch race_bringup mapping_launch.py map_name:=$(or $(MAP),rectangle1) slam_method:=$(or $(METHOD),cartographer) run_ftg:=$(or $(FTG),false)"; \
	elif [ -f /.dockerenv ]; then \
		bash -c "source /opt/ros/humble/install/setup.bash 2>/dev/null || source /opt/ros/humble/setup.bash; source out/install/setup.bash 2>/dev/null || true; ros2 launch race_bringup mapping_launch.py map_name:=$(or $(MAP),rectangle1) slam_method:=$(or $(METHOD),cartographer) run_ftg:=$(or $(FTG),false)"; \
	else \
		echo "Host does not have ROS 2 Humble. Delegating mapping to $(SERVICE) container..."; \
		docker compose exec -e DISPLAY= -u $(USER) $(SERVICE) bash -c "make mapping $(if $(MAP),MAP=$(MAP),) $(if $(METHOD),METHOD=$(METHOD),) $(if $(FTG),FTG=$(FTG),)"; \
	fi

finish_map: ## Save SLAM map and organize into 4-subfolder assets: make finish_map MAP=rectangle1
	@[ -n "$(MAP)" ] || (echo "[!] Error: MAP argument required (e.g. make finish_map MAP=rectangle1)"; exit 1)
	@if command -v ros2 >/dev/null 2>&1 && [ -f /opt/ros/humble/setup.bash ]; then \
		bash scripts/map/finish_map.sh $(MAP); \
	elif [ -f /.dockerenv ]; then \
		bash scripts/map/finish_map.sh $(MAP); \
	else \
		echo "Host does not have ROS 2 Humble. Delegating finish_map to $(SERVICE) container..."; \
		docker compose exec -e DISPLAY= -u $(USER) $(SERVICE) bash -c "make finish_map MAP=$(MAP)"; \
	fi

##@ 🏎️ Race Operations & Telemetry
pitlane: ## Launch 4-pane pitlane dashboard (defaults: CTRL=LATTICE, LOCALIZER=pf, TRAJ=iqp, MODE=h2h, REALISTIC=true): make pitlane [MAP=ifac_roboracer] [TRAJ=iqp|sp|cl] [MODE=h2h|qual|tt] [OPP=true] [LOCALIZER=pf|amcl]
	@if [ -f /.dockerenv ] || [ "$$(uname -s)" = "Linux" ]; then \
		bash scripts/race/pitlane_session.sh "$(or $(MAP),ifac_roboracer)" "$(SIM)" "$(OPP)" "$(OPP_TRAJ)" "$(OPP_SPEED)" "$(TRAJ)" "$(ORACLE)" "$(MODE)" "$(CTRL)" "$(REALISTIC)" "$(MU)" "$(PRESET)" "$(LOCALIZER)"; \
	else \
		docker compose exec -e CYCLONEDDS_URI="file:///etc/cyclonedds.xml" -it -u $(USER) $(SERVICE) bash scripts/race/pitlane_session.sh "$(or $(MAP),ifac_roboracer)" "$(SIM)" "$(OPP)" "$(OPP_TRAJ)" "$(OPP_SPEED)" "$(TRAJ)" "$(ORACLE)" "$(MODE)" "$(CTRL)" "$(REALISTIC)" "$(MU)" "$(PRESET)" "$(LOCALIZER)"; \
	fi

sim: ## Launch 2D Gym sim pitlane (defaults: LATTICE, iqp, h2h, realistic): make sim [MAP=ifac_roboracer] [TRAJ=iqp|sp|cl] [OPP=true] [MODE=h2h|qual|tt]
	@$(MAKE) pitlane SIM=true $(if $(MAP),MAP=$(MAP),) $(if $(TRAJ),TRAJ=$(TRAJ),) $(if $(MODE),MODE=$(MODE),) $(if $(OPP),OPP=$(OPP),) $(if $(CTRL),CTRL=$(CTRL),) $(if $(ORACLE),ORACLE=$(ORACLE),) $(if $(REALISTIC),REALISTIC=$(REALISTIC),) $(if $(PRESET),PRESET=$(PRESET),) $(if $(MU),MU=$(MU),) $(if $(OPP_TRAJ),OPP_TRAJ=$(OPP_TRAJ),) $(if $(OPP_SPEED),OPP_SPEED=$(OPP_SPEED),)

race: ## Launch real-car ORIN1 pitlane (defaults: SynPF, LATTICE, iqp, h2h): make race [MAP=ifac_roboracer] [TRAJ=iqp|sp|cl] [LOCALIZER=pf|amcl]
	@$(MAKE) pitlane SIM=false $(if $(MAP),MAP=$(MAP),) $(if $(TRAJ),TRAJ=$(TRAJ),) $(if $(MODE),MODE=$(MODE),) $(if $(CTRL),CTRL=$(CTRL),) $(if $(LOCALIZER),LOCALIZER=$(LOCALIZER),)

profile: ## View or switch active racecar profile: make profile [CAR=ORIN1|SIM]
	@if [ -n "$(CAR)" ]; then \
		sed -i '' 's/^RACECAR_VERSION=.*/RACECAR_VERSION=$(CAR)/' .env 2>/dev/null || sed -i 's/^RACECAR_VERSION=.*/RACECAR_VERSION=$(CAR)/' .env; \
		echo "Switched active racecar profile to: $(CAR)"; \
	else \
		echo "Current active profile in .env: $$(grep '^RACECAR_VERSION=' .env | cut -d= -f2)"; \
		echo "Available hardware profiles in src/race_bringup/config/:"; \
		for dir in src/race_bringup/config/*/; do \
			base=$$(basename "$$dir"); \
			if [ "$$base" != "global_planner" ]; then \
				echo "  - $$base"; \
			fi; \
			done; \
	fi

tuner: ## Launch Web Sector Tuner (speed & overtaking sectors): make tuner [PORT=8050]
	@echo "Launching Web Sector Tuner using $(PYTHON)..."
	@$(PYTHON) scripts/race/sector_tuner_web.py --port $(or $(PORT),8050)

sim_tool: ## Launch Web Sim Obstacle Studio (place/drag obstacles & opponents; auto-runs Qualifying Referee in MODE=qual): make sim_tool [MAP=ifac_roboracer] [PORT=8052]
	@echo "Launching Web Sim Obstacle Studio using $(PYTHON)..."
	@$(PYTHON) scripts/sim/sim_obstacle_web.py $(if $(MAP),--map $(MAP),) --port $(or $(PORT),8052)

monitor: ## Open Foxglove Studio / Web connected to live vehicle bridge (ws://localhost:8765 or ws://<car>:8765)
	@TARGET_HOST=$$(grep '^CAR_HOSTNAME=' .env 2>/dev/null | cut -d= -f2); \
	TARGET_HOST=$${TARGET_HOST:-localhost}; \
	if [ -f /.dockerenv ] || [ -f /etc/nv_tegra_release ]; then TARGET_HOST=localhost; fi; \
	echo "Connecting to Foxglove WebSocket at ws://$$TARGET_HOST:8765..."; \
	python3 -c "import webbrowser, subprocess; (subprocess.run(['open', f'foxglove://open?ds=foxglove-websocket&ds.url=ws://{TARGET_HOST}:8765'], capture_output=True).returncode == 0) or webbrowser.open(f'https://app.foxglove.dev/?ds=foxglove-websocket&ds.url=ws://{TARGET_HOST}:8765')"

benchmark: ## Run raceline benchmark comparison across tracks
	@echo "Running Benchmarks using $(PYTHON)..."
	@$(PYTHON) scripts/benchmarks/benchmark_optimizers.py

verify_h2h: ## Ground-truth H2H geometric overtake & zero-collision verifier: make verify_h2h [LAPS=5] [PASSES=1] [TIMEOUT=60]
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && python3 scripts/benchmarks/verify_h2h.py --laps $(or $(LAPS),5) --min-passes $(or $(PASSES),1) --timeout $(or $(TIMEOUT),60)"; \
	else \
		docker compose exec -it -u $(USER) $(SERVICE) bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && python3 scripts/benchmarks/verify_h2h.py --laps $(or $(LAPS),5) --min-passes $(or $(PASSES),1) --timeout $(or $(TIMEOUT),60)"; \
	fi

fuzz_h2h: ## Brute-force teleported H2H overtake matrix across track sectors: make fuzz_h2h [CASES=12] [GAP=2.2] [TIMEOUT=8]
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && python3 scripts/benchmarks/fuzz_overtake_matrix.py --cases $(or $(CASES),12) --gap $(or $(GAP),2.2) --timeout $(or $(TIMEOUT),8)"; \
	else \
		docker compose exec -it -u $(USER) $(SERVICE) bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && python3 scripts/benchmarks/fuzz_overtake_matrix.py --cases $(or $(CASES),12) --gap $(or $(GAP),2.2) --timeout $(or $(TIMEOUT),8)"; \
	fi

fuzz_q2: ## Randomized Q2 2-box static-obstacle Monte Carlo fuzzer: make fuzz_q2 [MAP=ifac_roboracer] [TRIALS=20] [SEED=42]
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && python3 scripts/benchmarks/fuzz_q2_obstacles.py --map $(or $(MAP),ifac_roboracer) --trials $(or $(TRIALS),20) --seed $(or $(SEED),42)"; \
	else \
		docker compose exec -T -e DISPLAY= -u $(USER) $(SERVICE) bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && python3 scripts/benchmarks/fuzz_q2_obstacles.py --map $(or $(MAP),ifac_roboracer) --trials $(or $(TRIALS),20) --seed $(or $(SEED),42)"; \
	fi

eval_h2h: ## Headless 4-mode H2H & Solo scorecard (0-100%): make eval_h2h [MAP=ifac_roboracer] [CELLS=solo_oracle,solo_sensor,h2h_oracle,h2h_sensor]
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		python3 scripts/benchmarks/eval_h2h_scorecard.py --map $(or $(MAP),ifac_roboracer) $(if $(TRAJ),--traj $(TRAJ),) $(if $(CELLS),--cells $(CELLS),) $(if $(CASES),--fuzz-cases $(CASES),); \
	else \
		docker compose exec -T -e DISPLAY= -u $(USER) $(SERVICE) python3 scripts/benchmarks/eval_h2h_scorecard.py --map $(or $(MAP),ifac_roboracer) $(if $(TRAJ),--traj $(TRAJ),) $(if $(CELLS),--cells $(CELLS),) $(if $(CASES),--fuzz-cases $(CASES),); \
	fi

eval_shootout: ## Sim2Real multi-track competition shootout: make eval_shootout [ALGOS=MAP,MPPI] [MAPS=ifac_roboracer,track4] [PROFILES=clean,realistic] [MODES=solo_endurance,static_qual,h2h] [MU=0.70]
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		python3 scripts/benchmarks/eval_sim2real_shootout.py $(if $(ALGOS),--algos $(ALGOS),) $(if $(MAPS),--maps $(MAPS),) $(if $(PROFILES),--profiles $(PROFILES),) $(if $(MODES),--modes $(MODES),) $(if $(MU),--sim-mu $(MU),) $(if $(SOLO_LAPS),--solo-laps $(SOLO_LAPS),) $(if $(QUAL_LAPS),--qual-laps $(QUAL_LAPS),) $(if $(CASES),--fuzz-cases $(CASES),); \
	else \
		docker compose exec -T -e DISPLAY= -u $(USER) $(SERVICE) python3 scripts/benchmarks/eval_sim2real_shootout.py $(if $(ALGOS),--algos $(ALGOS),) $(if $(MAPS),--maps $(MAPS),) $(if $(PROFILES),--profiles $(PROFILES),) $(if $(MODES),--modes $(MODES),) $(if $(MU),--sim-mu $(MU),) $(if $(SOLO_LAPS),--solo-laps $(SOLO_LAPS),) $(if $(QUAL_LAPS),--qual-laps $(QUAL_LAPS),) $(if $(CASES),--fuzz-cases $(CASES),); \
	fi
latency_check: ## Measure live end-to-end transport latency and node loop rates: make latency_check [DURATION=30]
	@echo "Profiling live system latency & loop rates..."
	@if [ -f /.dockerenv ] || [ "$$(uname -s)" = "Linux" ]; then \
		$(PYTHON) scripts/benchmarks/profile_latency.py $(if $(DURATION),--duration $(DURATION),); \
	else \
		docker compose exec -e CYCLONEDDS_URI="file:///etc/cyclonedds.xml" -it $(SERVICE) python3 scripts/benchmarks/profile_latency.py $(if $(DURATION),--duration $(DURATION),); \
	fi

evaluate: ## Run autonomous racing performance and raceline tracking evaluation: make evaluate [LAPS=4] [TIMEOUT=60]
	@echo "Running Autonomous Racing Performance Evaluator..."
	@if [ -f /.dockerenv ] || [ "$$(uname -s)" = "Linux" ]; then \
		$(PYTHON) scripts/benchmarks/evaluate_racing_performance.py $(if $(LAPS),--laps $(LAPS),) $(if $(TIMEOUT),--timeout $(TIMEOUT),); \
	else \
		docker compose exec -e CYCLONEDDS_URI="file:///etc/cyclonedds.xml" -it $(SERVICE) python3 scripts/benchmarks/evaluate_racing_performance.py $(if $(LAPS),--laps $(LAPS),) $(if $(TIMEOUT),--timeout $(TIMEOUT),); \
	fi

diagnose: ## Run 40Hz SAT polygon collision & state machine chattering audit: make diagnose [DURATION=30]
	@echo "Running Overtake Diagnostic Monitor (40 Hz SAT Polygon & State Chattering)..."
	@if [ -f /.dockerenv ] || [ "$$(uname -s)" = "Linux" ]; then \
		$(PYTHON) scripts/diagnose_overtaking.py $(if $(DURATION),--duration $(DURATION),); \
	else \
		docker compose exec -e CYCLONEDDS_URI="file:///etc/cyclonedds.xml" -it $(SERVICE) python3 scripts/diagnose_overtaking.py $(if $(DURATION),--duration $(DURATION),); \
	fi

pf_benchmark: ## Benchmark & tune Particle Filter parameters (RMSE & Raymarch FPS): make pf_benchmark [MAP=ifac_roboracer]
	@echo "Running Particle Filter Tuning & Accuracy Benchmark using $(PYTHON)..."
	@if [ -f /.dockerenv ] || [ "$$(uname -s)" = "Linux" ]; then \
		$(PYTHON) scripts/benchmarks/benchmark_pf_raymarch.py --map $(or $(MAP),ifac_roboracer); \
	else \
		docker compose exec -e CYCLONEDDS_URI="file:///etc/cyclonedds.xml" -it $(SERVICE) python3 scripts/benchmarks/benchmark_pf_raymarch.py --map $(or $(MAP),ifac_roboracer); \
	fi

record: ## Safe whitelisted rosbag logging without CPU/IO drop: make record [NAME=session1]
	@BAG_NAME=$(or $(NAME),f1tenth_$$(date +%Y%m%d_%H%M%S)); \
	BAG_DIR="assets/bags/$$BAG_NAME"; \
	TOPICS="/drive /opp_drive /scan /odom /car_state/odom /opp_racecar/odom /tf /tf_static /telemetry /imu/data /imu/data_raw /sensors/core /sensors/imu/raw /state /lap_data /ackermann_cmd /perception/obstacles /sim/ego_collision /sim/collision_source"; \
	echo "Starting safe whitelisted telemetry recording to $$BAG_DIR..."; \
	mkdir -p assets/bags; \
	if [ -f /.dockerenv ] || [ "$$(uname -s)" = "Linux" ]; then \
		ros2 bag record -o "$$BAG_DIR" $$TOPICS --compression-mode file --compression-format zstd --max-cache-size 67108864; \
	else \
		docker compose exec -e CYCLONEDDS_URI="file:///etc/cyclonedds.xml" -it $(SERVICE) ros2 bag record -o "$$BAG_DIR" $$TOPICS --compression-mode file --compression-format zstd --max-cache-size 67108864; \
	fi

sysid: ## Run Day-1 ROS 2 bag SysID fitter (Pacejka LUT + Soteria delay): make sysid BAG=assets/bags/sysid_run1 [VAL_BAG=assets/bags/sysid_val1] [OUT=out/sysid] [APPLY=true]
	@[ -n "$(BAG)" ] || (echo "[!] Error: BAG argument required (e.g. make sysid BAG=assets/bags/sysid_run1 [VAL_BAG=assets/bags/sysid_val1] [OUT=out/sysid] [APPLY=true])"; exit 1)
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash 2>/dev/null || true; python3 scripts/sysid_from_bag.py '$(BAG)' --out-dir '$(or $(OUT),out/sysid)'$(if $(VAL_BAG), --val-bag '$(VAL_BAG)',)$(if $(filter true 1 TRUE,$(APPLY)), --apply,)"; \
	else \
		docker compose exec -T -e DISPLAY= -u $(USER) $(SERVICE) bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash 2>/dev/null || true; python3 scripts/sysid_from_bag.py '$(BAG)' --out-dir '$(or $(OUT),out/sysid)'$(if $(VAL_BAG), --val-bag '$(VAL_BAG)',)$(if $(filter true 1 TRUE,$(APPLY)), --apply,)"; \
	fi

##@ 🌐 AutoDRIVE Simulator Bridge
autodrive_map: ## Launch AutoDRIVE SLAM mapping stack: make autodrive_map [BRIDGE=true] [FTG=false] [FOXGLOVE=true] [MAX_THROTTLE=0.15]
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && ros2 launch autodrive_f110th_adapter autodrive_mapping.launch.py launch_bridge:=$(or $(BRIDGE),true) launch_ftg:=$(or $(FTG),false) launch_foxglove:=$(or $(FOXGLOVE),true) max_throttle:=$(or $(MAX_THROTTLE),0.15)"; \
	else \
		docker compose exec -T -e DISPLAY= -u $(USER) $(SERVICE) bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && ros2 launch autodrive_f110th_adapter autodrive_mapping.launch.py launch_bridge:=$(or $(BRIDGE),true) launch_ftg:=$(or $(FTG),false) launch_foxglove:=$(or $(FOXGLOVE),true) max_throttle:=$(or $(MAX_THROTTLE),0.15)"; \
	fi

autodrive_race: ## Launch AutoDRIVE racing stack (defaults: MAP=autodrive1, LOCALIZER=synpf, CTRL=LATTICE): make autodrive_race [MAP=autodrive1] [MODE=tt|h2h] [CTRL=LATTICE] [LOCALIZE=false] [LOCALIZER=synpf|amcl] [ORACLE=false] [TRAJ=minimum_curvature] [MAX_THROTTLE=0.25] [BRIDGE=true] [FOXGLOVE=true] [GHOST=false] [GHOST_SPEED=0.45] [VIRTUAL_OBS=''] [STRESS=false]
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && ros2 launch autodrive_f110th_adapter autodrive_race.launch.py map_name:=$(or $(MAP),autodrive1) mode:=$(or $(MODE),tt) ctrl_algo:=$(or $(CTRL),LATTICE) localize:=$(or $(LOCALIZE),false) localizer:=$(or $(LOCALIZER),synpf) oracle:=$(or $(ORACLE),false) trajectory_type:=$(or $(TRAJ),minimum_curvature) max_throttle:=$(or $(MAX_THROTTLE),0.25) launch_bridge:=$(or $(BRIDGE),true) launch_foxglove:=$(or $(FOXGLOVE),true) ghost_opponent_enable:=$(or $(GHOST),false) ghost_opponent_speed_scale:=$(or $(GHOST_SPEED),0.45) $(if $(VIRTUAL_OBS),virtual_obstacles_json:='$(VIRTUAL_OBS)',) stress_enable:=$(or $(STRESS),false)"; \
	else \
		docker compose exec -T -e DISPLAY= -u $(USER) $(SERVICE) bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && ros2 launch autodrive_f110th_adapter autodrive_race.launch.py map_name:=$(or $(MAP),autodrive1) mode:=$(or $(MODE),tt) ctrl_algo:=$(or $(CTRL),LATTICE) localize:=$(or $(LOCALIZE),false) localizer:=$(or $(LOCALIZER),synpf) oracle:=$(or $(ORACLE),false) trajectory_type:=$(or $(TRAJ),minimum_curvature) max_throttle:=$(or $(MAX_THROTTLE),0.25) launch_bridge:=$(or $(BRIDGE),true) launch_foxglove:=$(or $(FOXGLOVE),true) ghost_opponent_enable:=$(or $(GHOST),false) ghost_opponent_speed_scale:=$(or $(GHOST_SPEED),0.45) $(if $(VIRTUAL_OBS),virtual_obstacles_json:='$(VIRTUAL_OBS)',) stress_enable:=$(or $(STRESS),false)"; \
	fi

autodrive_test: ## Run closed-loop AutoDRIVE adapter integration test (no Unity binary required)
	@if [ -f /opt/ros/humble/setup.bash ]; then \
		bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && python3 scripts/tests/test_autodrive_adapter.py"; \
	else \
		docker compose exec -T -e DISPLAY= -u $(USER) $(SERVICE) bash -c "source /opt/ros/humble/setup.bash && source out/install/setup.bash && python3 scripts/tests/test_autodrive_adapter.py"; \
	fi
