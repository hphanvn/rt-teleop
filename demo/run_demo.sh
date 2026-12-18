#!/usr/bin/env bash
set -euo pipefail

# End-to-end Remote-to-Dataset Teleoperation Demo Orchestrator.
# Keeps rt-teleop strictly decoupled from ros2-play-ground.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
OUT_DIR="$SCRIPT_DIR/out"
BUILD_DIR="${BUILD_DIR:-$REPO_ROOT/build}"

PLAYGROUND_DIR=""
ATTACH_ONLY=false
MOCK_MODE=false
DEMO_SCRIPT=false
GUI_MODE="headless"
USE_TMUX="auto"
RECORD_BAG=true
RATE_HZ=500
LATENCY_MS=120
JITTER_MS=30
DROP_RATE=0.05
DURATION_SEC=""
VIZ_PORT=9102

usage() {
  cat <<EOF
Usage: $0 [options]
  --playground-dir <path>   Path to ros2-play-ground (launches external_sdk.launch.py)
  --attach-only             Assume ros2-play-ground is already running on UDP 9000/9001
  --mock                    Run standalone against MockArmDriver (no ROS 2 playground needed)
  --demo-script             Run 45s hands-free choreographed demo sequence
  --gui                     Launch playground with RViz2 (X11 GUI=1)
  --wslg                    Launch playground with RViz2 (WSLg WSLG=1)
  --tmux                    Force tmux split layout
  --no-tmux                 Disable tmux; use background/foreground layout
  --no-bag                  Skip MCAP ros2 bag recording
  --rate <hz>               robot_daemon control loop rate (default: 500)
  --latency-ms <ms>         Simulated WAN latency (default: 120)
  --jitter-ms <ms>          Simulated WAN jitter (default: 30)
  --drop-rate <prob>        Simulated WAN packet loss [0..1] (default: 0.05)
  --duration <sec>          Override operator_client duration (seconds)
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --playground-dir) PLAYGROUND_DIR="$2"; shift 2 ;;
    --attach-only) ATTACH_ONLY=true; shift ;;
    --mock) MOCK_MODE=true; ATTACH_ONLY=true; RECORD_BAG=false; shift ;;
    --demo-script) DEMO_SCRIPT=true; shift ;;
    --gui) GUI_MODE="gui"; shift ;;
    --wslg) GUI_MODE="wslg"; shift ;;
    --tmux) USE_TMUX="yes"; shift ;;
    --no-tmux) USE_TMUX="no"; shift ;;
    --no-bag) RECORD_BAG=false; shift ;;
    --rate) RATE_HZ="$2"; shift 2 ;;
    --latency-ms) LATENCY_MS="$2"; shift 2 ;;
    --jitter-ms) JITTER_MS="$2"; shift 2 ;;
    --drop-rate) DROP_RATE="$2"; shift 2 ;;
    --duration) DURATION_SEC="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage; exit 1 ;;
  esac
done

if [[ -z "$PLAYGROUND_DIR" && "$ATTACH_ONLY" == false ]]; then
  if [[ -d "$REPO_ROOT/../ros2-play-ground" ]]; then
    PLAYGROUND_DIR="$(cd "$REPO_ROOT/../ros2-play-ground" && pwd)"
  else
    echo "[demo] Specify --playground-dir <path>, --attach-only, or --mock." >&2
    exit 1
  fi
fi

mkdir -p "$OUT_DIR"
CSV_PATH="$OUT_DIR/latest_telemetry.csv"
BAG_DIR="$OUT_DIR/latest_episode"
CLIENT_JSON="$OUT_DIR/latest_client_summary.json"
rm -f "$CSV_PATH" "$CLIENT_JSON"
rm -rf "$BAG_DIR"

# Build rt-teleop binaries if needed.
if [[ ! -x "$BUILD_DIR/robot_daemon" || ! -x "$BUILD_DIR/operator_client" ]]; then
  echo "[demo] Building rt-teleop in $BUILD_DIR..."
  cmake -S "$REPO_ROOT" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$BUILD_DIR" -j
fi

PG_PID=""
PG_CONTAINER=""
DOCKER_HELPER=""
DAEMON_PID=""
VIZ_PID=""
BAG_PID=""
CLEANED_UP=false

stop_pid_graceful() {
  local pid="$1"
  local sig="${2:-INT}"
  local wait_iters="${3:-50}"
  if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
    kill -s "$sig" "$pid" 2>/dev/null || true
    for ((i=0; i<wait_iters; i++)); do
      if ! kill -0 "$pid" 2>/dev/null; then
        return 0
      fi
      sleep 0.1
    done
    kill -s TERM "$pid" 2>/dev/null || true
    sleep 0.2
    kill -s KILL "$pid" 2>/dev/null || true
  fi
}

cleanup() {
  if [[ "$CLEANED_UP" == true ]]; then
    return
  fi
  CLEANED_UP=true
  echo ""
  echo "[demo] Stopping pipeline cleanly..."

  # Stop MCAP recorder first with SIGINT so the MCAP footer & index flush cleanly.
  if [[ -n "$DOCKER_HELPER" ]]; then
    docker exec "$DOCKER_HELPER" pkill -INT -f "ros2 bag" 2>/dev/null || true
    for ((i=0; i<80; i++)); do
      if ! docker exec "$DOCKER_HELPER" pgrep -f "ros2 bag" >/dev/null 2>&1; then
        break
      fi
      sleep 0.1
    done
    docker exec "$DOCKER_HELPER" pkill -INT -f "ros2_viz_bridge.py" 2>/dev/null || true
    docker rm -f "$DOCKER_HELPER" >/dev/null 2>&1 || true
  fi

  if [[ -n "$BAG_PID" ]]; then
    stop_pid_graceful "$BAG_PID" INT 80
  fi
  stop_pid_graceful "$VIZ_PID" INT 20
  stop_pid_graceful "$DAEMON_PID" INT 40

  if [[ -n "$PG_CONTAINER" ]]; then
    docker stop -t 3 "$PG_CONTAINER" >/dev/null 2>&1 || true
  fi
  stop_pid_graceful "$PG_PID" INT 40

  if [[ -f "$CSV_PATH" ]]; then
    python3 "$SCRIPT_DIR/audit_demo_episode.py" \
      --csv "$CSV_PATH" \
      --bag "$BAG_DIR" \
      --client-json "$CLIENT_JSON" || true
  fi
}
trap cleanup EXIT INT TERM

# 1. Optionally boot decoupled ROS 2 playground.
if [[ "$ATTACH_ONLY" == false && -n "$PLAYGROUND_DIR" ]]; then
  echo "[demo] Launching ros2-play-ground ($GUI_MODE) from $PLAYGROUND_DIR..."
  if [[ -f "$PLAYGROUND_DIR/docker-compose.yml" ]] && command -v docker >/dev/null 2>&1 && [[ ! -f /.dockerenv ]]; then
    COMPOSE_ARGS=(-f "$PLAYGROUND_DIR/docker-compose.yml")
    LAUNCH_GUI="false"
    if [[ "$GUI_MODE" == "gui" && -f "$PLAYGROUND_DIR/docker/docker-compose.x11.yml" ]]; then
      COMPOSE_ARGS+=(-f "$PLAYGROUND_DIR/docker/docker-compose.x11.yml")
      LAUNCH_GUI="true"
    elif [[ "$GUI_MODE" == "wslg" && -f "$PLAYGROUND_DIR/docker/docker-compose.wslg.yml" ]]; then
      COMPOSE_ARGS+=(-f "$PLAYGROUND_DIR/docker/docker-compose.wslg.yml")
      LAUNCH_GUI="true"
    fi
    PG_CONTAINER="rt_teleop_pg_sim_$$"
    docker compose "${COMPOSE_ARGS[@]}" run -d --rm --name "$PG_CONTAINER" ros2 \
      bash -c "ros2 launch teleop_bringup external_sdk.launch.py gui:=${LAUNCH_GUI}" \
      >"$OUT_DIR/playground.log" 2>&1
    docker logs -f "$PG_CONTAINER" >>"$OUT_DIR/playground.log" 2>&1 &
    PG_PID=$!
  else
    MAKE_FLAGS=""
    if [[ "$GUI_MODE" == "gui" ]]; then
      MAKE_FLAGS="GUI=1"
    elif [[ "$GUI_MODE" == "wslg" ]]; then
      MAKE_FLAGS="WSLG=1"
    fi
    make -C "$PLAYGROUND_DIR" external-sdk $MAKE_FLAGS >"$OUT_DIR/playground.log" 2>&1 &
    PG_PID=$!
  fi

  echo "[demo] Waiting for playground UDP state stream & controllers on port 9001..."
  python3 - "$OUT_DIR/playground.log" <<'PY'
import pathlib, socket, struct, sys, time
log_path = pathlib.Path(sys.argv[1])
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("0.0.0.0", 9001))
s.settimeout(0.2)
deadline = time.monotonic() + 35.0
got_ready_q = False
while time.monotonic() < deadline:
    try:
        data, _ = s.recvfrom(256)
        if len(data) == 168:
            q = struct.unpack_from("<6d", data, 24)
            if any(abs(v) > 0.01 for v in q):
                got_ready_q = True
    except socket.timeout:
        pass
    if got_ready_q and log_path.exists():
        txt = log_path.read_text(errors="ignore")
        if "Configured and activated forward_position_controller" in txt:
            s.close()
            sys.exit(0)
s.close()
if got_ready_q:
    sys.exit(0)
print("[demo] Timeout waiting for playground UDP 9001 ready state", file=sys.stderr)
sys.exit(1)
PY
fi

# 2. Start robot_daemon with CSV telemetry + local viz UDP mirror.
if [[ "$MOCK_MODE" == true ]]; then
  echo "[demo] Starting robot_daemon (mock 6-DoF @ ${RATE_HZ} Hz)..."
  "$BUILD_DIR/robot_daemon" \
    --driver mock \
    --rate "$RATE_HZ" \
    --log-csv "$CSV_PATH" \
    --viz-port "$VIZ_PORT" \
    >"$OUT_DIR/robot_daemon.log" 2>&1 &
else
  echo "[demo] Starting robot_daemon (playground 6-DoF @ ${RATE_HZ} Hz)..."
  "$BUILD_DIR/robot_daemon" \
    --robot-config "$REPO_ROOT/configs/playground_6dof.conf" \
    --driver playground \
    --rate "$RATE_HZ" \
    --log-csv "$CSV_PATH" \
    --viz-port "$VIZ_PORT" \
    >"$OUT_DIR/robot_daemon.log" 2>&1 &
fi
DAEMON_PID=$!
sleep 0.4

# 3. Start passive ROS 2 viz bridge & MCAP recording (native ros2 or playground Docker helper).
if command -v ros2 >/dev/null 2>&1; then
  if python3 -c "import rclpy" 2>/dev/null; then
    echo "[demo] Starting passive RViz marker bridge (/external_teleop/*)..."
    python3 "$SCRIPT_DIR/ros2_viz_bridge.py" --viz-port "$VIZ_PORT" \
      >"$OUT_DIR/viz_bridge.log" 2>&1 &
    VIZ_PID=$!
    sleep 0.3
  fi

  if [[ "$RECORD_BAG" == true ]]; then
    echo "[demo] Starting MCAP recording to $BAG_DIR..."
    ros2 bag record -s mcap -o "$BAG_DIR" \
      --topics /joint_states /wrist_cam/image_raw /external_teleop/status_text \
      >"$OUT_DIR/ros2_bag.log" 2>&1 &
    BAG_PID=$!
    sleep 0.5
  fi
elif [[ "$MOCK_MODE" == false ]] && command -v docker >/dev/null 2>&1 && docker image inspect ros2_teleop_playground:jazzy >/dev/null 2>&1; then
  DOCKER_HELPER="rt_teleop_ros2_helper_$$"
  ROS_DOMAIN="${ROS_DOMAIN_ID:-42}"
  echo "[demo] Starting ROS 2 helper container (viz bridge + MCAP recorder)..."
  docker run -d --rm --name "$DOCKER_HELPER" \
    --network host --ipc host \
    -e "ROS_DOMAIN_ID=$ROS_DOMAIN" \
    -e "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" \
    -v "$SCRIPT_DIR:/rt_demo" \
    ros2_teleop_playground:jazzy \
    sleep infinity >/dev/null

  docker exec -d "$DOCKER_HELPER" bash -c \
    "source /opt/ros/jazzy/setup.bash && python3 /rt_demo/ros2_viz_bridge.py --viz-port $VIZ_PORT > /rt_demo/out/viz_bridge.log 2>&1"
  sleep 0.4

  if [[ "$RECORD_BAG" == true ]]; then
    echo "[demo] Starting MCAP recording to $BAG_DIR..."
    docker exec -d "$DOCKER_HELPER" bash -c \
      "source /opt/ros/jazzy/setup.bash && ros2 bag record -s mcap -o /rt_demo/out/latest_episode --topics /joint_states /wrist_cam/image_raw /external_teleop/status_text > /rt_demo/out/ros2_bag.log 2>&1"
    sleep 0.8
  fi
elif [[ "$RECORD_BAG" == true ]]; then
  echo "[demo] Note: 'ros2' CLI not in this shell; skipping MCAP recording & RViz viz bridge."
fi

# 4. Build operator_client command.
CLIENT_ARGS=(
  --robot-ip 127.0.0.1
  --rate 60
  --sim-latency-ms "$LATENCY_MS"
  --sim-jitter-ms "$JITTER_MS"
  --sim-drop-rate "$DROP_RATE"
  --summary-json "$CLIENT_JSON"
)
if [[ "$DEMO_SCRIPT" == true ]]; then
  CLIENT_ARGS+=(--demo-script)
fi
if [[ -n "$DURATION_SEC" ]]; then
  CLIENT_ARGS+=(--duration "$DURATION_SEC")
fi

USE_TMUX_FINAL=false
if [[ "$USE_TMUX" == "yes" ]]; then
  USE_TMUX_FINAL=true
elif [[ "$USE_TMUX" == "auto" && -t 1 ]] && command -v tmux >/dev/null 2>&1 && [[ -z "${TMUX:-}" ]]; then
  USE_TMUX_FINAL=true
fi

if [[ "$USE_TMUX_FINAL" == true ]]; then
  SESSION="rt_teleop_demo"
  tmux kill-session -t "$SESSION" 2>/dev/null || true
  CMD_STR=$(printf '%q ' "$BUILD_DIR/operator_client" "${CLIENT_ARGS[@]}")
  tmux new-session -d -s "$SESSION" "$CMD_STR"
  tmux split-window -v -t "$SESSION" -l 8 "tail -n 20 -f '$OUT_DIR/robot_daemon.log'"
  tmux select-pane -t "$SESSION:0.0"
  tmux attach-session -t "$SESSION"
else
  "$BUILD_DIR/operator_client" "${CLIENT_ARGS[@]}"
fi
