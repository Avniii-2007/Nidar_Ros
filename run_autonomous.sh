#!/usr/bin/env bash
# Launch script for NIDAR AirMouse PX4 SITL & Dual-LiDAR Autonomous Drone Simulation
set -e

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Source ROS 2
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
fi

# Source this workspace
if [ -f "${WORKSPACE_DIR}/install/setup.bash" ]; then
    source "${WORKSPACE_DIR}/install/setup.bash"
else
    echo "Notice: Building workspace with colcon..."
    cd "${WORKSPACE_DIR}" && colcon build --symlink-install --event-handlers console_direct+
    source "${WORKSPACE_DIR}/install/setup.bash"
fi

export PATH="${HOME}/.local/bin:${PATH}"
export LD_LIBRARY_PATH="${HOME}/.local/lib:${LD_LIBRARY_PATH}"
export GZ_SIM_RESOURCE_PATH="${WORKSPACE_DIR}/src/nidar_gazebo/models:${GZ_SIM_RESOURCE_PATH}"
export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json

HEADLESS="true"
AUTO_START="true"
RVIZ="false"
ALTITUDE="1.22"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless|-s)
      HEADLESS="true"
      shift
      ;;
    --gui|-g)
      HEADLESS="false"
      shift
      ;;
    --auto-start|-a)
      AUTO_START="true"
      shift
      ;;
    --manual|--no-auto-start|-m)
      AUTO_START="false"
      shift
      ;;
    --rviz|-r)
      RVIZ="true"
      shift
      ;;
    --alt*|--altitude*)
      if [[ "$1" == *"="* ]]; then
        ALTITUDE="${1#*=}"
        shift
      else
        ALTITUDE="$2"
        shift 2
      fi
      ;;
    --help|-h)
      echo "Usage: ./run_autonomous.sh [options]"
      echo "Options:"
      echo "  --headless, -s         Run Gazebo Sim in headless mode (server only, default on SSH)"
      echo "  --gui, -g              Run Gazebo Sim with 3D GUI window on laptop display"
      echo "  --auto-start, -a       Automatically initiate takeoff and maze exploration (DEFAULT: true)"
      echo "  --manual, -m           Start in IDLE state (manual takeoff via GCS or terminal)"
      echo "  --rviz, -r             Launch RViz2 3D/2D visualization"
      echo "  --altitude, --alt      Cruising altitude in meters (default: 1.22m / 4.0 ft)"
      echo "  --stop                 Stop any running simulation, PX4, Gazebo, and GCS processes"
      exit 0
      ;;
    --stop)
      STOP_ONLY="true"
      shift
      ;;
    *)
      shift
      ;;
  esac
done

# If GUI mode is requested from an SSH session, forward to the laptop's active display
if [ "$HEADLESS" == "false" ] || [ "$RVIZ" == "true" ]; then
    if [ -z "$DISPLAY" ] && [ -e "/tmp/.X11-unix/X0" ]; then
        export DISPLAY=":0"
        MUTTER_AUTH=$(ls /run/user/1000/.mutter-Xwaylandauth.* 2>/dev/null | head -n 1)
        if [ -n "$MUTTER_AUTH" ]; then
            export XAUTHORITY="$MUTTER_AUTH"
        fi
        export WAYLAND_DISPLAY="wayland-0"
        export XDG_RUNTIME_DIR="/run/user/1000"
    fi
fi

# Clean up any lingering simulation processes before launch and on exit
cleanup_simulation() {
    pkill -9 -f '[b]in/px4' 2>/dev/null || true
    pkill -9 -f '[M]icroXRCEAgent' 2>/dev/null || true
    pkill -9 -f '[p]arameter_bridge' 2>/dev/null || true
    pkill -9 -f '[g]z sim' 2>/dev/null || true
    pkill -9 -f '[d]rone_autonomy_controller' 2>/dev/null || true
    pkill -9 -f '[s]urvivor_detector' 2>/dev/null || true
    pkill -9 -f '[m]ission_planner_gcs' 2>/dev/null || true
    pkill -9 -f '[a]sync_slam_toolbox_node' 2>/dev/null || true
    pkill -9 -f '[s]tatic_transform_publisher' 2>/dev/null || true
    pkill -9 -f '[r]viz2' 2>/dev/null || true
    pkill -9 -f '[n]idar_sim.launch.py' 2>/dev/null || true
    sleep 0.3
}

if [ "${STOP_ONLY:-false}" == "true" ]; then
    cleanup_simulation
    pkill -9 -f '[a]utonomous_drone.launch.py' 2>/dev/null || true
    echo "All simulation, PX4, Gazebo, and GCS processes stopped."
    exit 0
fi

cleanup_simulation
trap cleanup_simulation EXIT HUP TERM

HOST_IP=$(hostname -I | awk '{print $1}')

echo "=========================================================================="
echo "     NIDAR AirMouse - PX4 SITL Offboard & Dual-LiDAR Autonomous Drone"
echo "=========================================================================="
echo " Flight Ctrl: PX4 SITL (GPS-denied EKF2 + uXRCE-DDS Offboard Control)"
echo "   LiDAR 1 : Horizontal 360° 2D LiDAR (/scan) -> PX4 ObstacleDistance & SLAM"
echo "   LiDAR 2 : Downward ToF LiDAR (/drone/tf02_pro/scan) -> PX4 EKF2 Altitude"
echo " Vision    : Camera Survivor Localisation & Grid Box Tagging (/survivor_markers)"
echo " Mode      : Headless Sim (NVIDIA EGL Hardware Accelerated: ${HEADLESS})"
GCS_PORT="8080"
if ss -tuln | grep -q ":8080 "; then
    GCS_PORT="8081"
    echo " Note      : Port 8080 is currently occupied. GCS will bind to fallback port ${GCS_PORT}."
fi

echo " GCS Server: http://localhost:${GCS_PORT}"
if [ -n "$HOST_IP" ]; then
    echo " Network   : http://${HOST_IP}:${GCS_PORT} (Direct browser access on same network)"
    echo " SSH Tunnel: ssh -L ${GCS_PORT}:localhost:${GCS_PORT} shubham@${HOST_IP}"
fi
echo " Failsafes : 8ft (2.44m) Ceiling Net Limit & Emergency Wall Proximity Buffer"
echo "=========================================================================="

ros2 launch nidar_gazebo autonomous_drone.launch.py \
    headless:="${HEADLESS}" \
    auto_start:="${AUTO_START}" \
    rviz:="${RVIZ}" \
    target_altitude:="${ALTITUDE}" || true
