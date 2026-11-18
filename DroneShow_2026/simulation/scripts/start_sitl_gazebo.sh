#!/bin/bash
# ==============================================================================
# start_sitl_gazebo.sh — Launch Gazebo Harmonic + ArduPilot SITL (Non-GPS Flow)
# Project: NTM Drone Simulation (Tokyo University of Science Space Club)
# ==============================================================================

export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:$PATH"
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
LOG_DIR="${SIM_DIR}/logs"
CONFIG_DIR="${SIM_DIR}/config"
MODELS_DIR="${SIM_DIR}/models"
WORLDS_DIR="${SIM_DIR}/worlds"

mkdir -p "${LOG_DIR}"

MODE="headless"
export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=xcb
STOP_ONLY=0
RUN_TEST=0
RUN_SCRIPT=""
WAIT_MODE=0

while [[ $# -gt 0 ]]; do
    case "$1" in
        --gui)
            MODE="gui"
            shift
            ;;
        --headless)
            MODE="headless"
export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=xcb
            shift
            ;;
        --test)
            RUN_TEST=1
            shift
            ;;
        --run-script)
            shift
            if [[ $# -eq 0 ]]; then
                echo "ERROR: --run-script requires a script path argument."
                exit 1
            fi
            RUN_SCRIPT="$*"
            break
            ;;
        --params)
            shift
            CUSTOM_PARAM="$1"
            shift
            ;;
        --wait)
            WAIT_MODE=1
            shift
            ;;
        --stop)
            STOP_ONLY=1
            shift
            ;;
        *)
            echo "Unknown argument: $1"
            echo "Usage: $0 [--headless | --gui] [--test] [--run-script <path>] [--wait] [--stop]"
            exit 1
            ;;
    esac
done

# Function to clean up all simulation processes and stale EEPROM caches
stop_simulation() {
    echo "[CLEANUP] Stopping running simulation processes..."
    pkill -9 -f arducopter 2>/dev/null || true
    pkill -9 -f "gz sim" 2>/dev/null || true
    pkill -9 -f mavproxy 2>/dev/null || true
    rm -f "${LOG_DIR}/sim.pids"
    rm -f "./eeprom.bin" "${LOG_DIR}/eeprom.bin" "${SIM_DIR}/eeprom.bin" 2>/dev/null || true
    rm -f "${SIM_DIR}/logs"/*/eeprom.bin "${SIM_DIR}/logs"/eeprom.bin 2>/dev/null || true
    find "${SIM_DIR}" -name "eeprom.bin" -type f -delete 2>/dev/null || true
    sleep 1
    echo "[CLEANUP] Simulation processes stopped."
}

if [[ ${STOP_ONLY} -eq 1 ]]; then
    stop_simulation
    exit 0
fi

# 1. Clean up stale instances
stop_simulation

echo "=========================================================="
echo " Starting NTM Non-GPS Drone Gazebo SITL Simulation Stack"
echo " Mode: ${MODE}"
echo " Time: $(date -u '+%Y-%m-%dT%H:%M:%SZ')"
echo "=========================================================="

# 2. Configure Environment Variables
export ARDUPILOT_HOME="${HOME}/ardupilot"
export GZ_SIM_SYSTEM_PLUGIN_PATH="/usr/local/lib/ardupilot_gazebo:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="/usr/local/share/ardupilot_gazebo/models:/usr/local/share/ardupilot_gazebo/worlds:${MODELS_DIR}:${WORLDS_DIR}:${GZ_SIM_RESOURCE_PATH:-}"
export SDF_PATH="/usr/local/share/ardupilot_gazebo/models:/usr/local/share/ardupilot_gazebo/worlds:${MODELS_DIR}:${WORLDS_DIR}:${SDF_PATH:-}"
export PATH="${HOME}/.local/bin:${ARDUPILOT_HOME}/build/sitl/bin:${PATH}"

if [[ "${MODE}" == "headless" ]]; then
    export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=xcb
fi

WORLD_FILE="${WORLDS_DIR}/ntm_indoor_world.sdf"
if [[ -n "${CUSTOM_PARAM:-}" ]]; then
    if [[ "${CUSTOM_PARAM}" != /* ]]; then
        PARAM_FILE="${SIM_DIR}/${CUSTOM_PARAM}"
    else
        PARAM_FILE="${CUSTOM_PARAM}"
    fi
else
    PARAM_FILE="${CONFIG_DIR}/ntm_sitl_flow.param"
fi

if [[ ! -f "${WORLD_FILE}" ]]; then
    echo "ERROR: World file not found at ${WORLD_FILE}"
    exit 1
fi

if [[ ! -f "${PARAM_FILE}" ]]; then
    echo "ERROR: Parameter file not found at ${PARAM_FILE}"
    exit 1
fi

# 3. Launch Gazebo Harmonic Simulation World
echo "[STEP 1/3] Launching Gazebo Harmonic (${MODE})..."
if [[ "${MODE}" == "headless" ]]; then
    gz sim -s -r --headless-rendering "${WORLD_FILE}" < /dev/null > "${LOG_DIR}/gazebo.log" 2>&1 &
    GZ_PID=$!
else
    gz sim -r "${WORLD_FILE}" < /dev/null > "${LOG_DIR}/gazebo.log" 2>&1 &
    GZ_PID=$!
fi
echo "Gazebo Harmonic started with PID: ${GZ_PID}"

# Wait for Gazebo ArduPilotPlugin to bind UDP port 9002
echo "Waiting for Gazebo UDP port 9002..."
GZ_READY=0
for i in {1..35}; do
    if ss -u -l -n 2>/dev/null | grep -q ':9002 '; then
        echo "Gazebo UDP 9002 is active (ready after ${i}s)."
        GZ_READY=1
        break
    fi
    sleep 1
done

if [[ ${GZ_READY} -eq 0 ]]; then
    echo "WARNING: Port 9002 not detected yet. Proceeding with SITL launch..."
fi

# 4. Launch ArduPilot SITL (ArduCopter with JSON model and Non-GPS parameters)
echo "[STEP 2/3] Launching ArduPilot SITL (ArduCopter)..."
cd "${LOG_DIR}"
rm -f "${LOG_DIR}/eeprom.bin" "./eeprom.bin" 2>/dev/null || true

"${ARDUPILOT_HOME}/build/sitl/bin/arducopter" \
    --model JSON \
    --speedup 1 \
    --slave 0 \
    --sim-address=127.0.0.1 \
    -I0 \
    --home 35.6895,139.6917,50,0 \
    --defaults "${ARDUPILOT_HOME}/Tools/autotest/default_params/copter.parm,${ARDUPILOT_HOME}/Tools/autotest/default_params/gazebo-iris.parm,${PARAM_FILE}" \
    < /dev/null > "${LOG_DIR}/sitl.log" 2>&1 &
SITL_PID=$!
echo "ArduPilot SITL started with PID: ${SITL_PID}"

# Wait for SITL MAVLink TCP port 5760 to start listening
echo "Waiting for SITL MAVLink port 5760..."
SITL_READY=0
for i in {1..25}; do
    if ss -t -l -n 2>/dev/null | grep -q ':5760 '; then
        echo "SITL MAVLink port 5760 is listening (ready after ${i}s)."
        SITL_READY=1
        break
    fi
    sleep 1
done

if [[ ${SITL_READY} -eq 0 ]]; then
    echo "ERROR: ArduPilot SITL failed to bind port 5760. Check ${LOG_DIR}/sitl.log"
    kill -9 ${GZ_PID} 2>/dev/null || true
    exit 1
fi

# Detect Windows Host IP for auto-forwarding to Windows GCS (QGroundControl / Mission Planner)
WIN_HOST=$(ip route show default 2>/dev/null | awk '{print $3}' || echo "127.0.0.1")

# 5. Launch MAVProxy for GCS and autonomous script telemetry multiplexing
echo "[STEP 3/3] Launching MAVProxy MAVLink router..."
"${HOME}/.local/bin/mavproxy.py" \
    --master tcp:127.0.0.1:5760 \
    --out 127.0.0.1:14550 \
    --out "${WIN_HOST}:14550" \
    --daemon \
    --default-modules="log,signing" \
    < /dev/null > "${LOG_DIR}/mavproxy.log" 2>&1 &
MAV_PID=$!
echo "MAVProxy started with PID: ${MAV_PID}"

# Wait for ArduPilot SERIAL1 TCP port 5762 to be active
echo "Waiting for ArduPilot SERIAL1 port 5762..."
for i in {1..20}; do
    if ss -t -l -n 2>/dev/null | grep -q ':5762 '; then
        echo "ArduPilot SERIAL1 port 5762 is ready (after ${i}s)."
        break
    fi
    sleep 1
done

# Record PIDs
echo "GZ_PID=${GZ_PID}" > "${LOG_DIR}/sim.pids"
echo "SITL_PID=${SITL_PID}" >> "${LOG_DIR}/sim.pids"
echo "MAV_PID=${MAV_PID}" >> "${LOG_DIR}/sim.pids"

echo "=========================================================="
echo " Simulation Environment Successfully Initialized!"
echo " - Gazebo World: ${WORLD_FILE}"
echo " - SITL Params:  ${PARAM_FILE}"
echo " - MAVLink UDP:  127.0.0.1:14550 & ${WIN_HOST}:14550"
echo " - MAVLink TCP:  127.0.0.1:5760 / 5762"
echo " - Log Files:    ${LOG_DIR}/"
echo "=========================================================="

# Trap exits to cleanly tear down child processes when running test or script
cleanup_and_exit() {
    local code=$1
    echo "[SHUTDOWN] Terminating simulation background processes..."
    kill -15 "${MAV_PID}" 2>/dev/null || true
    kill -15 "${SITL_PID}" 2>/dev/null || true
    kill -15 "${GZ_PID}" 2>/dev/null || true
    sleep 2
    stop_simulation
    exit "${code}"
}

if [[ ${RUN_TEST} -eq 1 ]]; then
    echo ""
    echo ">>> Running test_sitl_connection.py against live simulation..."
    sleep 2
    TEST_CMD="python3 ${SIM_DIR}/scripts/test_sitl_connection.py"
    set +e
    ${TEST_CMD}
    TEST_CODE=$?
    set -e
    cleanup_and_exit "${TEST_CODE}"

elif [[ -n "${RUN_SCRIPT}" ]]; then
    echo ""
    read -r -a SCRIPT_CMD <<< "${RUN_SCRIPT}"
    SCRIPT_PATH="${SCRIPT_CMD[0]}"
    SCRIPT_ARGS=("${SCRIPT_CMD[@]:1}")
    if [[ "${SCRIPT_PATH}" != /* ]]; then
        SCRIPT_PATH="${SIM_DIR}/${SCRIPT_PATH}"
    fi
    echo ">>> Executing target script: ${SCRIPT_PATH} ${SCRIPT_ARGS[*]}..."
    sleep 4
    set +e
    python3 "${SCRIPT_PATH}" "${SCRIPT_ARGS[@]}"
    SCRIPT_CODE=$?
    set -e
    cleanup_and_exit "${SCRIPT_CODE}"

else
    echo "=========================================================="
    echo " Simulation running in interactive mode."
    echo " - Gazebo GUI: Active"
    echo " - MAVLink TCP: 127.0.0.1:5762 (Ready for scripts)"
    echo " - MAVLink UDP: 127.0.0.1:14550 & ${WIN_HOST}:14550 (Ready for QGC)"
    echo " Press Ctrl+C in this terminal to terminate all processes cleanly."
    echo "=========================================================="
    trap "cleanup_and_exit 0" SIGINT SIGTERM
    wait "${SITL_PID}"
fi
