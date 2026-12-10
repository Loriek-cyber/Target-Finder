#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TESI_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
ROS2_WS="$TESI_ROOT/ros2_ws"
PARAMS_FILE="$ROS2_WS/src/smart_guard_pkg/config/smart_guard_params.yaml"
RVIZ_CONFIG="$ROS2_WS/src/smart_guard_pkg/config/smart_guard.rviz"

# Attiva automaticamente ambiente ROS 2 Dashing + workspace Tesi
# shellcheck disable=SC1091
source "$SCRIPT_DIR/ros2_env.sh"

ensure_built() {
    if [[ ! -f "$ROS2_WS/install/setup.bash" ]]; then
        echo "[INFO] ros2_ws non ancora compilato. Avvio colcon build..."
        build_ws
        # shellcheck disable=SC1091
        source "$ROS2_WS/install/setup.bash"
    fi
}

build_ws() {
    echo ">>> Compilazione ros2_ws (colcon build --symlink-install)..."
    (cd "$ROS2_WS" && colcon build --symlink-install)
    # shellcheck disable=SC1091
    source "$ROS2_WS/install/setup.bash"
}

build_and_test() {
    build_ws
    echo ""
    echo ">>> Esecuzione pytest su smart_guard_pkg..."
    (cd "$ROS2_WS" && pytest -v src/smart_guard_pkg/test)
}

run_simulation() {
    local mode="$1"
    ensure_built

    local -a pids=()
    cleanup() {
        echo ""
        echo ">>> Chiusura nodi ROS 2 e RViz2..."
        for pid in "${pids[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                kill "$pid" 2>/dev/null || true
            fi
        done
        wait 2>/dev/null || true
    }
    trap cleanup EXIT INT TERM

    echo "============================================================"
    echo "  Avvio Simulazione Smart Guard (modalità: $mode)"
    echo "  Premi Ctrl+C per fermare tutti i nodi e RViz2."
    echo "============================================================"

    echo ">>> [1/3] Avvio smart_guard_node..."
    ros2 run smart_guard_pkg smart_guard_node "__params:=$PARAMS_FILE" &
    pids+=($!)
    sleep 1

    echo ">>> [2/3] Avvio RViz2..."
    QT_QPA_PLATFORM=xcb rviz2 -d "$RVIZ_CONFIG" >/dev/null 2>&1 &
    pids+=($!)
    sleep 1

    echo ">>> [3/3] Avvio radar_simulator_node ($mode)..."
    if [[ "$mode" == "interactive" ]]; then
        printf "radar_simulator_node:\n  ros__parameters:\n    mode: interactive\n" > /tmp/sim_interactive.yaml
        ros2 run smart_guard_pkg radar_simulator_node __params:=/tmp/sim_interactive.yaml
    else
        ros2 run smart_guard_pkg radar_simulator_node
    fi
}

MODE="${1:-menu}"

if [[ "$MODE" == "menu" ]]; then
    echo "============================================================"
    echo "  ROS 2 Starter — Progetto Tesi (ROS_DISTRO=${ROS_DISTRO:-dashing})"
    echo "============================================================"
    echo "  [1] Simulazione SCRIPTED + RViz2"
    echo "  [2] Simulazione INTERACTIVE + RViz2"
    echo "  [3] Compila ros2_ws + Pytest"
    echo "  [4] Avvia solo smart_guard_node"
    echo "  [5] Avvia solo radar_simulator_node (scripted)"
    echo "  [6] Avvia solo radar_simulator_node (interactive)"
    echo "  [7] Avvia solo RViz2"
    echo "  [8] Apri shell ROS 2 Tesi attiva"
    echo ""
    read -rp "Scegli [1-8]: " choice
    case "$choice" in
        1) MODE="sim-scripted" ;;
        2) MODE="sim-interactive" ;;
        3) MODE="build-test" ;;
        4) MODE="node-guard" ;;
        5) MODE="node-sim" ;;
        6) MODE="node-sim-interactive" ;;
        7) MODE="rviz" ;;
        8) MODE="shell" ;;
        *) echo "Scelta non valida." >&2; exit 1 ;;
    esac
fi

case "$MODE" in
    sim-scripted)
        run_simulation "scripted"
        ;;
    sim-interactive)
        run_simulation "interactive"
        ;;
    build)
        build_ws
        ;;
    build-test)
        build_and_test
        ;;
    node-guard)
        ensure_built
        exec ros2 run smart_guard_pkg smart_guard_node "__params:=$PARAMS_FILE"
        ;;
    node-sim)
        ensure_built
        exec ros2 run smart_guard_pkg radar_simulator_node
        ;;
    node-sim-interactive)
        ensure_built
        printf "radar_simulator_node:\n  ros__parameters:\n    mode: interactive\n" > /tmp/sim_interactive.yaml
        exec ros2 run smart_guard_pkg radar_simulator_node __params:=/tmp/sim_interactive.yaml
        ;;
    rviz)
        exec env QT_QPA_PLATFORM=xcb rviz2 -d "$RVIZ_CONFIG"
        ;;
    shell)
        echo "Ambiente ROS 2 Tesi attivo (ROS_DISTRO=${ROS_DISTRO:-dashing})."
        exec "${SHELL:-/usr/bin/fish}" -i
        ;;
    *)
        echo "Uso: $0 [menu|sim-scripted|sim-interactive|build|build-test|node-guard|node-sim|node-sim-interactive|rviz|shell]" >&2
        exit 1
        ;;
esac
