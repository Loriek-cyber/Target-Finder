#!/usr/bin/env bash
set -euo pipefail

TESI_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PIO_BIN="${PIO_BIN:-/home/loriek/.platformio/penv/bin/pio}"

if [[ ! -x "$PIO_BIN" ]]; then
    if command -v pio >/dev/null 2>&1; then
        PIO_BIN="$(command -v pio)"
    else
        echo "[ERRORE] PlatformIO CLI (pio) non trovato in $PIO_BIN né nel PATH." >&2
        exit 1
    fi
fi

print_header() {
    echo "============================================================"
    echo "  Tesi ESP32 Manager (PlatformIO)"
    echo "============================================================"
}

resolve_project() {
    case "${1:-}" in
        motor|firmware_esp32_motor|1)
            echo "firmware_esp32_motor"
            ;;
        sensor|firmware_esp32_sensor|2)
            echo "firmware_esp32_sensor"
            ;;
        *)
            return 1
            ;;
    esac
}

project_label() {
    case "$1" in
        firmware_esp32_motor)
            echo "firmware_esp32_motor (ESP32-S 38-pin / esp32dev)"
            ;;
        firmware_esp32_sensor)
            echo "firmware_esp32_sensor (XIAO ESP32C3 / seeed_xiao_esp32c3)"
            ;;
        *)
            echo "$1"
            ;;
    esac
}

list_ports() {
    local -a ports=()
    local dev
    for dev in /dev/ttyUSB* /dev/ttyACM*; do
        if [[ -e "$dev" ]]; then
            ports+=("$dev")
        fi
    done

    if [[ ${#ports[@]} -eq 0 ]]; then
        echo "Nessuna porta seriale ESP32 rilevata (/dev/ttyUSB* o /dev/ttyACM*)."
        return 1
    fi

    echo "Dispositivi seriali rilevati:"
    local i=1
    for dev in "${ports[@]}"; do
        local desc=""
        if [[ -d /dev/serial/by-id ]]; then
            local link target
            for link in /dev/serial/by-id/*; do
                [[ -e "$link" ]] || continue
                target="$(readlink -f "$link")"
                if [[ "$target" == "$dev" ]]; then
                    desc=" — $(basename "$link")"
                    break
                fi
            done
        fi
        echo "  [$i] $dev$desc"
        ((i++))
    done
    return 0
}

select_port() {
    local requested="${1:-auto}"
    if [[ -n "$requested" && "$requested" != "auto" ]]; then
        if [[ ! -e "$requested" ]]; then
            echo "[ERRORE] Porta seriale non trovata: $requested" >&2
            exit 1
        fi
        SELECTED_PORT="$requested"
        return 0
    fi

    local -a ports=()
    local dev
    for dev in /dev/ttyUSB* /dev/ttyACM*; do
        if [[ -e "$dev" ]]; then
            ports+=("$dev")
        fi
    done

    if [[ ${#ports[@]} -eq 0 ]]; then
        echo ""
        echo "[ATTENZIONE] Nessuna ESP32 rilevata su /dev/ttyUSB* o /dev/ttyACM*." >&2
        echo "Collega la scheda via USB e riprova (verifica anche che il cavo supporti dati)." >&2
        exit 1
    fi

    if [[ ${#ports[@]} -eq 1 ]]; then
        SELECTED_PORT="${ports[0]}"
        echo "Porta ESP32 rilevata automaticamente: $SELECTED_PORT"
        return 0
    fi

    echo ""
    echo "Sono collegate più schede ESP32! Scegli la porta di destinazione:"
    list_ports
    echo ""
    local choice
    while true; do
        read -rp "Seleziona porta [1-${#ports[@]}]: " choice
        if [[ "$choice" =~ ^[0-9]+$ ]] && (( choice >= 1 && choice <= ${#ports[@]} )); then
            SELECTED_PORT="${ports[$((choice - 1))]}"
            break
        fi
        echo "Scelta non valida."
    done
    echo "Porta selezionata: $SELECTED_PORT"
}

PROJECT_ARG="${1:-}"
ACTION="${2:-}"
PORT_ARG="${3:-auto}"

if [[ "$PROJECT_ARG" == "ports" || "$ACTION" == "ports" ]]; then
    print_header
    if list_ports; then
        echo ""
        echo "Dettagli PlatformIO (solo dispositivi USB/ACM):"
        "$PIO_BIN" device list --serial | awk '/^\/dev\/tty(USB|ACM)/{p=1} /^\/dev\/ttyS/{p=0} p'
    fi
    exit 0
fi

print_header

if [[ -z "$PROJECT_ARG" ]]; then
    echo "Scegli il progetto ESP32:"
    echo "  [1] firmware_esp32_motor  — ESP32-S 38-pin (Motori + OLED + DHT11 + MR24HPC1)"
    echo "  [2] firmware_esp32_sensor — XIAO ESP32C3 (Radar R24BBD1 / MR24BSD1)"
    echo ""
    read -rp "Progetto [1-2]: " PROJECT_ARG
fi

PROJECT="$(resolve_project "$PROJECT_ARG")" || {
    echo "[ERRORE] Progetto non valido: '$PROJECT_ARG'. Usa 'firmware_esp32_motor' o 'firmware_esp32_sensor'." >&2
    exit 1
}

if [[ -z "$ACTION" ]]; then
    echo ""
    echo "Scegli l'operazione per $(project_label "$PROJECT"):"
    echo "  [1] upload-monitor — Compila, installa (flash) e apri Monitor Seriale"
    echo "  [2] upload         — Compila e installa (flash) sulla ESP32"
    echo "  [3] build          — Compila soltanto"
    echo "  [4] monitor        — Apri solo Monitor Seriale (115200 baud)"
    echo "  [5] clean          — Pulisci build"
    echo ""
    read -rp "Operazione [1-5]: " action_choice
    case "$action_choice" in
        1) ACTION="upload-monitor" ;;
        2) ACTION="upload" ;;
        3) ACTION="build" ;;
        4) ACTION="monitor" ;;
        5) ACTION="clean" ;;
        *) echo "[ERRORE] Scelta non valida." >&2; exit 1 ;;
    esac
fi

PROJECT_DIR="$TESI_ROOT/$PROJECT"
if [[ ! -f "$PROJECT_DIR/platformio.ini" ]]; then
    echo "[ERRORE] platformio.ini non trovato in $PROJECT_DIR" >&2
    exit 1
fi

echo ""
echo "Progetto : $(project_label "$PROJECT")"
echo "Azione   : $ACTION"
echo "Cartella : $PROJECT_DIR"
echo ""

cd "$PROJECT_DIR"

case "$ACTION" in
    build)
        "$PIO_BIN" run
        ;;
    clean)
        "$PIO_BIN" run -t clean
        ;;
    upload)
        select_port "$PORT_ARG"
        "$PIO_BIN" run -t upload --upload-port "$SELECTED_PORT"
        ;;
    monitor)
        select_port "$PORT_ARG"
        "$PIO_BIN" device monitor --port "$SELECTED_PORT" --baud 115200
        ;;
    upload-monitor)
        select_port "$PORT_ARG"
        "$PIO_BIN" run -t upload --upload-port "$SELECTED_PORT"
        echo ""
        echo "Flash completato su $SELECTED_PORT. Avvio monitor seriale (Ctrl+C per uscire)..."
        "$PIO_BIN" device monitor --port "$SELECTED_PORT" --baud 115200
        ;;
    *)
        echo "[ERRORE] Azione sconosciuta: '$ACTION'." >&2
        echo "Azioni valide: build | upload | upload-monitor | monitor | clean | ports" >&2
        exit 1
        ;;
esac
