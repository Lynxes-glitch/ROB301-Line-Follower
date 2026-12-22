#!/usr/bin/env bash
# ==============================================================================
# ROB301 STM32 Line Follower - Unified Mission Control Cockpit Launcher
# Starts the Web Telemetry Cockpit on http://localhost:8080 & attaches to BLE
# ==============================================================================

set -e

# Change to project root directory
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# Color constants
CYAN='\033[0;36m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
BOLD='\033[1m'
NC='\033[0m' # No Color

# Default parameters
DEFAULT_BOT="RZ14"
TARGET_BOT="$DEFAULT_BOT"
OPEN_BROWSER=true
SERVER_ONLY=false
SERVER_ARGS=()

# Parse arguments & flags
for arg in "$@"; do
    case "$arg" in
        --no-browser)
            OPEN_BROWSER=false
            ;;
        --lan)
            SERVER_ARGS+=("--lan")
            ;;
        --server-only|--web-only)
            SERVER_ONLY=true
            ;;
        -h|--help)
            echo -e "${BOLD}Usage:${NC} ./start.sh [BOT_ID] [--lan] [--no-browser] [--server-only]"
            echo ""
            echo "Options:"
            echo "  BOT_ID         Sticker ID of BLE adapter (default: RZ14)"
            echo "  --lan          Allow phones/tablets on the same Wi-Fi (no auth!)"
            echo "  --server-only  Open the cockpit without auto-connecting"
            echo "  --no-browser   Do not automatically open the browser on start"
            echo "  -h, --help     Show this help message"
            echo ""
            echo "Examples:"
            echo "  ./start.sh               # Launch and connect to RZ14"
            echo "  ./start.sh VT78          # Launch with Bot 2 (VT78)"
            echo "  ./start.sh --server-only # If you run connect.py in another terminal"
            exit 0
            ;;
        *)
            if [[ "$arg" != -* ]]; then
                TARGET_BOT="$(echo "$arg" | tr '[:lower:]' '[:upper:]')"
            fi
            ;;
    esac
done

# Step 1: Locate Python Environment
PYTHON_BIN="$SCRIPT_DIR/DAY 1/.venv/bin/python"
if [ ! -f "$PYTHON_BIN" ]; then
    if command -v python3 >/dev/null 2>&1; then
        PYTHON_BIN="$(command -v python3)"
    else
        echo -e "${RED}[ERROR] Python 3 not found. Please install Python or set up the virtual environment.${NC}"
        exit 1
    fi
fi

# Step 2: Detect Network IP for Phone / Tablet Access
LOCAL_IP="127.0.0.1"
if command -v ipconfig >/dev/null 2>&1; then
    LOCAL_IP="$(ipconfig getifaddr en0 2>/dev/null || ipconfig getifaddr en1 2>/dev/null || echo "127.0.0.1")"
fi

# Step 3: Display Cockpit Banner
echo -e "${CYAN}${BOLD}"
echo "=================================================================="
echo "      🚀 STM32 LINE FOLLOWER MISSION CONTROL COCKPIT 🚀          "
echo "=================================================================="
echo -e "${NC}"
echo -e "  ${BOLD}Target Bot:${NC}      ${GREEN}C3-${TARGET_BOT}${NC}"
echo -e "  ${BOLD}Local Cockpit:${NC}   ${CYAN}http://localhost:8080${NC}"
if [ ${#SERVER_ARGS[@]} -gt 0 ]; then
    echo -e "  ${BOLD}Phone / WiFi:${NC}    ${CYAN}http://${LOCAL_IP}:8080${NC}  ${YELLOW}(LAN mode: no auth)${NC}"
else
    echo -e "  ${BOLD}Phone / WiFi:${NC}    disabled (add --lan to enable)"
fi
echo ""
echo -e "  ${YELLOW}Keyboard Shortcuts in Web Cockpit:${NC}"
echo -e "    • ${BOLD}Spacebar${NC}  -> Emergency STOP"
echo -e "    • ${BOLD}Enter${NC}     -> START Line Following"
echo -e "    • ${BOLD}R${NC}         -> REVERSE"
echo -e "    • ${BOLD}+ / -${NC}     -> Nudge Speed ±5%"
echo -e "    • ${BOLD}1 .. 9${NC}    -> Speed Presets (30% to 80%)"
echo -e "${CYAN}==================================================================${NC}"
echo ""

# Launch default browser in background
if [ "$OPEN_BROWSER" = true ]; then
    (sleep 1.2 && open "http://localhost:8080" 2>/dev/null || true) &
fi

# Let the cockpit own the bridge so the web controls can switch robots.
if [ "$SERVER_ONLY" = false ]; then
    SERVER_ARGS+=("--auto-connect")
fi
exec "$PYTHON_BIN" -u "$SCRIPT_DIR/web_panel/server.py" "$TARGET_BOT" ${SERVER_ARGS[@]+"${SERVER_ARGS[@]}"}
