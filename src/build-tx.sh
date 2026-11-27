#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Override the board profile for another ESP32/SX128x transmitter.
BOARD_CONFIG="${1:-radiomaster.tx_2400.ranger}"
PROFILE_FLAGS=""
if [[ "${BOARD_CONFIG}" == "radiomaster.tx_2400.ranger" ]]; then
  PROFILE_FLAGS="-DSTARBOUND_RANGER"
fi
TMP_CONF="$(mktemp "${SCRIPT_DIR}/.platformio-wake-tx.XXXXXX.ini")"
trap 'rm -f "${TMP_CONF}"' EXIT
cat > "${TMP_CONF}" <<CONFIG
[platformio]
build_dir = ${SCRIPT_DIR}/.pio/build-wake-tx
extra_configs = ${SCRIPT_DIR}/platformio.ini
[env:Unified_ESP32_2400_TX_via_UART]
board_config = ${BOARD_CONFIG}
CONFIG
cd "${SCRIPT_DIR}"
PLATFORMIO_BUILD_FLAGS="-DSTARBOUND_WAKE_TX ${PROFILE_FLAGS} ${PLATFORMIO_BUILD_FLAGS:-}" \
  pio run -c "${TMP_CONF}" -e Unified_ESP32_2400_TX_via_UART
