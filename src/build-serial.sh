#!/usr/bin/env bash
# Build the Spectra receiver and RadioMaster Ranger, then package full images.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUTPUT_DIR="${SCRIPT_DIR}/firmware/serial"
TX_BUILD="${SCRIPT_DIR}/.pio/build-wake-tx/Unified_ESP32_2400_TX_via_UART"
PIO_PYTHON="${HOME}/.platformio/penv/bin/python"
ESPTOOL="${HOME}/.platformio/packages/tool-esptoolpy/esptool.py"
if [[ $# -ne 0 ]]; then
  echo "Usage: bash src/build-serial.sh"
  exit 1
fi
bash "${SCRIPT_DIR}/build.sh"
bash "${SCRIPT_DIR}/build-tx.sh" radiomaster.tx_2400.ranger
mkdir -p "${OUTPUT_DIR}"
cp "${SCRIPT_DIR}/elrsCombined.bin" "${OUTPUT_DIR}/Starbound-Spectra-RemotePower-Serial.bin"
# ESP32 bootloader starts at 0x1000; merge pads from 0 so both full images
# can be flashed at offset 0x0. The C3 receiver bootloader starts at 0x0.
"${PIO_PYTHON}" "${ESPTOOL}" --chip esp32 merge_bin \
  -o "${OUTPUT_DIR}/Starbound-Ranger-RTK-RemoteWake-Serial.bin" \
  0x1000 "${TX_BUILD}/bootloader.bin" \
  0x8000 "${TX_BUILD}/partitions.bin" \
  0xE000 "${TX_BUILD}/boot_app0.bin" \
  0x10000 "${TX_BUILD}/firmware.bin"
(cd "${OUTPUT_DIR}" && shasum -a 256 Starbound-*-Serial.bin > SHA256SUMS)
echo "Serial images ready in ${OUTPUT_DIR}; flash either at offset 0x0."
