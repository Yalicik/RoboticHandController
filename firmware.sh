#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cli="${ARDUINO_CLI:-}"
if [[ -z "$cli" ]]; then
    cli="$(command -v arduino-cli || true)"
fi
if [[ -z "$cli" ]]; then
    cli="$HOME/ee451_ws/robocombo_hand/.tools/arduino-cli"
fi
if [[ ! -x "$cli" ]]; then echo "Arduino CLI not found." >&2; exit 1; fi
board="${FQBN:-arduino:avr:uno}"
sketch="$root/firmware/CloseOpenHand"
case "${1:-compile}" in
    compile)
        libraries=()
        if [[ -d "$HOME/.arduino15/libraries/Servo" ]]; then
            libraries+=(--library "$HOME/.arduino15/libraries/Servo")
        fi
        "$cli" compile --fqbn "$board" --build-path "$root/build" "${libraries[@]}" "$sketch"
        ;;
    upload)
        if [[ $# != 2 ]]; then echo "Usage: ./firmware.sh upload /dev/ttyACM0" >&2; exit 1; fi
        "$cli" upload --fqbn "$board" --port "$2" --input-dir "$root/build" "$sketch"
        ;;
    ports) "$cli" board list ;;
    *) echo 'Usage: ./firmware.sh {compile|ports|upload PORT}' >&2; exit 1 ;;
esac
