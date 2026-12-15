#!/usr/bin/env bash
# REFLEX Breath wrapper. Run from any directory. Writes only under breath/. Simulated pump only.
#   bash breath.sh                    DEMO: build, live QNX monitor (checks both sensors), monitoring starts
#                                     at once, monitor + nurse station open. Notify-only: nothing pauses; a
#                                     breathing signal flat for 10 s sends a minor notification to the nurse
#   bash breath.sh live               full pump interlock: two sensors on a person, console at http://127.0.0.1:8765
#   bash breath.sh live-fixed         the same with the fixed-priority channel (burst comparison)
#   bash breath.sh synthetic          QNX monitor with generated breathing (apnea, see-saw, slow buttons)
#   bash breath.sh demo               laptop only, generated breathing, no QNX timing
#   bash breath.sh rehearsal          laptop only, automated run through every pause reason
#   bash breath.sh exercise           QNX, generated breathing, automated run through every pause reason
#   bash breath.sh exercise-notify    QNX, generated breathing, automated check of the notify-only demo
#   bash breath.sh burst fixed|inherit   QNX, generated breathing, one P20 burst in a fresh session
#   bash breath.sh bedside            LED and button check on the Pi (watch the LED, then press the button)
#   bash breath.sh test | build | probe
#   bash breath.sh capture | analyze RAW.csv   (step 1 signal check tools)
# Each session gets a new folder under breath/runs. RUN_ID overrides its name. PORT changes the port.
# Bedside: LED_GPIO (default 17, pin 11) and BUTTON_GPIO (default 27, pin 13), -1 for none. BED labels
# notifications (default "Bed 1"). NOTIFY_URL (optional) also posts alarms to an ntfy-style webhook.
set -euo pipefail
cd "$(dirname "$0")"
cpu="${CPU:-0}"
PI="${PI:-qnxpi}"     # your SSH alias for the Pi
device="${I2C_DEVICE:-/dev/i2c1}"
need_pi() {
  if [[ ! "${PI:-}" =~ ^([a-zA-Z0-9_.]+@)?[a-zA-Z0-9][a-zA-Z0-9_.-]*$ ]]; then
    echo 'Set PI to your existing SSH alias or user@hostname.' >&2; exit 2
  fi
}
need_qcc() {
  if ! command -v qcc >/dev/null; then
    local envfile="" f
    for f in "${QNX_ENV:-}" "$HOME/qnx800/qnxsdp-env.sh" "$HOME/qnx/qnx800/qnxsdp-env.sh" "$PWD/../qnx800/qnxsdp-env.sh" \
             "$PWD/../../qnx/qnx800/qnxsdp-env.sh" "$PWD/../../../qnx/qnx800/qnxsdp-env.sh"; do
      [[ -n "$f" && -f "$f" ]] && { envfile="$f"; break; }
    done
    [[ -n "$envfile" ]] || { echo 'Source qnxsdp-env.sh or export QNX_ENV first.' >&2; exit 2; }
    set +u
    # shellcheck source=/dev/null
    source "$envfile"
    set -u
  fi
  command -v qcc >/dev/null
}
fresh_host_build() { make -C breath --no-print-directory all >/dev/null; }
port_free() {
  python3 - "$1" <<'PY'
import socket, sys
s = socket.socket()
try:
    s.bind(('127.0.0.1', int(sys.argv[1])))
except OSError:
    sys.exit('Port %s is busy: stop the other console (Ctrl+C) or set PORT.' % sys.argv[1])
PY
}
session_dir() {  # fresh evidence folder: breath/runs/<name>[-N]
  local base="${RUN_ID:-$1}" n=1 d
  case "$base" in *[!a-zA-Z0-9_-]*|'') echo "Invalid RUN_ID" >&2; exit 2;; esac
  d="breath/runs/$base"
  while [[ -e "$d" ]]; do n=$((n + 1)); d="breath/runs/$base-$n"; done
  printf '%s\n' "$d"
}
console() {
  python3 breath/console.py --port "${PORT:-8765}" --led "${LED_GPIO:-17}" --button "${BUTTON_GPIO:-27}" --bed "${BED:-Bed 1}" "$@"
}
fresh_pi_build() {
  if [[ ! -x breath/build/breath-pi || breath/src/monitor.c -nt breath/build/breath-pi ]]; then
    need_qcc
    make -C breath qnx
  fi
}
case "${1:-start}" in
  start)
    need_pi; fresh_pi_build; fresh_host_build; port_free "${PORT:-8765}"
    # The monitor reads both sensor identities itself before it starts (printed above the URLs).
    if ! console --target "$PI" --cpu "$cpu" --source imu --device "$device" --policy "${POLICY:-inherit}" \
      --notify-only --auto-begin --open --out "$(session_dir "notify-${POLICY:-inherit}")"; then
      echo "If a sensor line above says it was not found: power the Pi down, then check pins 1, 3, 5, 6 and AD0 of B to 3.3 V." >&2; exit 3
    fi
    ;;
  bedside)
    need_pi; fresh_pi_build
    console --target "$PI" --cpu "$cpu" --source bedside
    ;;
  test)
    make -C breath test
    ;;
  build)
    need_qcc
    make -C breath qnx
    file breath/build/breath-pi
    ;;
  probe)
    need_pi; fresh_pi_build
    python3 breath/console.py --source probe --target "$PI" --cpu "$cpu" --device "$device"
    ;;
  live|live-fixed)
    need_pi; fresh_pi_build; port_free "${PORT:-8765}"
    policy=inherit; [[ "$1" == live-fixed ]] && policy=fixed
    console --target "$PI" --cpu "$cpu" --source imu --device "$device" --policy "$policy" --out "$(session_dir "live-$policy")"
    ;;
  synthetic)
    need_pi; fresh_pi_build; port_free "${PORT:-8765}"
    console --target "$PI" --cpu "$cpu" --source synth --policy "${POLICY:-inherit}" --notify-only --out "$(session_dir "synthetic-${POLICY:-inherit}")"
    ;;
  demo)
    fresh_host_build; port_free "${PORT:-8765}"
    console --notify-only --auto-begin --out "$(session_dir demo)"
    ;;
  rehearsal)
    fresh_host_build
    console --exercise full --out "$(session_dir rehearsal)"
    ;;
  exercise)
    need_pi; fresh_pi_build
    console --target "$PI" --cpu "$cpu" --source synth --policy "${POLICY:-inherit}" --exercise full --out "$(session_dir "exercise-${POLICY:-inherit}")"
    ;;
  exercise-notify)
    need_pi; fresh_pi_build
    console --target "$PI" --cpu "$cpu" --source synth --policy "${POLICY:-inherit}" --exercise notify --out "$(session_dir "exercise-notify-${POLICY:-inherit}")"
    ;;
  burst)
    policy="${2:?Give fixed or inherit}"
    [[ "$policy" == fixed || "$policy" == inherit ]] || { echo "Give fixed or inherit" >&2; exit 2; }
    need_pi; fresh_pi_build
    console --target "$PI" --cpu "$cpu" --source synth --policy "$policy" --exercise burst --out "$(session_dir "breath-burst-$policy")"
    ;;
  capture)
    need_pi; fresh_pi_build
    run_id="${RUN_ID:-capture-$(date +%Y%m%d-%H%M%S)}"
    case "$run_id" in *[!a-zA-Z0-9_-]*|'') echo "Invalid RUN_ID" >&2; exit 2;; esac
    out="breath/runs/$run_id"
    [[ ! -e "$out" ]] || { echo "$out exists. Pick a new RUN_ID." >&2; exit 2; }
    python3 breath/capture.py --target "$PI" --cpu "$cpu" --device "$device" --lead "${LEAD:-15}" --out "$out"
    ;;
  analyze)
    raw="${2:?Give the raw.csv to analyse}"
    read -r lo hi <<<"${BAND:-0.1 1.0}"
    page="$(dirname "$raw")/signal-${lo}-${hi}Hz-$(date +%H%M%S).html"
    python3 breath/capture.py --analyze "$raw" --band "$lo" "$hi" --out "$page"
    ;;
  *) echo "Use (nothing) | live | live-fixed | synthetic | demo | rehearsal | exercise | exercise-notify | burst fixed|inherit | bedside | test | build | probe" >&2; exit 2;;
esac
