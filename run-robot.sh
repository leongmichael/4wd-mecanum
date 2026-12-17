#!/bin/sh

set -eu

cd "$(dirname "$0")"

for service in robot-controller.service robot-web.service; do
    if systemctl is-active --quiet "$service"; then
        printf '%s is active; stop it before using this launcher.\n' "$service" >&2
        exit 1
    fi
done

controller=./build/robot_controller
if [ ! -x "$controller" ]; then
    printf 'Missing %s; build the controller first.\n' "$controller" >&2
    exit 1
fi

"$controller" &
controller_pid=$!

cleanup() {
    trap - EXIT INT TERM
    if kill -0 "$controller_pid" 2>/dev/null; then
        kill -TERM "$controller_pid" 2>/dev/null || true
        wait "$controller_pid" 2>/dev/null || true
    fi
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

python3 app.py