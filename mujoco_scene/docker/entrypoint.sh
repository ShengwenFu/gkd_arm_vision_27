#!/bin/bash
set -euo pipefail
if [[ ! -f private_heavy/REVISION ]]; then
    echo '请先在宿主机用 fusion_build.py --archive 导入授权的私有模型。' >&2
    exit 1
fi
make -C "${GKD_CONTROL_DIR:-/game/GKD_Control}" test-heavy
python fusion_build.py
if [[ ${1:-play} == verify ]]; then
    exec python verify_game.py --output /tmp/results
fi
pids=()
cleanup() {
    trap - EXIT TERM INT
    if ((${#pids[@]})); then
        kill "${pids[@]}" 2>/dev/null || true
        wait || true
    fi
}
trap cleanup EXIT
trap 'exit 143' TERM
trap 'exit 130' INT
Xvfb "$DISPLAY" -screen 0 1440x900x24 -nolisten tcp -ac &
pids+=("$!")
for ((i=0;i<100;i++)); do
    if xdpyinfo >/dev/null 2>&1; then break; fi
    sleep .1
done
xdpyinfo >/dev/null
openbox &
pids+=("$!")
x11vnc -display "$DISPLAY" -localhost -nopw -forever -shared -rfbport 5900 -noxdamage &
pids+=("$!")
/usr/bin/websockify --web=/usr/share/novnc 8080 localhost:5900 &
pids+=("$!")
python drive_app.py &
pids+=("$!")
wait -n "${pids[@]}"
