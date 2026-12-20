#!/bin/zsh
set -e
cd "$(dirname "$0")"
if [[ ! -x .venv/bin/python ]]; then
    printf '%s\n' '请先按 README.md 安装仿真环境。'
    exit 1
fi
export PATH="/opt/homebrew/bin:/usr/local/bin:$PATH"
# The arms-only view does not load the driving libraries.
for arg in "$@"; do
    if [[ "$arg" == --arms ]]; then
        exec .venv/bin/python drive_app.py "$@"
    fi
done
controller="${GKD_CONTROL_DIR:-../../GKD_Control}"
if [[ ! -f "$controller/sim/heavy.hpp" ]]; then
    printf '未找到外部底盘项目 %s，请用 GKD_CONTROL_DIR 指定其目录。\n' "$controller" >&2
    exit 1
fi
make -C "$controller" heavy
.venv/bin/python fusion_build.py
exec .venv/bin/python drive_app.py "$@"
