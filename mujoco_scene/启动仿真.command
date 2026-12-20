#!/bin/zsh
set -e
cd "$(dirname "$0")"
if [[ ! -x .venv/bin/python ]]; then
    printf '%s\n' '找不到本地 Python 环境，请按 README.md 中的步骤安装。'
    exit 1
fi
exec .venv/bin/python app.py "$@"
