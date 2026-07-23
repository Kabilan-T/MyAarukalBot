#!/usr/bin/env bash
# source aarukal_ws/env.sh  (must be sourced, not run)

if [ -n "$CONDA_SHLVL" ]; then
    while [ "$CONDA_SHLVL" -gt 0 ]; do
        conda deactivate
    done
elif [ -n "$VIRTUAL_ENV" ] && command -v deactivate >/dev/null 2>&1; then
    deactivate
fi

export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_SHLVL CONDA_PROMPT_MODIFIER
unset VIRTUAL_ENV PYTHONPATH PYTHONHOME

source /opt/ros/jazzy/setup.bash

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export AARUKAL_WS="$WS_DIR"
if [ -f "$WS_DIR/install/setup.bash" ]; then
    source "$WS_DIR/install/setup.bash"
else
    echo "env.sh: install/setup.bash not found - run colcon build first" >&2
fi
