#!/usr/bin/env bash
# Install only in the named handeye environment. Run before the first activation.
set -eu
prefix=${CONDA_PREFIX:?Run with conda run -n robot-handeye}
if [[ ${prefix##*/} != robot-handeye ]]; then
    echo '请使用 conda run -n robot-handeye bash scripts/install_conda_hooks.sh' >&2
    exit 1
fi

mkdir -p "$prefix/etc/conda/activate.d" "$prefix/etc/conda/deactivate.d"
cat > "$prefix/etc/conda/activate.d/robot-handeye.sh" <<'ACTIVATE'
# Save unset and empty paths separately, including across child shells.
if [ -z "${_ROBOT_HANDEYE_ACTIVE-}" ]; then
    export _ROBOT_HANDEYE_ACTIVE=1
    if [ "${PYTHONPATH+x}" = x ]; then
        export _ROBOT_HANDEYE_PYTHONPATH="$PYTHONPATH"
    fi
    if [ "${LD_LIBRARY_PATH+x}" = x ]; then
        export _ROBOT_HANDEYE_LD_LIBRARY_PATH="$LD_LIBRARY_PATH"
    fi
fi
unset PYTHONPATH LD_LIBRARY_PATH
ACTIVATE

cat > "$prefix/etc/conda/deactivate.d/robot-handeye.sh" <<'DEACTIVATE'
if [ "${_ROBOT_HANDEYE_ACTIVE-}" = 1 ]; then
    unset PYTHONPATH LD_LIBRARY_PATH
    if [ "${_ROBOT_HANDEYE_PYTHONPATH+x}" = x ]; then
        export PYTHONPATH="$_ROBOT_HANDEYE_PYTHONPATH"
    fi
    if [ "${_ROBOT_HANDEYE_LD_LIBRARY_PATH+x}" = x ]; then
        export LD_LIBRARY_PATH="$_ROBOT_HANDEYE_LD_LIBRARY_PATH"
    fi
    unset _ROBOT_HANDEYE_ACTIVE _ROBOT_HANDEYE_PYTHONPATH _ROBOT_HANDEYE_LD_LIBRARY_PATH
fi
DEACTIVATE
