#!/bin/bash
_JXG_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JXG_ENV="${JXG_ENV:-$_JXG_SELF_DIR/jxg.env}"
# shellcheck disable=SC1090
[ -r "$JXG_ENV" ] && . "$JXG_ENV"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source "$JXG_INSTALL/setup.bash"
exec python3 "$JXG_SCRIPTS/brain_relay.py"
