#!/bin/bash
_JXG_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JXG_ENV="${JXG_ENV:-$_JXG_SELF_DIR/jxg.env}"
# shellcheck disable=SC1090
[ -r "$JXG_ENV" ] && . "$JXG_ENV"
export CYCLONEDDS_URI="file://$JXG_ROS_WS/config/jxg_dog_dds.xml"
exec "$JXG_HOME/.local/bin/micromamba" run -n ros bash -c "source '$JXG_INSTALL/setup.bash'; exec '$JXG_SCRIPTS/dog_node_run.sh'"
