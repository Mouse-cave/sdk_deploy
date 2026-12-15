# Source after the ROS 2 Jazzy setup in a fresh bash shell.
_s10_prefix="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)" || return
export AMENT_PREFIX_PATH="$_s10_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$_s10_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
unset _s10_prefix
