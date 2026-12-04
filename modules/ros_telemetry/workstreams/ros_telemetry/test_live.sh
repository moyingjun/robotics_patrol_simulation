#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
outer_net=$(readlink /proc/self/ns/net)
export ROS_LOG_DIR
ROS_LOG_DIR=$(mktemp -d /tmp/c6-ros-log.XXXXXX)
trap 'rm -r -- "$ROS_LOG_DIR"' EXIT
unshare -Urnm --propagation private bash -ec '
    ip link set lo up
    mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid c6-shm /dev/shm
    test "$(readlink /proc/self/ns/net)" != "$1"
    source /opt/ros/jazzy/setup.bash
    source /tmp/w267c0r2-nav2/install/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=198 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export GZ_IP=127.0.0.1 GZ_PARTITION="c6-telemetry-$$" PYTHONDONTWRITEBYTECODE=1
    if [ "$3" = fixture ]; then exec python3 "$2/test_dds.py"; fi
    if [ "$3" = mppi ]; then
        ulimit -c 0
        build=$(mktemp -d /tmp/c6-mppi.XXXXXX)
        trap "rm -r -- \"$build\"" EXIT
        cmake -S "$2/mppi_test" -B "$build" -DCMAKE_BUILD_TYPE=Release
        cmake --build "$build" --parallel 2
        python3 "$2/test_mppi.py" "$build/c6_mppi_fixture"
        exit
    fi
    exec python3 "$2/test_live.py" "${@:3}"
' c6 "$outer_net" "$here" "$@"
