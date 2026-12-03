#!/usr/bin/env bash
set -eo pipefail

here=$(cd -- "$(dirname -- "$0")" && pwd)
mode=${1:-full}
case "$mode" in smoke|full|stop-probe) ;; *) echo "usage: bash run_c3.sh [smoke|full|stop-probe]" >&2; exit 2;; esac

rid="w267s2c3_$(date -u +%Y%m%dT%H%M%S)_$(cut -c1-8 /proc/sys/kernel/random/uuid)"
dest="$here/runs/$rid"
mkdir -p "$dest"
echo "$mode" > "$dest/mode.txt"
echo "run=$rid mode=$mode evidence=$dest"
exec > >(tee -a "$dest/launcher.log") 2>&1

overlay=${C3_NAV2_OVERLAY:-/tmp/w267c0r2-nav2}
source /opt/ros/jazzy/setup.bash
source "$overlay/install/setup.bash"
export W260_RUN_ID="$rid" W260_RUN_TOKEN="$rid" W266_RUN_TOKEN="$rid"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=198 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_IP=127.0.0.1 GZ_PARTITION="$rid" PYTHONDONTWRITEBYTECODE=1
export PHASE1_OUTER_NET
PHASE1_OUTER_NET=$(readlink /proc/self/ns/net)
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER

{
    echo "kernel=$(uname -r)"
    echo "distro=$(. /etc/os-release && echo "$PRETTY_NAME")"
    echo "boot_id=$(cat /proc/sys/kernel/random/boot_id)"
    echo "ros_distro=$ROS_DISTRO ros_domain=$ROS_DOMAIN_ID gz_partition=$GZ_PARTITION"
    echo "git_head=$(git -C "$overlay/src" rev-parse HEAD)"
    for package in nav2_planner nav2_costmap_2d; do
        prefix=$(ros2 pkg prefix "$package")
        echo "$package=$prefix"
        test "$prefix" = "$overlay/install" || exit 9
    done
    sha256sum "$overlay/install/lib/libnav2_navfn_planner.so" \
              "$overlay/install/lib/libnav2_costmap_2d_core.so"
} >"$dest/host.txt" 2>&1

exec unshare -Urnm --propagation private bash -ec '
    ip link set lo up
    mount -t tmpfs -o mode=1777,size=512M,nodev,nosuid c3-shm /dev/shm
    exec python3 -u -B "$1/stage_a_run.py" "$2" "$3" "$4"
' c3 "$here" "$rid" "$mode" "$dest"
