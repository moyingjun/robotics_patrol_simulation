#!/usr/bin/env bash
# W2.57 — Nav2 patrol on the SLAM-built map (16-slot warehouse).
#
# run_w257_live.sh already defaults to the SLAM-map variant; this wrapper pins
# the W2.57 values explicitly so the console has one stable entry point, and
# allows overriding the rendered map PNG with W257_MAP_PNG.
#
#   map      maps/slam/w257_slam_map.yaml
#   params   config/nav2_params_w257_slam.yaml   (AMCL initial pose (0,0,0))
#   route    routes/w257_patrol_slam.json        (map = world + (2.6, 0))
#   offset   2.6, 0.0  -> vision converts world = map - offset
here=$(cd "$(dirname "$0")" && pwd)
w257=$(cd "$here/.." && pwd)

export W257_MAP_YAML=${W257_MAP_YAML:-$w257/maps/slam/w257_slam_map.yaml}
export W257_MAP_PNG=${W257_MAP_PNG:-$w257/maps/slam/w257_slam_map.png}
export W257_NAV2_PARAMS=${W257_NAV2_PARAMS:-$w257/config/nav2_params_w257_slam.yaml}
export W257_MAP_OFFSET_X=${W257_MAP_OFFSET_X:-2.6}
export W257_MAP_OFFSET_Y=${W257_MAP_OFFSET_Y:-0.0}
export W257_ROUTE=${W257_ROUTE:-$w257/routes/w257_patrol_slam.json}

exec bash "$w257/ready/run_w257_live.sh"
