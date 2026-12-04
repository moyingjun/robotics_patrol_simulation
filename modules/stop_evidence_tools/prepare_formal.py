"""Prepare a W2.60 launch adapter using the installed Nav2 launch and original core."""
from pathlib import Path
import sys
import yaml
from runtime import HERE, PROJECT
import launch_overlay

formal=PROJECT/"modules/mission_manager"
out=Path(sys.argv[1]).resolve()
out.mkdir(parents=True)
ros_launch=Path("/opt/ros/jazzy/share/nav2_bringup/launch")
nav=launch_overlay.derive((ros_launch/"navigation_launch.py").read_text())
i=nav.index("package='opennav_docking'")
j=nav.index("remappings=remappings,",i)
nav=nav[:j]+"remappings=remappings + [('cmd_vel', 'cmd_vel_dock_disabled')],"+nav[j+len("remappings=remappings,"):]
nav_file=out/"navigation_closeout.launch.py"
nav_file.write_text(nav)
bringup=(ros_launch/"bringup_launch.py").read_text()
old="os.path.join(launch_dir, 'navigation_launch.py')"
assert bringup.count(old)==1
(out/"bringup_closeout.launch.py").write_text(bringup.replace(old,repr(str(nav_file))))
terrain=PROJECT/"modules/inventory_mapping/config/nav2_params_w257_slam.yaml"
params=yaml.safe_load(terrain.read_text())
params["bt_navigator"]["ros__parameters"]["default_server_timeout"]=250
params["collision_monitor"]["ros__parameters"]["stop_pub_timeout"]=60.0
(out/"nav2_closeout.yaml").write_text(yaml.safe_dump(params,sort_keys=False))
entry=(formal/"ready/run_w260_live.sh").read_text()
patch={
    'here=$(cd "$(dirname "$0")" && pwd)': f'here="{formal/"ready"}"',
    "ros2 launch nav2_bringup bringup_launch.py": f'ros2 launch "{out/"bringup_closeout.launch.py"}"',
    'note "patrol manager node (W2.60: retries / pause / checkpoint / breaker)"':
        'export W266_RUN_TOKEN="$run_id"\n'
        'motion_run="$CLOSEOUT_FORMAL_RUN"\n'
        'python3 -B "$CLOSEOUT_DIR/formal_meta.py" "$motion_run" "$out" "$$" || exit 19\n'
        'python3 -B "$CLOSEOUT_DIR/arbiter.py" "$motion_run" >"$motion_run/logs/motion_arbiter.log" 2>&1 9>&- &\n'
        'pids+=($!)\n'
        'python3 -B "$CLOSEOUT_DIR/stop_worker.py" "$motion_run" >"$motion_run/logs/stop_worker.log" 2>&1 9>&- &\n'
        'pids+=($!)\n'
        'note "patrol manager node (W2.60: retries / pause / checkpoint / breaker)"',
    "exec python3 w260_patrol_node.py": 'exec python3 -B "$CLOSEOUT_DIR/formal_patrol.py"',
}
for a,b in patch.items():
    assert entry.count(a)==1,a
    entry=entry.replace(a,b)
(out/"run_w260_live.sh").write_text(entry)
