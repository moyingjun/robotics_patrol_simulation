"""Exercise a reversible obstacle in this candidate's idle Gazebo world."""
import json
from pathlib import Path
import subprocess
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

HOME = Path(__file__).resolve().parent
BASE = "http://127.0.0.1:8851"
ID = "w26710_probe_observation_block"

def active_paths(rid):
    markers = HOME / "raw" / rid / "runtime-paths.json"
    if markers.is_file():
        paths = json.loads(markers.read_text())
        if Path(paths["control"]).is_dir():
            return Path(paths["control"]), Path(paths["data"])
    return HOME / "runs" / rid, HOME / "runtime-data" / rid


def mission(endpoint, data=None):
    req = Request(BASE + "/api/mission/" + endpoint, None if data is None else json.dumps(data).encode(),
                  headers={"Origin": BASE, "Content-Type": "application/json"})
    try:
        with urlopen(req, timeout=50) as response:
            return response.status, json.load(response)
    except HTTPError as error:
        try:
            return error.code, json.load(error)
        except ValueError:
            return error.code, {"error": error.reason}


def main():
    rid = (HOME / "raw/live.run").read_text().strip()
    run, _ = active_paths(rid)
    meta = json.loads((run / "run_meta.json").read_text())
    pid = str(meta["pid"])
    assert meta["profile"] == "formal" and meta["run_id"] == rid
    assert Path("/proc/self/ns/net").readlink() != Path(f"/proc/{pid}/ns/net").readlink()
    launch = ["nsenter", "--target", pid, "--user", "--mount", "--net", "--preserve-credentials",
              "env", f"GZ_PARTITION=w26710_{rid}", "GZ_IP=127.0.0.1", "bash", "-c",
              'source /opt/ros/jazzy/setup.bash; exec gz "$@"', "gz"]
    report = HOME / "raw/obstacle-idle-nav2.json"
    results = {"run_id": rid, "scope": "REAL_GAZEBO_NAV2_IDLE_ONLY", "checks": []}

    def entry(stage, **row):
        results["checks"].append({"stage": stage, "monotonic": time.monotonic(), **row})
        report.write_text(json.dumps(results, ensure_ascii=False, indent=2))

    def idle():
        status, state = mission("state")
        return status == 200 and state["run_id"] == rid and state["motion"].get("state") == "IDLE"

    def check(stage):
        code, state = mission("plan", {"instruction": "巡检 B1 货架，完成后返回 HOME。", "parser": "RULES"})
        entry(stage, http_status=code, data=state)
        return code

    def gz(service, req_type, body):
        process = subprocess.run([*launch, "service", "-s", f"/world/default/{service}", "--timeout", "3500",
                                  "--reqtype", req_type, "--reptype", "gz.msgs.Boolean", "--req", body],
                                 text=True, capture_output=True, timeout=9)
        entry(service, returncode=process.returncode, output=process.stdout.strip(), error=process.stderr.strip())
        return process.returncode == 0 and "data: true" in process.stdout

    if not idle() or check("baseline") != 200 or not idle():
        entry("skipped", reason="candidate not idle or baseline unavailable")
        return
    source = json.loads((HOME.parent / "inventory_mapping/routes/w257_patrol_slam.json").read_text())
    target = next(p for p in source["stations"] if p["target"] == "B1")
    wx, wy = target["world"]
    sdf = f"""<sdf version='1.8'><model name='{ID}'><static>true</static>
    <pose>{wx} {wy} 0.4 0 0 0</pose><link name='body'>
    <collision name='box'><geometry><box><size>0.92 0.92 0.8</size></box></geometry></collision>
    <visual name='box'><geometry><box><size>0.92 0.92 0.8</size></box></geometry></visual>
    </link></model></sdf>"""
    entry("obstacle_pose", pose_world=[wx, wy], station=target["name"])
    try:
        if not gz("create", "gz.msgs.EntityFactory", "sdf: " + json.dumps(sdf)):
            return
        for _ in range(5):
            time.sleep(1.5)
            if not idle():
                entry("interrupted", reason="operator began a run")
                break
            if check("obstacle_active") != 200:
                break
    finally:
        gz("remove", "gz.msgs.Entity", f"name: {json.dumps(ID)} type: MODEL")
    if idle():
        time.sleep(2)
        check("obstacle_removed")


if __name__ == "__main__":
    main()
