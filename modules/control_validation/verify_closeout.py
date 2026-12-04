"""Check archived run ownership, frozen configuration and package completeness."""
import ast
import json
from pathlib import Path
import re
import subprocess

from build_dataset import load

ROOT=Path(__file__).resolve().parent


def main():
    for f in ROOT.glob("*.py"):
        ast.parse(f.read_text(encoding="utf-8"))
    for f in ROOT.glob("*.sh"):
        subprocess.run(["bash","-n",f],check=True)

    frozen=load(ROOT/"raw/frozen-baselines-verified.json")
    expected={"w2_67_11":9286,"w2_67_11R2":32200}
    assert frozen==expected
    baseline=next((ROOT.parent/"w2_67_11R2/runtime").glob("*/nav2_closeout.yaml")).read_bytes()
    configs=list((ROOT/"runtime").glob("*/nav2_closeout.yaml"))
    assert len(configs)==10 and all(f.read_bytes()==baseline for f in configs)
    old=ROOT.parent/"mission_ui_support/missions/b5ae01b162d44649902eddf623d87368"
    assert load(old/"mission.json")["status"]=="PREVIEW" and not (old/"confirmed.json").exists()

    formal={}
    for f in sorted((ROOT/"raw").glob("w260_*")):
        if not f.is_dir():
            continue
        rid=f.name
        log=ROOT/"runtime-data"/rid/"logs/run.log"
        proof=load(ROOT/"runs"/rid/"control/cancel_result.json",{})
        assert (f/"archive-complete").is_file() and "post_teardown_token_pids=0" in log.read_text(encoding="utf-8"),rid
        assert proof.get("ok") is True and proof.get("phase")=="STOPPED_SETTLED",rid
        formal[rid]={"archived":True,"scoped_remaining":0,"stop_phase":proof.get("phase"),"proof_ok":proof.get("ok")}
    assert len(formal)==10
    online={}
    for f in sorted((ROOT/"exploration").glob("w266o_*")):
        if not f.is_dir():
            continue
        stop=load(f/"stop_verification.json",{})
        end=load(f/"release.json",{}).get("teardown",{})
        admission=load(f/"gate_map.json",{})
        blocked=(f/"BLOCKED.json").is_file()
        if blocked:
            assert admission.get("auto_goals_sent") is False and not stop,f.name
        else:
            assert stop.get("ok") is True and stop.get("cancel",{}).get("phase")=="STOPPED_SETTLED",f.name
        assert end.get("ok") is True and end.get("remaining_token_pids")==[] and end.get("port_8848_free") is True,f.name
        online[f.name]={"stop_verified":stop.get("ok"),"teardown":end.get("ok"),
                        "remaining":end.get("remaining_token_pids"),"port_released":end.get("port_8848_free"),
                        "startup_blocked":blocked}
    assert len(online)==3 and sum(r["startup_blocked"] for r in online.values())==1

    expected_tokens={f"W260_RUN_TOKEN={rid}".encode() for rid in formal}
    expected_tokens.update(f"GZ_PARTITION=w26711r3_explore_{rid}".encode() for rid in online)
    remaining=[]
    for p in Path("/proc").iterdir():
        if not p.name.isdigit():
            continue
        try:
            if expected_tokens.intersection((p/"environ").read_bytes().split(b"\0")):
                remaining.append(int(p.name))
        except OSError:
            continue
    assert not remaining,remaining
    listening=subprocess.check_output(["ss","-H","-ltn","sport = :8856"],text=True).strip()
    assert not listening
    subprocess.run(["flock","-n","/tmp/w260_stack.lock","-c","true"],check=True)

    unresolved=[]
    for f in ROOT.glob("*.md"):
        for link in re.findall(r"\]\(([^)]+)\)",f.read_text(encoding="utf-8")):
            if "http" in link or link.startswith("#"):
                continue
            file_part=link.split("#",1)[0]
            if file_part not in {"SHA256SUMS.txt","raw/final-closeout.json"} and not (ROOT/file_part).exists():
                unresolved.append((f.name,link))
    assert not unresolved,unresolved
    result={"frozen_baseline_entries":frozen,"original_preview":"PREVIEW","nav2_byte_identical_scopes":len(configs),
            "owned_running_processes":remaining,"candidate_port_released":True,"shared_lock_available":True,
            "formal":formal,"frontier":online}
    (ROOT/"raw/final-closeout.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(result))


if __name__=="__main__":
    main()
