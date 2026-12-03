"""Bind the remapped W2.60 launcher to the same motion and STOP protocol."""
import os
from pathlib import Path
import sys
from runtime import HERE
from w266_stop_control import write_record

run, patrol=map(Path,sys.argv[1:3])
pid=int(sys.argv[3])
if run.name!=patrol.name or run.name!=os.environ.get("W260_RUN_TOKEN"):
    raise SystemExit("Formal patrol identity mismatch")
(run/"logs").mkdir(parents=True)
write_record(run/"run_meta.json",{"run_id":run.name,"run_token":run.name,"pid":pid,"state":"READY",
                                 "profile":"formal","patrol_dir":str(patrol)})
(run/"READY").write_text(run.name+"\n")
