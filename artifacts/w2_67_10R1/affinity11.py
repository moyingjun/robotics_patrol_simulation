"""Select one available core for the two latency-sensitive candidate workers."""
import os
from pathlib import Path

allowed = set(os.sched_getaffinity(0))
if len(allowed) < 4:
    raise SystemExit("Need at least four CPUs for the motion/background partition")
last = max(allowed)
text = Path(f"/sys/devices/system/cpu/cpu{last}/topology/thread_siblings_list").read_text().strip()
core = set()
for token in text.split(","):
    start, _, stop = token.partition("-")
    core.update(range(int(start), int(stop or start) + 1))
control = allowed & core
if len(allowed - control) < 2:
    control = {last}
print(",".join(map(str, sorted(control))), ",".join(map(str, sorted(allowed - control))))
