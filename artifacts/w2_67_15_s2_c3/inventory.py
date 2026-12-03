"""Aggregate only accepted, pose-bound W2.57 station observations."""
from collections import Counter
import json

import w257_inventory as w257


def commit(run, windows, scene):
    rows = []
    for frames in windows.values():
        rows.extend(frames)
    evidence = run / "patrol" / "accepted_frames.jsonl"
    with evidence.open("w", encoding="utf-8") as stream:
        for frame in rows:
            stream.write(json.dumps(frame, ensure_ascii=False) + "\n")
    result = w257.build(evidence, run / "patrol" / "inventory_w257.json", "SCN-A",
                        rc=scene, plan=w257.load_plan())
    reference = w257.load_plan()["slot_assignment"]
    observed = {row["slot_id"]: row for row in result["slots"]}
    identities = []
    for item in scene["bins"]:
        object_id = item["object_id"]
        expected, = (sid for sid, row in reference.items() if row.get("object_id") == object_id)
        seen = [sid for sid, row in observed.items()
                if row["state"] == w257.OCCUPIED and row["object_id"] == object_id]
        if len(seen) > 1:
            status = "DUPLICATE"
        elif seen:
            status = "VERIFIED" if seen[0] == expected else "WRONG_LOCATION"
        elif observed[expected]["state"] == w257.UNKNOWN:
            status = "UNVERIFIED"
        else:
            status = "MISSING"
        identities.append({"object_id": object_id, "sku_id": item["sku_id"],
                           "marker_id": item["marker_id"], "expected_slot": expected,
                           "observed_slots": seen, "status": status})
    result["identities"] = identities
    result["identity_counts"] = dict(Counter(row["status"] for row in identities))
    result["observations"] = [{"station": name, "frames": len(frames),
                               "first_sim": frames[0]["sim_stamp"], "last_sim": frames[-1]["sim_stamp"]}
                              for name, frames in windows.items()]
    result["unknown_slots"] = [{"slot_id": r["slot_id"], "reason": r["unknown_reason"]}
                               for r in result["slots"] if r["state"] == w257.UNKNOWN]
    result["anomalies"].extend({"type": "DUPLICATE_IDENTITY", "object_id": row["object_id"],
                                "observed_slots": row["observed_slots"]}
                               for row in identities if row["status"] == "DUPLICATE")
    result["anomaly_counts"] = dict(Counter(row["type"] for row in result["anomalies"]))
    return result
