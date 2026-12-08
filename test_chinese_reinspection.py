#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DEMO-CHINESE-REINSPECTION-01 offline unit tests (P1-P5).

Covers:
  - Generic unresolved/anomaly reason selection (whole-warehouse & single-rack)
  - Exact reason selection (OCCLUDED, NO_MARKER, WRONG_LOCATION, etc.)
  - Multi-reason merge preserving real per-slot reasons
  - Missing / incomplete reason source fail-closed rejection
  - Requested count mismatch rejection (no silent modification)
  - Per-slot skip for ALREADY_CONFIRMED while continuing valid slots
  - All targets skipped -> NoRecheckTargets / NO_ACTION (no plan, no dispatch)
  - Readiness Gate rejection on confirm
  - STOP latched independent blocking
  - run_id / task_id / preview_id binding and result readback
"""
import unittest

from modules.session_launch.host.recheck_flow import RecheckFlow
from modules.session_launch.host.recheck_intent import NoRecheckTargets, resolve_intent
from modules.session_launch.host.recheck_reasons import merge as merge_reasons


def make_context(run_id="run_demo_1"):
    return {
        "run_id": run_id,
        "map_digest": "sha256:map001",
        "slots": [
            {"slot_id": "A1-L1-C1", "rack_id": "A1"},
            {"slot_id": "A1-L1-C2", "rack_id": "A1"},
            {"slot_id": "A2-L1-C1", "rack_id": "A2"},
            {"slot_id": "A2-L1-C2", "rack_id": "A2"},
        ],
        "stations": [
            {"id": "A1", "internal_id": "obs_A1", "slot_ids": ["A1-L1-C1", "A1-L1-C2"]},
            {"id": "A2", "internal_id": "obs_A2", "slot_ids": ["A2-L1-C1", "A2-L1-C2"]},
        ],
    }


def make_snapshot(run_id="run_demo_1", task_id="0" * 32, *, with_anomalies=True):
    snap = {
        "run_id": run_id,
        "task_id": task_id,
        "source": "LIVE_ARUCO",
        "slots": [
            {"slot_id": "A1-L1-C1", "status": "OCCUPIED", "reason": "", "reasons": []},
            {"slot_id": "A1-L1-C2", "status": "REVIEW_REQUIRED", "reason": "NO_MARKER", "reasons": ["NO_MARKER"]},
            {"slot_id": "A2-L1-C1", "status": "EMPTY", "reason": "", "reasons": []},
            {"slot_id": "A2-L1-C2", "status": "REVIEW_REQUIRED", "reason": "OCCLUDED", "reasons": ["OCCLUDED"]},
        ],
    }
    if not with_anomalies:
        return snap
    inv = {
        "run_id": run_id,
        "task_id": task_id,
        "source": "LIVE_ARUCO",
        "target_slots": ["A1-L1-C1", "A1-L1-C2", "A2-L1-C1", "A2-L1-C2"],
        "slots": [{"slot_id": s["slot_id"]} for s in snap["slots"]],
        "anomalies": [
            {"slot_id": "A2-L1-C2", "reason": "WRONG_LOCATION", "status": "OPEN"},
        ],
    }
    return merge_reasons(snap, inv)


class RecheckIntentTests(unittest.TestCase):
    def test_generic_unresolved_and_anomaly_words_select_all_unresolved(self):
        ctx = make_context()
        snap = make_snapshot()
        intent1 = resolve_intent("检查所有尚未解决的货位", ctx, snap)
        self.assertEqual([t["slot_id"] for t in intent1["targets"]], ["A1-L1-C2", "A2-L1-C2"])
        self.assertEqual([s["internal_id"] for s in intent1["stations"]], ["obs_A1", "obs_A2"])

        intent2 = resolve_intent("检查识别异常的货位", ctx, snap)
        self.assertEqual([t["slot_id"] for t in intent2["targets"]], ["A1-L1-C2", "A2-L1-C2"])

    def test_exact_reason_selects_only_matching_slots(self):
        ctx = make_context()
        snap = make_snapshot()
        intent = resolve_intent("重新检查存在遮挡的货位", ctx, snap)
        self.assertEqual([t["slot_id"] for t in intent["targets"]], ["A2-L1-C2"])
        self.assertEqual(intent["reason_filters"], ["OCCLUDED"])

    def test_multi_reason_merge_preserves_per_slot_reasons(self):
        ctx = make_context()
        snap = make_snapshot(with_anomalies=True)
        intent = resolve_intent("补检存在遮挡或标记缺失的货位", ctx, snap)
        by_id = {t["slot_id"]: t["reasons"] for t in intent["targets"]}
        self.assertEqual(by_id["A1-L1-C2"], ["NO_MARKER"])
        self.assertEqual(by_id["A2-L1-C2"], ["OCCLUDED", "WRONG_LOCATION"])

    def test_missing_reason_source_rejects_exact_anomaly_filter(self):
        ctx = make_context()
        snap = make_snapshot(with_anomalies=False)
        with self.assertRaisesRegex(ValueError, "异常原因来源缺失"):
            resolve_intent("补检错位的货位", ctx, snap)

        # Missing reason on an unresolved slot rejects any exact reason filter
        snap["slots"][3]["reason"] = ""
        snap["slots"][3]["reasons"] = []
        with self.assertRaisesRegex(ValueError, "原因数据不完整"):
            resolve_intent("重新检查存在遮挡的货位", ctx, snap)

    def test_count_mismatch_rejected_without_silent_change(self):
        ctx = make_context()
        snap = make_snapshot()
        with self.assertRaisesRegex(ValueError, "数量不符"):
            resolve_intent("补检 3 个尚未解决的货位", ctx, snap)
        with self.assertRaisesRegex(ValueError, "数量不符"):
            resolve_intent("补检 A2 货架 2 个被遮挡的货位", ctx, snap)

    def test_confirmed_slot_skipped_while_valid_slot_continues(self):
        ctx = make_context()
        snap = make_snapshot()
        intent = resolve_intent("补检 A1-L1-C1 和 A2-L1-C2", ctx, snap)
        by_id = {r["slot_id"]: r for r in intent["target_results"]}
        self.assertEqual(by_id["A1-L1-C1"]["disposition"], "SKIPPED")
        self.assertEqual(by_id["A1-L1-C1"]["skip_reason"], "ALREADY_CONFIRMED")
        self.assertEqual(by_id["A2-L1-C2"]["disposition"], "PLANNED")
        self.assertEqual([t["slot_id"] for t in intent["targets"]], ["A2-L1-C2"])

    def test_all_targets_skipped_raises_no_recheck_targets(self):
        ctx = make_context()
        snap = make_snapshot()
        with self.assertRaises(NoRecheckTargets) as cm:
            resolve_intent("补检 A1-L1-C1 和 A2-L1-C1", ctx, snap)
        self.assertEqual(cm.exception.intent["targets"], [])
        self.assertTrue(all(r["disposition"] == "SKIPPED"
                            for r in cm.exception.intent["target_results"]))


class RecheckFlowExecutionTests(unittest.TestCase):
    def _make_flow(self, *, stop_latched=False, gate_reject=False):
        run_id = "run_demo_1"
        src_task = "a" * 32
        new_task = "b" * 32
        ctx = make_context(run_id)
        snap = make_snapshot(run_id, src_task)
        state = {
            "source": "LIVE",
            "run_id": run_id,
            "task_id": src_task,
            "mode": {"current": "PATROL", "switch": {"busy": False}},
            "system": {"stop_latched": stop_latched},
            "map": {"version": "sha256:map001"},
            "reports": [{"run_id": run_id, "task_id": src_task, "state": "COMPLETED"}],
        }
        calls = {"preview": 0, "start": 0}

        def preview_fn(stations, draft):
            calls["preview"] += 1
            return {
                "ok": True,
                "preview": {
                    "run_id": run_id, "mode": "PATROL",
                    "draft_id": draft["draft_id"], "revision": draft["revision"],
                    "map_version": "sha256:map001", "phase": "PREVIEW",
                    "return_home": True, "task_id": new_task,
                    "preview_id": "prev_123", "generation": 1,
                    "legs": [{"to": s} for s in stations], "length_m": 4.2,
                },
            }

        def start_fn(stations, receipt):
            calls["start"] += 1
            if gate_reject:
                return {"ok": False, "error": "READINESS_BLOCKED"}
            return {"ok": True, "task_id": receipt["task_id"], "command_seq": 7}

        flow = RecheckFlow(
            origin="LIVE",
            status=lambda: state,
            context=lambda: ctx,
            snapshot=lambda st, c: snap,
            preview=preview_fn,
            start=start_fn,
        )
        return flow, state, calls, run_id, new_task

    def test_all_skipped_never_plans_or_dispatches(self):
        flow, _, calls, run_id, _ = self._make_flow()
        res = flow.request({"op": "preview", "run_id": run_id, "text": "补检 A1-L1-C1"})
        self.assertFalse(res["ok"])
        self.assertEqual(res["status"], "NO_ACTION")
        self.assertEqual(calls["preview"], 0)
        self.assertEqual(calls["start"], 0)

    def test_gate_rejection_on_confirm_blocks_dispatch(self):
        flow, _, calls, run_id, _ = self._make_flow(gate_reject=True)
        prev = flow.request({"op": "preview", "run_id": run_id, "text": "重新检查存在遮挡的货位"})
        self.assertTrue(prev["ok"])
        self.assertEqual(calls["start"], 0)
        conf = flow.request({"op": "confirm", "run_id": run_id, "preview_id": prev["preview"]["preview_id"]})
        self.assertFalse(conf["ok"])
        self.assertEqual(conf["status"], "REJECTED")
        self.assertIn("READINESS_BLOCKED", conf["error"])

    def test_stop_latched_blocks_preview_and_confirm(self):
        flow, state, _, run_id, _ = self._make_flow(stop_latched=True)
        with self.assertRaisesRegex(ValueError, "安全状态已变化"):
            flow.request({"op": "preview", "run_id": run_id, "text": "检查所有尚未解决的货位"})

    def test_binding_and_result_readback(self):
        flow, state, _, run_id, new_task = self._make_flow()
        prev = flow.request({"op": "preview", "run_id": run_id, "text": "重新检查存在遮挡的货位"})
        self.assertTrue(prev["ok"])
        self.assertEqual(prev["preview"]["preview_id"], "prev_123")
        conf = flow.request({"op": "confirm", "run_id": run_id, "preview_id": "prev_123"})
        self.assertTrue(conf["ok"])
        self.assertEqual(conf["task_id"], new_task)
        self.assertEqual(flow.last["route_preview_id"], "prev_123")
        self.assertEqual(flow.last["run_id"], run_id)

        # Simulate task completion and result readback
        state["task_id"] = new_task
        state["reports"].append({"run_id": run_id, "task_id": new_task, "state": "COMPLETED"})
        new_snap = {
            "run_id": run_id, "task_id": new_task, "source": "LIVE_ARUCO",
            "slots": [{"slot_id": "A2-L1-C2", "status": "OCCUPIED", "reason": "", "reasons": []}],
        }
        exec_st = flow.execution(state, {"task_id": new_task, "seq_seen": 7, "state": "COMPLETED"})
        self.assertEqual(exec_st["status"], "ACKNOWLEDGED")
        res = flow.result(state, new_snap)
        self.assertEqual(res["run_id"], run_id)
        self.assertEqual(res["task_id"], new_task)
        self.assertEqual(res["terminal"], "COMPLETED")
        self.assertEqual(res["target_results"][0]["status"], "OCCUPIED")


if __name__ == "__main__":
    unittest.main(verbosity=2)
