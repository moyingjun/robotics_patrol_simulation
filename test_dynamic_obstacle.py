#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DEMO-DYNAMIC-OBSTACLE-01 offline unit tests (P1-P6).

Covers:
  - Obstacle spawn & remove (with Gazebo pose readback)
  - Map <-> Gazebo world coordinate transform (MAP_OFFSET = (2.6, 0.0))
  - Idempotent duplicate spawn & duplicate remove
  - Invalid / out-of-bounds / protected-zone coordinate rejection
  - Gazebo service & readback error handling (fail-closed)
  - LiDAR hit & Costmap lethal-cell update + post-remove Costmap recovery
  - Dynamic obstacle replanning trigger & STOP latch blocking
"""
import base64
import json
import math
import shutil
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest import mock

from modules.obstacles_and_voice.workers.obstacle.placement import (
    PALLET_SIZE_M,
    validate_placement,
)
from modules.patrol_integration.integration.host import c6_obstacle_agent as c6
from modules.patrol_integration.integration.host import w268_obstacle as obs_agent


def make_grid(width=40, height=40, res=0.25, origin=(-2.0, -4.0), fill=0):
    return {
        "width": width,
        "height": height,
        "resolution_m": res,
        "origin_xy": list(origin),
        "cells": [fill] * (width * height),
    }


def make_costmap_doc(run_id, seq, receive_time, *, lethal_xy=None, width=40, height=40,
                     res=0.25, origin=(-2.0, -4.0, 0.0)):
    cells = bytearray(width * height)
    if lethal_xy is not None:
        lx, ly = lethal_xy
        cx = int(math.floor((lx - origin[0]) / res))
        cy = int(math.floor((ly - origin[1]) / res))
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < width and 0 <= ny < height:
                    cells[ny * width + nx] = 254
    return {
        "run_id": run_id,
        "frame_id": "map",
        "sequence": seq,
        "receive_time": receive_time,
        "width": width,
        "height": height,
        "resolution_m": res,
        "origin": list(origin),
        "cells_b64": base64.b64encode(bytes(cells)).decode("ascii"),
    }


class PlacementAndCoordinatesTests(unittest.TestCase):
    def test_valid_placement_and_pallet_size(self):
        self.assertAlmostEqual(PALLET_SIZE_M, 0.30)
        grid = make_grid()
        protected = {"rects": [[0.0, 1.5, 2.0, 2.5]], "circles": [[0.0, 0.0, 0.4]]}
        res = validate_placement([2.0, -0.6], grid, protected)
        self.assertEqual(res, {"ok": True, "reason": None})

    def test_invalid_coordinates_and_protected_zones_rejected(self):
        grid = make_grid()
        protected = {"rects": [[1.0, 1.0, 2.0, 2.0]], "circles": [[0.0, 0.0, 0.4]]}
        # Non-finite / malformed
        self.assertEqual(validate_placement([float("nan"), 0.0], grid, protected)["ok"], False)
        self.assertEqual(validate_placement(["bad", 0.0], grid, protected)["reason"], "malformed_pose_map")
        # Outside map
        self.assertEqual(validate_placement([50.0, 50.0], grid, protected)["reason"], "outside_map")
        # Protected circle (HOME / robot / station)
        self.assertEqual(validate_placement([0.2, 0.0], grid, protected)["reason"], "protected_circle")
        # Protected rectangle (rack)
        self.assertEqual(validate_placement([1.5, 1.5], grid, protected)["reason"], "protected_rectangle")
        # Occupied cell
        grid_occ = make_grid(fill=100)
        self.assertEqual(validate_placement([2.0, -0.6], grid_occ, protected)["reason"], "occupied_cell")
        # Unknown cell
        grid_unk = make_grid(fill=-1)
        self.assertEqual(validate_placement([2.0, -0.6], grid_unk, protected)["reason"], "unknown_cell")

    def test_map_world_coordinate_transform(self):
        root = Path(tempfile.mkdtemp(prefix="dyn_obs_coord_"))
        try:
            agent = obs_agent.Agent(root)
            calls = []

            def fake_service(op, req_type, req):
                calls.append((op, req_type, req))
                return True

            # map=(2.316, -0.662) -> world=(2.316 - 2.6, -0.662 - 0.0) = (-0.284, -0.662)
            with mock.patch.object(agent, "service", side_effect=fake_service), \
                 mock.patch.object(agent, "read_model", return_value=(True, [-0.284, -0.662, 0.0])):
                agent.spawn([2.316, -0.662], 0.0)
            self.assertTrue(agent.active)
            self.assertEqual(agent.last["status"], "ACTIVE")
            self.assertTrue(agent.last["pose_confirmed"])
            self.assertAlmostEqual(agent.last["pose_map"][0], 2.316, places=3)
            self.assertAlmostEqual(agent.last["pose_map"][1], -0.662, places=3)
            self.assertIn("-0.284", calls[0][2])
        finally:
            shutil.rmtree(root, ignore_errors=True)


class GazeboAgentLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(tempfile.mkdtemp(prefix="dyn_obs_agent_"))
        (self.root / "control").mkdir(parents=True, exist_ok=True)
        self.agent = obs_agent.Agent(self.root)

    def tearDown(self):
        shutil.rmtree(self.root, ignore_errors=True)

    def _write_cmd(self, payload):
        cmd_path = self.root / "control/c6_obstacle_cmd.json"
        cmd_path.write_text(json.dumps(payload), encoding="utf-8")
        # Ensure mtime_ns changes across rapid test commands
        self.agent.seen = None

    def test_spawn_remove_and_idempotent_repeats(self):
        with mock.patch.object(self.agent, "service", return_value=True), \
             mock.patch.object(self.agent, "read_model", return_value=(True, [-0.6, -0.6, 0.0])):
            self._write_cmd({"op": "spawn", "entity": "c6_dynamic_obstacle",
                             "pose_map": [2.0, -0.6], "yaw": 0.0, "requested_at": 100.0})
            self.agent.poll()
            self.assertTrue(self.agent.active)
            self.assertEqual(self.agent.last["status"], "ACTIVE")

            # Duplicate spawn is idempotent (ignored without error)
            self._write_cmd({"op": "spawn", "entity": "c6_dynamic_obstacle",
                             "pose_map": [2.0, -0.6], "yaw": 0.0, "requested_at": 101.0})
            self.agent.poll()
            self.assertTrue(self.agent.active)
            self.assertEqual(self.agent.timeline[-1]["event"], "spawn_ignored_active")

        with mock.patch.object(self.agent, "service", return_value=True), \
             mock.patch.object(self.agent, "read_model", return_value=(True, None)):
            self._write_cmd({"op": "remove", "entity": "c6_dynamic_obstacle", "requested_at": 102.0})
            self.agent.poll()
            self.assertFalse(self.agent.active)
            self.assertEqual(self.agent.last["status"], "REMOVED")
            self.assertTrue(self.agent.last["verified_absent"])

            # Duplicate remove is idempotent
            self._write_cmd({"op": "remove", "entity": "c6_dynamic_obstacle", "requested_at": 103.0})
            self.agent.poll()
            self.assertFalse(self.agent.active)
            self.assertEqual(self.agent.timeline[-1]["event"], "remove_ignored_inactive")

    def test_gazebo_service_failure_and_bad_pose_fail_closed(self):
        # Malformed pose fails closed without invoking Gazebo
        with mock.patch.object(self.agent, "service") as svc:
            self.agent.spawn([float("nan"), 0.0], 0.0)
            svc.assert_not_called()
            self.assertFalse(self.agent.active)
            self.assertEqual(self.agent.last["status"], "SPAWN_FAILED")

        # Gazebo service rejects + entity absent -> SPAWN_FAILED
        with mock.patch.object(self.agent, "service", return_value=False), \
             mock.patch.object(self.agent, "read_model", return_value=(False, None)):
            self.agent.spawn([2.0, -0.6], 0.0)
            self.assertFalse(self.agent.active)
            self.assertEqual(self.agent.last["status"], "SPAWN_FAILED")

        # Remove fails when entity still present in pose/info -> REMOVE_FAILED
        self.agent.active = True
        with mock.patch.object(self.agent, "service", return_value=False), \
             mock.patch.object(self.agent, "read_model", return_value=(True, [-0.6, -0.6, 0.0])):
            self.agent.remove()
            self.assertTrue(self.agent.active)
            self.assertEqual(self.agent.last["status"], "REMOVE_FAILED")
            self.assertFalse(self.agent.last["verified_absent"])

    def test_lidar_costmap_confirm_and_post_remove_costmap_recovery(self):
        t0 = time.time()
        # Baseline empty costmap before spawn
        (self.root / "telemetry/costmap_global.json").write_text(
            json.dumps(make_costmap_doc(self.root.name, 1, t0 - 1.0)), encoding="utf-8")

        with mock.patch.object(self.agent, "service", return_value=True), \
             mock.patch.object(self.agent, "read_model", return_value=(True, [-0.6, -0.6, 0.0])):
            self.agent.spawn([2.0, -0.6], 0.0)
        self.assertEqual(self.agent.last["costmap_before"], 0)

        # Fresh LiDAR scan + lethal costmap cells at [2.0, -0.6]
        t1 = self.agent.last["spawned_at"] + 1.0
        (self.root / "telemetry/scan.json").write_text(json.dumps({
            "run_id": self.root.name, "sequence": 10, "receive_time": t1,
            "points": [[2000, -600], [2020, -590], [1980, -610]],
        }), encoding="utf-8")
        (self.root / "telemetry/costmap_global.json").write_text(
            json.dumps(make_costmap_doc(self.root.name, 11, t1, lethal_xy=(2.0, -0.6))),
            encoding="utf-8")
        self.agent.poll_perception()
        self.assertTrue(self.agent.last["lidar_confirmed"])
        self.assertTrue(self.agent.last["costmap_confirmed"])
        self.assertGreater(self.agent.last["lethal_cells"], 0)

        # Remove obstacle -> post-remove empty costmap -> costmap_cleared=True
        with mock.patch.object(self.agent, "service", return_value=True), \
             mock.patch.object(self.agent, "read_model", return_value=(True, None)):
            self.agent.remove()
        self.assertFalse(self.agent.last["costmap_cleared"])
        t2 = self.agent.last["removed_at"] + 1.0
        (self.root / "telemetry/costmap_global.json").write_text(
            json.dumps(make_costmap_doc(self.root.name, 15, t2, lethal_xy=None)),
            encoding="utf-8")
        self.agent.poll_perception()
        self.assertTrue(self.agent.last["costmap_cleared"])
        self.assertEqual(self.agent.last["lethal_cells_after_remove"], 0)


class StopLatchAndServerValidationTests(unittest.TestCase):
    def test_stop_latched_blocks_obstacle_gate(self):
        from modules.obstacles_and_voice.host.live_routes import ObstacleGate
        gate = ObstacleGate()
        status = {
            "run_id": "run_demo",
            "system": {"stop_latched": True},
            "obstacle": {"protocol": 2, "agent_ready": True, "datum_valid": True,
                         "status": "IDLE", "instances": []},
        }
        res = gate.perform(
            {"run_id": "run_demo", "op": "spawn", "pose_map": [2.0, -0.6]},
            lambda: status, lambda: {}, lambda: {}, lambda req: {"ok": True},
        )
        self.assertFalse(res["ok"])
        self.assertIn("STOP", res["error"])

    def test_server_on_obstacle_rejects_non_finite_and_out_of_bounds(self):
        from modules.patrol_integration.integration.host.server import Handler
        root = Path(tempfile.mkdtemp(prefix="dyn_obs_srv_"))
        try:
            (root / "control").mkdir(parents=True, exist_ok=True)
            fake = types.SimpleNamespace(bench=types.SimpleNamespace(run=root))
            res_nan = Handler.on_obstacle(fake, {"op": "spawn", "pose_map": [float("nan"), 0.0]})
            self.assertFalse(res_nan["ok"])
            res_str = Handler.on_obstacle(fake, {"op": "spawn", "pose_map": ["x", 0.0]})
            self.assertFalse(res_str["ok"])
            res_oob = Handler.on_obstacle(fake, {"op": "spawn", "pose_map": [99.0, 0.0]})
            self.assertFalse(res_oob["ok"])
            res_ok = Handler.on_obstacle(fake, {"op": "spawn", "pose_map": [2.0, -0.6]})
            self.assertTrue(res_ok["ok"])
            self.assertTrue((root / "control/c6_obstacle_cmd.json").is_file())
        finally:
            shutil.rmtree(root, ignore_errors=True)

    def test_patrol_worker_dynamic_replan_contract_present(self):
        worker_src = (
            Path(__file__).resolve().parent
            / "modules/patrol_integration/integration/host/patrol_worker.py"
        ).read_text(encoding="utf-8")
        self.assertIn("telemetry/obstacle_detour.json", worker_src)
        self.assertIn('strategy="DYNAMIC_REPLAN"', worker_src)
        self.assertIn("DETOUR_COMPLETE", worker_src)


if __name__ == "__main__":
    unittest.main(verbosity=2)
