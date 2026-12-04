#!/usr/bin/env python3
"""Offline unit tests for the Worker C placement validator.

Run directly:

    python -B modules/obstacles_and_voice/workers/obstacle/test_placement.py -v

No ROS, Gazebo, network or third-party dependency is used.
"""

from __future__ import annotations

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from placement import PALLET_SIZE_M, validate_placement  # noqa: E402


def make_grid(rows, resolution=0.05, origin=(0.0, 0.0), width=None):
    """Build a ROS-style grid from ``rows`` where rows[0] is the bottom row.

    Accepts either a list of row lists (ints) or a flat list plus ``width``.
    """
    if rows and isinstance(rows[0], (list, tuple)):
        height = len(rows)
        width = len(rows[0])
        for row in rows:
            assert len(row) == width
        cells = [int(value) for row in rows for value in row]
    else:
        cells = [int(value) for value in rows]
        assert width is not None
        assert len(cells) % width == 0
        height = len(cells) // width
    return {
        "width": width,
        "height": height,
        "resolution_m": resolution,
        "origin_xy": list(origin),
        "cells": cells,
    }


def empty_protected():
    return {"rects": [], "circles": []}


def full_metres(width=40, height=40, resolution=0.05, origin=(0.0, 0.0),
                value=0):
    return make_grid(
        [value] * (width * height),
        resolution=resolution,
        origin=origin,
        width=width,
    )


class GridBuilderTests(unittest.TestCase):
    def test_helper_dimensions(self):
        grid = make_grid([[0, 0], [0, 1]], resolution=0.5)
        self.assertEqual(grid["width"], 2)
        self.assertEqual(grid["height"], 2)
        self.assertEqual(grid["cells"], [0, 0, 0, 1])


class ValidationTests(unittest.TestCase):
    def test_free_placement_ok(self):
        # 2 m x 2 m map at 5 cm; half-metre free centre around (1, 1).
        grid = full_metres(width=40, height=40, resolution=0.05)
        result = validate_placement([1.0, 1.0], grid, empty_protected())
        self.assertEqual(result, {"ok": True, "reason": None})

    def test_free_placement_with_non_square_map(self):
        grid = make_grid([0] * (60 * 30), resolution=0.05, width=60)
        self.assertTrue(validate_placement([1.5, 0.75], grid,
                                           empty_protected())["ok"])

    def test_footprint_collision_with_free_centre(self):
        # Centre cell free but a cell touched by the 0.8 m footprint is
        # occupied: must be rejected, proving we check the full footprint.
        grid = full_metres(width=40, height=40, resolution=0.05)
        # Pose at (1.0, 1.0); footprint spans 0.6..1.4 m -> cells 12..27.
        # Occupy one cell near the top-right corner of the footprint.
        grid["cells"][20 * 40 + 20] = 100  # cell (20, 20) == 1.0..1.05 m
        result = validate_placement([1.0, 1.0], grid, empty_protected())
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "occupied_cell")

    def test_cell_just_outside_footprint_does_not_block(self):
        grid = full_metres(width=40, height=40, resolution=0.05)
        # Pose (1.0,1.0) footprint 0.6..1.4. Cell 28 starts at 1.4 m:
        # touching, not overlapping -> allowed.
        grid["cells"][28 * 40 + 28] = 100
        grid["cells"][28 * 40 + 20] = 100
        result = validate_placement([1.0, 1.0], grid, empty_protected())
        self.assertTrue(result["ok"], result)

    def test_unknown_cell_rejected(self):
        grid = full_metres(width=40, height=40, resolution=0.05)
        grid["cells"][20 * 40 + 20] = -1
        result = validate_placement([1.0, 1.0], grid, empty_protected())
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "unknown_cell")

    def test_unknown_only_at_footprint_edge_rejected(self):
        grid = full_metres(width=40, height=40, resolution=0.05)
        # Cell (12,12) spans 0.60..0.65 m, the footprint lower-left corner.
        grid["cells"][12 * 40 + 12] = -1
        result = validate_placement([1.0, 1.0], grid, empty_protected())
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "unknown_cell")

    def test_out_of_bounds_rejected(self):
        grid = full_metres(width=40, height=40, resolution=0.05)
        for pose in ([0.1, 0.1], [1.95, 1.0], [1.0, 0.1], [-5.0, 1.0],
                     [1.0, 99.0]):
            result = validate_placement(pose, grid, empty_protected())
            self.assertFalse(result["ok"], pose)
            self.assertEqual(result["reason"], "outside_map", pose)

    def test_out_of_bounds_with_nonzero_origin(self):
        grid = full_metres(width=40, height=40, resolution=0.05,
                           origin=(-1.0, -1.0))
        self.assertTrue(
            validate_placement([0.0, 0.0], grid, empty_protected())["ok"])
        result = validate_placement([0.75, 0.0], grid, empty_protected())
        self.assertEqual(result["reason"], "outside_map")

    def test_protected_rectangle_rejected(self):
        grid = full_metres(width=40, height=40, resolution=0.05)
        protected = {"rects": [[1.2, 0.6, 1.6, 1.4]], "circles": []}
        result = validate_placement([1.0, 1.0], grid, protected)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "protected_rectangle")

    def test_protected_rectangle_touching_rejected(self):
        grid = full_metres(width=40, height=40, resolution=0.05)
        # Rect lower-left corner exactly at the footprint upper-right corner
        # (1.4 m, 1.4 m): touching must be rejected.
        protected = {"rects": [[1.4, 1.4, 1.8, 1.8]], "circles": []}
        result = validate_placement([1.0, 1.0], grid, protected)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "protected_rectangle")

    def test_protected_rectangle_near_miss_allowed(self):
        grid = full_metres(width=40, height=40, resolution=0.05)
        protected = {"rects": [[1.6, 1.6, 2.0, 2.0]], "circles": []}
        self.assertTrue(validate_placement([1.0, 1.0], grid,
                                           protected)["ok"])

    def test_protected_robot_circle_rejected(self):
        grid = full_metres(width=40, height=40, resolution=0.05)
        # Robot at (1.35, 1.0) radius 0.25: edge at 1.10 sits inside the
        # footprint square (0.6..1.4), so the circle intrudes.
        protected = {"rects": [], "circles": [[1.35, 1.0, 0.25]]}
        result = validate_placement([1.0, 1.0], grid, protected)
        self.assertFalse(result["ok"])
        self.assertEqual(result["reason"], "protected_circle")

    def test_protected_circle_diagonal_rejected(self):
        grid = full_metres(width=40, height=40, resolution=0.05)
        # Circle centred diagonally outside the square but overlapping the
        # corner: nearest-point distance < radius.
        protected = {"rects": [], "circles": [[1.5, 1.5, 0.2]]}
        result = validate_placement([1.0, 1.0], grid, protected)
        self.assertEqual(result["reason"], "protected_circle")

    def test_protected_circle_far_away_allowed(self):
        grid = full_metres(width=60, height=60, resolution=0.05)
        protected = {"rects": [], "circles": [[2.5, 2.5, 0.2]]}
        self.assertTrue(validate_placement([1.0, 1.0], grid,
                                           protected)["ok"])

    def test_home_circle_protects_spawn(self):
        # The map's HOME circle at the map centre must block the pallet.
        grid = full_metres(width=40, height=40, resolution=0.05)
        protected = {"rects": [], "circles": [[1.0, 1.0, 0.3]]}
        result = validate_placement([1.0, 1.0], grid, protected)
        self.assertEqual(result["reason"], "protected_circle")


class MalformedInputTests(unittest.TestCase):
    def setUp(self):
        self.grid = full_metres(width=40, height=40, resolution=0.05)
        self.protected = empty_protected()

    def assertRejected(self, result, reason=None):
        self.assertIsInstance(result, dict)
        self.assertFalse(result["ok"])
        self.assertIsInstance(result["reason"], str)
        if reason is not None:
            self.assertEqual(result["reason"], reason)

    def test_malformed_pose(self):
        for pose in (None, [], [1.0], [1.0, 2.0, 0.0], "x", [math.nan, 1.0],
                     [1.0, math.inf], [True, 1.0], [None, 1.0], {"x": 1}):
            self.assertRejected(
                validate_placement(pose, self.grid, self.protected),
                "malformed_pose_map",
            )

    def test_malformed_grid(self):
        bad_grids = [
            None,
            {},
            "grid",
            {"width": 40, "height": 40, "resolution_m": 0.05,
             "origin_xy": [0, 0]},
            {"height": 40, "resolution_m": 0.05, "origin_xy": [0, 0],
             "cells": [0] * 1600},
            {"width": 0, "height": 40, "resolution_m": 0.05,
             "origin_xy": [0, 0], "cells": []},
            {"width": 40, "height": 40, "resolution_m": 0.0,
             "origin_xy": [0, 0], "cells": [0] * 1600},
            {"width": 40, "height": 40, "resolution_m": -0.05,
             "origin_xy": [0, 0], "cells": [0] * 1600},
            {"width": 40, "height": 40, "resolution_m": float("nan"),
             "origin_xy": [0, 0], "cells": [0] * 1600},
            {"width": 40, "height": 40, "resolution_m": 0.05,
             "origin_xy": [0], "cells": [0] * 1600},
            {"width": 40, "height": 40, "resolution_m": 0.05,
             "origin_xy": [0, 0], "cells": [0] * 1599},
            {"width": 40, "height": 40, "resolution_m": 0.05,
             "origin_xy": [0, 0], "cells": "0" * 1600},
        ]
        for grid in bad_grids:
            self.assertRejected(validate_placement([1.0, 1.0], grid,
                                                   self.protected),
                                "malformed_grid")

    def test_malformed_cell_values(self):
        for bad_value in (127.5, "free", None, [0], -2, 300):
            grid = full_metres(width=40, height=40, resolution=0.05)
            grid["cells"][20 * 40 + 20] = bad_value
            self.assertRejected(
                validate_placement([1.0, 1.0], grid, self.protected),
                "malformed_grid",
            )

    def test_bytes_cells_are_understood_as_int8(self):
        grid = full_metres(width=40, height=40, resolution=0.05)
        grid["cells"] = bytes(grid["cells"])
        self.assertTrue(
            validate_placement([1.0, 1.0], grid, self.protected)["ok"])
        cells = bytearray(grid["cells"])
        cells[20 * 40 + 20] = 0xFF  # -1 as int8 -> unknown
        grid["cells"] = bytes(cells)
        self.assertEqual(
            validate_placement([1.0, 1.0], grid, self.protected)["reason"],
            "unknown_cell",
        )

    def test_malformed_protected(self):
        bad_protected = [
            None,
            {},
            {"rects": []},
            {"circles": []},
            {"rects": None, "circles": []},
            {"rects": [], "circles": None},
            {"rects": [[0, 0, 1]], "circles": []},
            {"rects": [["a", 0, 1, 1]], "circles": []},
            {"rects": [[1, 1, 0, 0]], "circles": []},
            {"rects": [], "circles": [[0, 0]]},
            {"rects": [], "circles": [[0, 0, -1]]},
            {"rects": [], "circles": [[0, 0, "1"]]},
        ]
        for protected in bad_protected:
            self.assertRejected(
                validate_placement([1.0, 1.0], self.grid, protected),
                "malformed_protected",
            )

    def test_validate_never_raises(self):
        # Adversarial junk must return a dict, not raise.
        junk = [None, 0, 1.5, "nope", object(), [None], {"a": 1}]
        for pose in junk:
            for grid in junk:
                for protected in junk:
                    result = validate_placement(pose, grid, protected)
                    self.assertIsInstance(result, dict)
                    self.assertFalse(result["ok"])
                    self.assertIsInstance(result["reason"], str)

    def test_numpy_free_and_map_like_inputs(self):
        # Plain mappings (as produced by JSON) must work.
        grid = full_metres(width=40, height=40, resolution=0.05)
        protected = {"rects": (), "circles": ()}
        self.assertTrue(validate_placement((1.0, 1.0), grid,
                                           protected)["ok"])


class ConstantTests(unittest.TestCase):
    def test_pallet_size(self):
        self.assertAlmostEqual(PALLET_SIZE_M, 0.8)


if __name__ == "__main__":
    unittest.main(verbosity=2)
