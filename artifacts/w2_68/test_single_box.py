import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from round_scene import prepare
from warehouse_identity import box_color, verify


class SingleBoxTest(unittest.TestCase):
    def test_each_body_color_and_gray(self):
        for hue, expected in [(114,"blue"), (30,"yellow"), (145,"purple"), (64,"green")]:
            image = np.zeros((160, 200, 3), np.uint8)
            tone = cv2.cvtColor(np.uint8([[[hue, 220, 190]]]), cv2.COLOR_HSV2BGR)[0, 0]
            image[55:105, 41:67] = tone
            image[55:105, 133:159] = tone
            self.assertEqual(box_color(image, 100, 80, 205)[0], expected)
        image[:] = 100
        self.assertIsNone(box_color(image, 100, 80, 205)[0])

    def test_wrong_color_wrong_slot_and_empty_keep_separate(self):
        rows = [{"slot_id":"A1-L1-C1","state":"OCCUPIED","object_id":"BIN-101"},
                {"slot_id":"A1-L1-C2","state":"OCCUPIED","object_id":"BIN-102"},
                {"slot_id":"A1-L2-C2","state":"EMPTY"}]
        frame = {"labels_w268": [
            {"slot_id":"A1-L1-C1","identity":"BIN-101","color":"purple","color_confidence":.9},
            {"slot_id":"A1-L1-C2","identity":"BIN-102","color":None,"color_confidence":0}]}
        verify({"slots":rows}, {"obs_A1":[frame]})
        self.assertEqual(rows[0]["verification_w268"]["flags"], ["WRONG_COLOR"])
        self.assertEqual(rows[0]["verification_w268"]["identity_source"], "ARUCO")
        self.assertIn("WRONG_SLOT", rows[1]["verification_w268"]["flags"])
        self.assertIn("COLOR_UNCERTAIN", rows[1]["verification_w268"]["flags"])
        self.assertNotIn("verification_w268", rows[2])

    def test_models_have_only_single_visual_marker_and_unchanged_collision(self):
        root = Path(__file__).resolve().parent
        models = list((root/"models").glob("*/model.sdf"))
        self.assertEqual(len(models), 11)
        for path in models:
            link = ET.parse(path).find("model/link")
            names = {v.get("name") for v in link.findall("visual")}
            self.assertIn("marker_base", names)
            base = np.fromstring(link.findtext("visual[@name='body']/material/diffuse"), sep=" ")[:3]
            for v in link.findall("visual"):
                if v.get("name") != "body" and not v.get("name").startswith("marker_"):
                    trim = np.fromstring(v.findtext("material/diffuse"), sep=" ")[:3]
                    np.testing.assert_allclose(trim, base * .82, atol=.001)
            self.assertFalse(any(name.startswith(("w268_qr", "w268_colour")) for name in names))
            self.assertEqual(link.findtext("collision/geometry/box/size"), link.findtext("visual[@name='body']/geometry/box/size"))

    def test_random_changes_body_material(self):
        with TemporaryDirectory() as folder:
            world, models = prepare(Path(folder), 42)
            model = ET.parse(next(models.glob("*/model.sdf")))
            self.assertIn("0.96 0.83 0.04", model.findtext("model/link/visual[@name='body']/material/diffuse"))
            self.assertTrue(world.is_file())


if __name__ == "__main__":
    unittest.main()

