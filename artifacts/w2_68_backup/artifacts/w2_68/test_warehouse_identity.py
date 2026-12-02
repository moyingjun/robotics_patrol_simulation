import unittest

import cv2
import numpy as np

from build_labels import pattern
from warehouse_identity import category_color, verify


def evaluate(*entries):
    inventory = {"slots": [{"slot_id": slot, "state": "OCCUPIED", "object_id": aruco}
                           for slot, aruco, _, _ in entries]}
    frame = {"labels_w268": [{"slot_id": slot, "qr": [qr] if qr else [],
                             "color": color, "color_confidence": .9}
                            for slot, _, qr, color in entries]}
    return verify(inventory, {"station": [frame]})


class WarehouseIdentityTest(unittest.TestCase):
    def test_real_decoder_reads_each_generated_label(self):
        detector = cv2.QRCodeDetector()
        for index in range(101, 111):
            identity = f"BIN-{index}"
            image = pattern(identity).repeat(8, axis=0).repeat(8, axis=1)
            self.assertEqual(detector.detectAndDecode(image)[0], identity)

    def test_verify_independent_identity_color_and_slot(self):
        rows = evaluate(("A1-L1-C1", "BIN-101", "BIN-101", "blue"),
                        ("A1-L2-C1", "BIN-102", "BIN-102", "purple"),
                        ("B1-L1-C1", "BIN-103", "BIN-103", None),
                        ("B1-L2-C1", "BIN-107", "BIN-103", "green"),
                        ("B2-L1-C1", "BIN-109", "OTHER", "purple"),
                        ("B2-L2-C2", "BIN-110", None, "purple"))["slots"]
        results = [row["verification_w268"] for row in rows]
        self.assertEqual(results[0]["state"], "MATCHED")
        self.assertIn("WRONG_COLOR", results[1]["flags"])
        self.assertTrue({"WRONG_RACK", "DUPLICATE_QR", "COLOR_UNCERTAIN"} <= set(results[2]["flags"]))
        self.assertIn("QR_ARUCO_CONFLICT", results[3]["flags"])
        self.assertIn("UNKNOWN_IDENTITY", results[4]["flags"])
        self.assertIn("QR_UNREADABLE", results[5]["flags"])

    def test_low_color_confidence_is_not_wrong_color(self):
        frame = np.full((14, 14, 3), 128, dtype=np.uint8)
        self.assertEqual(category_color(frame), (None, 0.0))
        self.assertEqual(category_color(np.full((14, 14, 3), (240, 55, 12), dtype=np.uint8))[0], "blue")


if __name__ == "__main__":
    unittest.main()
