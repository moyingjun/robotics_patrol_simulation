"""Offline label-image regressions; real camera acceptance is a separate log."""
import sys
from pathlib import Path
import unittest
import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from inspection_vision import inspect_image, ROOT


class VisionBoundaryTests(unittest.TestCase):
    def test_blank_frame_is_unknown(self):
        result, _ = inspect_image(np.zeros((400,800,3), np.uint8), 'inspection_a')
        self.assertEqual(result['status'], 'unreadable')
        self.assertIsNone(result['qr'])

    def test_wrong_identity_never_passes(self):
        frame = cv2.imread(str(ROOT / 'assets/inspection_labels/materials/textures/inspection_a.png'))
        result, _ = inspect_image(frame, 'inspection_b')
        self.assertEqual(result['qr'], 'WH:A:001')
        self.assertEqual(result['status'], 'identity_mismatch')

    def test_color_region_outside_image_is_unknown(self):
        frame = cv2.imread(str(ROOT / 'assets/inspection_labels/materials/textures/inspection_a.png'))[:, :420]
        result, _ = inspect_image(frame, 'inspection_a')
        self.assertEqual(result['qr'], 'WH:A:001')
        self.assertEqual(result['observed_color'], 'unknown')
        self.assertEqual(result['status'], 'unreadable')

    def test_multiple_labels_are_ambiguous(self):
        folder = ROOT / 'assets/inspection_labels/materials/textures'
        frame = np.concatenate([cv2.imread(str(folder / f'{name}.png')) for name in ('inspection_a','inspection_b')], axis=1)
        result, _ = inspect_image(frame, 'inspection_a')
        self.assertEqual(result['status'], 'ambiguous')
        self.assertEqual(result['label_count'], 2)


if __name__ == '__main__':
    unittest.main()
