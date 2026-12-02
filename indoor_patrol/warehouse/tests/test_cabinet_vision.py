"""Offline boundary tests using real OpenCV QR decoding and known image pixels.

These tests do not constitute a Gazebo/camera or navigation acceptance test.
"""
import copy
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from cabinet_vision import CELL_IDS, inspect_cabinet, _decode, _refine_qr_corners


BGR = {'red': (25, 25, 225), 'yellow': (25, 215, 240), 'blue': (225, 65, 25),
       'green': (45, 170, 25), 'empty': (245, 245, 245), 'unknown': (90, 90, 90)}


def board(qr_value='CAB:A', contents=None):
    image = np.full((500, 1100, 3), 245, np.uint8)
    qr = cv2.QRCodeEncoder_create().encode(qr_value)
    # Integer scaling preserves exact quiet-zone and inner-code calibration.
    quiet = 4
    pixels = 8
    # QRCodeEncoder includes an internal white margin.  OpenCV detects the
    # actual inner code, so derive calibration from its non-white bounds.
    dark_y, dark_x = np.where(qr < 128)
    inner_x, inner_y = int(dark_x.min()), int(dark_y.min())
    inner_width = int(dark_x.max()-dark_x.min()+1)*pixels
    inner_height = int(dark_y.max()-dark_y.min()+1)*pixels
    outer = (qr.shape[0]+2*quiet)*pixels
    code = cv2.copyMakeBorder(qr, quiet, quiet, quiet, quiet, cv2.BORDER_CONSTANT, value=255)
    code = cv2.resize(code, (outer, outer), interpolation=cv2.INTER_NEAREST)
    image[95:95+outer, 20:20+outer] = cv2.cvtColor(code, cv2.COLOR_GRAY2BGR)
    calibration = {'image_size':[1100,500], 'qr_rect':[20+(quiet+inner_x)*pixels,95+(quiet+inner_y)*pixels,inner_width,inner_height],
                   'cells':{}, 'empty_rgb':[245,245,245]}
    contents = contents or {key:value for key,value in zip(CELL_IDS, ['red','yellow','blue','green','empty','red','empty','green'])}
    for row in range(2):
        for column in range(4):
            key = f'r{row+1}c{column+1}'
            x0, y0 = 355+column*178, 65+row*205
            # Sample the center, away from drawn borders and edge interpolation.
            calibration['cells'][key] = [x0+10,y0+10,x0+155,y0+165]
            cv2.rectangle(image,(x0,y0),(x0+165,y0+175),(45,45,45),2)
            cv2.rectangle(image,(x0+3,y0+3),(x0+162,y0+172),BGR[contents[key]],-1)
    return image, contents, calibration


def patterned_board():
    image, contents, calibration = board()
    calibration['empty_pattern'] = {'tile_px':20,'minimum_correlation':.65,
        'minimum_std':12,'maximum_shift_px':4}
    yy, xx = np.indices(image.shape[:2])
    backdrop = np.where((xx//20+yy//20)%2,255,205).astype(np.uint8)
    for key,value in contents.items():
        if value == 'empty':
            x0,y0,x1,y1 = calibration['cells'][key]
            roi = backdrop[y0-8:y1+8,x0-8:x1+8]
            image[y0-8:y1+8,x0-8:x1+8] = cv2.cvtColor(roi,cv2.COLOR_GRAY2BGR)
    return image, contents, calibration


class CabinetVisionTests(unittest.TestCase):
    def test_normal_grid_and_known_empty_cells(self):
        image, expected, calibration = board()
        result, annotation = inspect_cabinet(image, 'A', expected, calibration)
        self.assertEqual(result['decoded_qr'],'CAB:A')
        self.assertEqual(result['status'],'normal')
        self.assertTrue(result['complete'])
        self.assertEqual(result['counts']['empty'],2)
        self.assertEqual(result['cells']['r1c2']['observed'],'yellow')
        self.assertEqual(result['cells']['r2c1']['status'],'empty')
        self.assertTrue(all(value==0 for value in result['count_differences'].values()))
        self.assertEqual(annotation.shape,image.shape)

    def test_real_color_mismatch_and_excess_are_not_normal(self):
        image, actual, calibration = board()
        expected = {**actual,'r1c1':'blue','r2c2':'empty'}
        result,_ = inspect_cabinet(image,'A',expected,calibration)
        self.assertEqual(result['status'],'color_mismatch')
        self.assertEqual(result['cells']['r1c1']['status'],'mismatch')
        self.assertEqual(result['cells']['r2c2']['status'],'unexpected')
        self.assertEqual(result['count_differences']['red'],2)

    def test_empty_can_be_missing_without_becoming_unknown(self):
        image, actual, calibration = board()
        expected = {**actual,'r2c1':'yellow'}
        result,_ = inspect_cabinet(image,'A',expected,calibration)
        self.assertEqual(result['cells']['r2c1']['observed'],'empty')
        self.assertEqual(result['cells']['r2c1']['status'],'missing')
        self.assertEqual(result['status'],'color_mismatch')

    def test_gray_and_black_covers_never_count_as_empty(self):
        for cover in ((90,90,90),(0,0,0)):
            image, expected, calibration = board()
            x0,y0,x1,y1 = calibration['cells']['r2c1']
            image[y0-5:y1+5,x0-5:x1+5] = cover
            result,_ = inspect_cabinet(image,'A',expected,calibration)
            self.assertEqual(result['cells']['r2c1']['observed'],'unknown')
            self.assertEqual(result['status'],'unreadable')
            self.assertFalse(result['complete'])
            self.assertTrue(all(value is None for value in result['count_differences'].values()))

    def test_known_mismatch_is_not_hidden_by_another_unknown(self):
        image, actual, calibration = board()
        expected = {**actual,'r1c1':'blue'}
        x0,y0,x1,y1 = calibration['cells']['r2c1']
        image[y0-5:y1+5,x0-5:x1+5] = (80,80,80)
        result,_ = inspect_cabinet(image,'A',expected,calibration)
        self.assertEqual(result['status'],'color_mismatch')
        self.assertFalse(result['complete'])
        self.assertIn('r1c1',result['mismatched_cells'])

    def test_crop_with_readable_qr_keeps_outside_cells_unknown(self):
        image, expected, calibration = board()
        result,_ = inspect_cabinet(image[:,:700],'A',expected,calibration)
        self.assertEqual(result['decoded_qr'],'CAB:A')
        self.assertEqual(result['cells']['r1c4']['observed'],'unknown')
        self.assertEqual(result['cells']['r1c4']['reason'],'outside_camera')
        self.assertFalse(result['complete'])

    def test_wrong_cabinet_qr_does_not_apply_wrong_grid(self):
        image, expected, calibration = board('CAB:B')
        result,_ = inspect_cabinet(image,'A',expected,calibration)
        self.assertEqual(result['status'],'identity_mismatch')
        self.assertEqual(result['counts']['unknown'],8)

    def test_blank_and_multiple_qrs_are_not_inventory(self):
        image, expected, calibration = board()
        result,_ = inspect_cabinet(np.zeros_like(image),'A',expected,calibration)
        self.assertEqual(result['status'],'unreadable')
        second,_,_ = board('CAB:B')
        result,_ = inspect_cabinet(np.concatenate([image,second],axis=1),'A',expected,calibration)
        self.assertEqual(result['status'],'ambiguous')
        self.assertEqual(result['counts']['unknown'],8)

    def test_perspective_rectification_reads_all_four_colors(self):
        image, expected, calibration = board()
        # The field calibration samples the center of each cell, leaving room
        # for a small QR-corner localization error amplified across the board.
        calibration['cells'] = {key:[x0+30,y0+30,x1-30,y1-30]
            for key,(x0,y0,x1,y1) in calibration['cells'].items()}
        source=np.float32([[0,0],[1099,0],[1099,499],[0,499]])
        target=np.float32([[70,35],[1140,65],[1110,570],[35,530]])
        matrix=cv2.getPerspectiveTransform(source,target)
        photographed=cv2.warpPerspective(image,matrix,(1200,620),borderValue=(125,125,125))
        result,_=inspect_cabinet(photographed,'A',expected,calibration)
        self.assertEqual(result['status'],'normal')
        self.assertTrue(result['complete'])

    def test_incomplete_plan_and_bad_calibration_are_rejected(self):
        image, expected, calibration = board()
        missing=dict(expected);del missing['r1c1']
        with self.assertRaises(ValueError):inspect_cabinet(image,'A',missing,calibration)
        invalid=copy.deepcopy(calibration);invalid['cells']['r1c1']=[0,0,4000,4000]
        with self.assertRaises(ValueError):inspect_cabinet(image,'A',expected,invalid)

    def test_checkerboard_empty_is_visible_and_is_not_brightness_dependent(self):
        image, expected, calibration = patterned_board()
        # Simulate uniform darker illumination without changing the pattern.
        gray_empty = image.copy()
        for key in ('r2c1','r2c3'):
            x0,y0,x1,y1 = calibration['cells'][key]
            gray_empty[y0-8:y1+8,x0-8:x1+8] = (gray_empty[y0-8:y1+8,x0-8:x1+8]*.7).astype(np.uint8)
        result,_ = inspect_cabinet(gray_empty,'A',expected,calibration)
        self.assertEqual(result['status'],'normal')
        self.assertEqual(result['cells']['r2c1']['reason'],'calibrated_empty_pattern')

    def test_flat_white_and_gray_covers_cannot_replace_empty_pattern(self):
        for cover in ((255,255,255),(185,185,185),(80,80,80),(0,0,0)):
            image, expected, calibration = patterned_board()
            x0,y0,x1,y1 = calibration['cells']['r2c1']
            image[y0-8:y1+8,x0-8:x1+8] = cover
            result,_ = inspect_cabinet(image,'A',expected,calibration)
            self.assertEqual(result['cells']['r2c1']['observed'],'unknown')
            self.assertEqual(result['status'],'unreadable')
            self.assertIsNone(result['count_differences']['empty'])

    def test_wrong_high_texture_pattern_does_not_prove_empty(self):
        image, expected, calibration = patterned_board()
        x0,y0,x1,y1 = calibration['cells']['r2c1']
        noise=np.random.default_rng(12).integers(150,256,size=(y1-y0+16,x1-x0+16),dtype=np.uint8)
        image[y0-8:y1+8,x0-8:x1+8]=cv2.cvtColor(noise,cv2.COLOR_GRAY2BGR)
        result,_=inspect_cabinet(image,'A',expected,calibration)
        self.assertEqual(result['cells']['r2c1']['observed'],'unknown')
        self.assertEqual(result['cells']['r2c1']['reason'],'empty_pattern_mismatch')

    def test_readable_geometry_keeps_original_corner_estimator(self):
        image, expected, calibration=patterned_board()
        result,_=inspect_cabinet(image,'A',expected,calibration)
        audit=result['qr_corner_refinement']
        self.assertFalse(audit['accepted'])
        self.assertEqual(audit['reason'],'original_geometry_already_readable')
        self.assertEqual(audit['raw_corners'],audit['used_corners'])

    def test_subpixel_refinement_rejects_large_corner_movement(self):
        image, expected, calibration=patterned_board()
        points=_decode(image)[0][1]
        with patch('cv2.cornerSubPix',return_value=points+np.float32([5,0])):
            used,audit=_refine_qr_corners(image,points,calibration)
        self.assertFalse(audit['accepted'])
        self.assertTrue(np.array_equal(used,points))
        self.assertEqual(audit['reason'],'refinement_exceeds_geometry_bounds')

    def test_single_code_fallback_requires_same_identity_and_stable_known_pixels(self):
        image,_,calibration=patterned_board()
        points=_decode(image)[0][1]
        candidate=points+np.float32([.5,0])
        before={cell:'red' for cell in CELL_IDS};before['r2c4']='unknown'
        after={**before,'r2c4':'empty'}
        decoder=type('Decoder',(),{'detectAndDecode':lambda self,frame:('CAB:A',candidate,None)})()
        with patch('cv2.cornerSubPix',return_value=points),patch('cv2.QRCodeDetector',return_value=decoder),patch('cabinet_vision._geometry_classes',side_effect=[before,before,after]):
            used,audit=_refine_qr_corners(image,points,calibration,expected_qr='CAB:A')
        self.assertTrue(audit['accepted'])
        self.assertEqual(audit['reason'],'bounded_single_code_edges')
        self.assertTrue(np.array_equal(used,candidate))

    def test_single_code_fallback_cannot_substitute_another_cabinet(self):
        image,_,calibration=patterned_board()
        points=_decode(image)[0][1]
        before={cell:'red' for cell in CELL_IDS};before['r2c4']='unknown'
        decoder=type('Decoder',(),{'detectAndDecode':lambda self,frame:('CAB:B',points,None)})()
        with patch('cv2.cornerSubPix',return_value=points),patch('cv2.QRCodeDetector',return_value=decoder),patch('cabinet_vision._geometry_classes',side_effect=[before,before]):
            used,audit=_refine_qr_corners(image,points,calibration,expected_qr='CAB:A')
        self.assertFalse(audit['accepted'])
        self.assertTrue(np.array_equal(used,points))

    def test_border_band_inside_the_rect_is_excluded_from_the_empty_pattern(self):
        # The projected cell rectangle can run past the printed board at the far
        # cells and pick up the dark cabinet frame.  A noisy frame around the
        # cell must not be able to decide the cell: the inset removes it, so the
        # interior checkerboard still proves "empty".
        image, expected, calibration = patterned_board()
        x0, y0, x1, y1 = calibration['cells']['r2c1']
        band = 14
        frame = np.zeros((y1-y0, x1-x0), bool)
        frame[:band, :] = True
        frame[-band:, :] = True
        frame[:, :band] = True
        frame[:, -band:] = True
        patch = image[y0:y1, x0:x1]
        patch[frame] = np.random.default_rng(7).integers(
            0, 256, size=(int(frame.sum()), 3), dtype=np.uint8)
        image[y0:y1, x0:x1] = patch
        result, _ = inspect_cabinet(image, 'A', expected, calibration)
        cell = result['cells']['r2c1']
        self.assertEqual(cell['observed'], 'empty')
        self.assertEqual(cell['reason'], 'calibrated_empty_pattern')
        self.assertAlmostEqual(cell['ratios']['empty_pattern_inset_ratio'], 0.12)
        self.assertGreater(cell['ratios']['empty_pattern_correlation'], 0.95)

    def test_the_same_border_band_destroys_the_match_without_the_inset(self):
        # Counter-proof that the inset is what removes the band: with inset 0 the
        # identical pixels must fail the empty-pattern test.
        image, expected, calibration = patterned_board()
        calibration = copy.deepcopy(calibration)
        calibration['empty_pattern_inset_ratio'] = 0.0
        x0, y0, x1, y1 = calibration['cells']['r2c1']
        band = 14
        frame = np.zeros((y1-y0, x1-x0), bool)
        frame[:band, :] = True
        frame[-band:, :] = True
        frame[:, :band] = True
        frame[:, -band:] = True
        patch = image[y0:y1, x0:x1]
        patch[frame] = np.random.default_rng(7).integers(
            0, 256, size=(int(frame.sum()), 3), dtype=np.uint8)
        image[y0:y1, x0:x1] = patch
        result, _ = inspect_cabinet(image, 'A', expected, calibration)
        cell = result['cells']['r2c1']
        self.assertEqual(cell['observed'], 'unknown')
        self.assertIn(cell['reason'], ('empty_pattern_mismatch',
                                       'empty_pattern_saturation_mismatch',
                                       'empty_pattern_not_visible'))

    def test_empty_pattern_inset_ratio_must_stay_inside_its_bound(self):
        # Each value must be rejected *by the inset guard itself* (message names
        # the parameter), so deleting the guard cannot let a sub-case sneak
        # through on a stray ValueError from float() coercion.
        for value in (-0.01, 0.35, 1.0, True, 'wide'):
            image, expected, calibration = patterned_board()
            calibration['empty_pattern_inset_ratio'] = value
            with self.assertRaises(ValueError) as ctx:
                inspect_cabinet(image, 'A', expected, calibration)
            self.assertIn('empty_pattern_inset_ratio', str(ctx.exception))



if __name__ == '__main__':
    unittest.main()
