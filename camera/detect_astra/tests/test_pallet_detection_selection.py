"""Candidate ambiguity must use the same confidence gate as acquisition."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from pallet_acquisition import AcquisitionSession
from pallet_detection_selection import (
    unique_pallet_indices, evaluate_loaded_pallet_scene, box_on_pallet,
    MIN_PALLET_CONFIDENCE, MIN_BOX_CONFIDENCE,
)


class PalletSelectionTests(unittest.TestCase):
    names = {0: 'emty pallet', 1: 'pallets', 2: 'Box'}

    def test_recorded_background_false_positive_does_not_veto_real_pallet(self):
        # Live Astra capture 2026-11-17: pallet on floor and a bag on the desk.
        boxes = [[293.058, 281.813, 436.269, 381.260],
                 [375.142, 9.208, 465.984, 61.613]]
        self.assertEqual(unique_pallet_indices(boxes, [0, 1], [.9364, .7163], self.names), [0])

    def test_two_qualified_separate_pallets_remain_ambiguous(self):
        self.assertEqual(unique_pallet_indices([[0, 0, 100, 100], [150, 0, 250, 100]],
                         [0, 1], [.94, .80], self.names), [0, 1])

    def test_duplicate_labels_on_same_object_count_once(self):
        self.assertEqual(unique_pallet_indices([[0, 0, 100, 100], [1, 1, 99, 99]],
                         [0, 1], [.85, .93], self.names), [1])

    def test_box_class_does_not_count_as_pallet(self):
        self.assertEqual(unique_pallet_indices([[0, 0, 100, 100]], [2], [.99], self.names), [])

    def test_invalid_or_unqualified_candidates_cannot_seed(self):
        for score in (.7499, float('nan'), float('inf'), 1.01, -1.):
            with self.subTest(score=score):
                self.assertEqual(unique_pallet_indices([[0, 0, 100, 100]], [0], [score], self.names), [])
        for box in ([0, 0, 0, 100], [0, float('nan'), 100, 100]):
            self.assertEqual(unique_pallet_indices([box], [0], [.99], self.names), [])

    def test_selection_and_acquisition_agree_at_confidence_boundary(self):
        box = [0, 0, 100, 100]
        for score, eligible in ((MIN_PALLET_CONFIDENCE, True),
                                (MIN_PALLET_CONFIDENCE-1e-5, False)):
            with self.subTest(score=score):
                indices = unique_pallet_indices([box], [0], [score], self.names)
                session = AcquisitionSession()
                session.start(0., 100.)
                session.detection(100., .1, 100.1, True, score, box, 'emty pallet')
                self.assertEqual(bool(indices), eligible)
                self.assertEqual(bool(session.detections), eligible)




class LoadedPalletCargoTests(unittest.TestCase):
    names = {0: 'Box', 1: 'emty pallet', 2: 'pallets'}
    pallet_box = [280.0, 270.0, 420.0, 365.0]
    cargo_on_top = [300.0, 170.0, 405.0, 290.0]

    def test_accepts_pallets_with_box_on_top(self):
        scene = evaluate_loaded_pallet_scene(
            [self.pallet_box, self.cargo_on_top], [2, 0], [.93, .88], self.names,
            require_cargo=True)
        self.assertTrue(scene['accepted'])
        self.assertEqual(scene['eligible_indices'], [0])
        self.assertEqual(scene['loaded_pallet_count'], 1)

    def test_accepts_emty_pallet_label_when_box_is_on_top(self):
        scene = evaluate_loaded_pallet_scene(
            [self.pallet_box, self.cargo_on_top], [1, 0], [.95, .82], self.names,
            require_cargo=True)
        self.assertTrue(scene['accepted'])
        self.assertEqual(scene['eligible_indices'], [0])

    def test_rejects_empty_pallet_without_box(self):
        for cls_id in (1, 2):
            with self.subTest(cls_id=cls_id):
                scene = evaluate_loaded_pallet_scene(
                    [self.pallet_box], [cls_id], [.96], self.names, require_cargo=True)
                self.assertFalse(scene['accepted'])
                self.assertEqual(scene['eligible_indices'], [])
                self.assertEqual(scene['rejection_code'], 'EMPTY_PALLET_NO_BOX')
                self.assertEqual(scene['pallet_count'], 1)
                self.assertEqual(scene['box_count'], 0)

    def test_rejects_box_without_pallet(self):
        scene = evaluate_loaded_pallet_scene(
            [self.cargo_on_top], [0], [.94], self.names, require_cargo=True)
        self.assertFalse(scene['accepted'])
        self.assertEqual(scene['rejection_code'], 'BOX_WITHOUT_PALLET')
        self.assertEqual(scene['box_count'], 1)

    def test_rejects_box_beside_above_or_below_pallet(self):
        beside = [460.0, 220.0, 560.0, 320.0]
        high_shelf = [300.0, 50.0, 405.0, 150.0]
        below_floor = [300.0, 340.0, 405.0, 440.0]
        for bad_box in (beside, high_shelf, below_floor):
            with self.subTest(bad_box=bad_box):
                self.assertFalse(box_on_pallet(bad_box, self.pallet_box))
                scene = evaluate_loaded_pallet_scene(
                    [self.pallet_box, bad_box], [2, 0], [.92, .91], self.names,
                    require_cargo=True)
                self.assertFalse(scene['accepted'])
                self.assertEqual(scene['rejection_code'], 'BOX_NOT_ON_PALLET')

    def test_rejects_low_confidence_box(self):
        scene = evaluate_loaded_pallet_scene(
            [self.pallet_box, self.cargo_on_top], [2, 0], [.94, MIN_BOX_CONFIDENCE - 0.05],
            self.names, require_cargo=True)
        self.assertFalse(scene['accepted'])
        self.assertEqual(scene['rejection_code'], 'EMPTY_PALLET_NO_BOX')

    def test_picks_single_loaded_pallet_when_empty_pallet_also_present(self):
        other_empty = [50.0, 270.0, 180.0, 365.0]
        scene = evaluate_loaded_pallet_scene(
            [other_empty, self.pallet_box, self.cargo_on_top], [1, 2, 0], [.97, .91, .87],
            self.names, require_cargo=True)
        self.assertTrue(scene['accepted'])
        self.assertEqual(scene['eligible_indices'], [1])

    def test_rejects_two_loaded_pallets(self):
        p2 = [50.0, 270.0, 180.0, 365.0]
        b2 = [70.0, 175.0, 165.0, 285.0]
        scene = evaluate_loaded_pallet_scene(
            [self.pallet_box, self.cargo_on_top, p2, b2], [2, 0, 2, 0], [.93, .88, .91, .85],
            self.names, require_cargo=True)
        self.assertFalse(scene['accepted'])
        self.assertEqual(scene['rejection_code'], 'MULTIPLE_LOADED_PALLETS')




class GreenLoadedPalletTests(unittest.TestCase):
    names = {0: 'Box', 1: 'emty pallet', 2: 'pallets'}

    def make_scene_image(self):
        import numpy as np
        img = np.full((480, 640, 3), (200, 210, 220), dtype=np.uint8)
        # Left wood pallet (beige BGR) at [30, 280, 170, 370]
        img[280:370, 30:170] = (140, 175, 195)
        # Right green pallet (dark green BGR) at [210, 280, 350, 370]
        img[280:370, 210:350] = (60, 110, 65)
        # Boxes on top (white/brown)
        img[210:300, 40:160] = (130, 155, 180)
        img[210:300, 220:340] = (230, 230, 235)
        return img

    def test_accepts_only_green_loaded_pallet_when_wood_loaded_pallet_also_present(self):
        img = self.make_scene_image()
        wood_p = [30.0, 280.0, 170.0, 370.0]
        wood_b = [40.0, 210.0, 160.0, 300.0]
        green_p = [210.0, 280.0, 350.0, 370.0]
        green_b = [220.0, 210.0, 340.0, 300.0]
        scene = evaluate_loaded_pallet_scene(
            [wood_p, wood_b, green_p, green_b], [2, 0, 2, 0], [.90, .91, .86, .93],
            self.names, require_cargo=True, require_green=True, image_bgr=img)
        self.assertTrue(scene['accepted'])
        self.assertEqual(scene['eligible_indices'], [2])
        self.assertEqual(scene['pallet_count'], 2)
        self.assertEqual(scene['loaded_pallet_count'], 2)
        self.assertEqual(scene['green_loaded_pallet_count'], 1)

    def test_rejects_wood_loaded_pallet_alone(self):
        img = self.make_scene_image()
        wood_p = [30.0, 280.0, 170.0, 370.0]
        wood_b = [40.0, 210.0, 160.0, 300.0]
        scene = evaluate_loaded_pallet_scene(
            [wood_p, wood_b], [2, 0], [.90, .91],
            self.names, require_cargo=True, require_green=True, image_bgr=img)
        self.assertFalse(scene['accepted'])
        self.assertEqual(scene['rejection_code'], 'NON_GREEN_PALLET')

    def test_rejects_empty_green_pallet(self):
        img = self.make_scene_image()
        green_p = [210.0, 280.0, 350.0, 370.0]
        scene = evaluate_loaded_pallet_scene(
            [green_p], [1], [.95],
            self.names, require_cargo=True, require_green=True, image_bgr=img)
        self.assertFalse(scene['accepted'])
        self.assertEqual(scene['rejection_code'], 'EMPTY_PALLET_NO_BOX')


if __name__ == '__main__':
    unittest.main()
