"""Verify loaded-pallet rejection detection and operator reporting in r3_live_prepare."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from r3_live_prepare import (
        recognition_rejected, format_recognition_rejection_report, emit_recognition_rejection)
except ImportError as exc:
    raise unittest.SkipTest(str(exc))


class LoadedPalletRejectionTests(unittest.TestCase):
    def sample_status(self, **overrides):
        scene = dict(
            session=2,
            accepted=False,
            require_cargo=True,
            pallet_count=1,
            box_count=0,
            loaded_pallet_count=0,
            rejection_code='EMPTY_PALLET_NO_BOX',
            rejection_reason='Từ chối: phát hiện pallet trống (không có hàng Box trên pallet).',
            evaluated_frames=5,
            consecutive_rejected_frames=5,
            rejected_preview_path='/tmp/preview.jpg',
            all_detections=[dict(
                class_name='emty pallet', role='pallet', confidence=0.96,
                bbox_xyxy=[280.0, 270.0, 420.0, 365.0], qualified=True,
                eligible=False, has_cargo=False, matched_box_count=0)],
        )
        status = dict(
            session=2, phase='ACQUIRING', enabled=True, detections=0,
            require_cargo=True, scene_evaluation=scene,
            all_detections=scene['all_detections'],
        )
        status.update(overrides)
        return status

    def test_requires_min_frames_and_seconds_and_matching_session(self):
        st = self.sample_status()
        self.assertIsNotNone(recognition_rejected(st, 4.2))
        self.assertIsNone(recognition_rejected(st, 3.0))
        st_few = self.sample_status()
        st_few['scene_evaluation']['consecutive_rejected_frames'] = 4
        self.assertIsNone(recognition_rejected(st_few, 6.0))
        st_stale = self.sample_status()
        st_stale['scene_evaluation']['session'] = 1
        self.assertIsNone(recognition_rejected(st_stale, 6.0))
        st_off = self.sample_status(require_cargo=False)
        self.assertIsNone(recognition_rejected(st_off, 6.0))

    def test_emit_writes_json_report_without_creating_plan_dir(self):
        st = self.sample_status()
        with tempfile.TemporaryDirectory() as tmp:
            plan_dir = Path(tmp) / 'plan'
            emit_recognition_rejection(st, st['scene_evaluation'], 4.8, plan_dir)
            self.assertFalse(plan_dir.exists())
            report_file = Path(tmp) / 'recognition_rejection.json'
            self.assertTrue(report_file.exists())
            data = json.loads(report_file.read_text())
            self.assertEqual(data['status'], 'RECOGNITION_REJECTED')
            self.assertEqual(data['rejection_code'], 'EMPTY_PALLET_NO_BOX')
            self.assertEqual(data['robot_commands'], 0)
            text = format_recognition_rejection_report(st, st['scene_evaluation'], 4.8, report_file)
            self.assertIn('TỪ CHỐI LẤY HÀNG', text)
            self.assertIn('emty pallet', text)
            self.assertIn('KHÔNG', text)
