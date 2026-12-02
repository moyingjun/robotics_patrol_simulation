"""Meaningful malformed-response and independent policy-gate regression tests."""
import json
import sys
from pathlib import Path
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from laya_client import request_decision, validate_response, comparison_facts
from inspection_decision import decide


class LayaContractTests(unittest.TestCase):
    def test_missing_quality_is_not_invented_as_clear(self):
        facts = comparison_facts({})
        self.assertEqual(facts['画面'], '未说明')
        self.assertIsNone(facts['标签数量'])

    def test_missing_probability_is_rejected(self):
        with self.assertRaises(ValueError):
            validate_response({'answers': {'disposition': {'type': 'choice', 'choice': 'continue',
                'probabilities': {'continue': 1.}}}})

    def test_truncated_input_is_rejected(self):
        with self.assertRaises(ValueError):
            validate_response({'usage': {'truncated': True}, 'answers': {'disposition': {
                'type': 'choice', 'choice': 'continue',
                'probabilities': {'continue': 1., 'hold_review': 0., 'retry_observation': 0.}}}})

    def test_remote_endpoint_is_rejected_before_network(self):
        with self.assertRaises(ValueError):
            request_decision({}, {'base_url': 'https://example.com'})

    def test_model_cannot_release_known_anomaly(self):
        raw = {'source': 'laya', 'proposed_choice': 'continue', 'answer_probability': 1.}
        with patch('laya_client.request_decision', return_value=raw):
            result = decide({'status': 'color_mismatch'}, {}, backend='laya')
        self.assertEqual(result['proposed_choice'], 'continue')
        self.assertEqual(result['choice'], 'hold_review')
        self.assertEqual(result['choice_source'], 'policy_gate')
        self.assertFalse(result['automatic_motion_approved'])

    def test_unreadable_is_never_released(self):
        raw = {'source': 'laya', 'proposed_choice': 'continue', 'answer_probability': 1.}
        with patch('laya_client.request_decision', return_value=raw):
            result = decide({'status': 'unreadable'}, {}, backend='laya')
        self.assertEqual(result['choice'], 'retry_observation')

    def test_timeout_is_labeled_without_fake_model_output(self):
        with patch('laya_client.request_decision', side_effect=TimeoutError()):
            result = decide({'status': 'normal'}, {}, backend='laya')
        self.assertEqual(result['source'], 'rules')
        self.assertEqual(result['choice'], 'hold_review')
        self.assertNotIn('proposed_choice', result)


if __name__ == '__main__':
    unittest.main()
