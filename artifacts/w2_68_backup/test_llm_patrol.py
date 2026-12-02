import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parent / 'artifacts/w2_67_22/host'))
from llm_patrol import preview, stations_for

CONTEXT = {'slots':[{'slot_id':'B1-L1-C1','rack_id':'B1','level':'L1','station_id':'view:obs_B1'},
                    {'slot_id':'A2-L1-C1','rack_id':'A2','level':'L1','station_id':'view:obs_A2'}],
           'stations':[{'internal_id':'obs_A2'},{'internal_id':'obs_B1'}]}
INTENT = {'task_type':'inspect_inventory','targets':[{'rack':'B1'}],'require_confirmation':True}


class LlmPatrolTest(unittest.TestCase):
    def test_model_only_selects_scope_and_cannot_dispatch(self):
        bench = SimpleNamespace(mode='PATROL', stop_latched=lambda:False, run=Path('test-run'),
            task_preview=Mock(return_value={'ok':True,'preview':{'legs':[]}}), task_patrol_start=Mock(),
            context_payload=lambda:CONTEXT, patrol_goals=lambda names:names)
        interpreter = Mock(return_value={'ok':True,'candidate':INTENT})
        result = preview(bench, '检查食品货架', interpreter)
        self.assertEqual(result['stations'], ['obs_B1'])
        self.assertEqual(bench.task_preview.call_args.args[:3], ('PATROL',['obs_B1'],True))
        bench.task_patrol_start.assert_not_called()

    def test_rejects_coordinates_and_unknown_targets(self):
        for target in ({'x':1}, {'rack':'FAKE'}):
            with self.assertRaises(ValueError):
                stations_for({**INTENT, 'targets':[target]}, CONTEXT)


if __name__ == '__main__':
    unittest.main()
