import importlib.util
from pathlib import Path
import unittest

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('derive_offline', HERE / 'derive_offline.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
UPSTREAM = HERE / 'artifacts/w2_67_22/run_live.sh'


class DerivationTests(unittest.TestCase):
    def test_upstream_composition(self):
        text = UPSTREAM.read_text(encoding='utf-8')
        output = module.derive(text)
        self.assertEqual(output.count('rid="w26717b_'), 1)
        self.assertIn('"$artifacts/w2_67_25/host" "$rid" "$dest"', output)
        self.assertIn('"$1/w267_17_b_stage.py" "$2" "$3"', output)
        self.assertIn('gateway_script="$artifacts/w2_67_25/host/gateway_candidate.py"', output)
        self.assertIn('trap cleanup EXIT', output)
        self.assertIn('finalize()', output)
        self.assertIn('unset W26723_OBSTACLE_INTEGRATION W26723_OBSTACLE_AGENT', output)
        self.assertNotIn('gateway_script="$workstream/fix/host/autonomy_gateway.py"', output)
        self.assertIn('stop_flag="$candidate/evidence/stop"', output)
        self.assertNotIn('stop_flag=${W26717B_STOP_FLAG', output)

    def test_rejects_changed_and_ambiguous_stage(self):
        text = UPSTREAM.read_text(encoding='utf-8')
        anchor = 'exec python3 -B "$1/stage.py" "$2" "$3"'
        for changed in (text.replace(anchor, ''), text + '\n' + anchor):
            with self.assertRaises(ValueError):
                module.derive(changed)


if __name__ == '__main__':
    unittest.main(verbosity=2)
