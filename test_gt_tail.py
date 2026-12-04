from io import BytesIO
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).parent / "modules/navigation_preview"))
from gt_tail import complete_rows, seek_tail


class GroundTruthTailTest(unittest.TestCase):
    def test_pending_line_is_retried_after_append(self):
        source = BytesIO(b'{"x":1}\n{"x":')
        self.assertEqual(list(complete_rows(source)), [{"x": 1}])
        resume = source.tell()
        source.seek(0, 2)
        source.write(b'2}\n')
        source.seek(resume)
        self.assertEqual(list(complete_rows(source)), [{"x": 2}])

    def test_settle_start_does_not_begin_inside_partial_line(self):
        source = BytesIO(b'{"x":1}\n{"x":')
        seek_tail(source)
        self.assertEqual(list(complete_rows(source)), [])
        resume = source.tell()
        source.seek(0, 2)
        source.write(b'2}\n{"x":3}\n')
        source.seek(resume)
        self.assertEqual(list(complete_rows(source)), [{"x": 2}, {"x": 3}])


if __name__ == "__main__":
    unittest.main()

