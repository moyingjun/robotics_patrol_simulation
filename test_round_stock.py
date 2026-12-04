from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

from backend import round_session
from round_stock import HERE, prepare_stock, validate_edit


class StockTest(unittest.TestCase):
    def test_move_and_replace_do_not_duplicate_or_edit_catalog(self):
        original = (HERE/"catalog.json").read_bytes()
        with TemporaryDirectory() as directory:
            path = prepare_stock(Path(directory), {"slot":"A1-L1-C1","identity":"BIN-102"})
            includes = ET.parse(path).findall("world/include")
            names = [node.findtext("name") for node in includes]
            self.assertEqual(names.count("bin_102"), 1)
            self.assertNotIn("bin_101", names)
            box = next(node for node in includes if node.findtext("name") == "bin_102")
            self.assertEqual(box.findtext("pose").split()[:3], ["-1.95","2.15","0.58"])
        self.assertEqual((HERE/"catalog.json").read_bytes(), original)

    def test_fill_empty_and_move_out(self):
        with TemporaryDirectory() as directory:
            target = Path(directory)
            fill = prepare_stock(target, {"slot":"A1-L1-C2","identity":"BIN-101"})
            names = [n.findtext("name") for n in ET.parse(fill).findall("world/include")]
            self.assertNotIn("placard_1", names)
            self.assertEqual(names.count("bin_101"), 1)
            remove = prepare_stock(target, {"slot":"A1-L1-C1","identity":None})
            self.assertNotIn("bin_101", [n.findtext("name") for n in ET.parse(remove).findall("world/include")])

    def test_invalid_selector(self):
        with self.assertRaises(ValueError):
            validate_edit({"slot":"../../","identity":"BIN-101"})
