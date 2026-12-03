"""Convert the candidate's box visuals, preserving markers and geometry."""
import xml.etree.ElementTree as ET
from round_scene import CATALOG_PATH, paint_box
import json

def convert(root, color):
    link = root.find("model/link")
    for visual in list(link.findall("visual")):
        if visual.get("name", "").startswith(("w268_qr_", "w268_colour")):
            link.remove(visual)
    paint_box(root, color)

if __name__ == "__main__":
    catalog = json.loads(CATALOG_PATH.read_text(encoding="utf8"))
    for path in sorted((CATALOG_PATH.parent / "models").glob("*/model.sdf")):
        tag = path.parent.name.split("_")[2]
        identity = f"BIN-{tag}"
        color = catalog["racks"][catalog["bins"][identity]["home"].split("-")[0]]["color"]
        root = ET.parse(path)
        convert(root, "purple" if path.parent.name.endswith("_wrong") else color)
        root.write(path, encoding="utf-8", xml_declaration=True)

