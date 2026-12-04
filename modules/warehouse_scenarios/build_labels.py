"""Build Gazebo materials, geometry QR labels and derived worlds for W2.68."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
BASE = HERE.parent / "inventory_mapping"
CATALOG = json.loads((HERE / "catalog.json").read_text(encoding="utf-8"))
COLORS = {"blue": "0.06 0.24 0.92", "green": "0.06 0.77 0.23",
          "yellow": "0.96 0.83 0.04", "purple": "0.54 0.10 0.75"}


def box(link, name, pose, size, rgb):
    visual = ET.SubElement(link, "visual", name=name)
    ET.SubElement(visual, "pose").text = pose
    ET.SubElement(ET.SubElement(ET.SubElement(visual, "geometry"), "box"), "size").text = size
    material = ET.SubElement(visual, "material")
    for field in ("ambient", "diffuse", "emissive"):
        ET.SubElement(material, field).text = f"{rgb} 1"


def pattern(identity):
    matrix = cv2.QRCodeEncoder_create().encode(identity)
    rows, cols = np.where(matrix == 0)
    code = matrix[rows.min():rows.max()+1, cols.min():cols.max()+1]
    return np.pad(code, 4, constant_values=255)


def model(identity, info, wrong=False):
    suffix = identity.split("-")[1]
    name = f"w268_bin_{suffix}" + ("_wrong" if wrong else "")
    root = ET.parse(BASE / f"models/w257_bin_{suffix}/model.sdf")
    root.find("model").set("name", name)
    link = root.find("model/link")
    front = float(link.find("visual[@name='marker_base']/pose").text.split()[0])
    color = "purple" if wrong else CATALOG["racks"][info["home"].split("-")[0]]["color"]
    box(link, "w268_colour", f"{front-.008:.5f} -0.232 0 0 0 0", "0.003 0.075 0.105", COLORS[color])
    matrix = pattern(identity)
    side, center = 0.27, 0.317
    step = side / len(matrix)
    box(link, "w268_qr_white", f"{front-.007:.5f} {center} 0 0 0 0", f"0.003 {side} {side}", "0.96 0.96 0.96")
    for row, values in enumerate(matrix):
        black = np.flatnonzero(np.diff(np.r_[False, values == 0, False]))
        for left, right in zip(black[::2], black[1::2]):
            y = center + (len(values) / 2 - (left + right) / 2) * step
            z = (len(matrix) / 2 - row - 0.5) * step
            box(link, f"w268_qr_{row}_{left}", f"{front-.010:.5f} {y:.7f} {z:.7f} 0 0 0",
                f"0.002 {(right-left)*step:.7f} {step:.7f}", "0.009 0.009 0.009")
    target = HERE / "models" / name
    target.mkdir(parents=True, exist_ok=True)
    ET.indent(root)
    root.write(target / "model.sdf", encoding="utf-8", xml_declaration=True)
    (target / "model.config").write_text(
        f'<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>\n',
        encoding="utf-8")


def main():
    originals = (BASE / "world/w257_scn_a.sdf").read_text(encoding="utf-8")
    normal = originals.replace("model://w257_bin_", "model://w268_bin_")
    (HERE / "world").mkdir(exist_ok=True)
    (HERE / "world/qr.sdf").write_text(normal, encoding="utf-8")
    (HERE / "world/qr-anomaly.sdf").write_text(
        normal.replace("<uri>model://w268_bin_101</uri>", "<uri>model://w268_bin_101_wrong</uri>"),
        encoding="utf-8")
    occluder = """
    <!-- Visual screen for backup-view acceptance. Raised above the LiDAR. -->
    <model name="w268_camera_occluder">
      <static>true</static><pose>-1.93 1.03 0.56 0 0 0</pose>
      <link name="screen"><visual name="panel">
        <geometry><box><size>0.19 0.035 0.25</size></box></geometry>
        <material><ambient>0.22 0.22 0.22 1</ambient><diffuse>0.22 0.22 0.22 1</diffuse></material>
      </visual></link>
    </model>
"""
    (HERE / "world/qr-backup.sdf").write_text(normal.replace("</world>", occluder + "</world>"),
                                            encoding="utf-8")
    labels = HERE / "labels"
    labels.mkdir(exist_ok=True)
    for identity, row in CATALOG["bins"].items():
        model(identity, row)
        image = pattern(identity).repeat(10, axis=0).repeat(10, axis=1)
        assert cv2.QRCodeDetector().detectAndDecode(image)[0] == identity
        cv2.imwrite(str(labels / f"{identity}.png"), image)
    model("BIN-101", CATALOG["bins"]["BIN-101"], wrong=True)


if __name__ == "__main__":
    main()
