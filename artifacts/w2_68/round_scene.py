"""Seeded scene preparation using the existing stock and color catalog."""
import argparse
import json
from pathlib import Path
import random
import secrets
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
CATALOG_PATH = HERE / "catalog.json"
COLORS = {"blue": "0.06 0.24 0.92", "yellow": "0.96 0.83 0.04",
          "purple": "0.54 0.10 0.75", "green": "0.06 0.77 0.23"}


def paint_box(root, color):
    """Keep the box, lid and ribs in one hue while preserving the tag."""
    rgb = [float(channel) for channel in COLORS[color].split()]
    for visual in root.findall("model/link/visual"):
        name = visual.get("name", "")
        if name.startswith("marker_"):
            continue
        material = visual.find("material")
        if material is None:
            continue
        shade = 1 if name == "body" else .82
        rgba = " ".join(f"{channel * shade:.4g}" for channel in rgb) + " 1"
        for field in ("ambient", "diffuse", "emissive"):
            element = material.find(field)
            if element is not None:
                element.text = rgba if field != "emissive" else "0 0 0 1"


def preview(scene, seed=None):
    catalog = json.loads((HERE / "catalog.json").read_text(encoding="utf-8"))
    changes = []
    if scene == "qr-random":
        seed = secrets.randbits(32) if seed is None else seed
        rng = random.Random(seed)
        for identity in sorted(rng.sample(sorted(catalog["bins"]), rng.randint(1, 2))):
            slot = catalog["bins"][identity]["home"]
            expected = catalog["racks"][slot.split("-")[0]]["color"]
            actual = rng.choice(sorted(COLORS.keys() - {expected}))
            changes.append(dict(identity=identity, slot=slot, expected=expected, actual=actual))
    elif scene == "qr-anomaly":
        changes = [dict(identity="BIN-101", slot="A1-L1-C1", expected="blue", actual="purple")]
    elif scene != "qr":
        raise ValueError("未知场景")
    return {"scene": scene, "seed": seed, "changes": changes}


def prepare(derived, seed=None):
    scene = preview("qr-random", seed)
    resources = derived / "round_models"
    world = (HERE / "world/qr.sdf").read_text(encoding="utf-8")
    for change in scene["changes"]:
        original = "w268_bin_" + change["identity"].split("-")[1]
        name = original + "_round"
        model_dir = resources / name
        model_dir.mkdir(parents=True)
        model = ET.parse(HERE / "models" / original / "model.sdf")
        model.find("model").set("name", name)
        paint_box(model, change["actual"])
        model.write(model_dir / "model.sdf", encoding="utf-8", xml_declaration=True)
        config = ET.parse(HERE / "models" / original / "model.config")
        config.find("name").text = name
        config.write(model_dir / "model.config", encoding="utf-8", xml_declaration=True)
        uri = f"<uri>model://{original}</uri>"
        if world.count(uri) != 1:
            raise ValueError(f"货箱 {original} 在场景中应恰好出现一次")
        world = world.replace(uri, f"<uri>model://{name}</uri>")
    result = derived / "qr-random.sdf"
    result.write_text(world, encoding="utf-8")
    (derived / "round_scene.json").write_text(json.dumps(scene, ensure_ascii=False, indent=2),
                                             encoding="utf-8")
    return result, resources


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("scene", choices=("qr", "qr-anomaly", "qr-random"))
    parser.add_argument("--seed", type=int)
    options = parser.parse_args()
    print(json.dumps(preview(options.scene, options.seed), ensure_ascii=False, indent=2))

