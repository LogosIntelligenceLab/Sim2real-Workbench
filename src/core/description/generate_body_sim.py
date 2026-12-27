"""Regenerate body-only MuJoCo scenes from the maintained G1 + Revo2 scenes.

Run manually after editing either source scene. This is a repository asset
generator; neither the simulator nor the WBC executes Python at runtime.
"""

from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent / "models/g1/simulation"
for scene in ("empty", "scene_001"):
    source = ROOT / f"{scene}.xml"
    tree = ET.parse(source)
    model = tree.getroot()
    model.set("model", "g1_29dof")

    for asset in model.findall("asset/mesh"):
        if asset.get("file", "").startswith("../hand/"):
            model.find("asset").remove(asset)

    for parent in model.iter("body"):
        for child in list(parent):
            if child.tag == "body" and child.get("name") in {"left_mount", "right_mount"}:
                parent.remove(child)

    equality = model.find("equality")
    if equality is not None:
        model.remove(equality)
    actuator = model.find("actuator")
    for motor in list(actuator):
        if motor.get("joint", "").startswith(("left_thumb", "left_index", "left_middle", "left_ring", "left_pinky",
                                                   "right_thumb", "right_index", "right_middle", "right_ring", "right_pinky")):
            actuator.remove(motor)

    ET.indent(tree, space="  ")
    target = ROOT / f"{scene}_body.xml"
    tree.write(target, encoding="unicode", xml_declaration=False)
    print(target)
