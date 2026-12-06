"""Create the documented nominal-geometry, torque-driven MuJoCo scene.

The original Menagerie model and its BSD license remain unchanged under
models/ur5e/. This script creates models/scene.xml from that source. Meshes
are reused; only documented kinematic offsets, actuation, and scene change.
"""

from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent


def build_scene():
    tree = ET.parse(ROOT / "models/ur5e/ur5e.xml")
    root = tree.getroot()
    root.find("compiler").set("meshdir", "ur5e/assets")
    option = root.find("option")
    option.set("timestep", "0.001")
    option.set("gravity", "0 0 -9.81")

    # Align the rounded/simplified source geometry with our nominal UR5e
    # DH model. The lateral offsets satisfy 0.138-0.1317+0.127=0.1333.
    changes = {
        "shoulder_link": "0 0 0.1625",
        "forearm_link": "0 -0.1317 0.425",
        "wrist_1_link": "0 0 0.3922",
        "wrist_3_link": "0 0 0.0997",
    }
    for body in root.findall(".//body"):
        if body.get("name") in changes:
            body.set("pos", changes[body.get("name")])
    root.find(".//site[@name='attachment_site']").set("pos", "0 0.0996 0")

    # Use a capsule enclosing the original flange cylinder, so the SAME
    # collision primitives are evaluated by our geometry code and MuJoCo.
    root.find(".//default[@class='eef_collision']/geom").set("type", "capsule")
    for index, geom in enumerate(root.findall(".//worldbody//geom")):
        if geom.get("class") in ("collision", "eef_collision"):
            geom.set("name", f"robot_collision_{index}")

    # Remove the source's hidden position servos. Motor torques below are
    # commanded by explicit proportional joint-velocity feedback plus gravity
    # compensation; there is no hidden joint-position PD servo in the model.
    root.remove(root.find("actuator"))
    keyframe = root.find("keyframe")
    if keyframe is not None:
        root.remove(keyframe)
    actuators = ET.SubElement(root, "actuator")
    names = [
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ]
    for i, name in enumerate(names):
        limit = 150 if i < 3 else 28
        ET.SubElement(
            actuators,
            "motor",
            name=f"torque_{i+1}",
            joint=name,
            gear="1",
            ctrllimited="true",
            ctrlrange=f"{-limit} {limit}",
        )

    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="1600", offheight="1000")
    ET.SubElement(visual, "headlight", diffuse="0.8 0.8 0.8", ambient="0.4 0.4 0.4")
    ET.SubElement(
        root.find("asset"),
        "texture",
        name="studio_sky",
        type="skybox",
        builtin="gradient",
        rgb1="0.88 0.92 0.97",
        rgb2="1 1 1",
        width="256",
        height="1536",
    )
    world = root.find("worldbody")
    ET.SubElement(world, "light", pos="-0.3 -1 2", dir="0 0 -1", directional="true")
    ET.SubElement(
        world,
        "geom",
        name="floor",
        type="plane",
        size="2 2 0.1",
        rgba="0.93 0.94 0.96 1",
        contype="1",
        conaffinity="1",
    )
    ET.SubElement(
        world,
        "geom",
        name="obstacle",
        type="sphere",
        size="0.055",
        pos="1 1 0.5",
        rgba="0.91 0.34 0.12 1",
        contype="1",
        conaffinity="1",
    )
    ET.indent(tree, space="  ")
    output = ROOT / "models/scene.xml"
    tree.write(output, encoding="utf-8", xml_declaration=True)
    return output


if __name__ == "__main__":
    print(build_scene())
