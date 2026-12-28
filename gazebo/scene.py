"""Extract the repository's vehicle and ground in a test-only world."""
import xml.etree.ElementTree as ET
from pathlib import Path


def generate(source=Path("robot_scene.sdf"), output=Path("isolated.sdf")):
    world = ET.parse(source).getroot().find("world")
    target = ET.Element("sdf", version="1.9")
    test = ET.SubElement(target, "world", name="preview_trial")
    test.append(world.find("physics"))
    test.append(world.find("plugin[@filename='gz-sim-physics-system']"))
    test.append(world.find("model[@name='ground_plane']"))
    model = world.find("model[@name='vehicle_blue']")
    test.append(model)
    for link in model.findall("link"):
        for child in list(link):
            if child.tag in ("sensor", "visual"):
                link.remove(child)
    model.find("plugin[@filename='gz-sim-diff-drive-system']/topic").text = "/tn_drive"
    odom = ET.SubElement(model, "plugin", filename="gz-sim-odometry-publisher-system",
                         name="gz::sim::systems::OdometryPublisher")
    for key, value in [("odom_frame", "world"), ("robot_base_frame", "base_link"),
                       ("odom_topic", "/tn_truth"), ("dimensions", "3"),
                       ("odom_publish_frequency", "50")]:
        ET.SubElement(odom, key).text = value
    assert not list(test.iter("uri")) and not list(test.iter("sensor"))
    ET.ElementTree(target).write(output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    generate()
