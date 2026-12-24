"""Write the case world with all its wall boxes in one static model.

The released worlds hold about 1850 static one-box models, and Gazebo visits every model in each
1 ms step (0.2 times real time on our CPU). The merged world has the same boxes at the same poses.
Visuals are left out because nothing is rendered.
"""
import sys
import xml.etree.ElementTree as ET


def merge(source, target):
    tree = ET.parse(source)
    world = tree.getroot().find("world")
    walls = ET.Element("model", name="walls")
    ET.SubElement(walls, "static").text = "true"
    link = ET.SubElement(walls, "link", name="link")
    count = 0
    for model in world.findall("model"):
        parts = model.findall("link")
        if (model.findtext("static") != "true" or len(parts) != 1
                or parts[0].find("pose") is not None or parts[0].find("collision/pose") is not None):
            continue
        for shape in parts[0].findall("collision"):
            box = ET.SubElement(link, "collision", name=f"wall_{count}")
            ET.SubElement(box, "pose").text = model.findtext("pose")
            box.append(shape.find("geometry"))
            count += 1
        world.remove(model)
    world.append(walls)
    tree.write(target)
    return count


if __name__ == "__main__":
    print(merge(sys.argv[1], sys.argv[2]), "boxes merged")
