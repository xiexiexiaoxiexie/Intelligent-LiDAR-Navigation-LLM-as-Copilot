"""Readers for the authors' archives (scripts/cases) and osmAG map, shared by the demo scripts."""
import ast
import glob
import json
import math
import os
import re
import xml.etree.ElementTree as ET

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
CASES = ("case1", "case2", "case3", "case4")
# Table II of the paper, average path length in metres
PAPER_TABLE2 = {
    "ours": (192.5, 126.5, 236.3, 214.7),
    "move_base": (347.3, 202.2, 398.5, 267.5),
    "move_base_noclear": (220.1, 158.7, 248.1, 183.1),
}
UTM_OFFSET = (365557.0, 3450307.0)  # osm_utm_transform of scripts/config.json
REACHED = 1.5  # metres, the threshold of simple_command_move_base.py


def _one(pattern):
    found = [p for p in glob.glob(os.path.join(ROOT, "scripts", "cases", pattern))
             if "deepseek" not in p]
    if len(found) != 1:
        raise FileNotFoundError(pattern)
    return found[0]


def load(path):
    with open(path, encoding="utf-8") as handle:
        return json.load(handle)


def positions(odometry):
    return [(p["pose"]["position"]["x"], p["pose"]["position"]["y"]) for p in odometry]


def length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def case_config(case):
    return load(os.path.join(ROOT, "scripts", "cases", case, case + ".json"))[case]


def recorded_trials(case):
    """Trials of "our method": free pass, topic events in time order, odometry."""
    trials = []
    session = -1
    previous = float("inf")
    for entry in load(_one(f"{case}/{case}_archive*_checked.json")):
        odometry = entry["topics"]["/robot2/odom"]
        if not odometry:
            continue
        events = entry["topics"]["other_topic"]
        first = odometry[0]["timestamp"]
        if first < previous:  # simulation time restarted: new run of the nodes
            session += 1
        previous = odometry[-1]["timestamp"]
        free_pass = next(e["msg"] for e in events if e["topic_name"] == "/free_pass")
        trials.append({"free_pass": as_list(free_pass), "events": events,
                       "odom": odometry, "session": session})
    return trials


def baseline_trials(case, clearing=True):
    suffix = "[0-9].json" if clearing else "_noclear.json"
    return load(_one(f"{case}/robot1_archive1-*{suffix}"))


def as_list(message):
    """Lists were archived as lists or as their printed form."""
    return list(ast.literal_eval(message) if isinstance(message, str) else message)


def llm_json(text):
    """The JSON block of an LLM answer, as utility.check_response_legal extracts it."""
    match = re.search(r"(?<=```json\n)([\s\S]*?)(?=\n```)", text)
    return json.loads(match.group(0)) if match else None


def read_map():
    """Area polygons and passages of the osmAG map, in Gazebo coordinates."""
    root = ET.parse(os.path.join(ROOT, "osmAG", "real", "2F_ShanghaiTech_merge_utm.osm")).getroot()
    nodes = {n.get("id"): (float(n.get("x")) - UTM_OFFSET[0], float(n.get("y")) - UTM_OFFSET[1])
             for n in root.findall("node")}
    areas, passages = {}, {}
    for way in root.findall("way"):
        tags = {t.get("k"): t.get("v") for t in way.findall("tag")}
        points = [nodes[nd.get("ref")] for nd in way.findall("nd")]
        if tags.get("osmAG:type") == "area":
            areas[tags["name"]] = points
        elif tags.get("osmAG:type") == "passage":
            center = tuple(sum(c) / 2 for c in zip(points[0], points[1]))
            passages[tags["name"]] = (tags["osmAG:from"], tags["osmAG:to"], center)
    return areas, passages


def distance_to_area_door(point, area, passages):
    return min(math.dist(point, center) for a, b, center in passages.values() if area in (a, b))
