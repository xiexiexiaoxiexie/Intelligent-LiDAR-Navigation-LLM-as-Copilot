"""Gazebo closed loop: the authors' nodes, move_base and the recorded LLM answers.

Every trial starts all the nodes again. The experience file of the case is empty before the
first trial and is kept between the trials of one call, as in the paper.
"""
import argparse
import json
import os
import shutil
import signal
import subprocess
import tempfile

import merge_world
import osmag_data as data
from check_archives import closed_areas, enters
from recorded_llm import RecordedLlm

OUT_DIR = os.environ.get("OUT_DIR", ".")


def clear_experience(case):
    folder = os.path.join(data.ROOT, "scripts", "cases", case)
    path = os.path.join(folder, "experience_2floor.json")
    doors = dict.fromkeys(data.load(path))
    with open(path, "w", encoding="utf-8") as handle:
        json.dump({door: [] for door in doors}, handle)
    answers = os.path.join(folder, "passage_experience_from_openai.json")
    if os.path.exists(answers):
        os.remove(answers)


def run_trial(case, index, trial, areas, passages, options):
    config = data.case_config(case)
    polygon = areas[trial["free_pass"][0]]
    start = [sum(c) / len(polygon) for c in zip(*polygon)]
    name = f"{case}_{index + 1:02d}_{trial['free_pass'][0]}"
    output = os.path.join(OUT_DIR, name + ".json")
    work = tempfile.mkdtemp(prefix="trial_")
    job = {"free_pass": trial["free_pass"], "rtf": options.rtf, "limit": options.limit,
           "reached": data.REACHED, "output": output,
           "goal_doors": [door for a, b, door in passages.values()
                          if trial["free_pass"][1] in (a, b)],
           "params": {"/human_natural_language_command": config["human_natural_language_command"],
                      "/world_file": config["world_file"], "/case_num": case,
                      "/Bcommand_move_base": True, "/closed_passage": config["closed_passage"],
                      "/closed_area": config["closed_area"], "/case_text": "",
                      "/Change_floor": False, "/in_elevator": False, "/second_floor": False}}
    job_file = os.path.join(work, "job.json")
    with open(job_file, "w", encoding="utf-8") as handle:
        json.dump(job, handle)
    if os.path.exists(output):
        os.remove(output)
    llm = RecordedLlm(case, index)
    world = os.path.join(data.ROOT, "worlds", case + "_with_collision.world")
    if not options.original_world:
        merged = os.path.join(work, case + ".world")
        merge_world.merge(world, merged)
        world = merged
    environment = dict(os.environ, TRIAL_JOB=job_file, ROS_LOG_DIR=os.path.join(work, "ros"),
                       OPENAI_BASE_URL="http://recorded.invalid/v1", NO_PROXY="", no_proxy="")
    with open(os.path.join(OUT_DIR, name + ".log"), "w", encoding="utf-8") as log:
        launch = subprocess.Popen(
            ["roslaunch", "osmAG_intelligent_navigation", "gazebo_trial.launch",
             f"world:={world}", f"x:={start[0]}", f"y:={start[1]}"],
            stdout=log, stderr=subprocess.STDOUT, env=environment, start_new_session=True)
        try:
            launch.wait(timeout=options.wall)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGINT)
            launch.wait(timeout=60)
    llm.close()
    for node_log in ("osmAGPathPlanning", "PassageCostEvaluatorNode", "NavigationEventMonitor"):
        for folder, _dirs, files in os.walk(os.path.join(work, "ros")):
            for file in files:
                if file.startswith(node_log) and file.endswith("-stdout.log"):
                    shutil.copy(os.path.join(folder, file),
                                os.path.join(OUT_DIR, f"{name}_{node_log}.log"))
    shutil.rmtree(work, ignore_errors=True)
    if not os.path.exists(output):
        return {"name": name, "ok": False, "length": 0.0, "reached": False, "entered": False,
                "text": "no result (see the .log file)"}
    result = data.load(output)
    result["llm"] = llm.used
    with open(output, "w", encoding="utf-8") as handle:
        json.dump(result, handle)
    points = data.positions(result["odom"])
    reached = result["navigation_result"] == "True" or result["at_goal"]
    entered = enters(points, closed_areas(case, areas))
    recorded = data.length(data.positions(trial["odom"]))
    paths = [data.as_list(e["msg"]) for e in result["events"] if e["topic_name"] == "/areas_path"]
    archived = [data.as_list(e["msg"]) for e in trial["events"]
                if e["topic_name"] == "/areas_path"]
    rules = sum(u["source"] == "rule" for u in llm.used)
    return {"name": name, "ok": reached and not entered, "length": data.length(points),
            "reached": reached, "entered": entered, "recorded": recorded, "rules": rules,
            "text": f"{'reached' if reached else 'NOT REACHED'} "
                    f"(navigation_result {result['navigation_result']}), closed area entered: "
                    f"{entered}, path {data.length(points):.1f} m (recorded {recorded:.1f} m), "
                    f"final area path as recorded: {bool(paths) and paths[-1] == archived[-1]}, "
                    f"LLM answers {len(llm.used)} of which by rule {rules}, "
                    f"sim {result['sim_seconds']:.0f} s, wall {result['wall_seconds']:.0f} s"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", type=int, choices=(1, 2, 3, 4), required=True)
    parser.add_argument("--trials", default="all", help='"all" or 1-based numbers, e.g. 1,2,5')
    parser.add_argument("--rtf", type=float, default=1.0, help="real-time factor asked to Gazebo")
    parser.add_argument("--limit", type=float, default=2500, help="simulated seconds per trial")
    parser.add_argument("--wall", type=float, default=3000, help="wall seconds per trial")
    parser.add_argument("--original-world", action="store_true",
                        help="do not merge the wall boxes into one static model (slow)")
    options = parser.parse_args()
    case = f"case{options.case}"
    trials = data.recorded_trials(case)
    wanted = (range(len(trials)) if options.trials == "all"
              else [int(n) - 1 for n in options.trials.split(",")])
    areas, passages = data.read_map()
    clear_experience(case)
    results = []
    for index in wanted:
        result = run_trial(case, index, trials[index], areas, passages, options)
        results.append(result)
        print(f"[gazebo] {result['name']}: {result['text']}", flush=True)
    reached = sum(r["reached"] for r in results)
    entered = sum(r["entered"] for r in results)
    ok = all(r["ok"] for r in results)
    mean = sum(r["length"] for r in results) / len(results)
    print(f"[gazebo] {case}: {reached}/{len(results)} trials reached the goal, "
          f"{entered} entered a closed area, mean path {mean:.1f} m")
    if len(results) == len(trials):
        paper = data.PAPER_TABLE2["ours"][options.case - 1]
        ok = ok and abs(mean - paper) <= 0.1 * paper
        print(f"[gazebo] Table II 'our method' {paper} m, difference {100 * (mean / paper - 1):+.1f} %")
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return ok


if __name__ == "__main__":
    raise SystemExit(0 if main() else 1)
