"""Recompute Table I and Table II of the paper from the result files shipped by the authors."""
import glob
import os

from matplotlib.path import Path

import osmag_data as data


def baseline_mean(case, clearing, goals, passages):
    """Mean length over the runs that reached the goal (failed runs are left out)."""
    lengths, failed = [], 0
    for trial in data.baseline_trials(case, clearing):
        points = data.positions(trial["/robot1/odom"])
        goal = goals.get(tuple(trial["trial_free_pass"]))
        ok = points and goal and min(
            data.distance_to_area_door(points[-1], trial["trial_free_pass"][1], passages), 99) < 5
        if ok:
            lengths.append(data.length(points))
        else:
            failed += 1
    return sum(lengths) / len(lengths), failed


def closed_areas(case, areas):
    return [areas[a] for a in data.case_config(case)["closed_area"] if a in areas]


def enters(points, polygons):
    return bool(points) and any(Path(p).contains_points(points).any() for p in polygons)


def table1():
    labels = []
    for case in data.CASES:
        for trial in data.recorded_trials(case):
            labels += [e.get("checked_by_human") for e in trial["events"]
                       if e["topic_name"] == "/NavigationEventMonitor_response_json_str"]
    print(f"Table I  GPT-4o   : {labels.count(True)}/{len(labels)} answers labelled correct by the "
          f"authors = {labels.count(True) / len(labels):.3f} (paper 0.96)")
    labels = []
    for path in sorted(glob.glob(os.path.join(data.ROOT, "scripts/cases/case?/*deepseek*"))):
        labels += [e.get("checked_by_human") for e in data.load(path)]
    print(f"Table I  DeepSeek : {labels.count(True)}/{len(labels)} answers labelled correct by the "
          f"authors = {labels.count(True) / len(labels):.3f} (paper 0.93)")


def main():
    areas, passages = data.read_map()
    table1()
    ok = True
    baseline_entered = 0
    for index, case in enumerate(data.CASES):
        trials = data.recorded_trials(case)
        closed = closed_areas(case, areas)
        ours = sum(data.length(data.positions(t["odom"])) for t in trials) / len(trials)
        paper = data.PAPER_TABLE2["ours"][index]
        ok = ok and abs(ours - paper) <= 0.1
        entered = sum(enters(data.positions(t["odom"]), closed) for t in trials)
        baseline_entered += sum(enters(data.positions(t["/robot1/odom"]), closed)
                                for clearing in (True, False)
                                for t in data.baseline_trials(case, clearing))
        far = [round(data.distance_to_area_door(data.positions(t["odom"])[-1], t["free_pass"][1],
                                                passages), 2) for t in trials]
        goals = {tuple(t["free_pass"]): True for t in trials}
        text = []
        for name, clearing in (("move_base", True), ("move_base_noclear", False)):
            mean, failed = baseline_mean(case, clearing, goals, passages)
            text.append(f"{name} {mean:.1f} m (paper {data.PAPER_TABLE2[name][index]}, "
                        f"{failed} runs left out)")
        print(f"Table II {case}: {len(trials)} trials, our method {ours:.1f} m (paper {paper}); "
              + "; ".join(text))
        print(f"         {case}: recorded runs entering a closed area {entered}; "
              f"largest final distance to a door of the goal {max(far)} m")
    print(f"Baseline runs entering a closed area: {baseline_entered} of 74 (paper 25)")
    print(f"[archives] Table II 'our method' within 0.1 m in all cases: {ok}")
    return ok


if __name__ == "__main__":
    raise SystemExit(0 if main() else 1)
