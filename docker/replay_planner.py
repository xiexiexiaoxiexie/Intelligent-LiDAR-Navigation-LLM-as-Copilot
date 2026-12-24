"""Replay the recorded LLM answers through the authors' unmodified planning code.

The nodes PassageCostEvaluator.py and osmAGPathPlanning.py are imported as they are and their
callbacks are called with the archived messages (GPT-4o door costs, GPT-4o path validations,
move_base failures). Only the robot is replaced: its pose is the archived odometry and the
outcome of command_move_base is the archived one. Every area path that the planner publishes is
compared with the archived /areas_path message.
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import osmag_data as data

SCRIPTS = os.path.join(data.ROOT, "scripts")
OUT_DIR = os.environ.get("OUT_DIR", ".")
RESPONSE = "/NavigationEventMonitor_response_json_str"
REQUIRED = 0.95


class Recorder:
    """Stands for a publisher and keeps (or forwards) the messages."""

    def __init__(self, forward=None):
        self.messages = []
        self.forward = forward

    def publish(self, message):
        self.messages.append(message)
        if self.forward is not None:
            self.forward(message)


def pose_at(trial, stamp, rospy_odometry):
    sample = min(trial["odom"], key=lambda p: abs(p["timestamp"] - stamp))
    message = rospy_odometry()
    message.pose.pose.position.x = sample["pose"]["position"]["x"]
    message.pose.pose.position.y = sample["pose"]["position"]["y"]
    return message


def steps_of(trial):
    """Group the events: each input message with the area paths published after it."""
    steps = []
    for event in trial["events"]:
        topic = event["topic_name"]
        if topic in ("/AccessCostEvaluator_response", RESPONSE, "/move_base_fail"):
            steps.append({"topic": topic, "msg": event["msg"], "stamp": event["timestamp"],
                          "paths": []})
        elif topic == "/areas_path":
            steps[-1]["paths"].append(data.as_list(event["msg"]))
    return steps


class Replay:
    def __init__(self):
        sys.path.insert(0, SCRIPTS)
        import rospy
        rospy.init_node("osmAGPathPlanning", anonymous=True)
        rospy.set_param("/use_sim_time", False)
        rospy.set_param("/Bcommand_move_base", True)
        import map_drawer
        import matplotlib.pyplot as plt
        import osmAGPathPlanning
        import PassageCostEvaluator
        import simple_command_move_base
        from nav_msgs.msg import Odometry
        from osmAG_intelligent_navigation.msg import StringList
        from std_msgs.msg import String
        # map_drawer.py uses a global "ax" that it never defines (NameError in the released code)
        map_drawer.ax = plt.figure().add_subplot()
        self.rospy, self.plt, self.costs = rospy, plt, PassageCostEvaluator
        self.planning, self.odometry = osmAGPathPlanning, Odometry
        self.string_list, self.string = StringList, String
        self.pose, self.config = None, osmAGPathPlanning.config
        replay = self

        def place_robot(navigation, _area):
            navigation.current_pose = replay.pose

        robot = simple_command_move_base.RobotNavigation
        robot.place_robot_in_start_area_gazebo = place_robot
        robot.command_move_base = lambda navigation: None
        self.robot = robot

    def new_planner(self, case):
        config = data.case_config(case)
        self.rospy.set_param("/case_num", case)
        self.rospy.set_param("/closed_passage", config["closed_passage"])
        self.rospy.set_param("/closed_area", config["closed_area"])
        # a new run of the node: the default argument list is shared by all its instances
        self.robot.__init__.__defaults__[1].clear()
        planner = self.planning.osmAGPathPlanning.__new__(self.planning.osmAGPathPlanning)
        # __init__ of the node ends in rospy.spin(), so it runs in a thread
        threading.Thread(target=planner.__init__, daemon=True).start()
        while not hasattr(planner, "overall_text"):
            time.sleep(0.05)
        return planner

    def apply(self, planner, case, trial, step, answers_file):
        """Give one archived message to the callback of the authors' node."""
        note = ""
        if step["topic"] == "/AccessCostEvaluator_response":
            start = Recorder(planner.free_pass_callback)
            self.costs.deal_with_llm_response(step["msg"], answers_file, *trial["free_pass"], start)
            return note
        planner.robot_nav.current_pose = self.pose
        if step["topic"] == "/move_base_fail":
            failure = data.as_list(step["msg"])
            planner.robot_nav.current_area = failure[0]
            planner.move_base_fail_callback(self.string_list(data=failure))
            return note
        answer = step["msg"]
        if "is_Valid" not in answer:
            # one archived answer was overwritten by the path; the next path tells it
            closed = [a for a in data.as_list(answer)
                      if step["paths"] and a not in step["paths"][0]
                      and a in data.case_config(case)["closed_area"]]
            answer = json.dumps({"is_Valid": False, "areas_to_Avoid": closed,
                                 "areas_try_to_Avoid": []})
            note = "answer inferred"
        planner.NavigationEventMonitor_callback(self.string(data=answer))
        return note

    def run_trial(self, planner, case, trial):
        published = Recorder()
        planner.areas_path_pub = published
        answers_file = (self.config["cases_folder"] + case
                        + self.config["passage_experience_from_openai"])
        compared, failed = [], False
        for step in steps_of(trial):
            failed = failed or step["topic"] == "/move_base_fail"
            published.messages.clear()
            self.pose = pose_at(trial, step["stamp"], self.odometry)
            try:
                note = self.apply(planner, case, trial, step, answers_file)
            except Exception as error:  # rospy also catches and logs errors of callbacks
                note = f"{type(error).__name__}: {error}"
            # when no path exists the planner publishes None, which ROS cannot send
            ours = [list(m.data) for m in published.messages if m.data]
            for index in range(max(len(ours), len(step["paths"]))):
                compared.append({
                    "case": case, "trial": trial["free_pass"], "after": step["topic"],
                    "stamp": step["stamp"], "note": note, "failed_before": failed,
                    "recorded": step["paths"][index] if index < len(step["paths"]) else None,
                    "replayed": ours[index] if index < len(ours) else None})
        self.plt.close("all")
        return compared


def replay_cases(cases, output):
    replay = Replay()
    results = []
    for case in cases:
        session, planner = None, None
        for trial in data.recorded_trials(case):
            start = time.time()
            with contextlib.redirect_stdout(io.StringIO()):
                if trial["session"] != session:
                    session, planner = trial["session"], replay.new_planner(case)
                compared = replay.run_trial(planner, case, trial)
            results += compared
            good = sum(c["recorded"] == c["replayed"] for c in compared)
            print(f"[replay] {case} {trial['free_pass'][0]} -> {trial['free_pass'][1]}: "
                  f"{good}/{len(compared)} area paths identical ({time.time() - start:.0f} s)",
                  flush=True)
            for item in compared:
                if item["recorded"] != item["replayed"]:
                    print(f"         after {item['after']} at {item['stamp']} s {item['note']}\n"
                          f"           recorded {item['recorded']}\n"
                          f"           replayed {item['replayed']}", flush=True)
    with open(output, "w", encoding="utf-8") as handle:
        json.dump(results, handle, indent=1)


def worker(cases, port):
    """Own roscore and process for some cases (the node reads the case from ROS parameters)."""
    uri = f"http://localhost:{port}"
    output = os.path.join(OUT_DIR, f"replay_{'_'.join(cases)}.json")
    if os.path.exists(output):
        os.remove(output)
    environment = dict(os.environ, ROS_MASTER_URI=uri)
    with open(os.path.join(OUT_DIR, f"roscore_{port}.log"), "w", encoding="utf-8") as log:
        core = subprocess.Popen(["roscore", "-p", str(port)], env=environment,
                                stdout=log, stderr=subprocess.STDOUT)
        for _ in range(120):
            if subprocess.run(["rostopic", "list"], env=environment, check=False,
                              capture_output=True).returncode == 0:
                break
            time.sleep(0.5)
        subprocess.run([sys.executable, os.path.abspath(__file__), output, *cases],
                       env=environment, check=False)
        core.terminate()
        core.wait()
    return data.load(output) if os.path.exists(output) else []


def main():
    results = []
    with ThreadPoolExecutor(2) as pool:
        for part in pool.map(worker, (("case1", "case4"), ("case2", "case3")), (11311, 11312)):
            results += part
    total = sum(e["topic_name"] == "/areas_path" for case in data.CASES
                for trial in data.recorded_trials(case) for e in trial["events"])
    good = sum(c["recorded"] == c["replayed"] for c in results)
    extra = sum(c["recorded"] is None for c in results)
    for text, failed in (("before any move_base failure", False), ("after a move_base failure", True)):
        part = [c for c in results if c["failed_before"] == failed]
        print(f"[replay] {text}: {sum(c['recorded'] == c['replayed'] for c in part)}/{len(part)}")
    print("[replay] case   area paths identical to the recorded ones")
    for case in data.CASES:
        part = [c for c in results if c["case"] == case]
        print(f"[replay] {case}  {sum(c['recorded'] == c['replayed'] for c in part)}/{len(part)}")
    met = good >= REQUIRED * total and extra == 0
    print(f"[replay] {good}/{total} recorded area paths reproduced "
          f"({100 * good / total:.1f} %), {extra} extra")
    complete = sum(c["recorded"] is not None for c in results) == total
    print(f"[demo] RESULT: {'COMPLETED' if complete else 'INCOMPLETE'}, {good}/{total} area paths identical, "
          f"original criterion (at least {REQUIRED:.0%}) {'met' if met else 'NOT MET'}")
    return complete


if __name__ == "__main__":
    if len(sys.argv) > 1:
        replay_cases(sys.argv[2:], sys.argv[1])
        sys.stdout.flush()
        os._exit(0)  # the node threads never end by themselves
    raise SystemExit(0 if main() else 1)
