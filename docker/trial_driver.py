#!/usr/bin/env python3
"""Run one trial: set the parameters of the case node, publish the start and goal, log the run."""
import json
import math
import os
import time

import rospy
from gazebo_msgs.srv import GetPhysicsProperties, SetPhysicsProperties
from nav_msgs.msg import Odometry
from osmAG_intelligent_navigation.msg import StringList
from std_msgs.msg import String

EVERY = 10  # keep one odometry message out of 10


class Driver:
    def __init__(self, job):
        self.job = job
        self.events, self.odom, self.count = [], [], 0
        self.result, self.position = None, None
        for name, value in job["params"].items():
            rospy.set_param(name, value)
        for topic, kind in (("/areas_path", StringList), ("/move_base_fail", StringList),
                            ("/free_pass", StringList), ("/navigation_result", String),
                            ("/event_monitor_fail", String), ("/actual_areas_path", StringList),
                            ("/NavigationEventMonitor_response_json_str", String)):
            rospy.Subscriber(topic, kind, self.on_event, callback_args=topic)
        rospy.Subscriber("/robot2/odom", Odometry, self.on_odom)

    def on_event(self, message, topic):
        self.events.append({"timestamp": rospy.get_time(), "topic_name": topic,
                            "msg": message.data})
        if topic == "/navigation_result" and message.data in ("True", "False"):
            self.result = message.data

    def on_odom(self, message):
        point = message.pose.pose.position
        self.position = (point.x, point.y)
        self.count += 1
        if self.count % EVERY == 0:
            self.odom.append({"timestamp": rospy.get_time(),
                              "pose": {"position": {"x": point.x, "y": point.y, "z": point.z}}})

    def set_speed(self):
        rospy.wait_for_service("/gazebo/set_physics_properties")
        get = rospy.ServiceProxy("/gazebo/get_physics_properties", GetPhysicsProperties)()
        rospy.ServiceProxy("/gazebo/set_physics_properties", SetPhysicsProperties)(
            get.time_step, self.job["rtf"] / get.time_step, get.gravity, get.ode_config)

    def at_goal(self):
        return any(math.dist(self.position, door) < self.job["reached"]
                   for door in self.job["goal_doors"])

    def run(self):
        publisher = rospy.Publisher("trial_free_pass", StringList, queue_size=1)
        self.set_speed()
        # move_base gets its first map, and starts its server, only after the first plan
        while (publisher.get_num_connections() == 0 or self.position is None
               or not any(e["msg"] == "Parameter_ready" for e in self.events)):
            time.sleep(0.5)
        self.odom.clear()
        begin, wall = rospy.get_time(), time.time()
        publisher.publish(StringList(data=self.job["free_pass"]))
        arrived = None
        while not rospy.is_shutdown():
            time.sleep(0.2)
            now = rospy.get_time()
            if self.result == "True" or now - begin > self.job["limit"]:
                break
            if arrived is None and self.at_goal():
                arrived = now
            # the authors' node may miss its own arrival (see the log); do not wait for ever
            if arrived is not None and now - arrived > 30:
                break
        outcome = {"free_pass": self.job["free_pass"], "events": self.events, "odom": self.odom,
                   "navigation_result": self.result, "at_goal": arrived is not None,
                   "final_position": self.position, "sim_seconds": rospy.get_time() - begin,
                   "wall_seconds": time.time() - wall}
        with open(self.job["output"], "w", encoding="utf-8") as handle:
            json.dump(outcome, handle)


if __name__ == "__main__":
    rospy.init_node("trial_driver")
    with open(os.environ["TRIAL_JOB"], encoding="utf-8") as job_file:
        Driver(json.load(job_file)).run()
