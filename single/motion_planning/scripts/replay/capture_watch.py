#!/usr/bin/env python3
"""Freeze a capturing planner's replay ring when its rosout shows a known bug signature.

Usage (in the container, beside a run whose planner has replay/capture true):
  capture_watch.py [--node /uav1/planner_node] [--min-gap 30]
Dumps the planner's parameters into the capture folder it announces, then on a signature
(lgl: a dropped global plan followed by a local tree; drop: a dropped global plan;
bwf: any backtrack) waits for the planner's next logged event and calls <node>/replay_freeze.
"""
import argparse
import os
import re
import subprocess

import rospy
from rosgraph_msgs.msg import Log
from std_srvs.srv import Trigger

CAPTURING = re.compile(r"\[planner_replay\]: capturing into (\S+)")
EVENT = re.compile(r"\]: (Start Expanding Global|Start Expanding Local|Plan finished|Sent root|Global Backtracking|Backtracking)")


class Watch:
    def __init__(self, node, min_gap):
        self.node = node
        self.min_gap = min_gap
        self.in_global = False
        self.dropped = False
        self.armed = None
        self.last_freeze = -1e9
        self.freeze = rospy.ServiceProxy(node + "/replay_freeze", Trigger)

    def on_log(self, msg):
        if msg.name != self.node:
            return
        captured = CAPTURING.search(msg.msg)
        if captured:
            folder = captured.group(1)
            subprocess.run(["rosparam", "dump", os.path.join(folder, "params.yaml"), self.node], check=False)
            rospy.loginfo("capture_watch: parameters dumped into %s", folder)
            return
        match = EVENT.search(msg.msg)
        if not match:
            return
        event = match.group(1)
        now = msg.header.stamp.to_sec()
        if self.armed:
            self.call_freeze(now)
        if event == "Start Expanding Global":
            self.in_global, self.dropped = True, False
        elif event == "Start Expanding Local":
            if self.dropped:
                self.arm("lgl")
            self.in_global = self.dropped = False
        elif event == "Plan finished" and self.in_global:
            self.dropped = True
            self.arm("drop")
        elif event == "Sent root":
            self.in_global = self.dropped = False
        elif event.endswith("Backtracking"):
            self.arm("bwf")

    def arm(self, signature):
        if self.armed is None:
            self.armed = signature

    def call_freeze(self, now):
        signature, self.armed = self.armed, None
        if now - self.last_freeze < self.min_gap:
            return
        self.last_freeze = now
        try:
            self.freeze()
            rospy.loginfo("capture_watch: froze on %s at %.1f", signature, now)
        except rospy.ServiceException as error:
            rospy.logwarn("capture_watch: freeze failed: %s", error)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--node", default="/uav1/planner_node")
    parser.add_argument("--min-gap", type=float, default=30.0)
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node("capture_watch")
    watch = Watch(args.node, args.min_gap)
    rospy.Subscriber("/rosout_agg", Log, watch.on_log, queue_size=1000)
    rospy.spin()


if __name__ == "__main__":
    main()
