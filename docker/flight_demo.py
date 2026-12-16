#!/usr/bin/env python
"""Headless flight demos for aerial_autonomy with the quad_simulator_parser simulated quadrotor.

mode "goal" (simulator.launch, uav_system_node): Takeoff -> PositionYaw goal -> Land.
mode "vs" (docker/launch/visual_servoing_rpytref_simulator.launch, uav_vision_system_node): Takeoff ->
  a simulated tracked object is published -> TrackROI (relative-pose visual servoing with the polynomial
  reference + RPYT reference controller) -> Land.
Events are sent on the same ROS topics as the rqt GUI; the HTML system status the node publishes is parsed
for the state machine state and the vehicle position. Prints the state sequence, the final position error
and "[demo] flight: PASS|FAIL".
"""
import math
import re
import sys
import time

import rospy
from geometry_msgs.msg import Point, PoseStamped
from std_msgs.msg import String

STATE_RE = re.compile(r"Current state: </td><td[^>]*>([^<]*)<")


def field(status, name):
    match = re.search(name + r": ([-+0-9.eE]+|nan|inf)", status)
    return float(match.group(1)) if match else float("nan")


class FlightDemo(object):
    def __init__(self, goal, target, offset):
        self.goal = goal
        self.target = target
        self.offset = offset
        self.status = ""
        self.states = []
        self.event_pub = rospy.Publisher("/rqt_gui/event_trigger", String, queue_size=1)
        self.pose_pub = rospy.Publisher("/rqt_gui/pose_command_combined", PoseStamped, queue_size=1)
        self.target_pub = rospy.Publisher("/simulated_ros_tracker/target_tracker_point", Point, queue_size=1)
        rospy.Subscriber("/rqt_gui/system_status", String, self.status_cb, queue_size=1)

    def status_cb(self, msg):
        self.status = msg.data
        state = self.state()
        if state and (not self.states or self.states[-1] != state):
            self.states.append(state)
            rospy.loginfo("[demo] state -> %s  (x=%.3f y=%.3f z=%.3f)", state, *self.position())

    def state(self):
        match = STATE_RE.search(self.status)
        return match.group(1).strip() if match else None

    def position(self):
        return tuple(field(self.status, "Local " + axis) for axis in "xyz")

    def wait_state(self, wanted, timeout, resend=None):
        end = time.time() + timeout
        while time.time() < end and not rospy.is_shutdown():
            if self.state() == wanted:
                return True
            if resend is not None:
                resend()
            rospy.sleep(0.5)
        return self.state() == wanted

    def send_event(self, name):
        self.event_pub.publish(String(data=name))

    def send_goal(self):
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "world"
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = self.goal
        pose.pose.orientation.w = 1.0
        self.pose_pub.publish(pose)

    def send_target(self):
        self.target_pub.publish(Point(*self.target))

    def run_vs(self):
        checks = []
        checks.append(("initial Landed", self.wait_state("Landed", 60)))
        rospy.sleep(1.0)
        checks.append(("Takeoff -> Hovering", self.wait_state("Hovering", 60, lambda: self.send_event("Takeoff"))))
        for _ in range(5):
            self.send_target()
            rospy.sleep(0.2)
        t0 = time.time()

        def track():
            self.send_target()
            self.send_event("TrackROI")
        servoing = self.wait_state("VisualServoing", 10, track)
        checks.append(("TrackROI -> VisualServoing", servoing))
        done = servoing and self.wait_state("Hovering", 120, self.send_target)
        servo_time = time.time() - t0
        checks.append(("VisualServoing completed -> Hovering", done))
        expected = tuple(t + o for t, o in zip(self.target, self.offset))
        pos = self.position()
        yaw = field(self.status, "Yaw")
        err = math.sqrt(sum((p - g) ** 2 for p, g in zip(pos, expected)))
        print("[demo] target object at (%.2f, %.2f, %.2f); relative pose goal offset (%.3f, %.3f, %.3f), yaw 90 deg"
              % (self.target + self.offset))
        print("[demo] expected vehicle position (%.3f, %.3f, %.3f); reached x=%.3f y=%.3f z=%.3f yaw=%.1f deg "
              "in %.1f s, error %.3f m" % (expected + pos + (yaw, servo_time, err)))
        checks.append(("relative pose error < 0.2 m", err < 0.2))
        checks.append(("Land -> Landed", self.wait_state("Landed", 60, lambda: self.send_event("Land"))))
        print("[demo] state sequence: " + " -> ".join(self.states))
        for name, ok in checks:
            print("[demo] check %-38s %s" % (name, "ok" if ok else "FAILED"))
        return all(ok for _, ok in checks)

    def run(self):
        checks = []
        checks.append(("initial Landed", self.wait_state("Landed", 60)))
        rospy.sleep(1.0)
        checks.append(("Takeoff -> Hovering", self.wait_state("Hovering", 60, lambda: self.send_event("Takeoff"))))
        hover = self.position()
        t0 = time.time()
        self.send_goal()
        reached = self.wait_state("ReachingGoal", 10, self.send_goal)
        reached = reached and self.wait_state("Hovering", 120)
        goal_time = time.time() - t0
        checks.append(("PositionYaw goal -> Hovering", reached))
        pos = self.position()
        err = math.sqrt(sum((p - g) ** 2 for p, g in zip(pos, self.goal)))
        print("[demo] hover after takeoff: x=%.3f y=%.3f z=%.3f" % hover)
        print("[demo] goal (%.2f, %.2f, %.2f) reached at x=%.3f y=%.3f z=%.3f in %.1f s, error %.3f m"
              % (self.goal + pos + (goal_time, err)))
        checks.append(("goal error < 0.2 m", err < 0.2))
        checks.append(("Land -> Landed", self.wait_state("Landed", 60, lambda: self.send_event("Land"))))
        final = self.position()
        print("[demo] after landing: x=%.3f y=%.3f z=%.3f" % final)
        print("[demo] state sequence: " + " -> ".join(self.states))
        for name, ok in checks:
            print("[demo] check %-30s %s" % (name, "ok" if ok else "FAILED"))
        return all(ok for _, ok in checks)


def main():
    rospy.init_node("aa_flight_demo", disable_signals=True)
    def triple(name, default):
        return tuple(float(v) for v in str(rospy.get_param(name, default)).split(","))
    demo = FlightDemo(triple("~goal", "1.0,2.0,3.0"), triple("~target", "2.0,1.0,1.5"),
                      triple("~offset", "0.0,-0.595,0.255"))
    ok = demo.run_vs() if rospy.get_param("~mode", "goal") == "vs" else demo.run()
    print("[demo] flight: %s" % ("PASS" if ok else "FAIL"))
    sys.stdout.flush()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
