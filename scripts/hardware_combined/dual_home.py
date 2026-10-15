#!/usr/bin/env python3
import os
import sys
import rospy
import numpy as np
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

# Direct import path
sys.path.append('/home/addverb/Debojit_WS/Addverb_Heal_and_Syncro_Hardware/src/addverb_heal_motion_planning/utils/TRAJECTORY_PLANNERS')
from trajectory_planners import TrajectoryPlanner

# Default joint targets
DEFAULT_TARGETS = {
    'robotA': np.array([-0.2, 0.65, 0.0, 0.6, 1.32, 0.1]),
    'robotB': np.array([0.15, -0.65, 0.0, -0.75, 0.0, -0.1]),
}

TOLERANCE = 0.005  # radians

class VelocityCommander:
    def __init__(self,
                 robots=['robotA', 'robotB'],
                 targets=DEFAULT_TARGETS,
                 dt=0.01,
                 total_time=8.0):
        """
        Initialize velocity-based joint-space commander.

        Args:
            robots: List of robot namespaces
            targets: Dictionary mapping each robot to its target joint config
            dt: Control loop time step
            total_time: Duration of motion (s)
        """
        self.robots = robots
        self.targets = targets
        self.dt = dt
        self.T = total_time

        self.current_state = {r: None for r in self.robots}
        self.velocity_traj = {r: None for r in self.robots}
        self.current_idx = {r: 0 for r in self.robots}
        self.traj_generated = {r: False for r in self.robots}
        self.done = {r: False for r in self.robots}

        self.traj_planner = TrajectoryPlanner()

        # ROS publishers/subscribers
        self.pubs = {}
        for r in self.robots:
            self.pubs[r] = rospy.Publisher(f"/{r}/velocity_controller/command",
                                           Float64MultiArray, queue_size=1)
            rospy.Subscriber(f"/{r}/joint_states", JointState, self._make_callback(r))

    def _make_callback(self, robot_name):
        def callback(msg: JointState):
            q = np.array(msg.position)
            self.current_state[robot_name] = q

            if not self.traj_generated[robot_name]:
                target_q = self.targets[robot_name]
                _, vel_traj, _ = self.traj_planner.quintic_joint_trajectory(
                    q, target_q, self.T, self.dt
                )
                self.velocity_traj[robot_name] = vel_traj
                self.traj_generated[robot_name] = True
                self.current_idx[robot_name] = 0
                rospy.loginfo(f"[{robot_name}] Trajectory generated: {q} → {target_q}")
        return callback

    def is_done(self):
        """
        Return True if all robots have converged.
        """
        return all(self.done.values())

    def run(self, exit_on_done=True):
        """
        Execute the velocity-based trajectory for each robot.

        Args:
            exit_on_done: Whether to call rospy.signal_shutdown after convergence
        """
        rate = rospy.Rate(1.0 / self.dt)
        while not rospy.is_shutdown():
            for r in self.robots:
                if self.done[r] or self.current_state[r] is None:
                    continue

                # Check convergence
                if np.all(np.abs(self.current_state[r] - self.targets[r]) <= TOLERANCE):
                    zero_msg = Float64MultiArray(data=np.zeros_like(self.targets[r]).tolist())
                    self.pubs[r].publish(zero_msg)
                    self.done[r] = True
                    rospy.loginfo(f"[{r}] Reached target within ±{TOLERANCE} rad.")
                    continue

                if self.traj_generated[r]:
                    idx = self.current_idx[r]
                    traj = self.velocity_traj[r]
                    if idx < len(traj):
                        vel_cmd = traj[idx]
                        msg = Float64MultiArray(data=vel_cmd.tolist())
                        self.pubs[r].publish(msg)
                        self.current_idx[r] += 1
                    else:
                        zero_msg = Float64MultiArray(data=np.zeros_like(self.targets[r]).tolist())
                        self.pubs[r].publish(zero_msg)

            if self.is_done():
                rospy.loginfo("✅ All robots converged.")
                if exit_on_done:
                    rospy.signal_shutdown("All targets reached.")
                return

            rate.sleep()
