"""Humanoid Demonstration Intel Real Sense Box"""

#!/usr/bin/env python3
import os
import csv
import time
import threading
import numpy as np
import rospy
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401  (needed for 3D projection)
from geometry_msgs.msg import PoseStamped
from bi_manual_gripper_actions import HealBGripperSimpleController, HealWGripperSimpleController
from inspire_hand_gripper import InspireHandController
from ACSF_humanoidv2 import DualDSSyncController
from dual_home import VelocityCommander
from datetime import datetime
import time 
#time.sleep(20)
# -----------------------------------------------------------------------------
# Plotting function: 3D trajectory + spherical obstacle
# -----------------------------------------------------------------------------
def plot_trajectory_and_obstacle(trajectory, obstacle_center, obstacle_radius):
    """
    Plot Robot B’s 3D end‐effector trajectory alongside the spherical obstacle.

    Args:
        trajectory (list of [x, y, z]): recorded end‐effector positions.
        obstacle_center (tuple or list): (x, y, z) center of sphere.
        obstacle_radius (float): radius of sphere.
    """
    fig = plt.figure(figsize=(8, 6))
    ax = fig.add_subplot(111, projection="3d")

    # Convert trajectory to NumPy array
    traj = np.array(trajectory)

    # 1) Plot the trajectory line
    ax.plot(
        traj[:, 0],
        traj[:, 1],
        traj[:, 2],
        label="End Effector Path",
        color="blue",
        linewidth=2
    )

    # 2) Mark start (green) and end (red) points
    ax.scatter(traj[0, 0], traj[0, 1], traj[0, 2],
               color="green", s=50, label="Start")
    ax.scatter(traj[-1, 0], traj[-1, 1], traj[-1, 2],
               color="red", s=50, label="End")

    # 3) Plot the spherical obstacle
    u = np.linspace(0, 2 * np.pi, 50)
    v = np.linspace(0, np.pi, 50)
    x = obstacle_radius * np.outer(np.cos(u), np.sin(v)) + obstacle_center[0]
    y = obstacle_radius * np.outer(np.sin(u), np.sin(v)) + obstacle_center[1]
    z = obstacle_radius * np.outer(np.ones_like(u), np.cos(v)) + obstacle_center[2]
    ax.plot_surface(x, y, z, color="gray", alpha=0.5, linewidth=0)

    # 4) Labels & title
    ax.set_xlabel("X (m)", fontsize=12)
    ax.set_ylabel("Y (m)", fontsize=12)
    ax.set_zlabel("Z (m)", fontsize=12)
    ax.set_title("Robot End‐Effector Trajectory without Obstacle", fontsize=14)
    ax.legend()

    # 5) Equal aspect ratio
    max_range = np.array([
        traj[:, 0].max() - traj[:, 0].min(),
        traj[:, 1].max() - traj[:, 1].min(),
        traj[:, 2].max() - traj[:, 2].min()
    ]).max() / 2.0

    mid_x = 0.5 * (traj[:, 0].max() + traj[:, 0].min())
    mid_y = 0.5 * (traj[:, 1].max() + traj[:, 1].min())
    mid_z = 0.5 * (traj[:, 2].max() + traj[:, 2].min())

    ax.set_xlim(mid_x - max_range, mid_x + max_range)
    ax.set_ylim(mid_y - max_range, mid_y + max_range)
    ax.set_zlim(mid_z - max_range, mid_z + max_range)

    plt.tight_layout()
    plt.show()

# ——————————————————————————————————————————————————————
# globals for trajectories & error logging
trajectoryA = []
trajectoryB = []

error_data_phases = [
    {'pos_error_A': [], 'ori_error_A': [], 'pos_error_B': [], 'ori_error_B': []}
    for _ in range(3)
]

# these get rebound each phase
error_data    = error_data_phases[0]
current_phase = 0

targetA_pos = None
targetA_quat = None
targetB_pos = None
targetB_quat = None

# ensure logs directory
os.makedirs("logs", exist_ok=True)
# ——————————————————————————————————————————————————————

def normalize(q: np.ndarray) -> np.ndarray:
    return q / np.linalg.norm(q)

def ee_pose_callback_A(msg: PoseStamped):
    global trajectoryA, error_data, targetA_pos, targetA_quat
    p = msg.pose.position
    curr_pos = np.array([p.x, p.y, p.z])
    trajectoryA.append(curr_pos.tolist())

    if targetA_pos is not None:
        error_data['pos_error_A'].append(np.linalg.norm(curr_pos - targetA_pos))

    q = msg.pose.orientation
    curr_q = np.array([q.x, q.y, q.z, q.w])
    if targetA_quat is not None:
        dot = np.clip(abs(np.dot(curr_q, targetA_quat)), 0.0, 1.0)
        error_data['ori_error_A'].append(2 * np.arccos(dot))

def ee_pose_callback_B(msg: PoseStamped):
    global trajectoryB, error_data, targetB_pos, targetB_quat
    p = msg.pose.position
    curr_pos = np.array([p.x, p.y, p.z])
    trajectoryB.append(curr_pos.tolist())

    if targetB_pos is not None:
        error_data['pos_error_B'].append(np.linalg.norm(curr_pos - targetB_pos))

    q = msg.pose.orientation
    curr_q = np.array([q.x, q.y, q.z, q.w])
    if targetB_quat is not None:
        dot = np.clip(abs(np.dot(curr_q, targetB_quat)), 0.0, 1.0)
        error_data['ori_error_B'].append(2 * np.arccos(dot))

if __name__ == "__main__":
    rospy.init_node("dual_dls_ds_mover", anonymous=True)
    # subscribe to end-effector poses
    rospy.Subscriber("/robotA/end_effector_pose", PoseStamped, ee_pose_callback_A)
    rospy.Subscriber("/robotB/end_effector_pose", PoseStamped, ee_pose_callback_B)

    # obstacle parameters
    obstacleB_center = [-0.0065, 0.325691002100132, 0.21]
    obstacleB_radius = 0.0
    obstacleA_center = [0.3094306185016577, -0.45500344861848346, 0.08240409990427864]
    obstacleA_radius = 0.00 # 0.08

    controller = DualDSSyncController(
        node_name="dual_dls_ds_mover",
        obstacleB_center=obstacleB_center,
        obstacleB_radius=obstacleB_radius,
        obstacleA_center=obstacleA_center,
        obstacleA_radius=obstacleA_radius,
        log_scalars=True
    )

    try:
        heal_gripperA = HealWGripperSimpleController()
        inspire_gripper = InspireHandController()

        # --- Phase 1: async move ---
        current_phase = 0
        error_data = error_data_phases[current_phase]
        for lst in error_data.values(): lst.clear()

        healb_start, healw_start = controller._get_initial_poses()
        asyncB_pos = np.array([-0.312, -0.410, -0.165])
        asyncB_quat = normalize(np.array([0.983, 0.174, -0.019, 0.048]))
        targetB_pos, targetB_quat = asyncB_pos.copy(), asyncB_quat.copy()
        targetA_pos = controller._pos_np(healw_start)
        targetA_quat = controller._quat_np(healw_start)

        heal_gripperA.open_gripper()
        inspire_gripper.open_fully()
        controller._run_ds_move(
            startB=healb_start, startA=healw_start,
            goalB_pos=asyncB_pos, goalB_quat=asyncB_quat,
            goalA_pos=targetA_pos, goalA_quat=targetA_quat,
            tau_ci_pos=0.0, tau_ci_ori=0.0
        )
        inspire_gripper.grab_box(delay=0.3)

        # --- Phase 2: sync move ---
        current_phase = 1
        error_data = error_data_phases[current_phase]
        for lst in error_data.values(): lst.clear()

        healb_sync, healw_sync = controller._get_current_poses()
        syncB_pos = np.array([0.01547402142864479, -0.4345139865940525, 0.1920545004791129])
        syncB_quat = normalize(np.array([0.7492614813189474, -0.055049081108463634, 0.657410269587378, 0.05821141401736859]))
        syncA_pos = np.array([0.05193951920674292, -0.4096054722273143, 0.23004140097459114])
        syncA_quat = normalize(np.array([0.03716871494867866, -0.6820904359029062, -0.06536269582600773, 0.7273918076753438]))
        targetB_pos, targetB_quat = syncB_pos.copy(), syncB_quat.copy()
        targetA_pos, targetA_quat = syncA_pos.copy(), syncA_quat.copy()

        controller._run_ds_move(
            startB=healb_sync, startA=healw_sync,
            goalB_pos=syncB_pos, goalB_quat=syncB_quat,
            goalA_pos=syncA_pos, goalA_quat=syncA_quat,
            tau_ci_pos=0.0, tau_ci_ori=0.0
        )
        heal_gripperA.close_gripper()
        inspire_gripper.open_fully()

        # --- Phase 3: async move again ---
        current_phase = 2
        error_data = error_data_phases[current_phase]
        for lst in error_data.values(): lst.clear()

        healb_cur, healw_cur = controller._get_current_poses()
        asyncB2_pos = np.array([-0.450, -0.543, -0.094])
        asyncB2_quat = normalize(np.array([0.933, -0.236, 0.081, 0.258]))
        asyncA2_pos = np.array([0.486, -0.323, -0.036])
        asyncA2_quat = normalize(np.array([0.010, 0.998, -0.047, 0.050]))
        targetB_pos, targetB_quat = asyncB2_pos.copy(), asyncB2_quat.copy()
        targetA_pos, targetA_quat = asyncA2_pos.copy(), asyncA2_quat.copy()

        controller._run_ds_move(
            startB=healb_cur, startA=healw_cur,
            goalB_pos=asyncB2_pos, goalB_quat=asyncB2_quat,
            goalA_pos=asyncA2_pos, goalA_quat=asyncA2_quat,
            tau_ci_pos=0.0, tau_ci_ori=0.0
        )
        heal_gripperA.open_gripper()

        # plot_trajectory_and_obstacle(
        #         trajectory=trajectoryA,
        #         obstacle_center=tuple(obstacleA_center),
        #         obstacle_radius=obstacleA_radius
        #     )

        # proceed to any further tasks
        time.sleep(2)
        node = VelocityCommander()
        threading.Thread(target=node.run, kwargs={'exit_on_done': False}).start()
        time.sleep(9)

    except KeyboardInterrupt:
        rospy.loginfo("Ctrl+C caught; shutting down.")
    finally:
        rospy.signal_shutdown("User requested shutdown")
