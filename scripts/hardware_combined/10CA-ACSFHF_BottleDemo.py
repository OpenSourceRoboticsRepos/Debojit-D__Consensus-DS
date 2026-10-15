"""Humanoid Demonstration Milton Water Bottle"""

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
    obstacleB_center = [-0.22311953343797795, -0.404967954013958, -0.061004834387535364]
    obstacleB_radius = 0.00 #0.065
    obstacleA_center = [0.26358284770494866, -0.32317266424257875, 0.045383798388479114]
    obstacleA_radius = 0.00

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
        asyncB_pos = np.array([-0.14311953343797795, -0.364967954013958, -0.051004834387535364])
        asyncB_quat = normalize(np.array([0.695365930549121, 0.23184077036931872, 0.2145931784931002, 0.6454965898983079]))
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
        inspire_gripper.grab_bottle(delay=0.3)

        # --- Phase 2: sync move ---
        current_phase = 1
        error_data = error_data_phases[current_phase]
        for lst in error_data.values(): lst.clear()

        healb_sync, healw_sync = controller._get_current_poses()
        syncB_pos = np.array([0.051987104416052116, -0.40291754527613144, 0.11281310884664458])
        syncB_quat = normalize(np.array([0.6195860909024673, 0.3352486401734228, 0.3033218488036453, 0.6416519938879712]))
        #syncA_pos = controller._pos_np(healw_sync)
        #syncA_quat = controller._quat_np(healw_sync)
        syncA_pos = np.array([0.028301893209033313, -0.2740282029428048, 0.1241546289722065])
        syncA_quat = normalize(np.array([0.5537686920719244,-0.4740056033393452, -0.4570331925108138, 0.5096857704774856]))
        targetB_pos, targetB_quat = syncB_pos.copy(), syncB_quat.copy()
        targetA_pos, targetA_quat = syncA_pos.copy(), syncA_quat.copy()

        controller._run_ds_move(
            startB=healb_sync, startA=healw_sync,
            goalB_pos=syncB_pos, goalB_quat=syncB_quat,
            goalA_pos=syncA_pos, goalA_quat=syncA_quat,
            tau_ci_pos=0.0, tau_ci_ori=0.0
        )
        heal_gripperA.close_gripper()
        inspire_gripper.open_fully2()

        # --- Phase 3: async move again ---
        current_phase = 2
        error_data = error_data_phases[current_phase]
        for lst in error_data.values(): lst.clear()

        healb_cur, healw_cur = controller._get_current_poses()
        asyncB2_pos = np.array([-0.37133793329688414, -0.4434652760698661, 0.11131632016913451])
        asyncB2_quat = normalize(np.array([0.646924041866922, 0.23697884672406988, -0.01706745093346374, 0.7245957579081791]))
        asyncA2_pos = np.array([0.4782324584316119, -0.3230089383990502, 0.02463185391394355])
        asyncA2_quat = normalize(np.array([0.7211317940686703, -0.0024573795831886996, 0.057214975333591045, 0.690426928404782]))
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
        #         trajectory=trajectoryB,
        #         obstacle_center=tuple(obstacleB_center),
        #         obstacle_radius=obstacleB_radius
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
