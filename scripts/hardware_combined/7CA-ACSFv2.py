"""
Humanoid Demonstration.
"""


#!/usr/bin/env python3
import rospy
import threading
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401  (needed for 3D projection)
from geometry_msgs.msg import PoseStamped
from bi_manual_gripper_actions import HealBGripperSimpleController, HealWGripperSimpleController
from inspire_hand_gripper import InspireHandController

from ACSF_humanoidv2 import DualDSSyncController
from dual_home import VelocityCommander
import time

# -----------------------------------------------------------------------------
# Utility: Normalize a quaternion (or any vector)
# -----------------------------------------------------------------------------
def normalize(q: np.ndarray) -> np.ndarray:
    return q / np.linalg.norm(q)

# -----------------------------------------------------------------------------
# Collect Robot B's end-effector positions over time
# -----------------------------------------------------------------------------
trajectoryB = []  # Will hold lists of [x, y, z]
trajectoryA = []

def ee_pose_callback_B(msg: PoseStamped):
    """
    ROS subscriber callback for /robotB/end_effector_pose.
    Appends the (x, y, z) of the end effector to trajectoryB.
    """
    p = msg.pose.position
    trajectoryB.append([p.x, p.y, p.z])

def ee_pose_callback_A(msg: PoseStamped):
    """
    ROS subscriber callback for /robotA/end_effector_pose.
    Appends the (x, y, z) of the end effector to trajectoryB.
    """
    p = msg.pose.position
    trajectoryA.append([p.x, p.y, p.z])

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
    ax.set_title("Robot End‐Effector Trajectory with Obstacle", fontsize=14)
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

# -----------------------------------------------------------------------------
# Main
# -----------------------------------------------------------------------------
if __name__ == "__main__":
    # 1) Initialize ROS node
    rospy.init_node("dual_dls_ds_mover", anonymous=True)

    # 2) Subscribe to /robotB/end_effector_pose to record trajectory
    rospy.Subscriber(
        "/robotB/end_effector_pose",
        PoseStamped,
        ee_pose_callback_B
    )

    rospy.Subscriber(
        "/robotA/end_effector_pose",
        PoseStamped,
        ee_pose_callback_A
    )

    # 3) Instantiate the DualDSSyncController with your obstacle parameters
    # define separate spheres for B and A:
    obstacleB_center = [-0.0065, 0.325691002100132, 0.21]
    #obstacleB_radius = 0.080
    obstacleB_radius = 0.0
    #obstacleA_center = [-0.1675, 0.4515, 0.2053]
    obstacleA_center = [0.41079417930597295, -0.6332933058009316, 0.0476139393961837]     
    obstacleA_radius = 0.00
    #obstacleA_radius = 0.00
    controller = DualDSSyncController(
        node_name="dual_dls_ds_mover",
        obstacleB_center=obstacleB_center,
        obstacleB_radius=obstacleB_radius,
        obstacleA_center=obstacleA_center,
        obstacleA_radius=obstacleA_radius
    )

    try:
        heal_gripperA = HealWGripperSimpleController()
        inspire_gripper = InspireHandController()
        for i in range(1):
            healb_start_msg, healw_start_msg = controller._get_initial_poses()

            asyncB_pos = np.array([-0.41486897571360504, -0.5843649189449347, 0.07729544367235405])
            asyncB_quat = normalize(np.array([-0.6754604913860195, 0.026298506914367668, 0.7331845643571915, -0.07417484545981448]))

            heal_gripperA.open_gripper()
            inspire_gripper.open_fully()

            controller._run_ds_move(
                startB=healb_start_msg,
                startA=healw_start_msg,
                goalB_pos=asyncB_pos,
                goalB_quat=asyncB_quat,
                goalA_pos=controller._pos_np(healw_start_msg),
                goalA_quat=controller._quat_np(healw_start_msg),
                tau_ci_pos=0.0,
                tau_ci_ori=0.0,
            )

            inspire_gripper.grab_box(delay=0.1)
            
            healb_sync_start, healw_sync_start = controller._get_current_poses()

            #     # 4) Sync move for both robots
            syncB_pos = np.array([-0.2951387620556226, -0.6353637405494741, 0.22008483353542074])
            syncB_quat = normalize(np.array([0.9986653720200024, -0.04364259812886357, 0.026343624836234394, 0.008295287047525525]))
            syncA_pos = np.array([0.3057155103620795, -0.6918458813475135, 0.1559459558847605])
            syncA_quat = normalize(np.array([0.12473684148545161, -0.02237949262861364, -0.04471023754889175, 0.9909292978534043]))

            #heal_gripperW.open_gripper()    

            controller._run_ds_move(
                startB=healb_sync_start,
                startA=healw_sync_start,
                goalB_pos=syncB_pos,
                goalB_quat=syncB_quat,
                goalA_pos=syncA_pos,
                goalA_quat=syncA_quat,
                tau_ci_pos=1.0,
                tau_ci_ori=1.0,
            )
            
            heal_gripperA.close_gripper()
            inspire_gripper.open_fully()

            
            healb_cur, healw_cur = controller._get_current_poses()
            asyncA2_pos = np.array([0.6285756063290047, -0.5242671506880243, 0.06875295832374893])
            asyncA2_quat = normalize(np.array([0.16299398453247693, -0.7386459974019871, 0.10438914316835611,0.645707331781843]))


            asyncB2_pos = np.array([-0.4389436939409226, -0.6672266402226112, 0.1795172088933032])
            asyncB2_quat = normalize(np.array([0.7438809233630578, -0.06126008008475949, -0.6648426614440418,-0.029539972385511697]))
            controller._run_ds_move(
                startB=healb_cur,
                startA=healw_cur,
                goalB_pos= asyncB2_pos,
                goalB_quat= asyncB2_quat,
                goalA_pos=asyncA2_pos,
                goalA_quat=asyncA2_quat,
                tau_ci_pos=0.0,
                tau_ci_ori=0.0,
            )

            heal_gripperA.open_gripper()

        # plot_trajectory_and_obstacle(
        #     trajectory=trajectoryA,
        #     obstacle_center=tuple(obstacleA_center),
        #     obstacle_radius=obstacleA_radius
        # )
        time.sleep(2)
        node = VelocityCommander()
        threading.Thread(target=node.run, kwargs={'exit_on_done': False}).start()
        time.sleep(9)


    except KeyboardInterrupt:
        rospy.loginfo("Ctrl+C caught in main; shutting down.")
    finally:
       # guarantee that run() loops see rospy.is_shutdown()==True
        rospy.signal_shutdown("User requested shutdown")