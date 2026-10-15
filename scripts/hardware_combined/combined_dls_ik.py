#!/usr/bin/env python3
# File: dual_dls_velocity_commander.py
# Author: Debojit Das (2025)
#
# Description:
# - Damped Least Squares Cartesian velocity control.
# - Supports dual-arm systems (robotA and robotB) with flexible input.
# - Uses live pose feedback or forward kinematics.
# - Ensures quaternion hemisphere continuity.
# - Uses quaternion log-map for better orientation convergence.
# - Limits linear and angular velocities per axis.
# ------------------------------------------------------------------------

import os
import sys
import rospy
import numpy as np
import PyKDL as kdl
from geometry_msgs.msg import Pose, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from urdf_parser_py.urdf import URDF
from kdl_parser_py.urdf import treeFromParam
from scipy.spatial.transform import Rotation as R

# ---------------------------------------------------------------------
# Hard-coded joint limits  (rad).  Update these numbers per your robot.
# Structure: { robot_id : [ (q_min, q_max), … ] }
# ---------------------------------------------------------------------
JOINT_LIMITS = {
    "robotA": [(-np.pi, np.pi)] * 6,   # will raise if len ≠ n_joints
    "robotB": [(-np.pi, np.pi)] * 6,
}


# ------------------------ Utilities ------------------------
def normalize_quaternion(q):
    q = np.array(q)
    return q / np.linalg.norm(q)

def quaternion_multiply(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    x = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
    y = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2
    z = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2
    w = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
    return np.array([x, y, z, w])

def quaternion_log_error(q_target, q_current):
    q1 = normalize_quaternion(q_target)
    q2 = normalize_quaternion(q_current)
    q2_inv = np.array([-q2[0], -q2[1], -q2[2], q2[3]])
    q_err = quaternion_multiply(q1, q2_inv)
    q_err = normalize_quaternion(q_err)
    if q_err[3] < 0.0:
        q_err *= -1.0
    angle = 2 * np.arccos(np.clip(q_err[3], -1.0, 1.0))
    if angle < 1e-6:
        return np.zeros(3)
    axis = q_err[:3] / np.sin(angle / 2.0)
    return angle * axis

# ------------------------ Controller ------------------------
class DLSVelocityCommander:
    def __init__(self, robot_id, base_link, tip_link, joint_names,
                 target_pos, target_quat,
                 joint_state_topic, velocity_command_topic,
                 urdf_param,
                 ee_pose_topic=None,           
                 ee_pose_msg_type=PoseStamped, 
                 custom_ds=None,
                 max_cartesian_vel=0.05, max_angular_vel=0.05,
                 virtual_pose_fn=None,           # ← add this
                 virtual_goal=None,
                 coordinated_sync_mode=False):

        self.robot_id = robot_id
        self.damping = 0.1
        self.dt = 0.01
        self.max_cartesian_vel = max_cartesian_vel
        self.max_angular_vel = max_angular_vel
        self.custom_ds = custom_ds

        self.pos_thresh = 0.003
        self.ori_thresh = 0.005

        self.pub = rospy.Publisher(velocity_command_topic, Float64MultiArray, queue_size=1)
        self.joint_names_ordered = joint_names
        self.joint_state_sub = rospy.Subscriber(joint_state_topic, JointState, self.joint_state_callback)
        self.ee_pose_topic = ee_pose_topic
        if self.ee_pose_topic:
            # caller tells us which class to use
            self.ee_pose_sub = rospy.Subscriber(
                ee_pose_topic, ee_pose_msg_type, self.ee_pose_callback
            )

        if not rospy.has_param(urdf_param):
            rospy.logerr(f"Parameter '{urdf_param}' not set")
            exit(1)
        self.robot = URDF.from_parameter_server(urdf_param)
        success, tree = treeFromParam(urdf_param)
        if not success:
            rospy.logerr("Failed to construct KDL tree from URDF")
            exit(1)

        self.base_link = base_link
        self.tip_link = tip_link
        self.chain = tree.getChain(self.base_link, self.tip_link)
        self.n_joints = self.chain.getNrOfJoints()
        rospy.loginfo(f"[{robot_id}] KDL chain created with {self.n_joints} joints")

        self.fk_solver = kdl.ChainFkSolverPos_recursive(self.chain)
        self.jac_solver = kdl.ChainJntToJacSolver(self.chain)

        self.target_pos = kdl.Vector(*target_pos)
        qx, qy, qz, qw = normalize_quaternion(target_quat)
        self.target_quat = kdl.Rotation.Quaternion(qx, qy, qz, qw)
        self.target_frame = kdl.Frame(self.target_quat, self.target_pos)

        self.current_joint_state = None
        self.current_pose = None

        # ── NEW ATTRIBUTES FOR SYNC MODE ──
        self.sync_mode = False      # will be set to True by run_ds_move when tau_ci_pos/ori == 1
        self.partner = None         # will point to the other commander in run_ds_move
        # ───────────────────────────────────

        # TERMINATION FOR COORDINATED SYNC MODE
        self.coordinated_sync_mode = coordinated_sync_mode
        self.get_virtual_pose_fn = None         # set externally from DualDSSyncController
        self.virtual_ori_thresh = 0.005         # radians
        self.virtual_pos_thresh = 0.002         # meters
        self.get_virtual_pose_fn = virtual_pose_fn
        self._virtual_goal = virtual_goal



        rospy.on_shutdown(self.publish_zero_velocity)


    def ee_pose_callback(self, msg):
        if isinstance(msg, PoseStamped):
            msg = msg.pose
        pos = msg.position
        ori = msg.orientation
        quat = normalize_quaternion([ori.x, ori.y, ori.z, ori.w])
        self.current_pose = {
            "position": np.array([pos.x, pos.y, pos.z]),
            "rotation": kdl.Rotation.Quaternion(*quat),
            "orientation": np.array(quat)  
        }

    def joint_state_callback(self, msg):
        name_to_index = {name: i for i, name in enumerate(msg.name)}
        try:
            self.current_joint_state = np.array([
                msg.position[name_to_index[jn]] for jn in self.joint_names_ordered
            ])
        except KeyError as e:
            rospy.logwarn_throttle(1.0, f"[{self.robot_id}] Joint name {str(e)} not found")

    def has_converged(self):
        # ─────────────────────────────────────────────────────────────
        # Coordinated Synchronization Mode: 2-stage convergence check
        # ─────────────────────────────────────────────────────────────
        if self.coordinated_sync_mode and self.get_virtual_pose_fn is not None and self._virtual_goal is not None:
            virtual_pos, virtual_quat = self.get_virtual_pose_fn()
            goal_pos, goal_quat = self._virtual_goal

            # Stage 1: Virtual object convergence
            pos_error_virtual = np.linalg.norm(virtual_pos - goal_pos)
            ori_error_virtual = np.linalg.norm(quaternion_log_error(goal_quat, virtual_quat))

            virtual_converged = (
                pos_error_virtual < self.virtual_pos_thresh and
                ori_error_virtual < self.virtual_ori_thresh
            )

            if not virtual_converged:
                return False  # virtual pose hasn't reached goal yet

            # Stage 2: Individual arm convergence to propagated VO pose
            if self.current_pose is None:
                return False

            # Grasp parameters (q_d and r)
            if self.robot_id.endswith("A"):
                q_d = self.q_dA
                r   = self.r_A
            else:
                q_d = self.q_dB
                r   = self.r_B

            # Convert VO quaternion to rotation matrix
            R_V = R.from_quat(virtual_quat).as_matrix()

            # Propagated EE target from virtual pose
            ee_target_pos  = virtual_pos + R_V @ r
            ee_target_quat = quaternion_multiply(virtual_quat, q_d)

            ee_pos_err = np.linalg.norm(self.current_pose["position"] - ee_target_pos)
            ee_ori_err = np.linalg.norm(quaternion_log_error(ee_target_quat, self.current_pose["orientation"]))

            return ee_pos_err < self.pos_thresh and ee_ori_err < self.ori_thresh

        # ─────────────────────────────────────────────────────────────
        # Fallback: classic EE-only convergence (async or basic sync)
        # ─────────────────────────────────────────────────────────────
        if self.current_pose is None:
            return False

        pos_error = np.linalg.norm(
            self.current_pose["position"] - np.array([
                self.target_pos.x(), self.target_pos.y(), self.target_pos.z()
            ])
        )

        quat_target = np.array(self.target_quat.GetQuaternion())
        quat_current = self.current_pose["orientation"]
        log_err = quaternion_log_error(quat_target, quat_current)
        ori_error = np.linalg.norm(log_err)

        return pos_error < self.pos_thresh and ori_error < self.ori_thresh


        
    def publish_zero_velocity(self):
        rospy.loginfo(f"[{self.robot_id}] Shutdown: publishing zero velocity to stop motion.")
        msg = Float64MultiArray()
        msg.data = [0.0] * self.n_joints
        try:
            self.pub.publish(msg)
        except rospy.ROSException:
            # Topic already closed; nothing left to do
            pass

    def compute_dls_ik(self, q_current):
        if self.ee_pose_topic:
            if self.current_pose is None:
                return np.zeros(self.n_joints)
            current_pos = self.current_pose["position"]
            current_rot = self.current_pose["rotation"]
        else:
            current_frame = kdl.Frame()
            self.fk_solver.JntToCart(q_current, current_frame)
            current_pos = np.array([current_frame.p.x(), current_frame.p.y(), current_frame.p.z()])
            current_rot = current_frame.M

        if self.custom_ds:
            twist = self.custom_ds(current_pos)
            linear_error = twist[:3]
            angular_error = twist[3:]
            
            norm_lin = np.linalg.norm(linear_error)
            if norm_lin > self.max_cartesian_vel:
                linear_error = (linear_error / norm_lin) * self.max_cartesian_vel
                
            norm_ang = np.linalg.norm(angular_error)
            if norm_ang > self.max_angular_vel:
                angular_error = (angular_error / norm_ang) * self.max_angular_vel
                
        else:
            linear_error = self.target_frame.p - kdl.Vector(*current_pos)
            if not isinstance(linear_error, np.ndarray):
                linear_error = np.array([linear_error.x(), linear_error.y(), linear_error.z()])

            # Linear velocity clipping
            norm_lin = np.linalg.norm(linear_error)
            if norm_lin > self.max_cartesian_vel:
                linear_error = (linear_error / norm_lin) * self.max_cartesian_vel
            
            tgt_q = np.array(self.target_quat.GetQuaternion())
            cur_q = np.array(current_rot.GetQuaternion())

            if np.dot(tgt_q, cur_q) < 0.0:
                self.target_quat = kdl.Rotation.Quaternion(*-tgt_q)
                self.target_frame = kdl.Frame(self.target_quat, self.target_pos)

            angular_error = quaternion_log_error(tgt_q, cur_q)
            
            # Angular velocity clipping
            norm_ang = np.linalg.norm(angular_error)
            if norm_ang > self.max_angular_vel:
                angular_error = (angular_error / norm_ang) * self.max_angular_vel

        error_vec = np.concatenate((linear_error, angular_error))

        jacobian = kdl.Jacobian(self.n_joints)
        self.jac_solver.JntToJac(q_current, jacobian)
        J = np.array([[jacobian[i, j] for j in range(self.n_joints)] for i in range(6)])

        lambda_sq = self.damping ** 2
        damped_term = J @ J.T + lambda_sq * np.eye(6)
        try:
            inv_term = np.linalg.inv(damped_term)
        except np.linalg.LinAlgError:
            rospy.logerr(f"[{self.robot_id}] DLS inversion failed!")
            return np.zeros(self.n_joints)

        J_dls = J.T @ inv_term
        dq = J_dls @ error_vec

        # # ------------------------------------------------------------------
        # # >>>  secondary objective block  (null-space motion)  <<<
        # # ------------------------------------------------------------------
        # proj = self._null_space_projector(J, J_dls)

        # # ---- 1) joint-limit avoidance ------------------------------------
        # k_sec = 0.5                               # gain, tune 0…1
        # grad  = self._joint_limit_gradient(q)     # q already defined below
        # dq_null = proj @ (k_sec * grad)           # stays ≈0 when full rank

        # # ---- future objectives can accumulate here -----------------------
        # # e.g. dq_null += proj @ (k_sync * roll_sync_error)

        # dq = dq + dq_null                 # final joint velocity

        return dq
    

    def _null_space_projector(self, J, J_dls):
        """
        Return (I − J#J).  For DLS J# is already given (J_dls).
        """
        return np.eye(self.n_joints) - J_dls @ J
    

    def _joint_limit_gradient(self, q):
        """
        Yoshikawa-style gradient that attracts each joint toward mid-range.
        """
        q_min, q_max = self.joint_limits[:, 0], self.joint_limits[:, 1]
        q_mid   = 0.5 * (q_min + q_max)
        q_range = q_max - q_min
        return (q_mid - q) / (q_range ** 2)         # shape (n,)


    
    def run(self):
        rate = rospy.Rate(1.0 / self.dt)
        while True:
            # ── EARLY EXIT ON SHUTDOWN ──
            if rospy.is_shutdown():
                # As soon as ROS node begins shutting down, publish zeros and exit.
                self.publish_zero_velocity()
                return
            # ────────────────────────────

            if self.current_joint_state is None:
                rate.sleep()
                continue

            # ─────────────────────────────────────────────────────────────
            # New: Coordinated Synchronization DS Termination
            # ─────────────────────────────────────────────────────────────

            if self.coordinated_sync_mode:
                # Use virtual object convergence only (from either thread)
                if self.has_converged():
                    rospy.loginfo(f"[{self.robot_id}] Virtual object converged. Stopping controller.")
                    self.publish_zero_velocity()
                    break

            else:
                # Fallback to normal behavior
                converged_self = self.has_converged()

                if converged_self and self.sync_mode:
                    if self.partner is not None and not self.partner.has_converged():
                        # Partner not done
                        pass
                    else:
                        # Both done
                        rospy.loginfo(f"[{self.robot_id}] Both converged. Stopping controller.")
                        self.publish_zero_velocity()
                        break

                elif converged_self and not self.sync_mode:
                    rospy.loginfo(f"[{self.robot_id}] Goal reached in async mode. Stopping controller.")
                    self.publish_zero_velocity()
                    break

            # Otherwise (still moving, or sync but partner not done), compute & publish
            q_current = kdl.JntArray(self.n_joints)
            for i in range(self.n_joints):
                q_current[i] = self.current_joint_state[i]

            dq = self.compute_dls_ik(q_current)
            msg = Float64MultiArray()
            msg.data = dq.tolist()

            # ── GUARD AGAINST “publish() to closed topic” ──
            if rospy.is_shutdown():
                self.publish_zero_velocity()
                return
            try:
                self.pub.publish(msg)
            except rospy.ROSException:
                # Topic closed (shutdown) → just exit
                return
            # ───────────────────────────────────────────────

            rate.sleep()


