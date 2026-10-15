# ROS hardware integration; core equations are in consensus_ds.
#!/usr/bin/env python3

import rospy
import threading
import numpy as np
from geometry_msgs.msg import PoseStamped
from PyKDL import Rotation

from coordinated_sync_dsv2 import (
    CoupledDSSynchronizer,
    CoupledDSOrientationSynchronizer,
)
from combined_dls_ik import DLSVelocityCommander
from collision_avoidance_ds import DSModulatorSphereBased
import os 
import sys
import csv

# ────────────────────────────────────────────────────────────────
# Put this near the other imports (e.g. just after “import os”)
LOG_DIR = "/home/addverb/Debojit_WS/DS-Control/logs/final_plots/D2_bottle_abla"       # <--  HARD-CODED  path
# ────────────────────────────────────────────────────────────────



class DualDSSyncController:
    """Dual-arm handover controller for our humanoid (Fig. 3 of the paper).

    Runs one DLSVelocityCommander thread per arm. Each arm's callback computes
    the shared consensus clock, the coupled position and orientation
    velocities and the obstacle modulation. Arm lists are ordered
    [robotB, robotA] and quaternions are [x, y, z, w]. Topics, frames and the
    log path are specific to our robot.
    """

    def __init__(self,
                 node_name: str,
                 obstacleB_center: np.ndarray,
                 obstacleB_radius: float,
                 obstacleA_center: np.ndarray,
                 obstacleA_radius: float,
                 log_scalars: bool = False):
        """node_name: ROS node name. The obstacle centers and radii define one
        spherical obstacle per arm. log_scalars: after each move, write Robot
        B's per-step log to LOG_DIR as a CSV file.
        """
        # Initialize ROS node
        rospy.init_node(node_name, anonymous=True)

        # Store obstacle parameters
        self.obstacleB_center = np.array(obstacleB_center, dtype=float)
        self.obstacleB_radius = float(obstacleB_radius)
        self.obstacleA_center = np.array(obstacleA_center, dtype=float)
        self.obstacleA_radius = float(obstacleA_radius)

        # Placeholders for the most recent movers (for shutdown)
        self._last_moverA = None
        self._last_moverB = None

        self.log_scalars = log_scalars

        # Register a global shutdown hook to zero both arms
        rospy.on_shutdown(self._publish_zero_all)

    def _publish_zero_all(self):
        """Global shutdown hook: zero velocities on both arms if they exist."""
        rospy.loginfo("Global shutdown: zero all arms if active.")
        if self._last_moverA is not None:
            self._last_moverA.publish_zero_velocity()
        if self._last_moverB is not None:
            self._last_moverB.publish_zero_velocity()

    @staticmethod
    def _pos_np(msg: PoseStamped) -> np.ndarray:
        """Extract a (3,) numpy array from PoseStamped.position."""
        p = msg.pose.position
        return np.array([p.x, p.y, p.z])

    @staticmethod
    def _quat_np(msg: PoseStamped) -> np.ndarray:
        """Extract a (4,) numpy array from PoseStamped.orientation."""
        q = msg.pose.orientation
        return np.array([q.x, q.y, q.z, q.w])

    @staticmethod
    def _normalize(q: np.ndarray) -> np.ndarray:
        """Normalize a quaternion or any vector q."""
        return q / np.linalg.norm(q)

    @staticmethod
    def _same_hemi(q_ref: np.ndarray, q: np.ndarray) -> np.ndarray:
        """
        Ensure quaternion q is in the same hemisphere as q_ref.
        If dot(q_ref, q) < 0, flip the sign of q.
        """
        return -q if np.dot(q_ref, q) < 0 else q

    @staticmethod
    def _get_initial_poses() -> (PoseStamped, PoseStamped):
        """
        Block until both /robotB/end_effector_pose and /robotA/end_effector_pose
        topics publish once, then return those messages.
        """
        rospy.loginfo("Waiting for initial EE poses …")
        healb_msg = rospy.wait_for_message("/robotB/end_effector_pose", PoseStamped)
        healw_msg = rospy.wait_for_message("/robotA/end_effector_pose", PoseStamped)
        rospy.loginfo("Initial poses received.")
        return healb_msg, healw_msg
    
    @staticmethod
    def orientation_weight(x,      # current EE position (3,)
                       c,      # obstacle centre (3,)
                       r,      # obstacle radius
                       d_safe=0.05):
        """Return scalar w_ang in [0,1] that fades to 0 at the sphere surface."""
        d_clear = np.linalg.norm(x - c) - r          # signed clearance
        if d_clear >= d_safe:
            return 1.0
        elif d_clear > 0.0:
            return d_clear / d_safe                  # linear fade
        else:
            return 0.0      

    @staticmethod
    def _get_current_poses() -> (PoseStamped, PoseStamped):
        """
        Block until the next messages appear on each end‐effector topic;
        return them immediately.
        """
        healb_msg = rospy.wait_for_message("/robotB/end_effector_pose", PoseStamped)
        healw_msg = rospy.wait_for_message("/robotA/end_effector_pose", PoseStamped)
        return healb_msg, healw_msg

    def execute_move(self,
                     goalB_pos: np.ndarray,
                     goalB_quat: np.ndarray,
                     goalA_pos: np.ndarray,
                     goalA_quat: np.ndarray,
                     tau_ci_pos: float,
                     tau_ci_ori: float):
        """Read both start poses and move both arms to the given goals.

        Goals are (3,) positions and (4,) [x, y, z, w] quaternions. tau_ci_pos
        and tau_ci_ori are the coupling gates: 0 for asynchronous, 1 for
        coupled motion. Blocks until both arms finish.
        """
        # 1) Grab the “start” PoseStamped for both arms
        startB_msg, startA_msg = self._get_initial_poses()

        # 2) Call the internal helper to perform the DS‐move
        self._run_ds_move(
            startB=startB_msg,
            startA=startA_msg,
            goalB_pos=np.array(goalB_pos, dtype=float),
            goalB_quat=np.array(goalB_quat, dtype=float),
            goalA_pos=np.array(goalA_pos, dtype=float),
            goalA_quat=np.array(goalA_quat, dtype=float),
            tau_ci_pos=float(tau_ci_pos),
            tau_ci_ori=float(tau_ci_ori)
        )

    def _run_ds_move(self,
                     startB: PoseStamped,
                     startA: PoseStamped,
                     goalB_pos: np.ndarray,
                     goalB_quat: np.ndarray,
                     goalA_pos: np.ndarray,
                     goalA_quat: np.ndarray,
                     tau_ci_pos: float,
                     tau_ci_ori: float):
        """Set up the synchronizers for one move and run both arms to their goals.

        Each arm runs in its own thread, and both threads share the same
        synchronizer state. Robot B's callback also records the step log.
        """
        # Build DS start/goal lists in [robotB, robotA] order
        x1_list = [self._pos_np(startB), self._pos_np(startA)]
        x2_list = [goalB_pos, goalA_pos]
        q1_list = [self._quat_np(startB), self._quat_np(startA)]
        q2_list = [goalB_quat, goalA_quat]  # (A’s start‐quat reused if A isn’t moving)

        # Normalize & hemisphere-align (only index 0)
        for i in range(1):
            q1_list[i] = self._same_hemi(q2_list[i], self._normalize(q1_list[i]))
            q2_list[i] = self._normalize(q2_list[i])

        # Instantiate position‐DS and orientation‐DS synchronizers
        pos_ds = CoupledDSSynchronizer(
            x1_list, x2_list,
            beta1=4.0, beta2=0.1, A_gain=5.0,
            tau_ci_pos=tau_ci_pos
        )
        ori_ds = CoupledDSOrientationSynchronizer(
            q1_list, q2_list,
            beta1=0.2, beta2=0.5, A_gain=3.0,
            tau_ci_ori=tau_ci_ori
        )

        # Create one DSModulator for B and one for A
        modulatorB = DSModulatorSphereBased(self.obstacleB_center, self.obstacleB_radius)
        modulatorA = DSModulatorSphereBased(self.obstacleA_center, self.obstacleA_radius)


        # Initialize clocks using cross-arm starts
        def safe_alpha(xi, x1, x2):
            delta = x2 - x1
            denom = np.dot(delta, delta)
            if denom < 1e-8:
                return 0.0
            return float(np.dot((x2 - xi), delta) / denom)

        def safe_alpha_rot(qi, q1, q2):
            qi = self._normalize(qi)
            q1 = self._normalize(q1)
            q2 = self._normalize(q2)
            if np.dot(q2, q1) < 0:
                q1 = -q1
            if np.dot(q2, qi) < 0:
                qi = -qi

            w_tot = np.clip(abs(ori_ds._quat_mul(q2, ori_ds._quat_conj(q1)))[3], 0.0, 1.0)
            theta_tot = 2 * np.arccos(w_tot)
            if theta_tot < 1e-6:
                return 0.0
            w_rem = np.clip(abs(ori_ds._quat_mul(q2, ori_ds._quat_conj(qi)))[3], 0.0, 1.0)
            theta_rem = 2 * np.arccos(w_rem)
            return float(np.clip(theta_rem / theta_tot, 0.0, 1.0))

        pos_ds.z_list = [
            safe_alpha(x1_list[0], x1_list[1], x2_list[0]),
            safe_alpha(x1_list[1], x1_list[0], x2_list[1]),
        ]
        ori_ds.z_rot_list = [
            safe_alpha_rot(q1_list[0], q1_list[1], q2_list[0]),
            safe_alpha_rot(q1_list[1], q1_list[0], q2_list[1]),
        ]

        # ──────────────────────────────────────────────────────────────────────────────
        # Allocate a list that will collect per-step scalar logs and a counter
        # ──────────────────────────────────────────────────────────────────────────────
        scalar_rows = []          # ← will be written to CSV after the move
        step_idx    = 0           # closure-local counter (incremented in callback)

        # ──────────────────────────────────────────────────────────────────────────────
        # Callback for Robot B (with collision modulation)  –  *master logger*
        # ──────────────────────────────────────────────────────────────────────────────
        def ds_callback_B(_):
            nonlocal step_idx

            # 1. Read current EE poses
            curB_pos, curA_pos = moverB.current_pose["position"], moverA.current_pose["position"]
            curB_quat, curA_quat = moverB.current_pose["orientation"], moverA.current_pose["orientation"]

            # 2. Compute progress for both modalities
            alpha_q = ori_ds._all_alpha_rot([curB_quat, curA_quat])
            alpha_p = [
                pos_ds.compute_alpha(curB_pos, pos_ds.x1_list[0], pos_ds.x2_list[0]),
                pos_ds.compute_alpha(curA_pos, pos_ds.x1_list[1], pos_ds.x2_list[1]),
            ]

            # 3. Shared consensus clock, Eq. (18)
            N   = pos_ds.n
            z_d = 0.0
            z_c = (z_d + sum(alpha_p) + sum(alpha_q)) / (2 * (N + 1))

            # 4. Step both DS’s with the same clock
            ori_ds._update_z_rot(alpha_q, z_c_global=z_c)
            v_list = pos_ds.compute_velocity([curB_pos, curA_pos], z_c)
            raw_vB = v_list[0]

            # 5. Compute angular velocity from the updated orientation DS
            w_list = ori_ds.compute_angular_velocity([curB_quat, curA_quat])
            w_B    = w_list[0]

            # 6. Collision modulation on translation (Robot B)
            v_modB = modulatorB.compute(curB_pos, lambda _: raw_vB, autonomous=True)

            # 7. Angular fade near obstacle (additional to paper Section III-C)
            w_scaleB = self.orientation_weight(curB_pos, modulatorB.xi_o, modulatorB.r_o)
            w_modB   = w_scaleB * w_B

            # -----------------------------------------------------------------
            # --- NEW: kinematics, trajectory & obstacle metrics for logging ---
            # -----------------------------------------------------------------
            # 7.a  linear velocities (raw & modulated)
            raw_vA  = v_list[1]
            v_modA  = modulatorA.compute(curA_pos, lambda _: raw_vA, autonomous=True)

            vx_B, vy_B, vz_B = v_modB
            vx_A, vy_A, vz_A = v_modA
            v_norm_B = np.linalg.norm(v_modB)
            v_norm_A = np.linalg.norm(v_modA)

            # 7.b  angular velocities (raw & modulated)
            w_A      = w_list[1]
            w_scaleA = self.orientation_weight(curA_pos,
                                            modulatorA.xi_o,
                                            modulatorA.r_o)
            w_modA   = w_scaleA * w_A

            wx_B, wy_B, wz_B = w_modB
            wx_A, wy_A, wz_A = w_modA
            w_norm_B = np.linalg.norm(w_modB)
            w_norm_A = np.linalg.norm(w_modA)

            # 7.c  end-effector Cartesian positions
            x_B, y_B, z_B = curB_pos
            x_A, y_A, z_A = curA_pos

            # 7.e  end-effector orientations (quaternions)
            qx_B, qy_B, qz_B, qw_B = curB_quat
            qx_A, qy_A, qz_A, qw_A = curA_quat

            # 7.d  signed obstacle clearance
            d_clear_B = np.linalg.norm(curB_pos - self.obstacleB_center) - self.obstacleB_radius
            d_clear_A = np.linalg.norm(curA_pos - self.obstacleA_center) - self.obstacleA_radius
            # -----------------------------------------------------------------


            # 8. Log scalars
            scalar_rows.append({
                "step":         step_idx,

                # 1 ─ progress scalars -----------------------------------------
                "alpha_pos_B":  alpha_p[0],
                "alpha_pos_A":  alpha_p[1],
                "alpha_rot_B":  alpha_q[0],
                "alpha_rot_A":  alpha_q[1],

                # 2 ─ internal clocks ------------------------------------------
                "z_pos_B":      pos_ds.z_list[0],
                "z_pos_A":      pos_ds.z_list[1],
                "z_rot_B":      ori_ds.get_z_list_rot()[0],
                "z_rot_A":      ori_ds.get_z_list_rot()[1],
                "z_c":          z_c,

                # 3 ─ kinematics (commanded, **after** modulation) -------------
                "vx_B": vx_B, "vy_B": vy_B, "vz_B": vz_B, "‖v_B‖": v_norm_B,
                "vx_A": vx_A, "vy_A": vy_A, "vz_A": vz_A, "‖v_A‖": v_norm_A,
                "wx_B": wx_B, "wy_B": wy_B, "wz_B": wz_B, "‖ω_B‖": w_norm_B,
                "wx_A": wx_A, "wy_A": wy_A, "wz_A": wz_A, "‖ω_A‖": w_norm_A,

                # 4 ─ obstacle metrics -----------------------------------------
                "d_clear_B": d_clear_B,
                "d_clear_A": d_clear_A,

                # 5 ─ Cartesian trajectories -----------------------------------
                "x_B": x_B, "y_B": y_B, "z_B": z_B,
                "x_A": x_A, "y_A": y_A, "z_A": z_A,

                
                # 6 ─ quaternion log --------------------------------------------------
                "qx_B": qx_B, "qy_B": qy_B, "qz_B": qz_B, "qw_B": qw_B,
                "qx_A": qx_A, "qy_A": qy_A, "qz_A": qz_A, "qw_A": qw_A,
            
                # 7 ─ obstacle definition (constant each row) -------------------------
                "obsB_cx": self.obstacleB_center[0],
                "obsB_cy": self.obstacleB_center[1],
                "obsB_cz": self.obstacleB_center[2],
                "obsB_r":  self.obstacleB_radius,
                "obsA_cx": self.obstacleA_center[0],
                "obsA_cy": self.obstacleA_center[1],
                "obsA_cz": self.obstacleA_center[2],
                "obsA_r":  self.obstacleA_radius
            })

            step_idx += 1

            # 9. Return the 6-D twist for Robot B
            return np.hstack([v_modB, w_modB])


        # ──────────────────────────────────────────────────────────────────────────────
        # Callback for Robot A (same clock as Robot B; no duplicate logging)
        # ──────────────────────────────────────────────────────────────────────────────
        def ds_callback_A(_):
            # 1. Read current EE poses
            curB_pos, curA_pos = moverB.current_pose["position"], moverA.current_pose["position"]
            curB_quat, curA_quat = moverB.current_pose["orientation"], moverA.current_pose["orientation"]

            # 2. Compute progress for both modalities
            alpha_q = ori_ds._all_alpha_rot([curB_quat, curA_quat])
            alpha_p = [
                pos_ds.compute_alpha(curB_pos, pos_ds.x1_list[0], pos_ds.x2_list[0]),
                pos_ds.compute_alpha(curA_pos, pos_ds.x1_list[1], pos_ds.x2_list[1]),
            ]

            # 3. Shared consensus clock, Eq. (18), same as Robot B
            N   = pos_ds.n
            z_c = (sum(alpha_p) + sum(alpha_q)) / (2 * (N + 1))

            # 4. Step both DS’s with the same clock
            ori_ds._update_z_rot(alpha_q, z_c_global=z_c)
            v_list = pos_ds.compute_velocity([curB_pos, curA_pos], z_c)
            raw_vA = v_list[1]

            # 5. Compute angular velocity from the updated orientation DS
            w_list = ori_ds.compute_angular_velocity([curB_quat, curA_quat])
            w_A    = w_list[1]

            # 6. Collision modulation on translation (Robot A)
            v_modA = modulatorA.compute(curA_pos, lambda _: raw_vA, autonomous=True)

            # 7. Angular fade near obstacle (additional to paper Section III-C)
            w_scaleA = self.orientation_weight(curA_pos, modulatorA.xi_o, modulatorA.r_o)
            w_modA   = w_scaleA * w_A

            # 8. Return the 6-D twist for Robot A
            return np.hstack([v_modA, w_modA])



        # Instantiate two DLSVelocityCommander objects
        moverB = DLSVelocityCommander(
            robot_id="robotB",
            base_link="Torso",
            tip_link="end_effector_right",
            joint_names=[f"Joint_{i}" for i in range(1, 7)],
            target_pos=goalB_pos.tolist(),
            target_quat=goalB_quat.tolist(),
            joint_state_topic="/robotB/joint_states",
            velocity_command_topic="/robotB/velocity_controller/command",
            urdf_param="/robotB/robot_description",
            ee_pose_topic="/robotB/end_effector_pose",
            custom_ds=ds_callback_B,
            max_cartesian_vel=0.10, #0.15
            max_angular_vel=0.25,   #0.33
        )
        moverA = DLSVelocityCommander(
            robot_id="robotA",
            base_link="Torso",
            tip_link="end_effector_left",
            joint_names=[f"Joint_{i}" for i in range(1, 7)],
            target_pos=goalA_pos.tolist(),
            target_quat=goalA_quat.tolist(),
            joint_state_topic="/robotA/joint_states",
            velocity_command_topic="/robotA/velocity_controller/command",
            urdf_param="/robotA/robot_description",
            ee_pose_topic="/robotA/end_effector_pose",
            custom_ds=ds_callback_A,
            max_cartesian_vel=0.10,
            max_angular_vel=0.25,
        )

        # Save references for shutdown
        self._last_moverA = moverA
        self._last_moverB = moverB

        # Seed each mover’s current_pose from the “start” messages
        b_q0 = self._quat_np(startB)
        a_q0 = self._quat_np(startA)
        moverB.current_pose = {
            "position": self._pos_np(startB),
            "rotation": Rotation.Quaternion(*b_q0),
            "orientation": b_q0,
        }
        moverA.current_pose = {
            "position": self._pos_np(startA),
            "rotation": Rotation.Quaternion(*a_q0),
            "orientation": a_q0,
        }

        # Link partners and set sync_mode
        moverB.partner = moverA
        moverA.partner = moverB
        is_fully_coupled = (tau_ci_pos == 1.0 and tau_ci_ori == 1.0)
        moverB.sync_mode = is_fully_coupled
        moverA.sync_mode = is_fully_coupled

        # Launch both run() loops in separate threads
        tB = threading.Thread(target=moverB.run)
        tB.daemon = True
        tA = threading.Thread(target=moverA.run)
        tA.daemon = True
        tB.start()
        tA.start()

        # Wait for them to finish
        tB.join()
        tA.join()
        if self.log_scalars and scalar_rows:
            os.makedirs(LOG_DIR, exist_ok=True)
            fname = os.path.join(LOG_DIR,
                                f"scalars_{int(rospy.Time.now().to_nsec())}.csv")
            with open(fname, "w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=scalar_rows[0].keys())
                writer.writeheader()
                writer.writerows(scalar_rows)
            rospy.loginfo(f"[DualDSSyncController] wrote scalar log → {fname}")

