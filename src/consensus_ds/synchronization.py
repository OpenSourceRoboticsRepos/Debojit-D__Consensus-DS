"""Position and orientation synchronizers and the shared consensus clock.

Equation numbers refer to the ICRA 2026 paper "Consensus Driven Dynamical
Systems Control for Dual-Arm Handover" (Section III and the Appendix).
"""

import numpy as np
from typing import List

def build_consensus_clock(alpha_pos, alpha_rot=None, z_des=0.0):
    """Shared consensus clock, Eq. (18).

    With both progress lists the denominator is 2*(N+1), N being the number
    of arms. With alpha_rot=None it gives a position-only clock divided by
    N+1. z_des is the desired clock offset.
    """
    N = len(alpha_pos)
    if alpha_rot is None:
        # Position-only clock
        return (z_des + sum(alpha_pos)) / (N + 1)
    # unified clock: average of desired phase + all pos & rot progresses
    return (z_des + sum(alpha_pos) + sum(alpha_rot)) / (2 * (N + 1))

class CoupledDSSynchronizer:
    """Coupled position DS for N arms.

    compute_alpha gives the translational progress (Eq. 10), update_z steps
    the local clocks (Eq. 11) and compute_velocity returns the velocities of
    Eqs. (12) and (22). Both position gains are A_x = A_gain * I. With
    tau_ci_pos = 0 the coupling term drops out and each arm follows the
    asynchronous DS of Eq. (4).
    """

    def __init__(self, x1_list: List[np.ndarray], x2_list: List[np.ndarray], beta1: float = 1.0, beta2: float = 0.5, A_gain: float = 1.0, tau_ci_pos: float = 1.0):
        """x1_list, x2_list: start and goal positions, one (d,) array per arm.
        beta1, beta2: magnitude and slope of the clock dynamics (Eq. 11).
        A_gain: position gain. tau_ci_pos: coupling gate, 0 (asynchronous)
        to 1 (coupled).
        """
        self.n = len(x1_list)                       # Number of manipulators
        self.d = x1_list[0].shape[0]                # Dimensionality of task space
        self.x1_list = x1_list                      # List of x^{(1)}_i
        self.x2_list = x2_list                      # List of x^{(2)}_i
        self.z_list = [1.0 for _ in range(self.n)]  # Initialize z_i to 1.0 (start of trajectory)
        self.beta1 = beta1
        self.beta2 = beta2
        self.A_x = A_gain * np.eye(self.d)          # A_x = k * I (Eqs. (12), (22))
        self.tau_ci_pos = tau_ci_pos

    def compute_alpha(self, xi: np.ndarray, x1: np.ndarray, x2: np.ndarray) -> float:
        """Translational progress (Eq. 10): 1 at the start, 0 at the goal.

        Not clipped, so it can leave [0, 1] if the arm overshoots. Returns 0
        when start and goal coincide.
        """
        delta = x2 - x1
        denom = np.dot(delta, delta)
        if denom < 1e-8:
            return 0.0
        return float(np.dot((x2 - xi), delta) / denom)


    def update_z(self, alpha_list: List[float], z_c_rot: float, z_d: float = 0.0, dt=1):
        """Step each local position clock toward the shared clock (Eq. 11).

        Forward Euler with step dt. z_c_rot is the shared clock, despite its
        name; alpha_list and z_d are not used.
        """
        # Shared consensus clock (Eq. (18))
        self.z_c = z_c_rot
        new_z_list = []
        for z_i in self.z_list:
            # Intermediate DS (Eq. (11))
            dz = -self.beta1 * np.tanh(self.beta2 * (z_i - z_c_rot))   # follow shared clock
            new_z = z_i + dz*dt  # Euler step
            new_z_list.append(new_z)

        self.z_list = new_z_list

    def compute_velocity(self, x_list: List[np.ndarray], z_c_rot: float) -> List[np.ndarray]:
        """Velocity of each arm (Eqs. 12 and 22) for the shared clock z_c_rot.

        Steps the position clocks first (update_z with dt = 1). The result is
        neither modulated nor saturated.
        """
        # Step 1: Compute progress α_i for each manipulator (Eq. (10))
        alpha_list = [self.compute_alpha(x, x1, x2) for x, x1, x2 in zip(x_list, self.x1_list, self.x2_list)]
        self.alpha_list = alpha_list
         # Step 2 handed the *combined* clock in by the caller
        self.update_z(alpha_list, z_c_rot)

        v_list = []
        for i in range(self.n):
            x = x_list[i]
            x1 = self.x1_list[i]
            x2 = self.x2_list[i]
            z = self.z_list[i]
            tau_ci_pos = self.tau_ci_pos

            delta = x2 - x1  # Trajectory direction
            #x_star = x2 - z * delta  # Intermediate target (Eq. (9))

            # Clock rate from the updated local clock
            # dz = -self.beta1 * (1 - np.exp(-self.beta2 * (z - alpha_list[i]))) / (1 + np.exp(-self.beta2 * (z - alpha_list[i]))) # This was a minor mistake observed
            target = self.z_c                         # same clock, no lag
            dz = -self.beta1*np.tanh(self.beta2*(z - target))


            # Velocity DS (Eqs. (12), (22)): combines z-scaled progress and pose error
            term1 = -(z * self.A_x + dz * np.eye(self.d)) @ delta
            term2 = -self.A_x @ (x - x2)
            v = tau_ci_pos*(term1) + term2

            v_list.append(v)
        return v_list


class CoupledDSOrientationSynchronizer:
    """Coupled orientation DS for N arms, with quaternions as [x, y, z, w].

    _alpha_rot gives the rotational progress (Eq. 16), _update_z_rot steps
    the orientation clocks (Eq. 17) and compute_angular_velocity returns the
    angular velocities of Eqs. (15) and (23).
    """

    # ------------------------------------------------------------------ #
    #  Constructor                                                       #
    # ------------------------------------------------------------------ #
    def __init__(
        self,
        q1_list: List[np.ndarray],                 # start orientations
        q2_list: List[np.ndarray],                 # goal  orientations
        beta1 : float = 1.0,                       # Eq. (17) magnitude
        beta2 : float = 0.5,                       # Eq. (17) slope
        A_gain: float = 1.0,                       # a  in  A_R = a I₃
        tau_ci_ori: float = 1.0                    # coupling constat (if 0.0, no coupling, else 1.0, coupling)
    ):
        """q1_list, q2_list: start and goal quaternions, one per arm.
        beta1, beta2: magnitude and slope of the clock dynamics (Eq. 17).
        A_gain: orientation gain A_R. tau_ci_ori: coupling gate, 0
        (asynchronous) to 1 (coupled).
        """
        self.n  = len(q1_list)
        self.q1_list = [self._normalize(q) for q in q1_list]
        self.q2_list = [self._normalize(q) for q in q2_list]

        # Local rotational clocks start at 1
        self.z_rot_list = [1.0 for _ in range(self.n)]

        # Sigmoid parameters for z‑dynamics  (Eq. (17))
        self.beta1 = beta1
        self.beta2 = beta2

        # Orientation gain  A_R  (taken identical for every arm)
        self.A_R = A_gain * np.eye(3)
        self.tau_ci_ori = tau_ci_ori

    # ------------------------------------------------------------------ #
    #  Basic quaternion helpers                                          #
    # ------------------------------------------------------------------ #
    @staticmethod
    def _normalize(q: np.ndarray) -> np.ndarray:
        """Force unit norm."""
        return q / np.linalg.norm(q)

    @staticmethod
    def _quat_conj(q: np.ndarray) -> np.ndarray:
        """Quaternion conjugate (inverse for unit quats)."""
        return np.array([-q[0], -q[1], -q[2],  q[3]])

    @staticmethod
    def _quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
        """Hamilton product  q = q1 ⊗ q2 ."""
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2
        return np.array([
            w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2,
            w1*z2 + x1*y2 - y1*x2 + z1*w2,
            w1*w2 - x1*x2 - y1*y2 - z1*z2
        ])

    @staticmethod
    def _log_quat(q: np.ndarray) -> np.ndarray:
        """Quaternion log as a (3,) axis-angle vector, with angle 2*arccos(w)."""
        q = q / np.linalg.norm(q)
        v, w = q[:3], q[3]
        w = np.clip(w, -1.0, 1.0)
        theta = 2.0 * np.arccos(w)
        if theta < 1e-8:                    # near‑identity → no rotation
            return np.zeros(3)
        return theta * v / np.sin(theta/2.0)

    # ------------------------------------------------------------------ #
    #  Progress computation  (α_i  from Eq. (16))      #
    # ------------------------------------------------------------------ #
    def _alpha_rot(self, q, q1, q2) -> float:
        """Rotational progress (Eq. 16): remaining over total angle, clipped to [0, 1]."""
        q, q1, q2 = map(self._normalize, (q, q1, q2))

        # Flip to common hemisphere  (shortest‑arc)
        if np.dot(q2, q1) < 0: q1 = -q1
        if np.dot(q2, q)  < 0: q  = -q

        theta_tot = 2*np.arccos(np.clip(abs(self._quat_mul(q2, self._quat_conj(q1))[3]), 0, 1))
        theta_rem = 2*np.arccos(np.clip(abs(self._quat_mul(q2, self._quat_conj(q ))[3]), 0, 1))

        if theta_tot < 1e-6:
            return 0.0
        return float(np.clip(theta_rem/theta_tot, 0.0, 1.0))

    def _all_alpha_rot(self, q_list: List[np.ndarray]) -> List[float]:
        """Compute α_i for every manipulator and keep a copy for inspection."""
        self.alpha_rot = [
            self._alpha_rot(q, q1, q2)
            for q, q1, q2 in zip(q_list, self.q1_list, self.q2_list)
        ]
        return self.alpha_rot

    # ------------------------------------------------------------------ #
    #  z-dynamics (Eq. (17)) + coupling (Eq. (18))                            #
    # ------------------------------------------------------------------ #
    def _update_z_rot(
            self,
            alpha_rot_list: List[float],
            z_c_global: float,
            lam: float = 0.0,
            dt: float = 1.0
        ):
        """Step each orientation clock toward the shared clock (Eq. 17).

        With lam = 0 the clocks track z_c_global; lam > 0 blends in each
        arm's own progress. Forward Euler with step dt.
        """
        # store the clock for external inspection / logging
        self.z_c_rot = z_c_global

        new_z = []
        for z_i, alpha_i in zip(self.z_rot_list, alpha_rot_list):
            # reference phase for this arm (hybrid if lam > 0)
            z_ref = (1.0 - lam) * z_c_global + lam * alpha_i

            # sigmoid dynamics  (Eq. (17))
            dz = -self.beta1 * np.tanh(self.beta2 * (z_i - z_ref))

            # Euler integration
            new_z.append(z_i + dz * dt)

        self.z_rot_list = new_z


    # ------------------------------------------------------------------ #
    #  Diagnostics / sharing                                             #
    # ------------------------------------------------------------------ #
    def get_z_c_rot(self) -> float:
        """Shared clock from the last _update_z_rot call."""
        return self.z_c_rot

    # ------------------------------------------------------------------ #
    #  Public:  compute desired body‑frame angular velocities ωᵈ         #
    # ------------------------------------------------------------------ #
    def compute_angular_velocity(
        self,
        q_list: List[np.ndarray]
    ) -> List[np.ndarray]:
        """Angular velocity of each arm (Eqs. 15 and 23).

        Call _update_z_rot first; this method does not step the clocks.
        """
        omega_list: List[np.ndarray] = []
        for i, q in enumerate(q_list):
            # Normalize & hemisphere align
            q = self._normalize(q)
            q1 = self.q1_list[i]
            q2 = self.q2_list[i]
            if np.dot(q2, q) < 0.0:  q = -q
            if np.dot(q2, q1) < 0.0: q1 = -q1

            # Error & Δ (Eqs. (5), (13))
            Delta = self._log_quat(self._quat_mul(q2, self._quat_conj(q1)))
            e     = self._log_quat(self._quat_mul(q2, self._quat_conj(q)))

            # Current phase & its derivative
            z   = self.z_rot_list[i]
            # z_ref was already used in _update_z_rot to step z_i,
            # but we recompute it here for dz:
            # (lam=0→pure consensus)
            z_ref = self.z_c_rot
            dz = -self.beta1 * np.tanh(self.beta2 * (z - z_ref))

            # Build ωᵈ (Eqs. (15), (23))
            term1 = -(z * self.A_R + dz * np.eye(3)) @ Delta
            term2 =  self.A_R @ e
            omega_list.append(self.tau_ci_ori * term1 + term2)

        return omega_list

    # ------------------------------------------------------------------ #
    #  Diagnostics                                                       #
    # ------------------------------------------------------------------ #
    def get_z_list_rot(self) -> List[float]:
        """Return current rotational progress scalars  z_i  (useful for logs)."""
        return self.z_rot_list
    
    def get_alpha_rot(self) -> List[float]:
        """Rotational progress from the last _all_alpha_rot call."""
        return self.alpha_rot
