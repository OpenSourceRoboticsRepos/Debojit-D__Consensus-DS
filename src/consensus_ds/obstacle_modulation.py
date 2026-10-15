"""Obstacle modulation of DS velocities.

DSModulatorSphereBased is the spherical modulation of Eqs. (20)-(21) used in
the paper. DSModulatorEllipsoidBased is an older alternative that the
handover experiments don't use.
"""
import numpy as np

class DSModulatorSphereBased:
    """Modulate a velocity around a spherical obstacle (Eqs. 20-21).

    xi_o is the obstacle center and r_o its radius, in the same frame as the
    positions passed to compute.
    """
    def __init__(self, xi_o: np.ndarray, r_o: float):
        """
        Initialize the DSModulator for spherical obstacle avoidance.

        Parameters:
        -----------
        xi_o : np.ndarray
            The center of the spherical obstacle (shape: (d,))
        r_o : float
            Radius of the spherical obstacle
        """
        self.xi_o = xi_o
        self.r_o = r_o

    def modulation_matrix(self, xi_tilde: np.ndarray) -> np.ndarray:
        """Modulation matrix M_s (Eq. 20) for the offset xi_tilde from the center.

        Raises ValueError at the obstacle center.
        """
        xi_tilde = xi_tilde.reshape(-1, 1)
        d = xi_tilde.shape[0]

        norm_sq = float(np.dot(xi_tilde.T, xi_tilde))
        if norm_sq == 0:
            raise ValueError("xi_tilde must be non-zero.")

        factor = (self.r_o / norm_sq)**2
        identity = np.eye(d)
        outer = xi_tilde @ xi_tilde.T

        M_s = identity + factor * (norm_sq * identity - 2 * outer)
        #print(f"Modulation matrix M_s:\n{M_s}")
        return M_s

    def compute(self,
                xi: np.ndarray,
                f,
                t: float = None,
                autonomous: bool = True) -> np.ndarray:
        """
        Compute the modulated velocity vector.

        Parameters:
        -----------
        xi : np.ndarray
            Current position/state (shape: (d,))
        f : callable
            Original DS function. If autonomous: f(xi), else: f(t, xi)
        t : float, optional
            Current time (required if autonomous=False)
        autonomous : bool
            Toggle between autonomous and non-autonomous DS

        Returns:
        --------
        xi_dot : np.ndarray
            Modulated velocity vector (shape: (d,))
        """
        xi_tilde = xi - self.xi_o
        M_s = self.modulation_matrix(xi_tilde)

        # Evaluate original dynamics
        if autonomous:
            f_val = f(xi)
        else:
            if t is None:
                raise ValueError("Time t must be provided for non-autonomous DS.")
            f_val = f(t, xi)

        xi_dot = M_s @ f_val.reshape(-1, 1)
        return xi_dot.flatten()


class DSModulatorEllipsoidBased:
    """Ellipsoid / super-ellipsoid modulation, not used in the handover experiments.

    Equation numbers in this class refer to Khansari-Zadeh and Billard
    (Autonomous Robots, 2012), not to the ICRA paper.

    xi_o is the center, a, b, c the semi-axes, p the super-ellipsoid exponent,
    rho the reactivity and eta the safety factor.

    Boundary-case limitation: when triggered by eps_G and eps_v, the safeguard
    calls modulation_matrix without f_val, raising TypeError.
    """
    def __init__(self, xi_o, a, b, c, p=2, rho=1.0, eta=1.0,
                eps_G=1e-4, eps_v=1e-3, alpha=0.2):
        self.xi_o = np.asarray(xi_o, dtype=float)
        self.axes  = np.array([a, b, c], dtype=float)
        self.p     = p
        self.rho   = rho
        self.eta   = eta
        self._eps_G = eps_G
        self._eps_v = eps_v
        self._alpha = alpha

    # ---------------------------------------------------------------------
    #  Γ(ξ̃)  — Eq. (13) numerator   (we use |·| for super-ellipsoids)
    # ---------------------------------------------------------------------
    def _gamma(self, xi_tilde):
        scaled = np.abs(xi_tilde / (self.axes * self.eta))**self.p
        return np.sum(scaled) ** (1.0 / self.p)

    # ---------------------------------------------------------------------
    #  ∇Γ(ξ̃) — gradient needed for the normal n(ξ̃)   (Eq. 13)
    # ---------------------------------------------------------------------
    def _grad_gamma(self, xi_tilde):
        # abbreviations
        a, b, c = self.axes
        p       = self.p
        x, y, z = xi_tilde
        # powers with sign
        sx = np.sign(x) * np.abs(x)**(p-1)
        sy = np.sign(y) * np.abs(y)**(p-1)
        sz = np.sign(z) * np.abs(z)**(p-1)
        denom = (self._gamma(xi_tilde) ** (p - 1)) * (self.axes * self.eta) ** p
        # component-wise gradient
        return np.array([sx/denom[0], sy/denom[1], sz/denom[2]])

    # ---------------------------------------------------------------------
    #  E(ξ̃)  — basis matrix built from n and Eq. (14)
    # ---------------------------------------------------------------------
    def _basis_E(self, g):
        """Return matrix E = [n, e1, e2] (Eq. 16)."""
        d = g.size
        n = g / np.linalg.norm(g)                 # unit normal
        # choose reference index with largest |g| for numerical robustness
        ref = np.argmax(np.abs(g))
        g_ref = g[ref]
        e_list = []
        for j in range(d):
            if j == ref:
                continue
            e = np.zeros(d)
            e[ref] = -g[j]
            e[j]   =  g_ref                      # Eq. (14) pattern
            e_norm = np.linalg.norm(e)
            if e_norm > 1e-12:
                e_list.append(e / e_norm)
        return np.column_stack([n] + e_list)      # shape (d,d)

    # ---------------------------------------------------------------------
    #  D(Γ)  — diagonal eigenvalue matrix (Eq. 18, with ρ)
    # ---------------------------------------------------------------------
    def _diag_D(self, G, grad, f_val):
        n = grad / np.linalg.norm(grad)
        proj = np.dot(n, f_val)  # nᵀ·f

        if proj < 0:
            lam1 = 1.0 - 1.0 / (abs(G) ** (1.0 / self.rho))
        else:
            lam1 = 1.0  # mitigate tail-effect

        lamT = 1.0 + 1.0 / (abs(G) ** (1.0 / self.rho))
        d = len(self.axes)
        return np.diag([lam1] + [lamT] * (d - 1))

        
    def _escape_boundary_trap(self, xi, xi_tilde, xi_dot, dt):
        # columns 1.. are tangential directions
        E      = self._basis_E(self._grad_gamma(xi_tilde))
        e_i    = E[:, 1]                      # pick the first tangential basis
        alpha  = 0.2                          # tune 0.05–0.3 based on dt

        while True:
            xi_trial  = xi + alpha*e_i*dt
            xi_tilde  = xi_trial - self.xi_o
            M_trial   = self.modulation_matrix(xi_tilde)
            xi_dot    = M_trial @ self.last_f_val   # reuse stored f(xi)
            if (e_i @ xi_dot) > 0 or (E[:, 0] @ xi_dot) > 0:
                return xi_trial, xi_dot
            # else keep creeping along e_i   (local-minimum case)
            xi = xi_trial

    # ---------------------------------------------------------------------
    #  M(ξ̃)  — modulation matrix (Eq. 15)
    # ---------------------------------------------------------------------
    def modulation_matrix(self, xi_tilde, f_val):
        g  = self._grad_gamma(xi_tilde)           # Eq. 13
        E  = self._basis_E(g)                     # Eq. 14–16
        G  = self._gamma(xi_tilde)                # Γ
        D  = self._diag_D(G, g, f_val)            # Eq. 17–18
        return E @ D @ np.linalg.inv(E)           # Eq. 15

    # ---------------------------------------------------------------------
    #  Main API identical to your sphere class
    # ---------------------------------------------------------------------
    def compute(self, xi, f, t=None, autonomous=True, dt=0.01):
        # 1) standard modulation -------------------------------------------------
        xi_tilde = xi - self.xi_o
        f_val    = f(xi) if autonomous else f(t, xi)

        self.last_f_val = f_val  

        M        = self.modulation_matrix(xi_tilde, f_val)
        xi_dot   = (M @ f_val.reshape(-1, 1)).flatten()

        # 2) Section-4 safeguard (Algorithm 1) -----------------------------------
        G = self._gamma(xi_tilde)
        speed = np.linalg.norm(xi_dot)

        if abs(G - 1.0) < self._eps_G and speed < self._eps_v:
            xi, xi_dot = self._escape_boundary_trap(xi, xi_tilde, xi_dot, dt)

        return xi_dot
