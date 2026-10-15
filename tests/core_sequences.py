"""Deterministic inputs for replaying the original mathematical implementation.

These sequences test behavior, including existing exceptions; they are not a
controller derived from the paper. Only NumPy and the standard library are used.
"""
import ast
import hashlib
import numpy as np


def executable_digest(source):
    """Hash the AST after removing only module/class/function docstrings."""
    class StripDocs(ast.NodeTransformer):
        def generic_visit(self, node):
            super().generic_visit(node)
            if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef,
                                 ast.AsyncFunctionDef)):
                if (node.body and isinstance(node.body[0], ast.Expr)
                        and isinstance(node.body[0].value, ast.Constant)
                        and isinstance(node.body[0].value.value, str)):
                    node.body.pop(0)
            return node
    tree = StripDocs().visit(ast.parse(source))
    return hashlib.sha256(ast.dump(tree, include_attributes=False).encode()).hexdigest()


def plain(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {k: plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    return value


def exception_result(call):
    try:
        return plain(call())
    except Exception as exc:
        return {"exception": type(exc).__name__, "message": str(exc)}


def replay(sync, obstacles):
    """Return velocities, progress, clocks and every stored instance attribute."""
    traces = {}
    starts = [np.array([-.4, .2, .1]), np.array([.3, -.5, .2])]
    goals = [np.array([.1, -.3, .4]), np.array([-.2, .4, -.1])]
    qstarts = [np.array([0., 0., 0., 2.]), np.array([.2, -.1, .3, .9])]
    qgoals = [np.array([.3, .2, -.1, .9]), np.array([-.4, .3, .1, .8])]
    for gate in (0., 1., .35):
        pos = sync.CoupledDSSynchronizer(starts, goals, 4., .1, 5., gate)
        ori = sync.CoupledDSOrientationSynchronizer(qstarts, qgoals, .2, .5, 3., gate)
        rows = [{"initial_position": plain(vars(pos)), "initial_rotation": plain(vars(ori)),
                 "clock_before_update": exception_result(ori.get_z_c_rot)}]
        for step, fraction in enumerate((0., .13, .7, 1., 1.2, -.1, .4)):
            xs = [s + fraction * (g - s) for s, g in zip(starts, goals)]
            if step == 2:
                xs[0] = xs[0] + np.array([.07, -.02, .03])
            qs = [(1 - fraction) * s + fraction * g for s, g in zip(qstarts, qgoals)]
            if step % 2:
                qs[0] = -qs[0]
            ap = [pos.compute_alpha(x, s, g) for x, s, g in zip(xs, starts, goals)]
            aq = ori._all_alpha_rot(qs)
            clock = sync.build_consensus_clock(ap, aq)
            # Matches callback order: rotation clock, position clock/velocity, angular velocity.
            ori._update_z_rot(aq, clock)
            velocity = pos.compute_velocity(xs, clock)
            angular = ori.compute_angular_velocity(qs)
            rows.append(plain({"alpha_position": ap, "alpha_rotation": aq, "clock": clock,
                               "velocity": velocity, "angular": angular,
                               "position_state": vars(pos), "rotation_state": vars(ori)}))
        # Explicit timestep, hybrid rotational reference, and in-place coupling changes.
        for dt, lam in ((.01, 0.), (.2, .5), (1., 1.)):
            pos.update_z(ap, clock, z_d=.4, dt=dt)
            ori._update_z_rot(aq, clock, lam=lam, dt=dt)
            pos.tau_ci_pos = 1. - gate
            ori.tau_ci_ori = 1. - gate
            rows.append(plain({"explicit_dt": dt, "lam": lam,
                               "angular": ori.compute_angular_velocity(qs),
                               "position_state": vars(pos), "rotation_state": vars(ori)}))
        traces[f"gate_{gate}"] = rows
    pos = sync.CoupledDSSynchronizer([np.array([0., 0.])], [np.array([1., 2.])])
    q = sync.CoupledDSOrientationSynchronizer([qstarts[0]], [qstarts[0]])
    q._update_z_rot([0.], 0.)
    traces["edge_cases"] = plain({
        "zero_translation": pos.compute_alpha(starts[0], starts[0], starts[0]),
        "tiny_translation": pos.compute_alpha(np.zeros(3), np.zeros(3), np.ones(3)*1e-6),
        "two_dimensional_velocity": pos.compute_velocity([np.array([.2, .3])], .2),
        "identity_progress": q._alpha_rot(qstarts[0], qstarts[0], qstarts[0]),
        "antipodal_progress": q._alpha_rot(-qstarts[0], qstarts[0], qstarts[0]),
        "identity_angular": q.compute_angular_velocity([qstarts[0]]),
        "identity_log": q._log_quat(np.array([0., 0., 0., 1.])),
        "tiny_log": q._log_quat(np.array([1e-12, 0., 0., 1.])),
        "conjugate": q._quat_conj(qgoals[0]),
        "product": q._quat_mul(qstarts[1], qgoals[1]),
        "position_clock": sync.build_consensus_clock([.2, .9], z_des=.3),
        "combined_clock": sync.build_consensus_clock([.2, .9], [.5, .7], z_des=.3),
        "empty_clock": sync.build_consensus_clock([], []),
    })
    sphere_rows = []
    center = np.array([.1, -.2, .3])
    for radius in (0., .08, .4):
        sphere = obstacles.DSModulatorSphereBased(center, radius)
        for relative in (np.array([.2, .1, -.3]), np.array([.08, 0., 0.]),
                         np.array([.03, -.01, .02])):
            x = center + relative
            sphere_rows.append(plain({
                "radius": radius, "matrix": sphere.modulation_matrix(relative),
                "autonomous": sphere.compute(x, lambda a: -2.*a),
                "time_dependent": sphere.compute(x, lambda t, a: -t*a, t=.37, autonomous=False),
                "state": vars(sphere),
            }))
        sphere_rows.append({"center_exception": exception_result(lambda: sphere.compute(center, lambda a: a)),
                            "time_exception": exception_result(lambda: sphere.compute(center+1., lambda t, a: a, autonomous=False))})
    traces["sphere"] = sphere_rows
    ellipsoid_rows = []
    for p in (2, 4):
        ellipsoid = obstacles.DSModulatorEllipsoidBased(center, .2, .3, .4, p=p, rho=1.3, eta=1.1)
        for relative in (np.array([.4, .5, .6]), np.array([-.1, .2, .1])):
            for sign in (-1., 1.):
                f = sign * relative
                ellipsoid_rows.append(plain({
                    "gamma": ellipsoid._gamma(relative), "gradient": ellipsoid._grad_gamma(relative),
                    "basis": ellipsoid._basis_E(ellipsoid._grad_gamma(relative)),
                    "matrix": ellipsoid.modulation_matrix(relative, f),
                    "autonomous": ellipsoid.compute(center+relative, lambda a: f),
                    "time_dependent": ellipsoid.compute(center+relative, lambda t, a: t*f, t=.5, autonomous=False),
                    "state": vars(ellipsoid),
                }))
    trap = obstacles.DSModulatorEllipsoidBased(np.zeros(3), 1., 1., 1.)
    ellipsoid_rows.append({"boundary_exception": exception_result(
        lambda: trap.compute(np.array([1., 0., 0.]), lambda a: np.array([-1., 0., 0.])))})
    traces["ellipsoid"] = ellipsoid_rows
    return traces
