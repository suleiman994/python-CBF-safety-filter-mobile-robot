import numpy as np

from src.cbf_filter import (
    barrier_function,
    nominal_controller,
    cbf_safety_filter,
)


def simulate(mode, cfg):
    """
    mode:
        nominal
        cbf
    """

    dt = cfg["dt"]
    sim_time = cfg["sim_time"]
    n_steps = int(sim_time / dt)

    position = np.array(cfg["start"], dtype=float)
    goal = np.array(cfg["goal"], dtype=float)
    obstacle_center = np.array(cfg["obstacle_center"], dtype=float)

    safe_radius = cfg["obstacle_radius"] + cfg["safe_margin"]

    t_log = []
    position_log = []
    u_log = []
    u_nom_log = []
    h_log = []
    cbf_condition_log = []
    correction_log = []
    distance_obstacle_log = []

    for k in range(n_steps):
        t = k * dt

        if mode == "nominal":
            u = nominal_controller(
                position=position,
                goal=goal,
                obstacle_center=obstacle_center,
                safe_radius=safe_radius,
                cfg=cfg
            )

            u_nom = u.copy()

            h = barrier_function(position, obstacle_center, safe_radius)

            relative_position = position - obstacle_center

            cbf_condition = 2.0 * relative_position @ u + cfg["alpha"] * h

            correction_norm = 0.0

        elif mode == "cbf":
            u, u_nom, h, cbf_condition, correction_norm = cbf_safety_filter(
                position=position,
                goal=goal,
                obstacle_center=obstacle_center,
                safe_radius=safe_radius,
                cfg=cfg
            )

        else:
            raise ValueError("Unknown mode")

        # Robot dynamics:
        # p_dot = u
        position = position + dt * u

        distance_to_obstacle = np.linalg.norm(position - obstacle_center)

        t_log.append(t)
        position_log.append(position.copy())
        u_log.append(u.copy())
        u_nom_log.append(u_nom.copy())
        h_log.append(h)
        cbf_condition_log.append(cbf_condition)
        correction_log.append(correction_norm)
        distance_obstacle_log.append(distance_to_obstacle)

    data = {
        "mode": mode,
        "t": np.array(t_log),
        "p": np.array(position_log),
        "u": np.array(u_log),
        "u_nom": np.array(u_nom_log),
        "h": np.array(h_log),
        "cbf_condition": np.array(cbf_condition_log),
        "correction_norm": np.array(correction_log),
        "distance_to_obstacle": np.array(distance_obstacle_log),
    }

    return data
