import numpy as np


def compute_metrics(data, cfg):
    goal = np.array(cfg["goal"], dtype=float)

    p = data["p"]
    u = data["u"]

    safe_radius = cfg["obstacle_radius"] + cfg["safe_margin"]

    final_distance_to_goal = np.linalg.norm(p[-1] - goal)

    path_length = np.sum(
        np.linalg.norm(np.diff(p, axis=0), axis=1)
    )

    control_energy = np.sum(np.sum(u**2, axis=1)) * cfg["dt"]

    if len(u) > 1:
        control_smoothness = np.sum(
            np.linalg.norm(np.diff(u, axis=0), axis=1) ** 2
        )
    else:
        control_smoothness = 0.0

    min_distance_to_obstacle = np.min(data["distance_to_obstacle"])
    min_barrier_h = np.min(data["h"])

    entered_unsafe_zone = min_barrier_h < 0.0

    min_cbf_condition = np.min(data["cbf_condition"])

    cbf_violation = max(0.0, -min_cbf_condition)

    return {
        "mode": data["mode"],
        "final_distance_to_goal": final_distance_to_goal,
        "path_length": path_length,
        "control_energy": control_energy,
        "control_smoothness": control_smoothness,
        "min_distance_to_obstacle": min_distance_to_obstacle,
        "required_safe_radius": safe_radius,
        "min_barrier_h": min_barrier_h,
        "entered_unsafe_zone": entered_unsafe_zone,
        "min_cbf_condition": min_cbf_condition,
        "cbf_violation": cbf_violation,
    }
