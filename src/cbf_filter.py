import numpy as np


def barrier_function(position, obstacle_center, safe_radius):
    """
    CBF safety function:

        h(p) = ||p - p_obs||^2 - r_safe^2

    h > 0  -> safe
    h = 0  -> safety boundary
    h < 0  -> unsafe
    """

    relative_position = position - obstacle_center
    h = relative_position @ relative_position - safe_radius**2

    return h


def nominal_controller(position, goal, obstacle_center, safe_radius, cfg):
    """
    Nominal controller that tries to reach the goal.

    This controller is not safe by itself.
    A small tangential component is added near the obstacle so the
    CBF filter has a direction to move around the obstacle.
    """

    k_goal = cfg["k_goal"]
    swirl_gain = cfg["swirl_gain"]
    swirl_sigma = cfg["swirl_sigma"]

    error_to_goal = goal - position

    # Go toward the goal
    u_goal = k_goal * error_to_goal

    # Tangential component around the obstacle
    relative_position = position - obstacle_center
    distance_to_obstacle = np.linalg.norm(relative_position)

    if distance_to_obstacle > 1e-9:
        tangent = np.array([
            -relative_position[1],
             relative_position[0]
        ]) / distance_to_obstacle
    else:
        tangent = np.array([0.0, 1.0])

    distance_from_safe_boundary = max(distance_to_obstacle - safe_radius, 0.0)

    obstacle_weight = np.exp(
        -(distance_from_safe_boundary**2) / (2.0 * swirl_sigma**2)
    )

    u_swirl = swirl_gain * obstacle_weight * tangent

    u_nom = u_goal + u_swirl

    return u_nom


def cbf_safety_filter(position, goal, obstacle_center, safe_radius, cfg):
    """
    Closed-form CBF-QP safety filter.

    Robot dynamics:

        p_dot = u

    Barrier function:

        h(p) = ||p - p_obs||^2 - r_safe^2

    CBF condition:

        h_dot + alpha*h >= 0

    Since:

        h_dot = 2*(p - p_obs)^T*u

    The constraint becomes:

        2*(p - p_obs)^T*u + alpha*h >= 0

    QP:

        minimize    ||u - u_nom||^2
        subject to  2*(p - p_obs)^T*u + alpha*h >= 0

    The solution is projection of u_nom onto the safe half-space.
    """

    alpha = cfg["alpha"]

    u_nom = nominal_controller(
        position=position,
        goal=goal,
        obstacle_center=obstacle_center,
        safe_radius=safe_radius,
        cfg=cfg
    )

    relative_position = position - obstacle_center

    h = barrier_function(position, obstacle_center, safe_radius)

    # Constraint:
    # a^T u >= b
    a = 2.0 * relative_position
    b = -alpha * h

    cbf_condition_nominal = a @ u_nom + alpha * h

    if np.linalg.norm(a) < 1e-9:
        u_safe = u_nom.copy()
        correction_norm = 0.0

    elif cbf_condition_nominal >= 0.0:
        # Nominal controller is already safe
        u_safe = u_nom.copy()
        correction_norm = 0.0

    else:
        # Project u_nom onto the safe half-space:
        # a^T u >= b
        violation = b - a @ u_nom

        u_safe = u_nom + (violation / (a @ a)) * a

        correction_norm = np.linalg.norm(u_safe - u_nom)

    cbf_condition_safe = a @ u_safe + alpha * h

    return u_safe, u_nom, h, cbf_condition_safe, correction_norm
