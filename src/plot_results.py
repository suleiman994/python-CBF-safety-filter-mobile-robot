from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter


def draw_circle(ax, center, radius, **kwargs):
    theta = np.linspace(0, 2.0 * np.pi, 250)
    x = center[0] + radius * np.cos(theta)
    y = center[1] + radius * np.sin(theta)
    ax.plot(x, y, **kwargs)


def save_plots(results, cfg, results_dir):
    results_dir = Path(results_dir)
    results_dir.mkdir(exist_ok=True)

    start = np.array(cfg["start"], dtype=float)
    goal = np.array(cfg["goal"], dtype=float)
    obstacle_center = np.array(cfg["obstacle_center"], dtype=float)

    obstacle_radius = cfg["obstacle_radius"]
    safe_radius = cfg["obstacle_radius"] + cfg["safe_margin"]

    # ============================================================
    # 1) Trajectory comparison
    # ============================================================
    fig, ax = plt.subplots(figsize=(8, 8))

    for mode, data in results.items():
        p = data["p"]
        ax.plot(p[:, 0], p[:, 1], linewidth=2.5, label=mode)

    obstacle = plt.Circle(
        obstacle_center,
        obstacle_radius,
        color="gray",
        alpha=0.45,
        label="Obstacle"
    )
    ax.add_patch(obstacle)

    draw_circle(
        ax,
        obstacle_center,
        safe_radius,
        linestyle="--",
        linewidth=2.0,
        color="red",
        label="Safety boundary"
    )

    ax.scatter(start[0], start[1], s=90, marker="o", label="Start")
    ax.scatter(goal[0], goal[1], s=120, marker="x", label="Goal")

    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("CBF Safety Filter: Trajectory Comparison")
    ax.grid(True)
    ax.axis("equal")
    ax.legend()
    plt.tight_layout()
    plt.savefig(results_dir / "trajectory_comparison.png", dpi=300)

    # ============================================================
    # 2) Distance to obstacle
    # ============================================================
    plt.figure(figsize=(10, 6))

    for mode, data in results.items():
        plt.plot(
            data["t"],
            data["distance_to_obstacle"],
            linewidth=2.5,
            label=mode
        )

    plt.axhline(
        safe_radius,
        linestyle="--",
        linewidth=2.0,
        label="Required safe distance"
    )

    plt.xlabel("Time [s]")
    plt.ylabel("Distance to obstacle [m]")
    plt.title("Distance to Obstacle")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(results_dir / "distance_to_obstacle.png", dpi=300)

    # ============================================================
    # 3) Barrier function h
    # ============================================================
    plt.figure(figsize=(10, 6))

    for mode, data in results.items():
        plt.plot(data["t"], data["h"], linewidth=2.5, label=mode)

    plt.axhline(0.0, linestyle="--", linewidth=2.0, label="h = 0 boundary")

    plt.xlabel("Time [s]")
    plt.ylabel("h(p)")
    plt.title("Barrier Function h(p)")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(results_dir / "barrier_function.png", dpi=300)

    # ============================================================
    # 4) CBF condition
    # ============================================================
    plt.figure(figsize=(10, 6))

    for mode, data in results.items():
        plt.plot(
            data["t"],
            data["cbf_condition"],
            linewidth=2.5,
            label=mode
        )

    plt.axhline(0.0, linestyle="--", linewidth=2.0, label="CBF boundary")

    plt.xlabel("Time [s]")
    plt.ylabel("h_dot + alpha*h")
    plt.title("CBF Constraint Check: h_dot + alpha*h >= 0")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(results_dir / "cbf_constraint.png", dpi=300)

    # ============================================================
    # 5) Control inputs
    # ============================================================
    plt.figure(figsize=(10, 6))

    for mode, data in results.items():
        u = data["u"]
        plt.plot(data["t"], u[:, 0], linewidth=2.0, label=f"{mode} ux")
        plt.plot(data["t"], u[:, 1], linewidth=2.0, label=f"{mode} uy")

    plt.xlabel("Time [s]")
    plt.ylabel("Control input")
    plt.title("Control Inputs")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(results_dir / "control_inputs.png", dpi=300)

    # ============================================================
    # 6) CBF correction magnitude
    # ============================================================
    plt.figure(figsize=(10, 6))

    for mode, data in results.items():
        plt.plot(
            data["t"],
            data["correction_norm"],
            linewidth=2.5,
            label=mode
        )

    plt.xlabel("Time [s]")
    plt.ylabel("||u_safe - u_nom||")
    plt.title("CBF Safety Filter Correction")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(results_dir / "cbf_correction.png", dpi=300)

    print("\nSaved plots:")
    print("results/trajectory_comparison.png")
    print("results/distance_to_obstacle.png")
    print("results/barrier_function.png")
    print("results/cbf_constraint.png")
    print("results/control_inputs.png")
    print("results/cbf_correction.png")


def save_animation(results, cfg, results_dir):
    results_dir = Path(results_dir)
    results_dir.mkdir(exist_ok=True)

    start = np.array(cfg["start"], dtype=float)
    goal = np.array(cfg["goal"], dtype=float)
    obstacle_center = np.array(cfg["obstacle_center"], dtype=float)

    obstacle_radius = cfg["obstacle_radius"]
    safe_radius = cfg["obstacle_radius"] + cfg["safe_margin"]

    fig, ax = plt.subplots(figsize=(8, 8))

    ax.set_title("CBF Safety Filter Mobile Robot")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(True)
    ax.axis("equal")

    obstacle = plt.Circle(
        obstacle_center,
        obstacle_radius,
        color="gray",
        alpha=0.45,
        label="Obstacle"
    )
    ax.add_patch(obstacle)

    draw_circle(
        ax,
        obstacle_center,
        safe_radius,
        linestyle="--",
        linewidth=2.0,
        color="red",
        label="Safety boundary"
    )

    ax.scatter(start[0], start[1], s=90, marker="o", label="Start")
    ax.scatter(goal[0], goal[1], s=120, marker="x", label="Goal")

    lines = {}
    points = {}

    for mode in results.keys():
        line, = ax.plot([], [], linewidth=2.5, label=mode)
        point, = ax.plot([], [], "o", markersize=8)
        lines[mode] = line
        points[mode] = point

    all_p = np.vstack([data["p"] for data in results.values()])
    margin = 0.8

    ax.set_xlim(all_p[:, 0].min() - margin, all_p[:, 0].max() + margin)
    ax.set_ylim(all_p[:, 1].min() - margin, all_p[:, 1].max() + margin)

    ax.legend()

    n = min(len(data["p"]) for data in results.values())
    skip = max(1, n // 250)
    frames = list(range(0, n, skip))

    def update(frame):
        for mode, data in results.items():
            p = data["p"][:frame + 1]

            lines[mode].set_data(p[:, 0], p[:, 1])
            points[mode].set_data([p[-1, 0]], [p[-1, 1]])

        return list(lines.values()) + list(points.values())

    anim = FuncAnimation(fig, update, frames=frames, interval=40, blit=True)

    gif_path = results_dir / "cbf_mobile_robot_animation.gif"
    anim.save(gif_path, writer=PillowWriter(fps=25))

    print(f"Saved animation: {gif_path}")
