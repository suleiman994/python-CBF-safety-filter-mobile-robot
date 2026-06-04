from pathlib import Path

from src.simulate import simulate
from src.metrics import compute_metrics
from src.plot_results import save_plots, save_animation


PROJECT_DIR = Path(__file__).resolve().parent
RESULTS_DIR = PROJECT_DIR / "results"
RESULTS_DIR.mkdir(exist_ok=True)


def main():
    cfg = {
        "dt": 0.02,
        "sim_time": 18.0,

        "start": [0.0, 0.0],
        "goal": [5.0, 5.0],

        "obstacle_center": [2.5, 2.5],
        "obstacle_radius": 0.65,
        "safe_margin": 0.25,

        # CBF gain alpha in:
        # h_dot + alpha*h >= 0
        "alpha": 1.2,

        # Nominal controller parameters
        "k_goal": 0.60,
        "swirl_gain": 0.45,
        "swirl_sigma": 0.80,
    }

    safe_radius = cfg["obstacle_radius"] + cfg["safe_margin"]

    print("\n========== CBF Safety Filter Mobile Robot ==========")
    print("State: p = [x, y]")
    print("Dynamics: p_dot = u")
    print("Start:", cfg["start"])
    print("Goal:", cfg["goal"])
    print("Obstacle center:", cfg["obstacle_center"])
    print("Obstacle radius:", cfg["obstacle_radius"])
    print("Safe radius:", safe_radius)

    print("\nBarrier function:")
    print("h(p) = ||p - p_obs||^2 - r_safe^2")

    print("\nSafe condition:")
    print("h(p) >= 0")

    print("\nCBF condition:")
    print("h_dot + alpha*h >= 0")

    print("\nSafety filter QP:")
    print("minimize ||u - u_nom||^2")
    print("subject to h_dot + alpha*h >= 0")

    modes = ["nominal", "cbf"]

    results = {}

    for mode in modes:
        print(f"\nRunning mode: {mode}")
        results[mode] = simulate(mode, cfg)

    print("\n========== Metrics ==========")

    for mode in modes:
        m = compute_metrics(results[mode], cfg)

        print(f"\nMode: {m['mode']}")
        print(f"Final distance to goal: {m['final_distance_to_goal']:.4f} m")
        print(f"Path length: {m['path_length']:.4f} m")
        print(f"Control energy: {m['control_energy']:.4f}")
        print(f"Control smoothness: {m['control_smoothness']:.4f}")
        print(f"Minimum distance to obstacle: {m['min_distance_to_obstacle']:.4f} m")
        print(f"Required safe radius: {m['required_safe_radius']:.4f} m")
        print(f"Minimum barrier h: {m['min_barrier_h']:.6f}")
        print(f"Entered unsafe zone: {m['entered_unsafe_zone']}")
        print(f"Minimum CBF condition h_dot + alpha*h: {m['min_cbf_condition']:.8f}")
        print(f"CBF violation: {m['cbf_violation']:.8f}")

    save_plots(results, cfg, RESULTS_DIR)
    save_animation(results, cfg, RESULTS_DIR)

    print("\n========== Finished ==========")
    print("Results saved in results/ folder.")


if __name__ == "__main__":
    main()
