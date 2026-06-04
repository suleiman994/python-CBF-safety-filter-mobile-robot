# Python CBF Safety Filter for Mobile Robot

<p align="center">
  <img src="results/cbf_mobile_robot_animation.gif" width="650">
</p>



This project demonstrates a Control Barrier Function (CBF) safety filter for a simple 2D mobile robot using Python.

The goal is to show how CBF can modify a nominal controller to keep the robot safe around obstacles.

This project focuses on **safety and obstacle avoidance**, not optimal control.

---

## 1. Project Idea

A mobile robot starts from an initial position and moves toward a goal.

However, there is a circular obstacle between the start and the goal.

A nominal controller tries to move directly toward the goal, but this may lead to collision.

The CBF safety filter modifies the nominal control input only when safety is at risk.

The idea is:

```text
Nominal controller
        ↓
u_nom
        ↓
CBF safety filter
        ↓
u_safe
        ↓
Robot motion
```

---

## 2. Robot Model

The robot is modeled as a 2D point robot.

The state is:

```text
p = [x, y]
```

The control input is:

```text
u = [ux, uy]
```

The robot dynamics are:

```text
p_dot = u
```

This means the control input directly controls the robot velocity.

---

## 3. Obstacle and Safety Radius

The obstacle is circular.

In this project:

```text
obstacle center = [2.5, 2.5]
obstacle radius = 0.65 m
safe margin     = 0.25 m
```

Therefore, the required safe radius is:

```text
r_safe = obstacle_radius + safe_margin = 0.90 m
```

The robot must keep its distance from the obstacle center greater than or equal to `0.90 m`.

---

## 4. Control Barrier Function

The barrier function is:

```text
h(p) = ||p - p_obs||^2 - r_safe^2
```

where:

* `p` is the robot position
* `p_obs` is the obstacle center
* `r_safe` is the required safe radius

Safety is defined as:

```text
h(p) >= 0
```

Meaning:

```text
h(p) > 0  → safe
h(p) = 0  → on the safety boundary
h(p) < 0  → unsafe
```

---

## 5. CBF Safety Condition

To keep the robot safe over time, the CBF condition is:

```text
h_dot + alpha*h >= 0
```

where `alpha > 0` controls how strongly the safety constraint reacts.

For:

```text
p_dot = u
```

and:

```text
h(p) = ||p - p_obs||^2 - r_safe^2
```

we get:

```text
h_dot = 2*(p - p_obs)^T*u
```

Therefore, the CBF constraint becomes:

```text
2*(p - p_obs)^T*u + alpha*h >= 0
```

This constraint prevents the robot from moving into the unsafe region.

---

## 6. CBF-QP Safety Filter

The nominal controller computes:

```text
u_nom
```

The CBF safety filter solves:

```text
minimize    ||u - u_nom||^2

subject to  h_dot + alpha*h >= 0
```

This means:

```text
Stay as close as possible to the nominal control,
but enforce the safety constraint.
```

In this project, the QP is solved in closed form using projection onto a safe half-space.

No external optimization solver is required.

---

## 7. Compared Controllers

This project compares two modes.

### 1. Nominal Controller

The nominal controller moves toward the goal.

It may reach the goal, but it can pass through the unsafe obstacle region.

### 2. CBF Safety Filter

The CBF controller modifies the nominal control only when needed.

It allows the robot to reach the goal while staying outside the safety boundary.

---

## 8. Simulation Results

Example results:

```text
Mode: nominal
Final distance to goal: 0.0033 m
Path length: 7.0683 m
Minimum distance to obstacle: 0.2190 m
Required safe radius: 0.9000 m
Minimum barrier h: -0.762019
Entered unsafe zone: True
CBF violation: 15.97200000

Mode: cbf
Final distance to goal: 0.0033 m
Path length: 7.5763 m
Minimum distance to obstacle: 1.1148 m
Required safe radius: 0.9000 m
Minimum barrier h: 0.432820
Entered unsafe zone: False
CBF violation: 0.00000000
```

The nominal controller reaches the goal but violates safety.

The CBF safety filter reaches the goal while keeping the robot outside the unsafe region.

---

## 9. What the Plots Show

The project generates:

```text
results/trajectory_comparison.png
results/distance_to_obstacle.png
results/barrier_function.png
results/cbf_constraint.png
results/control_inputs.png
results/cbf_correction.png
results/cbf_mobile_robot_animation.gif
```

### Trajectory Comparison

Shows the nominal path and the CBF-safe path.

The nominal path passes through the obstacle safety region.

The CBF path moves around the obstacle.

### Distance to Obstacle

Shows the robot distance to the obstacle center.

The CBF controller keeps this distance above the required safe radius.

### Barrier Function

Shows the value of:

```text
h(p)
```

For safety, `h(p)` must remain nonnegative.

### CBF Constraint

Shows:

```text
h_dot + alpha*h
```

For the CBF controller, this value should remain greater than or equal to zero.

### CBF Correction

Shows how much the CBF safety filter modifies the nominal control input.

---

## 10. Project Structure

```text
python-cbf-safety-filter-mobile-robot/
│
├── README.md
├── requirements.txt
├── main.py
│
├── src/
│   ├── cbf_filter.py
│   ├── simulate.py
│   ├── metrics.py
│   └── plot_results.py
│
└── results/
    ├── trajectory_comparison.png
    ├── distance_to_obstacle.png
    ├── barrier_function.png
    ├── cbf_constraint.png
    ├── control_inputs.png
    ├── cbf_correction.png
    └── cbf_mobile_robot_animation.gif
```

---

## 11. How to Run

Create a virtual environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
```

Install dependencies:

```bash
pip install -r requirements.txt
```

Run the project:

```bash
python main.py
```

---

## 12. Requirements

* Python 3
* NumPy
* Matplotlib
* Pillow

---

## 13. Key Takeaway

CBF is a safety filter.

It does not replace the nominal controller.

Instead, it modifies the nominal control input only when the robot is about to violate safety.

The main idea is:

```text
Controller says: go to the goal.
CBF says: go, but do not enter the unsafe region.
```

This project shows that CBF can enforce obstacle safety while still allowing the robot to reach the goal.

---

## Important Note

CBF handles safety.

CLF handles convergence to the goal.

A full safe navigation controller can combine both:

```text
CLF-CBF-QP = convergence + safety
```

---

## Author

Suleiman Diabat
