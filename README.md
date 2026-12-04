powershell -NoProfile -Command "$md = @'
# Guidance Law for UAV Surveillance — Lamé-Curve Vector-Field Tracking & Obstacle Avoidance

Lyapunov-stable vector-field guidance law on **Lamé (superellipse) curves** coupled with **fluid-inspired tangential vector-field obstacle avoidance** for autonomous fixed-wing UAV perimeter surveillance in MATLAB.

## Key Highlights & Benchmarks

* **Lyapunov-Stable Lamé-Curve Guidance:** Parameterizes sharp-cornered rectangular and polygonal surveillance orbits smoothly as superellipses ($\vert{}x/a\vert{}^n + \vert{}y/b\vert{}^n = 1$) using an exponential shaping function to guarantee global asymptotic convergence without turn-rate saturation.
* **Fluid-Inspired Tangential Obstacle Avoidance:** Modulates the nominal guidance vector field smoothly around obstacles using tangential circulation terms within a defined safety zone ($r_o$), preventing local minima while respecting fixed-wing airspeed and heading constraints.
* **Validated Performance:** Achieves **< 1% cross-track error** along Lamé-curve orbits and a **95% obstacle-avoidance success rate** across **50+ Monte Carlo simulations**.

## Simulation Demonstrations

All simulation videos are stored locally in [`results/Simulation_videos/`](results/Simulation_videos/) and embedded below:

### 1. Lamé-Curve Perimeter Surveillance & Obstacle Avoidance
https://github.com/Parth-Madure/Guidance-Law-for-UAV-Surveillance/blob/main/results/Simulation_videos/simulation_1.mp4

### 2. Multi-Obstacle Avoidance Maneuver
https://github.com/Parth-Madure/Guidance-Law-for-UAV-Surveillance/blob/main/results/Simulation_videos/simulation_2.mp4

### 3. Comparative Trajectory Tracking Benchmark
https://github.com/Parth-Madure/Guidance-Law-for-UAV-Surveillance/blob/main/results/Simulation_videos/simulation_3.mp4

### 4. Comparative Obstacle Avoidance Benchmark
https://github.com/Parth-Madure/Guidance-Law-for-UAV-Surveillance/blob/main/results/Simulation_videos/simulation_4.mp4

## Repository Structure

```text
Guidance-Law-for-UAV-Surveillance/
├── docs/                                            # Conference manuscripts & derivation notes
├── src/
│   ├── Prposed_model.m                              # Proposed Lamé-curve guidance & fluid-inspired obstacle avoidance
│   ├── mod_obs.m                                    # Tangential vector-field obstacle avoidance module
│   ├── reference_model_code.m                       # Baseline reference vector-field guidance law
│   ├── comparision_Trajectory_tracking.m            # Cross-track error & trajectory tracking comparison
│   └── comparision_Obstacle_Avoidance.m             # Obstacle clearance & avoidance benchmark
├── results/
│   └── Simulation_videos/                           # Recorded 2D/3D trajectory & obstacle-avoidance runs (.mp4)
├── .gitignore
└── README.md