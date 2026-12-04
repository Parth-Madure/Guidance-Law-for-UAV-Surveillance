powershell -NoProfile -Command "$md = @'
# Guidance Law for UAV Surveillance — Lamé-Curve Vector-Field Tracking & Obstacle Avoidance

Lyapunov-stable vector-field guidance law on **Lamé (superellipse) curves** coupled with **fluid-inspired tangential vector-field obstacle avoidance** for autonomous fixed-wing UAV perimeter surveillance in MATLAB.

## Key Highlights & Benchmarks

* **Lyapunov-Stable Lamé-Curve Guidance:** Parameterizes sharp-cornered rectangular and polygonal surveillance orbits smoothly as superellipses ($\vert{}x/a\vert{}^n + \vert{}y/b\vert{}^n = 1$) using an exponential shaping function to guarantee global asymptotic convergence without turn-rate saturation.
* **Fluid-Inspired Tangential Obstacle Avoidance:** Modulates the nominal guidance vector field smoothly around obstacles using tangential circulation terms within a defined safety zone ($r_o$), preventing local minima while respecting fixed-wing airspeed and heading constraints.
* **Validated Performance:** Achieves **< 1% cross-track error** along Lamé-curve orbits and a **95% obstacle-avoidance success rate** across **50+ Monte Carlo simulations**.

## Simulation Demonstrations

Downloadable `.mp4` recordings are stored in [`results/Simulation_videos/`](results/Simulation_videos/):

### 1. Lamé-Curve Perimeter Surveillance & Obstacle Avoidance ([`simulation_1.mp4`](results/Simulation_videos/simulation_1.mp4))

https://github.com/user-attachments/assets/4c1ba1af-0a39-407c-9df6-5f0710399563

### 2. Multi-Obstacle Avoidance Maneuver ([`simulation_2.mp4`](results/Simulation_videos/simulation_2.mp4))

https://github.com/user-attachments/assets/6b6b090a-fdab-4d64-9542-7f29dbc2c6c2

### 3. Comparative Trajectory Tracking Benchmark ([`simulation_3.mp4`](results/Simulation_videos/simulation_3.mp4))

https://github.com/user-attachments/assets/c4561863-f71d-4dac-9c5c-6715613e5759

### 4. Comparative Obstacle Avoidance Benchmark ([`simulation_4.mp4`](results/Simulation_videos/simulation_4.mp4))

https://github.com/user-attachments/assets/b3c08442-a826-4be4-97a3-e0d8d060e363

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

## Publications & Author

### Peer-Reviewed Conference Papers

* **IEEE SPACE 2026** — P. P. Madure, G. Khurd, S. Pal, and S. Hota, *"Guidance Law for Surveillance by UAVs,"* in **2026 3rd IEEE International Conference on Space, Aerospace & Defence (IEEE SPACE)**, Bangalore, India, July 19–21, 2026.  
  [[Paper PDF](docs/IEEE_SPACE_2026_UAV_Surveillance.pdf)] | [[IEEE Xplore](https://doi.org/10.1109/YOUR_DOI_HERE)]

<details>
<summary><b>Cite (BibTeX)</b></summary>

```bibtex
@inproceedings{madure2026guidance,
  author    = {Madure, Parth Prashant and Khurd, Gururaj and Pal, Sayantan and Hota, Sikha},
  title     = {Guidance Law for Surveillance by UAVs},
  booktitle = {2026 3rd IEEE International Conference on Space, Aerospace \& Defence (IEEE SPACE)},
  year      = {2026},
  address   = {Bangalore, India},
  month     = {July}
}