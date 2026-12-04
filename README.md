# \# Guidance Law for UAV Surveillance — Vector-Field Tracking \& Obstacle Avoidance

# 

# Lyapunov-stable vector-field guidance law on \*\*Lamé (superellipse) curves\*\* coupled with \*\*fluid-inspired tangential vector-field obstacle avoidance\*\* for autonomous fixed-wing/VTOL UAV perimeter surveillance in MATLAB.

# 

# \## Overview \& Guidance Architecture

# 

# Perimeter and area surveillance missions frequently require tracking sharp-cornered rectangular or polygonal boundaries without aggressive turn-rate saturation. This repository implements a unified guidance framework combining:

# 

# \* \*\*Lamé-Curve Vector-Field Guidance:\*\* Parameterizes smooth superellipse surveillance orbits ($\\vert{}x/a\\vert{}^n + \\vert{}y/b\\vert{}^n = 1$) with global asymptotic convergence guaranteed via Lyapunov stability analysis.

# \* \*\*Fluid-Inspired Tangential Obstacle Avoidance:\*\* Modulates the nominal guidance vector field smoothly around static and moving obstacles using tangential circulation terms, avoiding local minima and maintaining forward airspeed constraints.

# \* \*\*Benchmark Comparisons:\*\* Evaluates tracking accuracy, control effort, and obstacle-clearance margins against classical reference vector-field guidance laws.

# 

# \## Simulation Videos

# 

# Recorded MATLAB simulation runs are stored locally in \[`results/Simulation\_videos/`](results/Simulation\_videos/):

# 

# | Run | File | Description |

# | :--- | :--- | :--- |

# | \*\*Simulation 1\*\* | \[`simulation\_1.mp4`](results/Simulation\_videos/simulation\_1.mp4) | Nominal Lamé-curve perimeter surveillance tracking |

# | \*\*Simulation 2\*\* | \[`simulation\_2.mp4`](results/Simulation\_videos/simulation\_2.mp4) | Single/multi-obstacle avoidance maneuver along surveillance path |

# | \*\*Simulation 3\*\* | \[`simulation\_3.mp4`](results/Simulation\_videos/simulation\_3.mp4) | Comparative trajectory tracking performance |

# | \*\*Simulation 4\*\* | \[`simulation\_4.mp4`](results/Simulation\_videos/simulation\_4.mp4) | Comparative obstacle avoidance response |

# 

# \## Repository Structure

# 

# ```text

# Guidance-Law-for-UAV-Surveillance/

# ├── docs/                                            # Conference papers, derivations \& static plots

# ├── src/

# │   ├── Prposed\_model.m                              # Proposed Lamé-curve vector-field guidance \& obstacle avoidance

# │   ├── mod\_obs.m                                    # Fluid-inspired tangential obstacle avoidance module

# │   ├── reference\_model\_code.m                       # Baseline reference guidance law implementation

# │   ├── comparision\_Trajectory\_tracking.m            # Cross-track error \& trajectory tracking benchmark script

# │   └── comparision\_Obstacle\_Avoidance.m             # Obstacle clearance \& avoidance comparison script

# ├── results/

# │   └── Simulation\_videos/                           # Recorded trajectory \& obstacle-avoidance animations (.mp4)

# ├── .gitignore

# └── README.md

