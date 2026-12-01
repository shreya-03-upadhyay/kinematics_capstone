# State-Space Modeling & LQR Control Design for a Robotic Manipulator Joint

**Lab 5: Capstone Assignment (CO3, CO4)**  
**Student:** Shreya Upadhyay (Roll No: 2501630007)  
**Program:** B.Tech CSE (AI & Robotics), K.R. Mangalam University  

---

## Overview
This project develops a continuous-time state-space model for a single-link DC-motor-driven robotic manipulator joint, verifies full state controllability, and designs an optimal **Linear Quadratic Regulator (LQR)** controller in Python. Closed-loop stability, eigenvalue placement, step-tracking response, and quadratic actuator energy expenditure ($\int u^2\,dt$) are analyzed and benchmarked against a tuned **PID** baseline controller.

---

## System Model & Control Design

### 1. Physical Dynamics & State-Space Representation
For a robotic joint with moment of inertia $J = 0.05\text{ kg}\cdot\text{m}^2$ and viscous damping $b = 0.10\text{ N}\cdot\text{m}\cdot\text{s/rad}$, the rotational equation of motion is:

$$J\ddot{\theta} + b\dot{\theta} = \tau$$

Selecting state vector $\mathbf{x} = [\theta,\; \dot{\theta}]^T$, input $u = \tau$, and output $y = \theta$:

$$\mathbf{A} = \begin{bmatrix} 0 & 1 \\ 0 & -2 \end{bmatrix}, \quad \mathbf{B} = \begin{bmatrix} 0 \\ 20 \end{bmatrix}, \quad \mathbf{C} = \begin{bmatrix} 1 & 0 \end{bmatrix}, \quad \mathbf{D} = \begin{bmatrix} 0 \end{bmatrix}$$

### 2. Controllability & LQR Optimal Gain
* **Controllability Matrix:** $\mathcal{C} = [\mathbf{B} \;\; \mathbf{A}\mathbf{B}] = \begin{bmatrix} 0 & 20 \\ 20 & -40 \end{bmatrix}$, $\text{rank}(\mathcal{C}) = 2 = n$ (**Completely State Controllable**).
* **Weighting Matrices:** $\mathbf{Q} = \text{diag}(50.0,\; 1.0)$, $R = [0.5]$.
* **Optimal State-Feedback Gain:** $\mathbf{K} = \begin{bmatrix} 10.0000 & 1.6349 \end{bmatrix}$, Reference Feedforward Gain $\bar{N} = 10.0000$.
* **Eigenvalue Shift:** Open-loop poles $\{0,\; -2\}$ shift strictly into the Open Left-Half Plane at $\lambda_{1,2} = \{-7.30,\; -27.40\}$, guaranteeing asymptotic stability and critically damped tracking.

---

## Performance Summary (LQR vs. PID)

| Performance Metric | LQR Controller | PID Baseline ($K_p=12, K_i=8, K_d=1.2$) |
| :--- | :---: | :---: |
| **Percentage Overshoot (%)** | **0.00 %** | 7.47 % |
| **2% Settling Time (s)** | **0.576 s** | 2.073 s |
| **Peak Control Torque $\|u\|_{\max}$** | **10.00 N·m** | 12.00 N·m |
| **Control Effort ($\int u^2\,dt$)** | **1.48 $\text{N}^2\text{m}^2\text{s}$** | 2.91 $\text{N}^2\text{m}^2\text{s}$ |

---

## Repository Structure

```text
├── capstone.py               # State-space modeling, CARE solver, eigenvalue analysis & simulation
├── lqr_vs_pid_results.png    # Step tracking, angular velocity & actuator torque comparison plot
└── README.md                 # Project documentation and mathematical summary
```

---

## How to Run

### Prerequisites
Ensure Python 3.x is installed along with `numpy`, `scipy`, and `matplotlib`:
```bash
python3 -m pip install numpy scipy matplotlib
```

### Execution
Run the main simulation script from the terminal:
```bash
python3 capstone.py
```
The script prints the state-space matrices, controllability rank, optimal gain $\mathbf{K}$, open/closed-loop eigenvalues, and performance comparison table to the console, and exports `lqr_vs_pid_results.png`.