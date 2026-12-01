import numpy as np
import scipy.linalg as la
from scipy.integrate import solve_ivp
import matplotlib.pyplot as plt

# ==========================================
# 1. SYSTEM PARAMETERS & STATE-SPACE MODEL
# ==========================================
J = 0.05  # Moment of inertia (kg*m^2)
b = 0.10  # Viscous damping (N*m*s/rad)

A = np.array([[0.0, 1.0],
              [0.0, -b / J]])
B = np.array([[0.0],
              [1.0 / J]])
C = np.array([[1.0, 0.0]])
D = np.array([[0.0]])

print("--- 1. STATE-SPACE MATRICES ---")
print("A =\n", A)
print("B =\n", B)

# ==========================================
# 2. CONTROLLABILITY CHECK
# ==========================================
Ctrb = np.hstack((B, A @ B))
rank_ctrb = np.linalg.matrix_rank(Ctrb)
print("\n--- 2. CONTROLLABILITY ANALYSIS ---")
print("Controllability Matrix C =\n", Ctrb)
print(f"Rank of C: {rank_ctrb} (System Order n = {A.shape[0]})")
print("Controllable:", rank_ctrb == A.shape[0])

# ==========================================
# 3. LQR CONTROLLER DESIGN
# ==========================================
Q = np.diag([50.0, 1.0])
R = np.array([[0.5]])

P = la.solve_continuous_are(A, B, Q, R)
K = np.linalg.inv(R) @ B.T @ P
N_bar = -1.0 / (C @ np.linalg.inv(A - B @ K) @ B)[0, 0]

print("\n--- 3. LQR DESIGN ---")
print("Q =\n", Q)
print("R =\n", R)
print("Optimal LQR Gain K =", K)
print(f"Feedforward Gain N_bar = {N_bar:.4f}")

# ==========================================
# 4. EIGENVALUE & STABILITY ANALYSIS
# ==========================================
eig_open = np.linalg.eigvals(A)
A_cl = A - B @ K
eig_closed = np.linalg.eigvals(A_cl)
wn = np.abs(eig_closed[0])
zeta = -np.real(eig_closed[0]) / wn

print("\n--- 4. EIGENVALUE ANALYSIS ---")
print("Open-Loop Eigenvalues :", eig_open)
print("Closed-Loop Eigenvalues:", eig_closed)
print(f"Natural Frequency (wn): {wn:.3f} rad/s | Damping Ratio (zeta): {zeta:.3f}")

# ==========================================
# 5 & 6. SIMULATION: LQR vs. PID BASELINE
# ==========================================
t_span = (0.0, 3.0)
t_eval = np.linspace(0.0, 3.0, 600)
r_target = 1.0


def lqr_dynamics(t, x):
    x_vec = x.reshape(-1, 1)
    u = (-K @ x_vec + N_bar * r_target)[0, 0]
    return (A @ x_vec + B * u).flatten()


sol_lqr = solve_ivp(lqr_dynamics, t_span, [0.0, 0.0], t_eval=t_eval)
theta_lqr = sol_lqr.y[0]
omega_lqr = sol_lqr.y[1]
u_lqr = np.array([
    (-K @ sol_lqr.y[:, i].reshape(-1, 1) + N_bar * r_target)[0, 0]
    for i in range(len(t_eval))
])

Kp, Ki, Kd = 12.0, 8.0, 1.2


def pid_dynamics(t, state):
    theta, omega, int_err = state
    err = r_target - theta
    u = Kp * err + Ki * int_err + Kd * (-omega)
    return [omega, -(b / J) * omega + (1.0 / J) * u, err]


sol_pid = solve_ivp(pid_dynamics, t_span, [0.0, 0.0, 0.0], t_eval=t_eval)
theta_pid = sol_pid.y[0]
omega_pid = sol_pid.y[1]
int_err_pid = sol_pid.y[2]
u_pid = Kp * (r_target - theta_pid) + Ki * int_err_pid