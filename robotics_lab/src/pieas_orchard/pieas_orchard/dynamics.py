"""Task-space conditioning and static payload loads from the active URDF FK."""
import numpy as np


def task_metrics(fk, positions, mass_kg, length=.20):
    q = np.array(positions, dtype=float)
    columns = []
    for axis in range(len(q)):
        dq = np.zeros_like(q)
        dq[axis] = 1e-5
        derivative = (fk(q+dq)-fk(q-dq))/(2e-5)
        columns.append(np.r_[derivative[:3, 3], derivative[:3, 2]])
    jac = np.array(columns).T
    # XYZ and tool direction (two independent angles); yaw is free.
    scaled = jac.copy()
    scaled[:3] /= length
    scaled[:, 0] *= length  # joint 1 is a linear slide
    sv = np.linalg.svd(scaled, compute_uv=False)
    # Approximate fruit COM at TCP. Positive effort compensates downward gravity.
    return float(sv[4]), jac[2] * mass_kg * 9.81
