"""Generate Flash-resident condensed QP tables for the STM32H723 LMPC controller.

Formulation (Constrained Reference-Policy MPC):
    State vector:
        x = [theta, dtheta, pos_x, vel_x, phi, dphi]^T
    Normalized decision variables:
        v_k in [-1, 1]^2, physical input u_k = diag(LIMIT) * v_k = [T_wheel, Tp_leg]^T
    Prediction dynamics (exact zero-order hold at Ts = 5 ms):
        x_{k+1} = A_d(L) * x_k + B_d(L) * diag(LIMIT) * v_k,   k = 0 .. N-1
    Stage objective (penalizes deviation from coupled LQR policy K_ref(L) over horizon):
        J(v) = OBJECTIVE_SCALE * sum_{k=0}^{N-1} || u_k + K_ref(L) * x_k - [b_wheel, 0]^T ||_R^2
    Box & slew-rate constraints (enforced inside ADMM + active-set polish):
        u_min <= u_k <= u_max
        |u_k - u_{k-1}| <= STEP

Offline precomputation eliminates all target-side matrix inversions:
    W  = (H +       rho * C^T C)^{-1}
    WM = (H +  16 * rho * C^T C)^{-1}
    WH = (H + 256 * rho * C^T C)^{-1}
    J  = chol(H)
"""

from pathlib import Path
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

# Horizon and dimensions
N = 10
NU = 2
NX = 6
TS = 0.005

# Physical parameters of the 4015/2808 6-motor prototype (32.5 mm wheel radius)
WHEEL_RADIUS_M = 0.0325
BODY_MASS_KG = 1.25
WHEEL_MASS_PER_SIDE_KG = 0.16096497286824266
LEG_MASS_PER_SIDE_KG = 0.014035027131757314
BODY_COM_HEIGHT_M = 0.04
BODY_PITCH_INERTIA_PER_SIDE = 0.0008802083333333332
LEG_INERTIA_PER_SIDE = 1.0146155030666223e-5
GRAVITY_M_S2 = 9.80665

# Gain-scheduled leg-length grid: 40 mm to 140 mm in 10 mm steps (11 tables)
LENGTHS_M = np.round(np.arange(0.040, 0.141, 0.010), 3)

# Actuator authority envelope and per-5ms slew limits
LIMIT = np.array([0.100, 0.300])  # [T_wheel (Nm), Tp_leg (Nm)]
STEP = np.array([0.003, 0.002])   # [dT_wheel (Nm/step), dTp_leg (Nm/step)]
LEG_FEEDBACK_SCALE = 1.80
R = np.diag([1.0, 1.0])
OBJECTIVE_SCALE = 10000.0


def load_parking_gain(length: float, parking_data: dict) -> np.ndarray:
    """Lookup coupled LQR gain K_ref(L) from structured model table (I term excluded)."""
    rows = parking_data["rows"]
    start = parking_data["length_start_m"]
    step = parking_data["length_step_m"]
    if np.shape(rows) != (45, 14):
        raise ValueError("Unexpected parking gain table dimensions")
    index = int(round((length - start) / step))
    if not np.isclose(length, start + index * step):
        raise ValueError(f"Leg length {length} m does not land on a parking gain knot")
    gain = np.array(rows[index][:12], dtype=float).reshape((2, 6), order="F")
    gain[1] *= LEG_FEEDBACK_SCALE
    return gain


def matrix_exp(a: np.ndarray) -> np.ndarray:
    """Padé-free scaling-and-squaring Taylor matrix exponential."""
    scale = max(0, int(np.ceil(np.log2(max(1.0, np.linalg.norm(a, 1))))))
    scaled = a / (2 ** scale)
    out = np.eye(a.shape[0])
    term = np.eye(a.shape[0])
    for k in range(1, 100):
        term = term @ scaled / k
        out = out + term
        if np.linalg.norm(term, 1) < 1e-17:
            break
    for _ in range(scale):
        out = out @ out
    return out


def discrete_plant(length: float) -> tuple[np.ndarray, np.ndarray]:
    """Linearized sagittal wheel-leg dynamics discretized at TS."""
    body = BODY_MASS_KG / 2.0
    radius = WHEEL_RADIUS_M
    wheel = WHEEL_MASS_PER_SIDE_KG
    leg = LEG_MASS_PER_SIDE_KG
    h = BODY_COM_HEIGHT_M
    half = length / 2.0
    coupling = body * length + leg * half

    inertia = np.array([
        [body + leg + 1.5 * wheel, coupling, -body * h],
        [coupling, LEG_INERTIA_PER_SIDE + leg * half ** 2 + body * length ** 2, -body * length * h],
        [-body * h, -body * length * h, BODY_PITCH_INERTIA_PER_SIDE + body * h * h],
    ])

    a = np.zeros((6, 6))
    b = np.zeros((6, 2))
    a[0, 1] = a[2, 3] = a[4, 5] = 1.0
    a[[3, 1, 5], 0] = np.linalg.solve(inertia, [0.0, coupling * GRAVITY_M_S2, 0.0])
    a[[3, 1, 5], 4] = np.linalg.solve(inertia, [0.0, 0.0, body * h * GRAVITY_M_S2])
    b[[3, 1, 5], :] = np.linalg.solve(inertia, [[1.0 / radius, 0.0], [-1.0, 1.0], [0.0, 1.0]])

    augmented = np.zeros((8, 8))
    augmented[:6, :6] = a
    augmented[:6, 6:] = b
    discrete = matrix_exp(augmented * TS)
    return discrete[:6, :6], discrete[:6, 6:]


def condense_qp(length: float, parking_data: dict) -> dict:
    """Build condensed Hessian, gradient maps, and pre-inverted ADMM matrices."""
    a, b = discrete_plant(length)
    kref = load_parking_gain(length, parking_data)
    if max(abs(np.linalg.eigvals(a - b @ kref))) >= 1.0:
        raise ValueError(f"Reference policy is open-loop unstable at L={length:.3f} m")

    sx = np.zeros((NX * N, NX))
    su = np.zeros((NX * N, NU * N))
    powers = [np.linalg.matrix_power(a, k) for k in range(N + 1)]
    for k in range(N):
        sx[NX * k : NX * (k + 1)] = powers[k + 1]
        for j in range(k + 1):
            su[NX * k : NX * (k + 1), NU * j : NU * (j + 1)] = powers[k - j] @ b @ np.diag(LIMIT)

    prex = np.vstack([np.eye(NX), sx[:-NX]])
    preu = np.vstack([np.zeros((NX, NU * N)), su[:-NX]])
    ex = np.kron(np.eye(N), kref) @ prex
    eu = np.kron(np.eye(N), np.diag(LIMIT)) + np.kron(np.eye(N), kref) @ preu

    diff = np.eye(NU * N)
    for k in range(NU, NU * N):
        diff[k, k - NU] = -1.0

    rbar = np.kron(np.eye(N), R)
    h = OBJECTIVE_SCALE * 2.0 * eu.T @ rbar @ eu
    f = OBJECTIVE_SCALE * 2.0 * eu.T @ rbar @ ex
    wheel_bias_gradient = OBJECTIVE_SCALE * 2.0 * eu.T @ rbar @ np.tile([1.0, 0.0], N)
    g_prev = np.zeros((NU * N, NU))
    c = np.concatenate([np.eye(NU * N), diff])

    eigen = np.linalg.eigvalsh(h)
    rho = float(np.sqrt(eigen[0] * eigen[-1]))
    ctc = c.T @ c

    return {
        "A": a,
        "B": b,
        "H": h,
        "F": f,
        "G": g_prev,
        "L": np.linalg.cholesky(h + rho * ctc),
        "J": np.linalg.cholesky(h),
        "W": np.linalg.inv(h + rho * ctc),
        "WM": np.linalg.inv(h + 16.0 * rho * ctc),
        "WH": np.linalg.inv(h + 256.0 * rho * ctc),
        "rho": np.array(rho),
        "P": np.zeros((NX, NX)),
        "C": c,
        "Kref": kref,
        "wheel_bias_gradient": wheel_bias_gradient,
    }


def format_c_array(value, indent: int = 0, per_line: int = 6) -> str:
    """Format multi-dimensional NumPy arrays into readable, wrapped C initializers."""
    pad = " " * indent
    arr = np.asarray(value)
    if arr.ndim == 0:
        return f"{float(arr):.9e}f"
    if arr.ndim == 1:
        tokens = [f"{float(v):.9e}f" for v in arr]
        if len(tokens) <= per_line:
            return "{ " + ", ".join(tokens) + " }"
        lines = []
        for idx in range(0, len(tokens), per_line):
            lines.append(pad + "    " + ", ".join(tokens[idx : idx + per_line]))
        return "{\n" + ",\n".join(lines) + "\n" + pad + "}"
    inner = [format_c_array(sub, indent + 4, per_line) for sub in arr]
    return "{\n" + ",\n".join(" " * (indent + 4) + item.lstrip() for item in inner) + "\n" + pad + "}"


def render_header() -> str:
    return f"""/* Auto-generated by scripts/generate_lmpc.py. Do not edit manually. */
#ifndef LMPC_TABLES_H
#define LMPC_TABLES_H

#define LMPC_N           {N}
#define LMPC_VARS        {NU * N}
#define LMPC_CONSTRAINTS {2 * NU * N}
#define LMPC_TABLES      {len(LENGTHS_M)}

typedef struct {{
    float H[LMPC_VARS][LMPC_VARS];
    float F[LMPC_VARS][{NX}];
    float G[LMPC_VARS][{NU}];
    float W[LMPC_VARS][LMPC_VARS];
    float WM[LMPC_VARS][LMPC_VARS];
    float WH[LMPC_VARS][LMPC_VARS];
    float J[LMPC_VARS][LMPC_VARS];
    float rho;
}} LmpcTable;

extern const LmpcTable lmpc_tables[LMPC_TABLES];
extern const float lmpc_limit[{NU}];
extern const float lmpc_step[{NU}];
extern const float lmpc_reference_gain[LMPC_TABLES][{NU * NX}]; /* K[row + 2 * state] */
extern const float lmpc_wheel_bias_gradient[LMPC_TABLES][LMPC_VARS];

static inline unsigned LmpcTable_Nearest(float length)
{{
    unsigned index = (unsigned)((length - 0.04f) / 0.01f + 0.5f);
    return index < LMPC_TABLES ? index : LMPC_TABLES - 1U;
}}

#endif /* LMPC_TABLES_H */
"""


def render_source(tables: list[dict]) -> str:
    parts = [
        "/* Auto-generated by scripts/generate_lmpc.py. Do not edit manually. */",
        '#include "lmpc_tables.h"',
        "",
        f"const float lmpc_limit[{NU}] = {format_c_array(LIMIT)};",
        f"const float lmpc_step[{NU}] = {format_c_array(STEP)};",
        "",
        f"const LmpcTable lmpc_tables[LMPC_TABLES] = {{",
    ]
    table_entries = []
    for idx, t in enumerate(tables):
        fields = [
            f"/* L = {LENGTHS_M[idx]:.3f} m */",
            f".H = {format_c_array(t['H'], indent=8)}",
            f".F = {format_c_array(t['F'], indent=8)}",
            f".G = {format_c_array(t['G'], indent=8)}",
            f".W = {format_c_array(t['W'], indent=8)}",
            f".WM = {format_c_array(t['WM'], indent=8)}",
            f".WH = {format_c_array(t['WH'], indent=8)}",
            f".J = {format_c_array(t['J'], indent=8)}",
            f".rho = {format_c_array(t['rho'])}",
        ]
        body = ",\n        ".join(fields[1:])
        table_entries.append(f"    {{\n        {fields[0]}\n        {body}\n    }}")
    parts.append(",\n".join(table_entries))
    parts.append("};\n")

    kref_flat = np.array([t["Kref"].ravel(order="F") for t in tables])
    bias_grad = np.array([t["wheel_bias_gradient"] for t in tables])
    parts.append(
        f"const float lmpc_reference_gain[LMPC_TABLES][{NU * NX}] = "
        f"{format_c_array(kref_flat, indent=0)};\n"
    )
    parts.append(
        f"const float lmpc_wheel_bias_gradient[LMPC_TABLES][LMPC_VARS] = "
        f"{format_c_array(bias_grad, indent=0)};\n"
    )
    return "\n".join(parts)


def main() -> None:
    parking_data = json.loads((ROOT / "models/parking_gains.json").read_text(encoding="utf-8"))
    tables = [condense_qp(float(length), parking_data) for length in LENGTHS_M]

    (ROOT / "Control/LMPC/Inc/lmpc_tables.h").write_text(render_header(), encoding="utf-8")
    (ROOT / "Control/LMPC/Src/lmpc_tables.c").write_text(render_source(tables), encoding="utf-8")

    np.savez(
        ROOT / "models/lmpc_tables.npz",
        lengths=LENGTHS_M,
        limit=LIMIT,
        step=STEP,
        **{key: np.array([t[key] for t in tables]) for key in tables[0]},
    )

    metadata = {
        "total_mass_kg": BODY_MASS_KG + 2.0 * (WHEEL_MASS_PER_SIDE_KG + LEG_MASS_PER_SIDE_KG),
        "body_mass_kg": BODY_MASS_KG,
        "other_mass_kg": 2.0 * (WHEEL_MASS_PER_SIDE_KG + LEG_MASS_PER_SIDE_KG),
        "wheel_radius_m": WHEEL_RADIUS_M,
        "body_com_height_m": BODY_COM_HEIGHT_M,
        "wheel_width_m": 0.024,
        "body_dimensions_m": [0.120, 0.150, 0.050],
        "plate_thickness_m": 0.007,
        "Ts": TS,
        "prediction_horizon": N,
        "control_horizon": N,
        "R": list(R.diagonal()),
        "torque_limit_nm": list(LIMIT),
        "torque_step_nm": list(STEP),
        "joint_limit_nm": 0.68,
        "state_order": ["theta", "dtheta", "x", "dx", "phi", "dphi"],
        "feedback_convention": "analytical B, u = -K * x",
        "objective": "OBJECTIVE_SCALE * sum ||u_k + K_ref(L)*x_k - [wheel_bias_nm, 0]||_R^2",
        "objective_scale": OBJECTIVE_SCALE,
        "reference_policy_source": "models/parking_gains.json",
        "leg_feedback_scale": LEG_FEEDBACK_SCALE,
        "length_grid_m": [float(v) for v in LENGTHS_M],
        "length_schedule": "nearest table, clamped to [0.040, 0.140] m",
    }
    (ROOT / "models/lmpc_parameters.json").write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
    )
    print(f"Generated {len(LENGTHS_M)} condensed QPs ({NU * N} vars, {2 * NU * N} constraints).")
    print("ADMM base rho:", [round(float(t["rho"]), 5) for t in tables])


if __name__ == "__main__":
    main()
