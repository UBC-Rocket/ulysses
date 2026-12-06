import casadi as ca

from .geometry import so3
from .geometry.quaternion import quat2rot, quatconj, quatmul
from .state import IMU, ErrorState, ProcessNoise, State


def boxplus(x: ca.SX, dx: ca.SX) -> ca.SX:
    assert x.shape == (State.DIM, 1)
    assert dx.shape == (ErrorState.DIM, 1)

    out = ca.SX.zeros(State.DIM, 1)

    out[State.POS] = x[State.POS] + dx[ErrorState.POS]
    out[State.VEL] = x[State.VEL] + dx[ErrorState.VEL]
    out[State.QUAT] = quatmul(x[State.QUAT], so3.exp_map(dx[ErrorState.ATT]))
    out[State.GYRO_BIAS] = x[State.GYRO_BIAS] + dx[ErrorState.GYRO_BIAS]
    out[State.ACCEL_BIAS] = x[State.ACCEL_BIAS] + dx[ErrorState.ACCEL_BIAS]
    out[State.BARO_BIAS] = x[State.BARO_BIAS] + dx[ErrorState.BARO_BIAS]
    out[State.GND_HEIGHT] = x[State.GND_HEIGHT] + dx[ErrorState.GND_HEIGHT]

    return out


def boxminus(x1: ca.SX, x2: ca.SX) -> ca.SX:
    # Compute the 17D error between two 18D nominal states.
    assert x1.shape == (State.DIM, 1)
    assert x2.shape == (State.DIM, 1)

    out = ca.SX.zeros(ErrorState.DIM, 1)

    out[ErrorState.POS] = x1[State.POS] - x2[State.POS]
    out[ErrorState.VEL] = x1[State.VEL] - x2[State.VEL]
    out[ErrorState.ATT] = so3.log_map(quatmul(quatconj(x2[State.QUAT]), x1[State.QUAT]))
    out[ErrorState.GYRO_BIAS] = x1[State.GYRO_BIAS] - x2[State.GYRO_BIAS]
    out[ErrorState.ACCEL_BIAS] = x1[State.ACCEL_BIAS] - x2[State.ACCEL_BIAS]
    out[ErrorState.BARO_BIAS] = x1[State.BARO_BIAS] - x2[State.BARO_BIAS]
    out[ErrorState.GND_HEIGHT] = x1[State.GND_HEIGHT] - x2[State.GND_HEIGHT]

    return out


def propagate_error(x: ca.SX, dx: ca.SX, imu: ca.SX, process_noise: ca.SX, dt: ca.SX) -> ca.SX:
    # Nominal state
    q = x[State.QUAT]
    bw = x[State.GYRO_BIAS]
    ba = x[State.ACCEL_BIAS]

    dp = dx[ErrorState.POS]
    dv = dx[ErrorState.VEL]
    dtheta = dx[ErrorState.ATT]
    dbw = dx[ErrorState.GYRO_BIAS]
    dba = dx[ErrorState.ACCEL_BIAS]
    dbb = dx[ErrorState.BARO_BIAS]
    dhg = dx[ErrorState.GND_HEIGHT]

    nw = process_noise[ProcessNoise.GYRO]
    na = process_noise[ProcessNoise.ACCEL]
    nbw = process_noise[ProcessNoise.GYRO_BIAS]
    nba = process_noise[ProcessNoise.ACCEL_BIAS]
    nbb = process_noise[ProcessNoise.BARO_BIAS]
    nhg = process_noise[ProcessNoise.GND_HEIGHT]

    # Bias-corrected IMU measurements
    w_nom = imu[IMU.GYRO] - bw
    a_nom = imu[IMU.ACCEL] - ba

    phi = w_nom * dt

    # Midpoint rotation
    q_half = so3.exp_map(phi / 2)
    q_mid = quatmul(q, q_half)
    R_mid = quat2rot(q_mid)

    # SO(3) Jacobians
    R_half_inv = quat2rot(quatconj(q_half))
    R_full_inv = quat2rot(so3.exp_map(-phi))

    Jr_half = so3.right_jacobian(phi / 2)
    Jr_full = so3.right_jacobian(phi)

    # Midpoint attitude error
    dtheta_mid = R_half_inv @ dtheta - Jr_half @ (dbw + nw) * dt / 2

    # World-frame acceleration error
    da_world = -R_mid @ (so3.skew_sym(a_nom) @ dtheta_mid + dba + na)

    # Error-state propagation
    dx_next = ca.SX.zeros(ErrorState.DIM, 1)
    dx_next[ErrorState.POS] = dp + dv * dt + 0.5 * da_world * dt**2
    dx_next[ErrorState.VEL] = dv + da_world * dt
    dx_next[ErrorState.ATT] = R_full_inv @ dtheta - Jr_full @ (dbw + nw) * dt
    dx_next[ErrorState.GYRO_BIAS] = dbw + nbw
    dx_next[ErrorState.ACCEL_BIAS] = dba + nba
    dx_next[ErrorState.BARO_BIAS] = dbb + nbb
    dx_next[ErrorState.GND_HEIGHT] = dhg + nhg

    return dx_next


def error_state_prediction_jacobians() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    dx = ca.SX.sym("dx", ErrorState.DIM)
    imu = ca.SX.sym("u", IMU.DIM)
    process_noise = ca.SX.sym("n", ProcessNoise.DIM)
    dt = ca.SX.sym("dt")

    dx_next = propagate_error(x, dx, imu, process_noise, dt)
    F = ca.jacobian(dx_next, dx)
    G = ca.jacobian(dx_next, process_noise)

    return ca.Function(
        "ulysses_eskf_error_state_jacobians",
        [x, imu, dt],
        [F, G],
        ["x", "u", "dt"],
        ["F", "G"],
        {"cse": True},
    )
