import casadi as ca

from .geometry import so3
from .geometry.quaternion import quat2rot, quatmul, quatnormalize
from .state import IMU, State


## @brief build the nominal state propagation for one imu step.
# @return casadi function that takes the current state, imu sample, gravity, and step duration.
def nominal_state_model() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    imu = ca.SX.sym("u", IMU.DIM)
    g = ca.SX.sym("g", 3)
    dt = ca.SX.sym("dt")

    p = x[State.POS]
    v = x[State.VEL]
    q = x[State.QUAT]
    bw = x[State.GYRO_BIAS]
    ba = x[State.ACCEL_BIAS]
    bb = x[State.BARO_BIAS]
    hg = x[State.GND_HEIGHT]

    w_meas = imu[IMU.GYRO]
    a_meas = imu[IMU.ACCEL]

    w_nom = w_meas - bw
    a_nom = a_meas - ba

    # rotate the measured acceleration using the midpoint attitude over the imu step.
    q_mid = quatmul(q, so3.exp_map(w_nom * dt / 2))
    q_next = quatnormalize(quatmul(q, so3.exp_map(w_nom * dt)))

    # midpoint integration
    a_world_mid = quat2rot(q_mid) @ a_nom + g

    x_next = ca.SX.zeros(State.DIM, 1)
    x_next[State.POS] = p + v * dt + 0.5 * a_world_mid * dt**2
    x_next[State.VEL] = v + a_world_mid * dt
    x_next[State.QUAT] = q_next
    # the nominal biases and ground height stay constant over the step.
    x_next[State.GYRO_BIAS] = bw
    x_next[State.ACCEL_BIAS] = ba
    x_next[State.BARO_BIAS] = bb
    x_next[State.GND_HEIGHT] = hg

    return ca.Function(
        "ulysses_nominal_propagate",
        [x, imu, g, dt],
        [x_next],
        ["x", "u", "g", "dt"],
        ["x_next"],
    )
