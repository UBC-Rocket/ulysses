import casadi as ca

from ..covariance import P_TRIU_PATTERN
from ..geometry.quaternion import quat2rot
from ..state import ErrorState, State
from ..tangent import boxminus, boxplus


def _predict_lidar(x: ca.SX, r_body_lidar_m: ca.SX) -> ca.SX:
    assert x.shape == (State.DIM, 1)
    assert r_body_lidar_m.shape == (3, 1)

    p = x[State.POS]
    q = x[State.QUAT]
    hg = x[State.GND_HEIGHT]

    R = quat2rot(q)
    p_lidar = p + R @ r_body_lidar_m
    down_body = ca.DM([0, 0, -1])
    down_world = R @ down_body

    return (hg - p_lidar[2]) / down_world[2]


def lidar_measurement_model() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    dx = ca.SX.sym("dx", ErrorState.DIM)
    r_body_lidar = ca.SX.sym("r_body_lidar", 3)

    # Predicted measurement
    z_hat = _predict_lidar(x, r_body_lidar)

    # Error-state measurement Jacobian
    z_perturbed = _predict_lidar(boxplus(x, dx), r_body_lidar)

    H = ca.substitute(
        ca.jacobian(z_perturbed, dx),
        dx,
        ca.SX.zeros(ErrorState.DIM, 1),
    )

    return ca.Function(
        "ulysses_eskf_lidar_measurement",
        [x, r_body_lidar],
        [z_hat, H],
    )


def lidar_update(update_1d: ca.Function) -> ca.Function:
    x = ca.MX.sym("x", State.DIM)
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)
    measured_range = ca.MX.sym("measured_range")
    r_body_lidar = ca.MX.sym("r_body_lidar", 3)
    range_variance = ca.MX.sym("range_variance")
    nis_threshold = ca.MX.sym("nis_threshold")

    z_hat, H = lidar_measurement_model()(x, r_body_lidar)
    innovation = measured_range - z_hat

    x_next, P_next_upper, accepted, nis = update_1d(
        x, P_upper, innovation, H, range_variance, nis_threshold
    )

    return ca.Function(
        "ulysses_eskf_lidar_update",
        [x, P_upper, measured_range, r_body_lidar, range_variance, nis_threshold],
        [x_next, P_next_upper, accepted, nis],
        ["x", "P_upper", "measured_range", "r_body_lidar", "range_variance", "nis_threshold"],
        ["x_next", "P_next_upper", "accepted", "nis"],
    )


def _initialize_height(x: ca.SX, measured_range: ca.SX, offset: ca.SX) -> ca.SX:
    initialized = ca.SX(x)
    q = x[State.QUAT]
    hg = x[State.GND_HEIGHT]

    Rq = quat2rot(q)

    # z_body = hg + r*R_zz - (R*l)_z
    initialized[State.POS.start + 2] = hg + measured_range * Rq[2, 2] - (Rq @ offset)[2]

    return initialized


def height_initialization_model() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    dx = ca.SX.sym("dx", ErrorState.DIM)
    measured_range = ca.SX.sym("range")
    offset = ca.SX.sym("offset", 3)
    noise = ca.SX.sym("range_noise")

    initialized = _initialize_height(x, measured_range, offset)

    error = boxminus(
        _initialize_height(boxplus(x, dx), measured_range + noise, offset), initialized
    )

    perturbations = ca.vertcat(dx, noise)
    zeros = ca.SX.zeros(ErrorState.DIM + 1, 1)

    J = ca.substitute(ca.jacobian(error, dx), perturbations, zeros)
    L = ca.substitute(ca.jacobian(error, noise), perturbations, zeros)

    return ca.Function(
        "ulysses_eskf_height_initialize",
        [x, measured_range, offset],
        [initialized, J, L],
        ["x", "range", "offset"],
        ["initialized", "J", "L"],
    )
