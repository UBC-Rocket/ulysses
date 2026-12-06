import casadi as ca

from ..covariance import P_TRIU_PATTERN
from ..geometry.quaternion import quat2rot
from ..geometry.so3 import skew_sym
from ..state import ErrorState, State
from ..tangent import boxplus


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
    measured_range = ca.SX.sym("range")
    offset = ca.SX.sym("offset", 3)

    initialized = _initialize_height(x, measured_range, offset)
    height = ErrorState.POS.start + 2
    world_z_row = quat2rot(x[State.QUAT])[2, :]
    height_vector = ca.vertcat(0, 0, measured_range) - offset

    # A right attitude perturbation changes R @ v by -R @ skew(v) @ dtheta.
    J = ca.SX.eye(ErrorState.DIM)
    J[height, height] = 0
    J[height, ErrorState.ATT] = -world_z_row @ skew_sym(height_vector)
    J[height, ErrorState.GND_HEIGHT] = 1
    L = ca.SX.zeros(ErrorState.DIM, 1)
    L[height] = world_z_row[2]

    return ca.Function(
        "ulysses_eskf_height_initialize",
        [x, measured_range, offset],
        [initialized, J, L],
        ["x", "range", "offset"],
        ["initialized", "J", "L"],
    )


def lidar_height_initialize() -> ca.Function:
    """Initialize vertical position and its covariance from a lidar range."""
    x = ca.SX.sym("x", State.DIM)
    P_upper = ca.SX.sym("P_upper", P_TRIU_PATTERN)
    measured_range = ca.SX.sym("measured_range")
    r_body_lidar = ca.SX.sym("r_body_lidar", 3)
    range_variance = ca.SX.sym("range_variance")

    x_next, J, L = height_initialization_model()(x, measured_range, r_body_lidar)
    Z_IDX = ErrorState.POS.start + 2

    height_jacobian = J[Z_IDX, :]
    cross_covariance = height_jacobian @ ca.triu2symm(P_upper)

    # only the initialized height changes, so update its row and column in packed P.
    P_next_upper = ca.SX(P_upper)
    P_next_upper[:Z_IDX, Z_IDX] = cross_covariance[:, :Z_IDX].T
    P_next_upper[Z_IDX, Z_IDX + 1 :] = cross_covariance[:, Z_IDX + 1 :]
    P_next_upper[Z_IDX, Z_IDX] = (
        cross_covariance @ height_jacobian.T + L[Z_IDX] ** 2 * range_variance
    )

    return ca.Function(
        "ulysses_eskf_lidar_height_initialize",
        [x, P_upper, measured_range, r_body_lidar, range_variance],
        [x_next, P_next_upper],
        ["x", "P_upper", "measured_range", "r_body_lidar", "range_variance"],
        ["x_next", "P_next_upper"],
    )
