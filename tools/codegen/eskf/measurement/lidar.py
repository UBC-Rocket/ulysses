import casadi as ca

from ..covariance import P_TRIU_PATTERN
from ..geometry.quaternion import quat2rot
from ..geometry.so3 import skew_sym
from ..state import ErrorState, State
from ..tangent import boxplus


## @brief predict range by intersecting the lidar beam with the ground plane.
# @param x nominal state including the ground height.
# @param r_body_lidar_m body-frame offset from the body origin to the lidar in meters.
# @return predicted range in meters along the beam.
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


## @brief build the range measurement model for a downward-facing lidar.
# @return casadi function that predicts the range and its error-state jacobian.
def lidar_measurement_model() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    dx = ca.SX.sym("dx", ErrorState.DIM)
    r_body_lidar = ca.SX.sym("r_body_lidar", 3)

    z_hat = _predict_lidar(x, r_body_lidar)

    # perturb the full state before differentiating the beam intersection.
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


## @brief build the filter update for a lidar range sample.
# @param update_1d generic scalar measurement update.
# @return casadi function that applies the gated range correction.
def lidar_update(update_1d: ca.Function) -> ca.Function:
    x = ca.MX.sym("x", State.DIM)
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)
    measured_range = ca.MX.sym("measured_range")
    r_body_lidar = ca.MX.sym("r_body_lidar", 3)
    range_variance = ca.MX.sym("range_variance")
    nis_threshold = ca.MX.sym("nis_threshold")

    z_hat, H = lidar_measurement_model()(x, r_body_lidar)
    innovation = measured_range - z_hat

    # pass the range residual and its scalar covariance to the common update.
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


## @brief solve the beam intersection for the body's world-frame height.
# @param x nominal state including the ground height and attitude.
# @param measured_range measured range in meters along the beam.
# @param offset body-frame offset from the body origin to the lidar in meters.
# @return nominal state with its vertical position replaced.
def _initialize_height(x: ca.SX, measured_range: ca.SX, offset: ca.SX) -> ca.SX:
    initialized = ca.SX(x)
    q = x[State.QUAT]
    hg = x[State.GND_HEIGHT]

    Rq = quat2rot(q)

    initialized[State.POS.start + 2] = hg + measured_range * Rq[2, 2] - (Rq @ offset)[2]

    return initialized


## @brief build the lidar height initialization and its covariance transform.
# @return casadi function that produces the initialized state and jacobians for state and range.
def height_initialization_model() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    measured_range = ca.SX.sym("range")
    offset = ca.SX.sym("offset", 3)

    initialized = _initialize_height(x, measured_range, offset)
    height = ErrorState.POS.start + 2
    world_z_row = quat2rot(x[State.QUAT])[2, :]
    height_vector = ca.vertcat(0, 0, measured_range) - offset

    # the initialized height depends on attitude, ground height, and range.
    # the previous vertical position has zero influence.
    J = ca.SX.eye(ErrorState.DIM)
    J[height, height] = 0
    J[height, ErrorState.ATT] = -world_z_row @ skew_sym(height_vector)
    J[height, ErrorState.GND_HEIGHT] = 1
    # map range noise into vertical position through the beam's vertical projection.
    L = ca.SX.zeros(ErrorState.DIM, 1)
    L[height] = world_z_row[2]

    return ca.Function(
        "ulysses_eskf_height_initialize",
        [x, measured_range, offset],
        [initialized, J, L],
        ["x", "range", "offset"],
        ["initialized", "J", "L"],
    )


## @brief initialize vertical position and its covariance from a lidar range.
# @return casadi function that produces the initialized state and packed covariance.
def lidar_height_initialize() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    P_upper = ca.SX.sym("P_upper", P_TRIU_PATTERN)
    measured_range = ca.SX.sym("measured_range")
    r_body_lidar = ca.SX.sym("r_body_lidar", 3)
    range_variance = ca.SX.sym("range_variance")

    x_next, J, L = height_initialization_model()(x, measured_range, r_body_lidar)
    Z_IDX = ErrorState.POS.start + 2

    height_jacobian = J[Z_IDX, :]
    cross_covariance = height_jacobian @ ca.triu2symm(P_upper)

    # only the initialized height changes, so update its row and column in packed storage.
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
