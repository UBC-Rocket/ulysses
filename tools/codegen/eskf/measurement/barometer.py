import casadi as ca

from ..covariance import P_TRIU_PATTERN
from ..state import ErrorState, State
from ..tangent import boxplus


## @brief build the barometer model from world-frame vertical position.
# @return casadi function that predicts altitude and its error-state jacobian.
def barometer_measurement_model() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    dx = ca.SX.sym("dx", ErrorState.DIM)

    z_hat = x[State.POS.start + 2]
    z_perturbed = boxplus(x, dx)[State.POS.start + 2]

    # evaluate the error-state jacobian at the nominal state.
    H = ca.substitute(
        ca.jacobian(z_perturbed, dx),
        dx,
        ca.SX.zeros(ErrorState.DIM, 1),
    )

    return ca.Function(
        "ulysses_eskf_barometer_measurement",
        [x],
        [z_hat, H],
        ["x"],
        ["z_hat", "H"],
    )


## @brief build the filter update for a barometric altitude sample.
# @param update_1d generic scalar measurement update.
# @return casadi function that applies the gated altitude correction.
def barometer_update(update_1d: ca.Function) -> ca.Function:
    x = ca.MX.sym("x", State.DIM)
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)
    measured_altitude = ca.MX.sym("measured_altitude")
    altitude_variance = ca.MX.sym("altitude_variance")
    nis_threshold = ca.MX.sym("nis_threshold")

    z_hat, H = barometer_measurement_model()(x)
    innovation = measured_altitude - z_hat

    # the altitude variance is the scalar measurement covariance.
    x_next, P_next_upper, accepted, nis = update_1d(
        x, P_upper, innovation, H, altitude_variance, nis_threshold
    )

    return ca.Function(
        "ulysses_eskf_barometer_update",
        [x, P_upper, measured_altitude, altitude_variance, nis_threshold],
        [x_next, P_next_upper, accepted, nis],
        ["x", "P_upper", "measured_altitude", "altitude_variance", "nis_threshold"],
        ["x_next", "P_next_upper", "accepted", "nis"],
    )
