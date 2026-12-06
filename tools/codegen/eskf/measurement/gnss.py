import casadi as ca

from ..covariance import P_TRIU_PATTERN
from ..state import ErrorState, State
from ..tangent import boxplus


def gnss_measurement_model() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    dx = ca.SX.sym("dx", ErrorState.DIM)

    x_perturbed = boxplus(x, dx)

    z_hat = ca.vertcat(x[State.POS], x[State.VEL])
    z_perturbed = ca.vertcat(x_perturbed[State.POS], x_perturbed[State.VEL])

    H = ca.substitute(
        ca.jacobian(z_perturbed, dx),
        dx,
        ca.SX.zeros(ErrorState.DIM, 1),
    )

    return ca.Function(
        "ulysses_eskf_gnss_measurement",
        [x],
        [z_hat, H],
        ["x"],
        ["z_hat", "H"],
    )


def gnss_update(update_6d: ca.Function) -> ca.Function:
    x = ca.MX.sym("x", State.DIM)
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)
    nis_threshold = ca.MX.sym("nis_threshold")

    z_hat, H = gnss_measurement_model()(x)
    m = z_hat.size1()

    position_velocity = ca.MX.sym("position_velocity", m)
    R = ca.MX.sym("R", m, m)

    innovation = position_velocity - z_hat
    x_next, P_next_upper, accepted, nis = update_6d(x, P_upper, innovation, H, R, nis_threshold)

    return ca.Function(
        "ulysses_eskf_gnss_update",
        [x, P_upper, position_velocity, R, nis_threshold],
        [x_next, P_next_upper, accepted, nis],
        ["x", "P_upper", "position_velocity", "R", "nis_threshold"],
        ["x_next", "P_next_upper", "accepted", "nis"],
    )
