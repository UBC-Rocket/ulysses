import casadi as ca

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
