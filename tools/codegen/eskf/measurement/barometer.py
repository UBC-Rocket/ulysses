import casadi as ca

from ..state import ErrorState, State
from ..tangent import boxplus


def barometer_model() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    dx = ca.SX.sym("dx", ErrorState.DIM)

    z_hat = x[State.POS.start + 2]
    z_perturbed = boxplus(x, dx)[State.POS.start + 2]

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
