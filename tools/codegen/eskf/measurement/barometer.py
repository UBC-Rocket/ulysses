import casadi as ca

from ..state import ErrorState, State, dx, x
from ..tangent import boxplus


def barometer_model() -> ca.Function:
    z_hat = x[State.POS.start + 2]
    z_perturbed = boxplus(x, dx)[State.POS.start + 2]
    
    H = ca.substitute(
        ca.jacobian(z_perturbed, dx),
        dx,
        ca.SX.zeros(ErrorState.DIM, 1),
    )
    
    return ca.Function(
        "barometer_measurement",
        [x],
        [z_hat, ca.densify(H)],
        ["x"],
        ["z_hat", "H"],
    )
