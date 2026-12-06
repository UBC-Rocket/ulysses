import casadi as ca

from .geometry import so3
from .geometry.quaternion import quatnormalize
from .state import ErrorState, State
from .tangent import boxplus


def injection_model() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    dx = ca.SX.sym("dx", ErrorState.DIM)

    x_injected = boxplus(x, dx)
    x_injected[State.QUAT] = quatnormalize(x_injected[State.QUAT])

    G_reset = ca.SX.eye(ErrorState.DIM)
    G_reset[ErrorState.ATT, ErrorState.ATT] = so3.right_jacobian(dx[ErrorState.ATT])

    return ca.Function(
        "error_state_inject",
        [x, dx],
        [ca.densify(x_injected), G_reset],
        ["x", "dx"],
        ["x_injected", "G_reset"],
    )
