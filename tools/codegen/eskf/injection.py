import casadi as ca

from .geometry import so3
from .geometry.quaternion import quatnormalize
from .state import ErrorState, State
from .tangent import boxplus


## @brief build the correction that injects a local error into the nominal state.
# @return casadi function that produces the corrected state and covariance reset jacobian.
def error_state_injection_model() -> ca.Function:
    x = ca.SX.sym("x", State.DIM)
    dx = ca.SX.sym("dx", ErrorState.DIM)

    x_injected = boxplus(x, dx)
    x_injected[State.QUAT] = quatnormalize(x_injected[State.QUAT])

    # express attitude uncertainty in the tangent space of the corrected quaternion.
    G_reset = ca.SX.eye(ErrorState.DIM)
    G_reset[ErrorState.ATT, ErrorState.ATT] = so3.right_jacobian(dx[ErrorState.ATT])

    return ca.Function(
        "ulysses_eskf_inject_error_state",
        [x, dx],
        [ca.densify(x_injected), G_reset],
        ["x", "dx"],
        ["x_injected", "G_reset"],
    )
