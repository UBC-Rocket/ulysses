import casadi as ca

from .covariance import P_TRIU_PATTERN, accumulate_upper_product, unpack_covariance
from .injection import error_state_injection_model
from .nominal import nominal_state_model
from .state import IMU, ErrorState, ProcessNoise, State
from .tangent import error_state_prediction_jacobians


def prediction_update() -> ca.Function:
    x = ca.MX.sym("x", State.DIM)
    imu = ca.MX.sym("u", IMU.DIM)
    g = ca.MX.sym("g", 3)
    dt = ca.MX.sym("dt")
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)
    Q_diag = ca.MX.sym("Q_diag", ProcessNoise.DIM)

    x_next = nominal_state_model()(x, imu, g, dt)
    F, G = error_state_prediction_jacobians()(x, imu, dt)

    P = unpack_covariance(P_upper)
    Q = ca.diag(Q_diag)

    P_propagated = accumulate_upper_product(F @ P, F.T, ca.MX.zeros(P_TRIU_PATTERN))
    P_next_upper = accumulate_upper_product(G @ Q, G.T, P_propagated)

    return ca.Function(
        "ulysses_eskf_prediction_update",
        [x, imu, g, dt, P_upper, Q_diag],
        [x_next, P_next_upper],
        ["x", "imu", "g", "dt", "P_upper", "Q_diag"],
        ["x_next", "P_next_upper"],
    )


def _innovation_factor(m: int) -> ca.Function:
    S = ca.SX.sym("S", m, m)
    innovation = ca.SX.sym("innovation", m)

    U = ca.chol(S)
    nis = ca.sumsqr(ca.solve(U.T, innovation))

    return ca.Function(
        f"innovation_factor_{m}d",
        [S, innovation],
        [U, nis],
    )


def _measurement_innovation(m: int) -> ca.Function:
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)
    innovation = ca.MX.sym("innovation", m)
    H = ca.MX.sym("H", m, ErrorState.DIM)
    R = ca.MX.sym("R", m, m)

    P = unpack_covariance(P_upper)
    PHt = P @ H.T
    S = ca.mac(H, PHt, R)
    U, nis = _innovation_factor(m)(S, innovation)

    return ca.Function(
        f"measurement_innovation_{m}d",
        [P_upper, innovation, H, R],
        [U, PHt, nis],
    )


def _measurement_switch(m: int) -> ca.Function:
    U_TRIU_PATTERN = ca.Sparsity.upper(m)

    n = ErrorState.DIM
    x = ca.MX.sym("x", State.DIM)
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)
    innovation = ca.MX.sym("innovation", m)
    H = ca.MX.sym("H", m, n)
    R = ca.MX.sym("R", m, m)
    U = ca.MX.sym("U", U_TRIU_PATTERN)
    PHt = ca.MX.sym("PHt", n, m)

    Y = ca.solve(U.T, PHt.T)
    K = ca.solve(U, Y).T
    dx = K @ innovation
    x_next, G_reset = error_state_injection_model()(x, dx)

    P = unpack_covariance(P_upper)
    # Apply I - K @ H on both sides using the measurement-sized factors.
    neg_K = -K

    AP = ca.mac(neg_K, PHt.T, P)
    P_corrected = ca.mac(AP @ H.T, neg_K.T, AP)
    P_corrected = ca.mac(K @ R, K.T, P_corrected)

    # The reset Jacobian differs from identity only in the attitude block.
    att = ErrorState.ATT
    G_att = G_reset[att, att]
    P_corrected[att, :] = G_att @ P_corrected[att, :]
    P_corrected[:, att] = P_corrected[:, att] @ G_att.T
    P_next_upper = ca.project(P_corrected, P_TRIU_PATTERN)

    inputs = [x, P_upper, innovation, H, R, U, PHt]

    accept = ca.Function(
        f"accept_measurement_{m}d",
        inputs,
        [x_next, P_next_upper],
    )

    reject = ca.Function(
        f"reject_measurement_{m}d",
        inputs,
        [x, P_upper],
    )

    return ca.Function.if_else(
        f"switch_measurement_{m}d",
        accept,
        reject,
    )


def measurement_update(measurement_dim: int) -> ca.Function:
    m = measurement_dim
    x = ca.MX.sym("x", State.DIM)
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)
    innovation = ca.MX.sym("innovation", m)
    H = ca.MX.sym("H", m, ErrorState.DIM)
    R = ca.MX.sym("R", m, m)
    nis_threshold = ca.MX.sym("nis_threshold")

    U, PHt, nis = _measurement_innovation(m)(P_upper, innovation, H, R)
    accepted = ca.logic_and(
        ca.fabs(nis) < ca.inf,  # finite nis
        nis <= nis_threshold,  # less than threshold
    )

    update = _measurement_switch(m)
    x_next, P_next_upper = update(accepted, x, P_upper, innovation, H, R, U, PHt)

    return ca.Function(
        f"ulysses_eskf_measurement_update_{m}d",
        [x, P_upper, innovation, H, R, nis_threshold],
        [x_next, P_next_upper, accepted, nis],
        ["x", "P_upper", "innovation", "H", "R", "nis_threshold"],
        ["x_next", "P_next_upper", "accepted", "nis"],
    )
