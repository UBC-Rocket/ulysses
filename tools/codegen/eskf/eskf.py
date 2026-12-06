import casadi as ca

from .covariance import P_TRIU_PATTERN, accumulate_upper_product, unpack_covariance
from .injection import error_state_injection_model
from .nominal import nominal_state_model
from .state import IMU, ErrorState, ProcessNoise, State
from .tangent import error_state_prediction_jacobians


## @brief build the prediction kernel for the nominal state and packed covariance.
# @details compose the scalar models with matrix operations in an mx graph.
# @return casadi function that predicts both from an imu sample, gravity, and process noise.
def prediction_update() -> ca.Function:
    x = ca.MX.sym("x", State.DIM)
    imu = ca.MX.sym("u", IMU.DIM)
    g = ca.MX.sym("g", 3)
    dt = ca.MX.sym("dt")
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)  # upper triangular of process covariance
    Q_diag = ca.MX.sym(
        "Q_diag", ProcessNoise.DIM
    )  # diagonal process covariance (must be all positive)

    x_next = nominal_state_model()(x, imu, g, dt)
    F, G = error_state_prediction_jacobians()(x, imu, dt)

    P = unpack_covariance(P_upper)
    Q = ca.diag(Q_diag)  # process covariance

    # accumulate only the upper triangle of the propagated covariance and noise term.
    P_propagated = accumulate_upper_product(F @ P, F.T, ca.MX.zeros(P_TRIU_PATTERN))
    P_next_upper = accumulate_upper_product(G @ Q, G.T, P_propagated)

    return ca.Function(
        "ulysses_eskf_prediction_update",
        [x, imu, g, dt, P_upper, Q_diag],
        [x_next, P_next_upper],
        ["x", "imu", "g", "dt", "P_upper", "Q_diag"],
        ["x_next", "P_next_upper"],
    )


## @brief factor the innovation covariance and compute the normalized innovation squared.
# @param m measurement dimension.
# @return casadi function that produces the upper cholesky factor and innovation score.
def _innovation_factor(m: int) -> ca.Function:
    S = ca.SX.sym("S", m, m)
    y = ca.SX.sym("innovation", m)

    # the normalized innovation squared is the squared norm of the whitened residual.
    # nis = y.T @ inv(S) @ y
    #     = y.T @ inv(U.T @ U) @ y
    #     = y.T @ inv(U) @ inv(U.T) @ y
    # so U @ sqrt(nis) = y
    # therefore sqrt(nis) = solve(U, y)

    U = ca.chol(S)
    nis = ca.sumsqr(ca.solve(U.T, y))

    return ca.Function(
        f"innovation_factor_{m}d",
        [S, y],
        [U, nis],
    )


## @brief build the calculations shared by the gate and correction.
# @param m measurement dimension.
# @return casadi function that produces the factor, cross covariance, and innovation score.
def _measurement_innovation(m: int) -> ca.Function:
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)
    y = ca.MX.sym("innovation", m)
    H = ca.MX.sym("H", m, ErrorState.DIM)  # measurement jacobian
    R = ca.MX.sym("R", m, m)  # measurement covariance

    P = unpack_covariance(P_upper)
    PHt = P @ H.T

    # reuse the state-measurement cross covariance when computing the kalman gain.

    # S = H @ P @ H.T + R
    S = ca.mac(H, PHt, R)
    U, nis = _innovation_factor(m)(S, y)

    return ca.Function(
        f"measurement_innovation_{m}d",
        [P_upper, y, H, R],
        [U, PHt, nis],
    )


## @brief build a conditional state and covariance correction for a gated measurement.
# @param m measurement dimension.
# @return casadi function that applies the correction on acceptance or returns its input.
def _measurement_switch(m: int) -> ca.Function:
    U_TRIU_PATTERN = ca.Sparsity.upper(m)

    n = ErrorState.DIM
    x = ca.MX.sym("x", State.DIM)
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)
    y = ca.MX.sym("innovation", m)
    H = ca.MX.sym("H", m, n)  # measurement jacobian
    R = ca.MX.sym("R", m, m)  # measurement covariance
    U = ca.MX.sym("U", U_TRIU_PATTERN)  # upper triangular of S
    PHt = ca.MX.sym("PHt", n, m)

    # solve against both triangular factors of the innovation covariance for the gain.
    # Kalman Gain:
    # K = P @ H.T @ inv(S) = PHt @ inv(S)

    # => K @ S = PHt
    # => S.T @ K.T = PHt.T
    # => S @ K.T = PHt.T

    # S = U.T @ U from Cholesky decomposition
    # Let X = K.T
    # Then:
    # U.T @ U @ X = PHt.T
    # Y = U @ X = solve(U.T, PHt.T)
    # So U @ X = Y, and X = solve(U, Y)
    # Therefore K = X.T = solve(U, T).T

    Y = ca.solve(U.T, PHt.T)
    K = ca.solve(U, Y).T

    dx = K @ y
    x_next, G_reset = error_state_injection_model()(x, dx)

    P = unpack_covariance(P_upper)

    # apply the joseph covariance update using measurement-sized factors.
    # Joseph update: P+ = (I - K @ H) @ P- @ (I - K @ H).T + K @ R @ K.T

    # Let A = (I - K @ H)

    neg_K = -K

    # A @ P = (I - K @ H) @ P
    #       = P - K @ H @ P
    #       = P - K @ (P @ H.T).T
    #       = P - K @ PHt.T
    AP = ca.mac(neg_K, PHt.T, P)

    # P+ = AP - AP @ H.T @ K.T + K @ R @ K.T
    P_corrected = ca.mac(AP @ H.T, neg_K.T, AP)
    P_corrected = ca.mac(K @ R, K.T, P_corrected)

    # the reset jacobian differs from identity only in the attitude block.
    att = ErrorState.ATT
    G_att = G_reset[att, att]
    P_corrected[att, :] = G_att @ P_corrected[att, :]
    P_corrected[:, att] = P_corrected[:, att] @ G_att.T
    P_next_upper = ca.project(P_corrected, P_TRIU_PATTERN)

    inputs = [x, P_upper, y, H, R, U, PHt]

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

    # branch before the correction so rejected measurements skip state and covariance math.
    return ca.Function.if_else(
        f"switch_measurement_{m}d",
        accept,
        reject,
    )


## @brief build a measurement update for the given measurement dimension.
# @param measurement_dim number of components in the measurement residual.
# @return casadi function that produces the state, packed covariance, gate result, and score.
def measurement_update(measurement_dim: int) -> ca.Function:
    m = measurement_dim
    x = ca.MX.sym("x", State.DIM)
    P_upper = ca.MX.sym("P_upper", P_TRIU_PATTERN)
    y = ca.MX.sym("innovation", m)
    H = ca.MX.sym("H", m, ErrorState.DIM)
    R = ca.MX.sym("R", m, m)
    nis_threshold = ca.MX.sym("nis_threshold")

    # S = U.T @ U, PHt = P @ H.T
    U, PHt, nis = _measurement_innovation(m)(P_upper, y, H, R)

    # reject nonfinite scores and measurements outside the configured gate.
    accepted = ca.logic_and(
        ca.fabs(nis) < ca.inf,
        nis <= nis_threshold,
    )

    update = _measurement_switch(m)
    x_next, P_next_upper = update(accepted, x, P_upper, y, H, R, U, PHt)

    return ca.Function(
        f"ulysses_eskf_measurement_update_{m}d",
        [x, P_upper, y, H, R, nis_threshold],
        [x_next, P_next_upper, accepted, nis],
        ["x", "P_upper", "innovation", "H", "R", "nis_threshold"],
        ["x_next", "P_next_upper", "accepted", "nis"],
    )
