import casadi as ca

ANGLE_EPS = 1e-4


## @brief normalize a quaternion to unit length.
# @param q nonzero quaternion in scalar-first order.
# @return quaternion divided by its norm.
def quatnormalize(q: ca.SX) -> ca.SX:
    assert q.shape == (4, 1)

    return q / ca.sqrt(ca.sumsqr(q))


## @brief conjugate a quaternion.
# @param q quaternion in scalar-first order.
# @return conjugate, which gives the inverse rotation for a unit quaternion.
def quatconj(q: ca.SX) -> ca.SX:
    assert q.shape == (4, 1)

    return ca.vertcat(q[0], -q[1:4])


## @brief compose rotations with the hamilton product.
# @param q1 left quaternion in scalar-first order.
# @param q2 right quaternion in scalar-first order.
# @return product that applies the right rotation first for unit operands.
def quatmul(q1: ca.SX, q2: ca.SX) -> ca.SX:
    assert q1.shape == (4, 1)
    assert q2.shape == (4, 1)

    s1, v1 = q1[0], q1[1:4]
    s2, v2 = q2[0], q2[1:4]

    return ca.vertcat(
        s1 * s2 - ca.dot(v1, v2),
        s1 * v2 + s2 * v1 + ca.cross(v1, v2),
    )


## @brief convert a unit quaternion to its rotation matrix.
# @param q unit quaternion in scalar-first order.
# @return matrix that applies the same rotation as the quaternion.
def quat2rot(q: ca.SX) -> ca.SX:
    assert q.shape == (4, 1)

    w, x, y, z = ca.vertsplit(q)

    return ca.vertcat(
        ca.horzcat(1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
        ca.horzcat(2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
        ca.horzcat(2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
    )
