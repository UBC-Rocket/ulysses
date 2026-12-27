import casadi as ca

from .state import ErrorState

## @brief packed covariance layout with the diagonal included in column-major order.
P_TRIU_PATTERN = ca.Sparsity.upper(ErrorState.DIM)

## @brief number of entries in a packed covariance.
P_PACKED_DIM = P_TRIU_PATTERN.nnz()

# map each full-matrix entry to the packed index shared with its transpose.
_P_SYMMETRIC_NZ = [
    P_TRIU_PATTERN.get_nz(min(row, col), max(row, col))
    for col in range(ErrorState.DIM)
    for row in range(ErrorState.DIM)
]


## @brief reconstruct the full symmetric covariance.
# @param P_upper packed upper triangle, including the diagonal.
# @return dense covariance with the off-diagonal entries mirrored.
def unpack_covariance(P_upper: ca.MX) -> ca.MX:
    return ca.reshape(P_upper.nz[_P_SYMMETRIC_NZ], ErrorState.DIM, ErrorState.DIM)


## @brief add the upper triangle of a matrix product to a packed accumulator.
# @param left left factor with one row per error-state component.
# @param right right factor with one column per error-state component.
# @param accumulator packed upper triangle to add the product to.
# @return packed sum of the accumulator and the upper triangle of the product.
def accumulate_upper_product(left: ca.MX, right: ca.MX, accumulator: ca.MX) -> ca.MX:
    sparsity = right.sparsity()
    row_indices = sparsity.row()
    column_offsets = sparsity.colind()
    packed_offsets = P_TRIU_PATTERN.colind()

    # use the nonzero rows of each right column to select the participating left columns.
    columns = []
    for col in range(ErrorState.DIM):
        start, stop = column_offsets[col : col + 2]
        packed_start, packed_stop = packed_offsets[col : col + 2]
        left_column = left[: col + 1, row_indices[start:stop]]
        column = accumulator.nz[packed_start:packed_stop]

        # skip output rows with no structural contribution to this column.
        active_rows = sorted(set(left_column.sparsity().row()))
        if active_rows:
            column[active_rows] = ca.mac(
                left_column[active_rows, :], right.nz[start:stop], column[active_rows]
            )
        columns.append(column)

    return ca.sparsity_cast(ca.vertcat(*columns), P_TRIU_PATTERN)
