import casadi as ca

from .state import ErrorState

P_TRIU_PATTERN = ca.Sparsity.upper(ErrorState.DIM)
P_PACKED_DIM = P_TRIU_PATTERN.nnz()

# Packed source index for each entry of the full matrix in column-major order.
_P_SYMMETRIC_NZ = [
    P_TRIU_PATTERN.get_nz(min(row, col), max(row, col))
    for col in range(ErrorState.DIM)
    for row in range(ErrorState.DIM)
]


def unpack_covariance(P_upper: ca.MX) -> ca.MX:
    return ca.reshape(P_upper.nz[_P_SYMMETRIC_NZ], ErrorState.DIM, ErrorState.DIM)


def accumulate_upper_product(left: ca.MX, right: ca.MX, accumulator: ca.MX) -> ca.MX:
    sparsity = right.sparsity()
    row_indices = sparsity.row()
    column_offsets = sparsity.colind()
    packed_offsets = P_TRIU_PATTERN.colind()

    columns = []
    for col in range(ErrorState.DIM):
        start, stop = column_offsets[col : col + 2]
        packed_start, packed_stop = packed_offsets[col : col + 2]
        left_column = left[: col + 1, row_indices[start:stop]]
        column = accumulator.nz[packed_start:packed_stop]

        # Update only rows with a structural contribution to this column.
        active_rows = sorted(set(left_column.sparsity().row()))
        if active_rows:
            column[active_rows] = ca.mac(
                left_column[active_rows, :], right.nz[start:stop], column[active_rows]
            )
        columns.append(column)

    return ca.sparsity_cast(ca.vertcat(*columns), P_TRIU_PATTERN)
