import casadi as ca

from .state import ErrorState

P_TRIU_PATTERN = ca.Sparsity.upper(ErrorState.DIM)
P_PACKED_DIM = P_TRIU_PATTERN.nnz()
