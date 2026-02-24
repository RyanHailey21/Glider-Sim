import dataclasses
from typing import List

@dataclasses.dataclass
class DesignVector:
    """Raw continuous and discrete optimizer parameters (inputs from CMA-ES)."""
    # Wing
    b: float     # span
    cr: float    # root chord
    lambda_: float  # taper ratio (tip chord = lambda_ * cr)
    iw: float    # wing incidence
    
    # Tail
    St: float    # tail area
    lt: float    # tail arm length (positive value, placed behind wing)
    it: float    # tail incidence
    
    # Fuselage 
    Lf: float    # length
    t: float     # thickness proxy
    
    # Payload (3 point mass weights for softmax)
    u1: float
    u2: float
    u3: float
    # Payload positions
    x1: float; z1: float
    x2: float; z2: float
    x3: float; z3: float
    
    # Discrete
    Nw_raw: float # segments per half wing (continuous proxy to be rounded, e.g. 1.0 -> 1)
