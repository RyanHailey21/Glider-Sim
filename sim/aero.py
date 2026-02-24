import numpy as np
from sim.config import SimConfig

def polar_lookup(alpha: float, Re: float) -> tuple[float, float, float]:
    """
    Placeholder aerodynamic polar lookup for Milestone 1.
    Calculates 2D airfoil CL, CD, Cm given angle of attack (rad) and Reynolds number.
    Uses simple linear aerodynamics, splicing into a post-stall model at high alpha.
    """
    # Simple thin airfoil theory: CL = 2*pi*alpha
    # Stall happens roughly around 12 degrees (0.21 radians)
    alpha_stall = 0.21
    CL_max = 2 * np.pi * alpha_stall
    
    # Stall model:
    if abs(alpha) <= alpha_stall:
        CL = 2 * np.pi * alpha
        CD = 0.02 + 0.05 * CL**2
        Cm = -0.05
    else:
        # Post-stall splice (flat plate like approximation)
        sign = np.sign(alpha)
        # smooth drop off or flat plate drag crossover
        CL_flat = 2 * np.sin(alpha) * np.cos(alpha)
        CL = sign * CL_max * np.exp(-10*(abs(alpha) - alpha_stall)) + CL_flat
        # Drag spikes significantly post stall
        CD = 0.02 + 2.0 * np.sin(alpha)**2
        Cm = -0.1 * sign # Center of pressure shifts backward
        
    return float(CL), float(CD), float(Cm)
