import numpy as np
from sim.config import SimConfig
from sim.geometry import DecodedDesign

def is_printable(design: DecodedDesign, config: SimConfig = SimConfig()) -> bool:
    """Checks basic physical manufacturing constraints."""
    if design.seg_span > config.Xp:
        return False
    if design.t < config.t_min:
        return False
    return True

def evaluate_structures(M_root_peak: float, design: DecodedDesign, config: SimConfig = SimConfig()) -> bool:
    """Evaluates whether the peak root bending moment exceeds allowable limits."""
    # Simple linear scaling proxy for allowable moment based on joints
    M_allow = min(config.M_spar_allow, config.M_joint_allow * design.Nw)
    return M_root_peak <= M_allow
