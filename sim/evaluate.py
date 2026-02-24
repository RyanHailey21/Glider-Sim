import numpy as np
from sim.config import SimConfig
from sim.design import DesignVector
from sim.geometry import decode_design
from sim.massprops import compute_mass_props
from sim.dynamics import rk4_step
from sim.structures import is_printable, evaluate_structures
from typing import Tuple, Dict

def evaluate_glider(dv: DesignVector, config: SimConfig = SimConfig(), track_history: bool = False) -> Tuple[float, Dict]:
    """
    Simulates a glider given a design vector.
    Returns:
        fitness: negative flight time (minimization), or positive penalty.
        info: Dictionary of debug info, optionally containing 'history'
    """
    # 1. Decode generic variables into geometry
    design = decode_design(dv, config)
    
    # 2. Printability gate
    if not is_printable(design, config):
        return 1e9, {"status": "unprintable", "time": 0.0}
        
    # 3. Mass properties computation
    mass = compute_mass_props(design, config)
    if mass.m <= 0 or mass.Iyy <= 0:
        return 1e9, {"status": "invalid_mass", "time": 0.0}
        
    # 4. Simulation Integration Loop
    # State: [x, z, theta, vx, vz, omega]
    state = np.array([0.0, config.z0, config.theta0, 0.0, -config.v0, 0.0])
    
    t = 0.0
    dt = config.dt
    M_root_peak = 0.0
    
    history_x = []
    history_z = []
    history_theta = []
    history_t = []
    
    if track_history:
        history_x.append(state[0])
        history_z.append(state[1])
        history_theta.append(state[2])
        history_t.append(t)
    
    while state[1] > 0 and t < config.t_max:
        # One RK4 step
        state, Lw = rk4_step(state, dt, design, mass, config)
        t += dt
        
        # Approximate peak root bending moment on the wing
        M_root = abs(Lw) * (design.b / 4.0)
        if M_root > M_root_peak:
            M_root_peak = M_root
            
        # Divergence safety
        V_eff = np.sqrt(state[3]**2 + state[4]**2)
        if V_eff > 150.0 or abs(state[5]) > 200.0:
            return 1e9, {"status": "diverged", "time": t}
            
            
        if track_history:
            history_x.append(state[0])
            history_z.append(state[1])
            history_theta.append(state[2])
            history_t.append(t)
            
    # 5. Structural integrity gate
    info = {"time": t, "M_root_peak": M_root_peak}
    if track_history:
        info["history"] = {
            "x": history_x, "z": history_z, 
            "theta": history_theta, "t": history_t
        }
    
    if not evaluate_structures(M_root_peak, design, config):
        info["status"] = "structural_fail"
        return 1e9, info
        
    # Returns negative t for CMA-ES minimizing
    info["status"] = "ok"
    return -t, info
