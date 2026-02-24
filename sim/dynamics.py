import numpy as np
from typing import Tuple
from sim.config import SimConfig
from sim.geometry import DecodedDesign
from sim.massprops import MassProps
from sim.aero import polar_lookup

def dynamics_deriv(t: float, state: np.ndarray, design: DecodedDesign, mass: MassProps, config: SimConfig) -> Tuple[np.ndarray, float]:
    """Derivative function for glider state (x, z, theta, vx, vz, omega)."""
    x, z, theta, vx, vz, omega = state
    
    # Kinematics
    dx = vx
    dz = vz
    dtheta = omega
    
    V_eff = np.sqrt(vx**2 + vz**2)
    if V_eff < 0.1: 
        V_eff = 0.1 # Avoid singularity at V=0
        
    gamma = np.arctan2(vz, vx)
    alpha = theta - gamma
    
    # Wing aero
    alpha_w = alpha + design.iw
    # downwash proxy: k_eps * alpha_w
    k_eps = 0.3
    downwash = k_eps * alpha_w
    alpha_t = alpha + design.it - downwash
    
    # Reynolds numbers
    Re_w = config.rho * V_eff * design.cbar / config.mu if config.mu > 0 else 1e5
    CLw, CDw, Cmw = polar_lookup(alpha_w, Re_w)
    
    # simple tail proxy chord ~ 0.5 cbar for Re calculation
    Re_t = config.rho * V_eff * (0.5 * design.cbar) / config.mu if config.mu > 0 else 1e5
    CLt, CDt, Cmt = polar_lookup(alpha_t, Re_t)
    
    # 3D drag corrections (induced drag)
    if design.AR > 0:
        CDi_w = CLw**2 / (np.pi * 0.8 * design.AR)
        CDw += CDi_w
    
    q = 0.5 * config.rho * V_eff**2
    
    # Forces in wind frame (Lift perpendicular to V, Drag parallel/opposite to V)
    Lw = q * design.S * CLw
    Dw = q * design.S * CDw
    Mw_airfoil = q * design.S * design.cbar * Cmw
    
    Lt = q * design.St * CLt
    Dt = q * design.St * CDt
    Mt_airfoil = q * design.St * (0.5 * design.cbar) * Cmt
    
    # Transform to world frame forces
    Fx_w = -Dw * np.cos(gamma) - Lw * np.sin(gamma)
    Fz_w = -Dw * np.sin(gamma) + Lw * np.cos(gamma)
    
    Fx_t = -Dt * np.cos(gamma) - Lt * np.sin(gamma)
    Fz_t = -Dt * np.sin(gamma) + Lt * np.cos(gamma)
    
    Fx_aero = Fx_w + Fx_t
    Fz_aero = Fz_w + Fz_t
    
    # Accelerations
    dvx = Fx_aero / mass.m
    dvz = (Fz_aero / mass.m) - config.g
    
    # Pitching moments about COM
    # Transform body lever arm vectors to world frame to calculate moments
    cw = np.cos(theta)
    sw = np.sin(theta)
    
    # Convert body vector to world vector
    def body_to_world(bx, bz):
        wx = bx * cw - bz * sw
        wz = bx * sw + bz * cw
        return wx, wz
        
    rx_w, rz_w = body_to_world(design.xw_ac - mass.x_com, design.zw_ac - mass.z_com)
    rx_t, rz_t = body_to_world(design.xt_ac - mass.x_com, design.zt_ac - mass.z_com)
    
    # 2D cross product: r x F = rx*Fz - rz*Fx
    M_w_force = rx_w * Fz_w - rz_w * Fx_w
    M_t_force = rx_t * Fz_t - rz_t * Fx_t
    
    M_total = Mw_airfoil + Mt_airfoil + M_w_force + M_t_force
    
    domega = M_total / mass.Iyy if mass.Iyy > 0 else 0.0
    
    return np.array([dx, dz, dtheta, dvx, dvz, domega]), Lw

def rk4_step(state: np.ndarray, dt: float, design: DecodedDesign, mass: MassProps, config: SimConfig) -> Tuple[np.ndarray, float]:
    """Performs one RK4 integration step."""
    k1, Lw1 = dynamics_deriv(0, state, design, mass, config)
    k2, _ = dynamics_deriv(0, state + 0.5 * dt * k1, design, mass, config)
    k3, _ = dynamics_deriv(0, state + 0.5 * dt * k2, design, mass, config)
    k4, _ = dynamics_deriv(0, state + dt * k3, design, mass, config)
    
    next_state = state + (dt / 6.0) * (k1 + 2*k2 + 2*k3 + k4)
    return next_state, Lw1
