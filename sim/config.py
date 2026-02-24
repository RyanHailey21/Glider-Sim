import dataclasses

@dataclasses.dataclass(frozen=True)
class SimConfig:
    # Environment
    g: float = 9.81  # m/s^2
    rho: float = 1.225  # kg/m^3 (sea level standard)
    mu: float = 1.81e-5 # kg/(m*s) (dynamic viscosity)
    
    # Initial Conditions
    z0: float = 18.8  # m
    theta0: float = -0.5  # rad (nosedive)
    v0: float = 1.0  # m/s (downward speed, avoiding V=0 aero singularity)
    
    # Simulation
    dt: float = 0.01  # s
    t_max: float = 60.0  # s
    
    # Material / Manufacturing (ASA)
    payload_mass_total: float = 0.200  # kg
    Xp: float = 0.250  # m (printer envelope spanwise limit per part)
    t_min: float = 0.002  # m (min thickness proxy)
    
    # Joints
    m_per_joint: float = 0.005  # kg
    M_joint_allow: float = 2.0  # N*m (per segment joint threshold)
    M_spar_allow: float = 10.0  # N*m (global root bending limit)
    
    # ASA Proxies
    density_eff: float = 1070.0  # kg/m^3 (ASA material density)
