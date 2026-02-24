import dataclasses
from sim.config import SimConfig
from sim.geometry import DecodedDesign

@dataclasses.dataclass
class MassProps:
    m: float
    x_com: float
    z_com: float
    Iyy: float

def compute_mass_props(design: DecodedDesign, config: SimConfig = SimConfig()) -> MassProps:
    """Computes total mass, Center of Mass, and moment of inertia (Iyy)."""
    # 1) Airframe mass proxies (Wing + Tail + Fuselage)
    # Wing volume proxy
    V_wing = design.S * design.t
    m_wing = V_wing * config.density_eff
    
    # Tail volume proxy
    V_tail = design.St * design.t
    m_tail = V_tail * config.density_eff
    
    # Fuselage volume (simple rod/beam cross section area ~ t^2)
    V_fuse = design.Lf * (design.t ** 2)
    m_fuse = V_fuse * config.density_eff
    
    m_airframe = m_wing + m_tail + m_fuse
    
    # Airframe mass distribution
    x_fuse = 0.0
    z_fuse = 0.0
    
    sum_mx = m_wing * design.xw_ac + m_tail * design.xt_ac + m_fuse * x_fuse
    sum_mz = m_wing * design.zw_ac + m_tail * design.zt_ac + m_fuse * z_fuse
    
    # 2) Payload
    m_payload = 0.0
    for p in design.payloads:
        m_payload += p.m
        sum_mx += p.m * p.x
        sum_mz += p.m * p.z
        
    # 3) Joints
    m_joints = 0.0
    for j in design.joints:
        m_joints += j.m
        sum_mx += j.m * j.x
        sum_mz += j.m * j.z
        
    m_total = m_airframe + m_payload + m_joints
    
    # COM Calculation
    x_com = sum_mx / m_total if m_total > 0 else 0.0
    z_com = sum_mz / m_total if m_total > 0 else 0.0
    
    # 4) Inertia (Iyy) about COM
    Iyy = 0.0
    # Point mass proximations for components offset
    Iyy += m_wing * ((design.xw_ac - x_com)**2 + (design.zw_ac - z_com)**2)
    Iyy += m_tail * ((design.xt_ac - x_com)**2 + (design.zt_ac - z_com)**2)
    Iyy += m_fuse * ((x_fuse - x_com)**2 + (z_fuse - z_com)**2)
    
    # Self-inertia of fuselage (rod of length Lf)
    Iyy += (1.0/12.0) * m_fuse * (design.Lf ** 2)
    
    # Payload items
    for p in design.payloads:
        Iyy += p.m * ((p.x - x_com)**2 + (p.z - z_com)**2)
        
    # Joints
    for j in design.joints:
        Iyy += j.m * ((j.x - x_com)**2 + (j.z - z_com)**2)
        
    return MassProps(m=m_total, x_com=x_com, z_com=z_com, Iyy=Iyy)
