import dataclasses
import numpy as np
from typing import List
from sim.design import DesignVector
from sim.config import SimConfig

@dataclasses.dataclass
class PayloadMass:
    m: float
    x: float
    z: float

@dataclasses.dataclass
class JointMass:
    m: float
    x: float
    z: float

@dataclasses.dataclass
class DecodedDesign:
    """Physical representation decoded from the optimizer vector with derived geometry."""
    # Wing metrics
    b: float
    cr: float
    ct: float
    S: float
    AR: float
    cbar: float
    iw: float
    xw_ac: float
    zw_ac: float
    
    # Tail metrics
    St: float
    lt: float
    it: float
    xt_ac: float
    zt_ac: float
    
    # Fuselage
    Lf: float
    t: float
    
    # Segmentation & Joints
    Nw: int
    seg_span: float
    Nj: int
    joints: List[JointMass]
    
    # Payloads
    payloads: List[PayloadMass]

def decode_design(dv: DesignVector, config: SimConfig = SimConfig()) -> DecodedDesign:
    """Translates generic optimization vector to derived geometric components."""
    # Wing derivatives
    ct = dv.lambda_ * dv.cr
    S = 0.5 * (dv.cr + ct) * dv.b
    AR = (dv.b**2 / S) if S > 0 else 0.0
    
    # Mean aerodynamic chord for trapezoidal wing
    if dv.lambda_ != 1.0 and dv.cr > 0:
        cbar = (2.0/3.0) * dv.cr * (1.0 + dv.lambda_ + dv.lambda_**2) / (1.0 + dv.lambda_)
    else:
        cbar = dv.cr

    # AC locations (Body Coordinates. Origin (0,0) is wing root LE)
    xw_ac = 0.25 * cbar
    zw_ac = 0.0
    
    # Tail AC location
    xt_ac = -dv.lt
    zt_ac = 0.0
    
    # Payload Mass via Softmax
    u = np.array([dv.u1, dv.u2, dv.u3])
    exp_u = np.exp(u - np.max(u)) # stabilization for softmax
    masses = config.payload_mass_total * exp_u / np.sum(exp_u)
    
    payloads = [
        PayloadMass(float(masses[0]), dv.x1, dv.z1),
        PayloadMass(float(masses[1]), dv.x2, dv.z2),
        PayloadMass(float(masses[2]), dv.x3, dv.z3)
    ]
    
    # Segmentation
    Nw = max(1, int(round(dv.Nw_raw)))
    seg_span = (dv.b / 2.0) / Nw if Nw > 0 else 0.0
    Nj = 2 * (Nw - 1)
    
    # Joint placement logic
    # simple assumption: joints lie on the 0.25 cbar line along the span
    joints = []
    for _ in range(Nj):
        joints.append(JointMass(config.m_per_joint, x=xw_ac, z=zw_ac))
        
    return DecodedDesign(
        b=dv.b, cr=dv.cr, ct=ct, S=S, AR=AR, cbar=cbar, iw=dv.iw,
        xw_ac=xw_ac, zw_ac=zw_ac,
        St=dv.St, lt=dv.lt, it=dv.it, xt_ac=xt_ac, zt_ac=zt_ac,
        Lf=dv.Lf, t=dv.t,
        Nw=Nw, seg_span=seg_span, Nj=Nj, joints=joints,
        payloads=payloads
    )
