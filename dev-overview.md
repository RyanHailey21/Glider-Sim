# 2D Fixed-Wing Glider Simulator + Optimizer (Low-Re, Multi-Part ASA) — Dev Plan

## 0) Goal

Build a deterministic, physics-based **2D rigid-body glider simulator** (x–z plane + pitch) that explores a **parametric design space** and **optimizes maximum flight time** from an initial **nosedive release at 18.8 m**.
Glider is **3D printed (ASA)**, **multi-part allowed**, with **200 g payload split into 3 movable point masses**.

Primary metric: **time until ground impact** (`z <= 0`).
Secondary: feasibility + sanity checks (printability, structure, stability).

---

## 1) Core Modeling Decisions (locked)

### Dynamics

* 2D rigid body: state = `(x, z, theta, vx, vz, omega)`
* Integrator: **RK4**, fixed timestep `dt`
* Forces: gravity + aerodynamic wing/tail forces
* Torques: aerodynamic pitching moment + force-application moment arms

### Design Space

* Continuous geometry parameters (wing, tail, fuselage proxy)
* Payload: 3 point masses (sum = 0.2 kg) with variable locations
* Discrete: **wing segmentation count chosen by optimizer** (`Nw` segments per half-wing)

### Manufacturing

* Not single-piece constrained.
* Each part must fit a given printer envelope (spanwise length limit in 2D).
* Joints modeled simply: **mass per joint + allowable bending moment threshold**.

### Aero (Low Reynolds)

* Use **airfoil polar library**: `CL(alpha, Re), CD(alpha, Re), Cm(alpha, Re)`
* Precompute polars for each candidate airfoil (or single chosen airfoil initially).
* Runtime interpolation in **alpha** and **Re**.
* Explicit stall/post-stall “splice” to keep optimizer deterministic.

---

## 2) Project Structure

```
/sim
  config.{py|hpp}
  design.{py|hpp}
  geometry.{py|hpp}
  massprops.{py|hpp}
  aero_polars/
    <airfoil_id>_ReXXXX_NcritY.json  (or parquet/csv)
  aero.{py|hpp}
  structures.{py|hpp}
  dynamics.{py|hpp}
  evaluate.{py|hpp}
  optimize.{py|hpp}
  logging.{py|hpp}
  tests/
  tools/
    generate_polars.{py|sh}   # XFOIL/XFLR5/QBlade pipeline wrapper
    clean_polars.{py}         # de-spike + stall splice + fit splines
```

---

## 3) Inputs / Config (fixed environment + process)

### Simulation

* `z0 = 18.8 m`
* `theta0 = fixed nose-down` (set once for fairness)
* `v0 = small downward seed` (avoid V=0 aero singularity)
* `rho` (constant or ISA)
* `g`
* `dt`, `t_max`

### Printing & Material (ASA effective parameters)

* Printer part spanwise limit: `Xp` (max segment span length)
* Minimum thickness proxy: `t_min`
* Joint:

  * `m_per_joint`
  * `M_joint_allow` (per segment / mapping)
  * optional global cap `M_spar_allow`
* ASA effective:

  * `density_eff` (maps geometry → mass)
  * `sigma_allow` (if later expanding beyond moment-threshold checks)
  * `safety_factor`

> These are not “design constraints”; they define environment, print process, and feasibility gates.

---

## 4) Design Vector (Optimizer Variables)

### Continuous (keep wide numeric bounds to avoid NaNs)

**Wing**

* span `b`
* root chord `cr`
* taper ratio `lambda` (tip chord = `lambda*cr`)
* wing incidence `iw`

**Tail**

* tail area `St`
* tail arm `lt`
* tail incidence `it`

**Fuselage proxy**

* fuselage length `Lf`
* thickness proxy `t`

**Payload**

* 3 raw weights `u1,u2,u3` → masses via softmax:

  * `mi = 0.2 * exp(ui) / sum(exp(u))`
* 3 positions `(xi, zi)` bounded by *derived* internal volume from `Lf` and `t`

### Discrete

* `Nw` segments per half-wing

  * Optimize as continuous `seg_raw` then map `Nw = 1 + round(seg_raw)` and clamp to `[1..Nw_max]`

---

## 5) Geometry Module (Derived Values)

Given decoded design:

### Wing

* `ct = lambda * cr`
* `S = 0.5*(cr + ct)*b`
* `AR = b^2 / S`
* `cbar` (mean aerodynamic chord for trapezoid)
* wing AC location in body coords: `(xw_ac = 0.25*cbar, zw_ac = 0)`

### Tail

* tail AC location: `(xt_ac = -lt, zt_ac = 0)`

### Segmentation

* segment span length: `seg_span = (b/2)/Nw`
* joint count total: `Nj = 2*(Nw - 1)`
* joint mass distribution (simple): place joint masses at `x = 0.25*cbar`, `z = 0` (body)

Deliverables:

* `DecodedDesign` struct with all derived geometric data and joint placement.

---

## 6) Mass Properties Module

Compute:

* Airframe mass `m_a(d)` from geometry proxies and `density_eff`
* Airframe COM `r_a(d)` and inertia `I_a(d)` from simple plate/beam proxies (v1)
* Add:

  * payload point masses `(xi, zi, mi)`
  * joint masses at joint locations
* Output:

  * total mass `m`
  * COM `(x_com, z_com)`
  * inertia about COM `Iyy`

> v1 is proxy-based but consistent. v2 can swap in voxel/mesh integration without changing other modules.

---

## 7) Aerodynamics (Low-Re)

### Runtime calculations per step

From state:

* `V = sqrt(vx^2 + vz^2)` (clamp to `V_eff`)
* `gamma = atan2(vz, vx)`
* `alpha = theta - gamma`
* `alpha_w = alpha + iw`
* `alpha_t = alpha + it + downwash(alpha_w)` where `downwash = k_eps * alpha_w` (v1)

### Force/Moment from polars

Lookup:

* `Re_w = rho * V_eff * cbar / mu` (mu fixed)
* `CLw, CDw, Cmw = polar_lookup(alpha_w, Re_w)`
* Wing forces: `Lw = q*S*CLw`, `Dw = q*S*CDw`, `Mw_airfoil = q*S*cbar*Cmw`

Tail:

* `Re_t = rho * V_eff * c_tbar / mu` (define a tail chord proxy)
* `CLt, CDt, Cmt = polar_lookup(alpha_t, Re_t)`
* `Lt = q*St*CLt`, `Dt = q*St*CDt` (tail Cm optional v1)

3D corrections:

* Induced drag add-on (optional if polars are 2D):

  * `CDi = CL^2 / (pi * e * AR)`
  * add to wing CD (and/or tail)

### Stall / post-stall behavior (critical)

Polars MUST be deterministic even beyond convergence limits.

* Use computed/measured polar up to trusted alpha range.
* Beyond that, splice in:

  * `CL` capped near `CLmax`, then decays smoothly
  * `CD` grows steeply with |alpha|
  * `Cm` bounded and smooth

Deliverable:

* `polar_lookup(alpha, Re)` function with:

  * alpha interpolation (spline or monotonic cubic)
  * Re interpolation (between bracketing Re tables)
  * stall splice fallback

---

## 8) Structures + Printability Feasibility Gates

### A) Printability gate

Fail if:

* `seg_span > Xp`
* `t < t_min`

### B) Joint/wing bending gate (simple model)

During simulation track wing lift `Lw(t)` and approximate root bending:

* `M_root(t) = |Lw(t)| * (b/4)` (elliptical-ish proxy)

Allowable moment function:

* `M_allow = min(M_spar_allow, M_joint_allow * Nw)` (simple scaling; tune later)

Fail if:

* `max_t M_root(t) > M_allow`

### C) Stability sanity gate (v1)

Static pitch stability check at representative alpha (or small alpha sweep):

* require `dCm_total/dalpha < 0` about expected glide alpha
* or enforce tail volume coefficient above a threshold (derived metric)

Fail if unstable (or apply heavy penalty).

---

## 9) Dynamics Module (2D Rigid Body)

Equations:

* Translational: `a = (F_aero + F_gravity)/m`
* Rotational: `alpha_rot = M_total / Iyy`

Compute total aero moment about COM:

* `M_total = M_airfoil_w + (r_w_ac - r_com) × F_w + (r_t_ac - r_com) × F_t (+ tail airfoil moment if used)`

Integration:

* Fixed-step RK4
* Stop when `z <= 0` or `t >= t_max`
* Divergence safety: if `|V|` or `|omega|` explode, fail.

---

## 10) Evaluation Function (Fitness)

Return:

* For valid designs: `fitness = -flight_time` (minimize)
* For invalid designs: large penalty `1e9`

Evaluation flow:

1. Decode design vector → physical design
2. Printability gate
3. Mass properties computation
4. Sim run:

   * integrate until ground
   * record `t_end`
   * track `M_root_peak`
5. Structural gate using `M_root_peak`
6. Stability gate (if not already)
7. Return objective

---

## 11) Optimizer

* Start with **CMA-ES** (good for non-smooth stall regions)
* Population size: 16–64 depending on runtime
* Parallelize evaluations (each candidate independent)
* Mixed discrete (Nw) handled via rounding mapping.

Outputs per generation:

* best fitness/time
* best decoded design parameters
* feasibility reasons stats (how many failed where)

---

## 12) Low-Re Polar Pipeline (Dev Tooling)

### A) Generate polars (offline, batch)

For each airfoil:

* Choose Re grid across expected envelope (log spacing recommended)
* Choose alpha sweep dense near stall (e.g., -10°..+20° with fine steps)
* Run viscous analysis (XFOIL/XFLR5/QBlade)
* Store raw results with flags for non-convergence

### B) Clean and fit

* Remove spikes / nonconverged points
* Identify usable alpha range
* Apply stall/post-stall splice
* Fit interpolation splines for CL/CD/Cm vs alpha for each Re
* Save in runtime-friendly format (JSON, parquet, etc.)

### C) Runtime lookup

`polar_lookup(alpha, Re)`:

1. Find bracketing Re tables (Re_i, Re_{i+1})
2. Interpolate within each table by alpha
3. Interpolate between Re_i and Re_{i+1}
4. If alpha outside trusted range → use splice model

Acceptance criteria for polars:

* No NaNs in runtime lookup
* CL/CD/Cm continuous in alpha and Re
* Post-stall yields increasing drag and bounded moment

---

## 13) Logging + Debug Outputs (Required)

Per simulation (for best candidates and/or debug sampling):

* time series: `z(t), V(t), alpha(t), theta(t), CLw(t), CDw(t), Lw(t), M_root(t)`
* summary:

  * flight time
  * max dynamic pressure `q_max`
  * M_root_peak and M_allow
  * feasibility status + failure reason

Also provide a “single-run replay” mode for a specific design vector.

---

## 14) Test Plan (Minimum)

### Unit tests

* Decode/encode stable; payload masses sum to 0.2 kg
* Polar lookup returns finite values across alpha/Re grid
* Massprops COM and inertia behave with simple known configurations
* RK4 integration stable on trivial cases (zero aero → ballistic)

### Integration tests

* Known stable glider baseline yields finite glide time
* Increasing drag reduces flight time (sanity)
* Moving payload forward increases stability (expected pitch behavior direction)
* Larger span increases bending moment and triggers structural gate (prevents unbounded)

---

## 15) Milestones

### Milestone 1: Deterministic Sim Core

* Geometry, massprops (proxy), aero (placeholder + induced drag), dynamics, evaluation
* No optimizer yet; run single design and log traces

### Milestone 2: Feasibility + Segmentation

* Printability gate and joint/bending gate
* Discrete Nw mapping + joint mass injection

### Milestone 3: Low-Re Polars Integrated

* Offline polar generation scripts + runtime lookup + stall splice
* Replace placeholder aero with polar-based CL/CD/Cm

### Milestone 4: Optimization

* CMA-ES integration + parallel eval
* Output best design + replay plots/logs

### Milestone 5: Calibration Loop (Optional but recommended)

* Compare a few printed prototypes vs sim ranking
* Tune: joint mass, allowable moments, density_eff, and (optionally) Ncrit selection

---

## 16) Acceptance Criteria

A build is “good” when:

* Optimizer consistently improves best flight time over generations
* Best candidates remain feasible under printability/structure gates
* Results are deterministic with fixed seed/config
* Low-Re polar lookup never causes numerical instability
* Logs show physically plausible behavior (dive → pullout → glide → impact)
