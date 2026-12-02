# PD vs. PFL in Genetic-Algorithm Gait Optimization — Reproducibility Package

Companion repository of the paper

> O. Polo, E. López, D. A. Mercado-Ravell, A. Sánchez,
> "An Analysis and Comparison of Control Performance in Humanoid Biped Locomotion,"
> *IC2AI 2027* (submitted). Corresponding author: arturo.sanchez@cinvestav.mx

Repository: https://github.com/elsuxhi/IC2AI2027_pdvspfl

It contains everything needed to (1) re-run any of the 200 GA searches analyzed in the paper,
(2) replay the best gait of each search, and (3) recompute every number and figure from the
stored results.

> Items marked `TODO` are still being completed by the authors.

---

## 1. Contents

```
.
├── README.md
├── searches_200.csv          # one row per analyzed search: seed, budget, workers, outcome, best gene vector
├── model/                    # Simscape Multibody model (.slx) and CAD geometry          TODO: copy
├── scripts/                  # simulation + GA pipeline (sim_*.m)                         TODO: copy
├── cluster/                  # SLURM wrappers that pass explicit seeds                    TODO: copy
├── analysis/                 # measures.csv, claims_check.csv; analysis code pd_pfl_*.m       TODO: copy
└── data/                     # one folder per search: results.mat, final .mat, SLURM log  TODO: upload (Zenodo)
```

`searches_200.csv` columns:

| Column | Meaning |
|---|---|
| `controller` | `PD` or `PFL` |
| `job_id` | SLURM job ID (= folder name in `data/`) |
| `rng_seed` | explicit seed passed to `rng()` at the start of the GA |
| `generation_cap` | maximum generations allowed (60 or 100) |
| `generations_run` | generation at which the search stopped (stagnation) |
| `cores_requested` | cores requested from SLURM |
| `pool_min`, `pool_max` | smallest / largest parallel pool actually used (pool restarts may shrink it) |
| `reward` | reward of the best gait (= −f(x) of the GA) |
| `duration_s`, `distance_m`, `walked_20s` | outcome of the final 20 s replay |
| `x1`…`x13` | best gene vector: hip, knee, ankle waypoints (x1–x12, normalized to [−1, 1]) and gait period T in s (x13) |

All 200 rows were cross-checked: seed in the SLURM log = seed in the results table, generations
in the log = table, and `x13` = `results.data.meta.gaitPeriod` (max. difference 5e−7 s).

---

## 2. Software and hardware

| Item | Version / value |
|---|---|
| MATLAB | R2025b **Update 3** (cluster); replay was also checked on R2025b Update 5 (desktop) |
| Toolboxes | Simulink, Simscape, Simscape Multibody, Global Optimization, Parallel Computing |
| Cluster | CIMAT Supercomputing Laboratory, partition C0, **c-0 nodes only** (`--exclude=c-2-[1-15]`) |
| Node | 2 × Intel Xeon Silver 4314 (Ice Lake-SP, AVX-512), 32 cores, 125 GiB usable, Ubuntu 22.04.5 |
| Post-processing | Python 3 with `scipy`, `h5py`, `pandas`, `matplotlib` (or the MATLAB scripts in `analysis/`) |

Headless MATLAB on the cluster requires:

```bash
export QT_QPA_PLATFORM=offscreen
unset DISPLAY XAUTHORITY
```

### Determinism

* On the same processor family, a rollout is **bit-exact**: the same gene vector gives the same
  reward on any worker and on the client.
* On a different processor (different BLAS vector paths), integrated quantities (distance, work,
  CoT) change by ≈0.1 %, and discrete events can shift by one heel strike (one penalty term
  changed by 3.7 % in a test). To reproduce the stored numbers exactly, use a Xeon Silver 4314
  (Ice Lake-SP) node.
* The GA itself is deterministic given the seed. **TODO:** confirm that the segmented GA
  (pool restart every 10 generations) also restores the RNG state between segments; if not,
  only unsegmented searches are bit-exact.

---

## 3. Re-running a search

```bash
# TODO: replace with the exact wrapper / sim_runHeadless signature used on the cluster
matlab -batch "sim_runHeadless('controller','PFL', 'rngSeed',488778465, ...
               'generations',100, 'population',50, 'workers',25, 'torqueMode','realistic')"
```

Take `controller`, `rng_seed` and `generation_cap` from `searches_200.csv`.
Each search writes `results.mat` (HDF5, v7.3) plus the final `.mat` with `bestX`.

**Integrity checks** applied to every search (mismatches indicate a filename collision):

1. the seed printed in the log equals `results.rngSeed`;
2. `bestX(13)` equals `results.data.meta.gaitPeriod`;
3. `results.data.controlSignal` equals the waypoints decoded from `bestX`.

## 4. Replaying a stored gait

Use `sim_Main` (desktop) or `sim_runFinalSimulation` with the `bestX` of a search.
The Model Workspace of the `.slx` decodes the waypoints **only when the model loads**;
the replay script therefore calls

```matlab
hws = get_param(mdl,'ModelWorkspace'); hws.reload();
```

before `sim()` and checks that the model's `gaitPeriod` equals `x(13)`. Without the reload,
a second replay in the same MATLAB session silently simulates the previous vector
(signature: fall at ≈2.5 s with fitness ≈ −24).

---

## 5. Model, controller and optimization parameters

### Robot and simulation

| Parameter | Value |
|---|---|
| Model | extension of the Simscape Multibody *Humanoid Walker* example; 14 CAD solids, densities 990 kg/m³ (lower body) and 1900 kg/m³ (upper body) |
| Mass / height | 42.496 kg / 1.54 m; leg length L₁+L₂+L₃ = 0.809 m |
| Actuated DoF | hip, knee, ankle per leg (sagittal); arms passive |
| Trunk | not actuated; linked to the world by a 6-component bushing with damping c_w = 3 N·s/m on the vertical and rotational components |
| Contact | 6 spheres per foot; k = 1e5 N/m, c = 1e5 N·s/m, μs = 1.0, μk = 0.9, radius 0.01 m, transition width 1e−3 m, critical velocity 1e−3 m/s |
| Control period / logging | 1 ms / 40 Hz (Ts = 0.025 s) |
| Rollout | 20 s, initial pose hip −30°, knee +30°, ankle −10° (both legs) |
| Solver | see *Solver configuration* below |

### Solver configuration

The `.slx` files store four configuration sets; the **active one is `Configuration3`**
(`configSet3`, `Active="true"` in `configSetInfo.xml`). `configSet0` (`ode45`) is the one shown
first when the model is opened, but it is **not** used. The PD and PFL models have identical
solver settings.

| Setting | Value |
|---|---|
| Solver | `daessc` (variable step, for Simscape DAEs) |
| Relative / absolute tolerance | 1e−3 / 1e−3 |
| Maximum order | 5 |
| Initial / max / min step | auto |
| Stop time | `params.simulation.Tf` = 20 s |
| Solver reset method | Fast |
| Jacobian | auto (`SolverJacobianMethodControl`) |
| Extrapolation order / Newton iterations | 4 / 1 |
| Algebraic loop solver | TrustRegion |
| Zero-crossing detection | Nonadaptive, `UseLocalSettings`, max. 1000 consecutive crossings, relative step tolerance 10·128·eps |
| Min-step diagnostics (scalar GA runs) | `MinStepSizeMsg = warning`, `MaxConsecutiveMinStep = 1` (model defaults) |
| Simulation mode | normal (no accelerator) |
| Logging (scalar GA branch) | `SignalLogging` off during the search (only `yout`, the scalar reward); the final replay logs signals at 40 Hz |

The NSGA-II branch of the platform (not used in this paper) overrides `MinStepSizeMsg = error`
and `MaxConsecutiveMinStep = 20`.

### Reference generator (13 genes)

* Four waypoints per joint at 0, 25, 50 and 75 % of the period, **held constant** between them
  (zero-order hold, no interpolation); the left leg repeats the right-leg pattern with a delay of T/2.
* Affine decoding θ = u·(θmax−θmin)/2 + (θmax+θmin)/2:

| Joint | Range | Decoding (deg) |
|---|---|---|
| Hip | −90° to +30° | θ = 60u − 30 |
| Knee | +5° to +90° | θ = 42.5u + 47.5 |
| Ankle | −20° to +20° | θ = 20u |

* x13 = T ∈ [0.5, 2.0] s. All 200 searches use the corrected waypoint triggers (verified: the
  11 gaits with T < 0.75 s show four holds of T/4).

### Joint controllers

| | Law |
|---|---|
| PD | τ = sat( K(θ_ref − θ) − B·θ̇ ), K = 80 N·m/rad, B = 1 N·m·s/rad (derivative on the measured velocity) |
| PFL | same + C_L(θ, θ̇)θ̇ + G_L(θ) of a fixed-base three-link leg model (no inertia term, no base coupling, no contact compensation) |

Internal leg model of the compensation (hard-coded in the MATLAB Function blocks):

| Link | m (kg) | L (m) | l_c (m) | I_c (10⁻³ kg·m²) |
|---|---|---|---|---|
| Thigh | 2.7698 | 0.36449 | 0.21969 | 78.69 |
| Shank | 2.4675 | 0.36449 | 0.18308 | 70.81 |
| Foot | 1.9899 | 0.08001 | 0.05970 | 24.26 |

**Torque saturation actually applied:** ±70 N·m (hip), ±50 N·m (knee), ±50 N·m (ankle).
The nominal limits are asymmetric (hip 70/55, knee 100/50, ankle 50/18 N·m, after Harbo et al. 2012),
but the joint block applies the positive-direction value symmetrically; all 199 walking gaits
reach exactly ±70 / ±50 N·m.

### Reward (scalar GA)

J(x) = Σ_t [ w₁ v_y + w₂ Δt − w₃ p − w₄ Δz² − w₅ Δx² ], w = (1, 1, 5e−4, 25, 5), Δt = 0.025 s

* v_y forward torso velocity; Δz vertical torso displacement from the nominal height; Δx lateral
  torso position (verified: verticalPenalty = −25 Δz², lateralPenalty = −5 Δx², R² = 1).
* p = Σ τ_j ω_j is the **signed** net joint power: absorbed power lowers the penalty.
* The five terms are stored separately in `results.data.rewards`.
* Early termination: torso drop > 0.5 m, lateral drift > 1 m, rotation > 30° about any axis,
  or forward progress < 0.5 m in 2 s.

### Genetic algorithm (MATLAB `ga`)

| Option | Value |
|---|---|
| Population | 50 |
| Creation / selection / crossover / mutation | uniform / stochastic uniform / scattered / adaptive feasible |
| Bounds | x1–x12 ∈ [−1, 1], x13 ∈ [0.5, 2.0] s |
| Stopping | 10 generations without improvement (stall), or generation cap (60 or 100) |
| Segmentation | 10-generation segments with parallel-pool restart; population and scores carried over; stall counted across segments |
| FunctionTolerance | MATLAB default |
| Seeds | explicit, passed from the SLURM wrapper (see `searches_200.csv`) |

---

## 6. Searches analyzed

* 100 searches per controller, **all ended by stagnation**: 92 PD and 100 PFL with a 100-generation
  cap, plus 8 PD with a 60-generation cap. **TODO:** list the 4 PD searches that ran as a single
  unsegmented GA call.
* One PFL gait (job 211538) falls at 16 s: it enters the reward and search statistics only; the
  gait measures use 100 PD + 99 PFL walking gaits.

## 7. Measures (as used in the paper)

| Measure | Definition |
|---|---|
| Tracking RMSE | RMS of (controlSignal − θ) over 20 s, per joint and mean of six joints |
| Accumulated torque | ∫\|τ_j\| dt per joint |
| Positive / negative work | ∫ of the positive / negative parts of τ_j ω_j, summed over joints |
| CoT | W⁺/(m g d) |
| CoM variability | SD of CoM height and lateral position, t ≥ 5 s |
| Poincaré statistics | joint state at the first right heel strike of each reference cycle, t ≥ 5 s; per-gait SD of angle and velocity; one-SD ellipse |
| Tracking delay | lag maximizing the angle–reference cross-correlation; delay-removed RMSE after that shift |
| Swing ratio | SD of executed angle / SD of reference |
| Time at torque limit | share of samples with \|τ\| ≥ 0.98 × the saturation actually applied (±70 / ±50 / ±50 N·m), t ≥ 5 s, mean of right and left |
| Top decile | reward > 90th percentile of the 200 searches (= 1208) |
| Expected best of k | exact expectation of the maximum of k searches drawn without replacement from the 100 of a controller |
| Cycle-to-cycle dispersion | reference cycles between upward crossings of the right-hip reference through its median (crossings closer than 0.4 × median period discarded); six joint-angle curves per cycle resampled at 101 phase points; SD across cycles starting at t ≥ 5 s at each phase point and joint, RMS over joints, mean over phase (rad, no normalization) |
| Settling onto a cycle | whole trial; difference(i) = RMS over phase and joints of C(i+K) − C(i), K = smallest K ≤ 4 with d_K < 0.1 rad (else 1); settled at the start of the cycle after the last difference ≥ ε = 0.05 rad; never settled = 25 s in the 55-measure table |
| Lateral / CoP margins | Hof's extrapolated CoM x + ẋ/ω₀ with ω₀ = √(g/L_eff), L_eff = median CoP→CoM distance over stance samples; support polygon = convex hull of active contacts. Both margins: **median** over the finite samples with t ≥ 5 s |
| Torque rate | RMS of dτ_j/dt (sample difference / median dt), t ≥ 5 s, mean of right and left |
| Peak joint speed / range of motion | 95th percentile of \|θ̇_j\|; 97.5th − 2.5th percentile of θ_j (t ≥ 5 s), mean of right and left |
| CoM lateral SD | SD of the lateral CoM position after removing its linear trend (t ≥ 5 s) |
| Full list of the 55 measures | `analysis/measures.csv`: code name, group, joint, unit, window, definition, better direction, medians, Cliff's δ, Mann–Whitney p, BH q over the 55, significance and favored controller, as output by the analysis code (38 significant: 23 favor PFL, 4 favor PD, 11 descriptive). Rows with `status = definition pending` still need their definition copied from the analysis code. Claim-by-claim check against an independent recomputation: `analysis/claims_check.csv`. **Note:** the analysis code computes the time at the torque limit with the nominal asymmetric limits; with the limits actually applied (symmetric, §5) the hip values are 30.9 % (PFL) vs 23.6 % (PD), as reported in the paper; both versions are significant in the same direction. |

Statistics: Mann–Whitney U; Cliff's δ = mean of sign(PFL_i − PD_j) with 95 % percentile bootstrap
intervals, resampling each controller separately (2000 resamples, seed 1, for the main table;
500 resamples, seed 21, for the 55 measures); Holm over six tests (reward of all searches,
mean tracking RMSE, total accumulated torque, CoT, positive and negative work); Benjamini–Hochberg
over the 55 measures together and separately within each figure; Fisher's exact test for the
share of settled gaits (p = 4.0e−10) and a binomial GLM `settled ~ isPFL + speed_c` (speed minus
the pooled median) for the speed-adjusted odds ratio (6.74).

## 8. Structure of `results.mat`

HDF5 (v7.3), variable `results`:

* `results.data` — time, com, torso (incl. `dz`, `x`, `vy`), joints (θ, θ̇), torque, contact,
  controlSignal (reference actually tracked), rewards (five terms), meta (gaitPeriod, ...)
* `results.metrics` — CoP, CoT, GRF, gait events, stride, symmetry, stability, poincare,
  periodicOrbit, orbitalEnergy, power, energy, loading, distance, speed
* `results.rngSeed` — seed of the search

## 9. Known modelling caveats

* The trunk–world damping c_w = 3 N·s/m is artificial dissipation inherited from the reference
  model; it acts on both controllers alike.
* Torque saturation is symmetric (see §5), so knee extension is limited to 50 N·m.
* The power penalty uses signed power (rewards absorption).
* Gait events are detected at 40 Hz (0.025 s resolution).
* Contact normal forces are cleaned before any metric: 3-sample median filter, then a 4th-order
  zero-phase Butterworth (`filtfilt`) at 0.5 × Nyquist (10 Hz); raw peaks are kept for auditing.
* Numerical floors (not physical criteria): minimum forward speed 0.01 m/s, minimum net distance
  0.10 m, minimum effective pendulum length 0.05 m.

## 10. Citation and license

**TODO:** BibTeX of the paper, Zenodo DOI, and license (e.g., MIT for code, CC-BY 4.0 for data).

## Acknowledgment

Work carried out in collaboration with the Centro de Investigación en Matemáticas (CIMAT), whose
Supercomputing Laboratory provided the computing resources.
