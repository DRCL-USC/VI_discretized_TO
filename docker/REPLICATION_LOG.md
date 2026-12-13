---
venue: ICRA
year: 2025
repo: DRCL-USC__VI_discretized_TO
url: https://github.com/DRCL-USC/VI_discretized_TO
commit: ebb998b
paper: High Accuracy Aerial Maneuvers on Legged Robots using Variational Integrator Discretized Trajectory Optimization
languages: MATLAB (C/C++ only in the bundled CasADi binaries)
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/prepare_main.py, docker/octave/genDynamics.m, docker/octave/vito_write_function.m, docker/octave/vito_run.m, docker/octave/vito_demo.m, docker/octave/vito_gen.m, docker/octave/round.m
base_image: debian:bookworm
gpu_required: "no"
data: none
demo: "GNU Octave port of the upstream TO scripts (CasADi 3.6.7 + IPOPT): single/double pendulum and cart-pendulum swing-up solved with Euler and VI and replayed open loop on the continuous dynamics, then the paper's 2D A1 triple backflip off a 3 m platform with VI"
run_command: docker build -t osrr/drcl-usc__vi_discretized_to:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/drcl-usc__vi_discretized_to:demo
result: partial
result_detail: "A1 triple backflip VI TO solved (IPOPT optimal, 128 iterations, 187 s; dx=-1.5 m, dz=-3.0 m, -3.000 turns); VI open-loop replay error lower than Euler on 3/3 contact-free examples (28x, 16x, 1.1x); Simulink validation not run (MATLAB-only), 3_CartPole VI does not converge, acrobat/Hector examples not tried"
fixes: Octave/SymPy port of genDynamics (char strings, own matlabFunction writer, closed-form VI_JointTermCon); generated functions use vertcat/horzcat (Octave [a,b;c,d] fails with CasADi MX) and a cached casadi.Function for MX inputs; Main scripts converted headless (strip MATLAB-desktop path setup and plot/Simulink tail, string == to strcmp); round(x,n) shim; CasADi Octave 3.6.7 build instead of bundled MATLAB mex; quadruped dynamics pre-generated at build time
image_size: 1.13 GB
build_minutes: 15
work_minutes: 150
date: "2026-12-13"
---

## Summary

The repository is pure MATLAB. It uses the Symbolic Math Toolbox to generate Lagrangian dynamics from a tree description of the robot, CasADi `Opti` with IPOPT for the trajectory optimisation (TO), and Simscape/Simulink models to replay the result. The paper's contribution is to discretise the dynamics constraints with a variational integrator (VI) instead of forward Euler, so that the optimised trajectories stay dynamically consistent. The headline example is a 2D A1 quadruped doing a triple backflip off a 3 m platform.

MATLAB is not available, so the replication ports the dynamics generator to GNU Octave 7.3 + octave-symbolic (SymPy) and runs the upstream `Main_*.m` scripts in Octave with the official CasADi 3.6.7 Octave build. The scripts are converted mechanically and are otherwise unchanged. The ported generator reproduces the MATLAB-generated dynamics files bundled upstream to 1e-15.

The default `docker run` takes about 10 minutes with `--cpus=3` and ends with `[demo] RESULT: PASS`. It runs three contact-free swing-ups (single pendulum, double pendulum, cart-pendulum) with both Euler and VI. Each result is replayed open loop with ode45 on the continuous dynamics, as a stand-in for the Simulink check, and VI is more accurate in all three. The demo then solves the paper's A1 triple backflip with VI: IPOPT reaches an optimal solution in 128 iterations (187 s), and the body ends 1.5 m back, 3.0 m lower and rotated exactly -3 turns.

The result is **partial**. The Simulink/Simscape validation, which is the paper's own accuracy evidence, cannot run. The cart-pole VI problem does not converge in this toolchain. The acrobat and Hector examples were not run. CPU only.

## Repository

- `1_SinglePendulum` ... `7_Quadruped_2D` (plus `3_5_CartPendulum`, `8_G1_Biped_2D_WORK_IN_PROGRESS`, `_Development`). Each folder has a `Main_*.m` (TO with `INTEGRATION_METHOD = "Euler" | "VI"`, then plots, animation and a Simulink run), a `get*Struct*.m` and an `animate_*.m`.
- `Utilities/Functions/genDynamics.m`: kinematics, Lagrangian, Euler `M`/`C`, VI momenta `p0`/`p1`, contact Jacobian `Jf`, `VI_JointTermCon`. Written with `matlabFunction` into `dynamicsFunctions\` (Windows path separators).
- `Utilities/casadi*`: MATLAB CasADi 3.4 (Linux) and 3.5.1 (Windows) binaries. These are the source of the C/C++ counted by the triage; there is no C++ code of the authors.
- `SimulinkModels/`: `.slx` Simscape models (Simulink >= R2023b).
- Bundled MATLAB-generated `dynamicsFunctions/` for `1_SinglePendulum`, `3_5_CartPendulum` and G1.

## Steps

1. Inspected the repo. There is no runnable C++, and everything needs MATLAB + Symbolic Math Toolbox + Simulink. The scripts locate themselves with `matlab.desktop.editor.getActiveFilename` and use MATLAB `string` objects (`"dynamicsFunctions\" + name`, `INTEGRATION_METHOD == "Euler"`). I decided to try Octave.
2. Base image: `debian:bookworm`, chosen because it ships Octave 7.3.0, which is exactly the version of the official `casadi-3.6.7-linux64-octave7.3.0.zip`, plus octave-symbolic 3.0.1 and SymPy 1.11.1. A smoke test of CasADi Opti/IPOPT in Octave worked, including `lb <= x <= ub`.
3. octave-symbolic's `matlabFunction` cannot take vector `Vars`: `CodeGenArgumentListError: Argument list didn't specify: q11, q21`. I wrote `docker/octave/vito_write_function.m`, which emits `.m` files with `in1(i)` unpacking and SymPy `octave_code` elements. I also ported `genDynamics.m` to `docker/octave/genDynamics.m` (cell arrays for the node tree, `subs` of the user's `sym('q',[n 1])` symbols, output folder from `VITO_DYN`). Cross-check against the MATLAB-generated files bundled upstream: `C`, `M`, `p0`, `p1`, `Jf`, `p<node>` for the single pendulum and the cart-pendulum agree to max |diff| <= 8.9e-16 over 20 random states.
4. `docker/prepare_main.py` converts each `Main_*.m`. It keeps the part from `%% Robot Parameters and Dynamics Generation` up to `%% Plot`, rewrites `X == "abc"` as `strcmp`, adds a `VITO_METHOD` override and removes the backspace progress counters.
   - `round(T/dt,0)` failed ("Invalid call to round"), so I added a `round(x,n)` shim.
   - The scripts use `res` for the time-step resolution, which clobbered my result struct ("scalar cannot be indexed with ."). Renamed mine to `vito_res`.
5. Single pendulum passed on the first try with both methods. Double pendulum and cart-pendulum also passed. `3_CartPole` with VI ended at `Maximum_Iterations_Exceeded` after 2000 IPOPT iterations (Euler converges in 26), so it is left out of the default demo.
6. Quadruped (7 DOF): the SymPy generation is slow. With `simplify` it ran more than 35 min, used 10 GB of RAM and did not finish. Without `simplify` it got stuck in the `VI_JointTermCon` step: a symbolic 3x3 solve plus `subs` into large momenta. I replaced that step with its closed form: momenta = M(q)·dq, so with zero joint rates p_joint = M_jb·M_bb⁻¹·p_body. It is written as a function of the generated `M`. Generation then takes about 14 min, so the Dockerfile does it at build time (`vito_gen.m`, `VITO_SIMPLIFY=0`).
7. Quadruped TO failures and fixes:
   - `octave_base_value::map_value(): wrong type argument 'scalar'` in `Jf`. In Octave, `[a, b; c, d]` fails when a row of doubles is stacked with CasADi MX rows. Fix: generate `vertcat(horzcat(...), ...)`.
   - Building the constraints then took more than 10 min, because the 80 KB expressions are evaluated op by op on MX through the Octave mex. Fix: generated functions trace once on SX and call a cached `casadi.Function` for MX inputs. Constraint building now takes seconds.
   - `eval_sx not defined for LinsolQr`: an MX `\` inside `VI_JointTermCon` cannot be expanded (`expand=true`). Fix: trace `VI_JointTermCon` on SX as well, which gives a symbolic 3x3 solve.
   - After these fixes the problem solves in 128 iterations.
8. Final image built (`docker build`, about 14 min, almost all of it the quadruped dynamics generation), then the default demo was run with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`: PASS. Every `docker run` in this work used `--cpus=3`. `docker build` itself has no CPU limit option.

## Result

```
[demo] 1_SinglePendulum: best replay error Euler 2.861e-02 vs VI 1.020e-03 -> VI 28.1x more accurate: OK
[demo] 2_DoublePendulum: best replay error Euler 5.889e+00 vs VI 3.632e-01 -> VI 16.2x more accurate: OK
[demo] 3_5_CartPendulum: best replay error Euler 5.213e-01 vs VI 4.591e-01 -> VI 1.1x more accurate: OK
[demo] 7_Quadruped_2D: method=VI status=Solve_Succeeded iterations=128 objective=1097.29 time=187.1s
[demo] 7_Quadruped_2D: final q = [ -1.6685 -2.8274 -18.8496 1.2566 -2.3562 1.2566 -2.3562]
[demo] 7_Quadruped_2D: body displacement dx=-1.500 m, dz=-3.000 m, rotation=-3.000 turns
[demo] 7_Quadruped_2D: OK
[demo] ===== summary =====
[demo] 1_SinglePendulum_Euler   Euler  Solve_Succeeded        iter=   7  obj=89.3304       replay_err(lin/zoh)=8.433e-02/2.861e-02  8.6s
[demo] 1_SinglePendulum_VI      VI     Solve_Succeeded        iter=   7  obj=89.8727       replay_err(lin/zoh)=1.020e-03/3.895e-02  3.9s
[demo] 2_DoublePendulum_Euler   Euler  Solve_Succeeded        iter=  25  obj=48000.4       replay_err(lin/zoh)=5.889e+00/8.409e+00  11.8s
[demo] 2_DoublePendulum_VI      VI     Solve_Succeeded        iter=  95  obj=43542.3       replay_err(lin/zoh)=9.126e-01/3.632e-01  6.4s
[demo] 3_5_CartPendulum_Euler   Euler  Solve_Succeeded        iter=  11  obj=142.056       replay_err(lin/zoh)=6.325e+00/5.213e-01  6.4s
[demo] 3_5_CartPendulum_VI      VI     Solve_Succeeded        iter=  12  obj=145.538       replay_err(lin/zoh)=4.591e-01/3.936e+00  3.1s
[demo] 7_Quadruped_2D           VI     Solve_Succeeded        iter= 128  obj=1097.29       replay_err(lin/zoh)=NaN/NaN  187.1s
[demo] RESULT: PASS
real	9m58.550s
```

The replay error is max over time of |q_sim − q_TO| (rad or m). The optimised torques are replayed with ode45 (tolerances 1e-10) using linear or zero-order-hold interpolation, and each method is credited with its better interpolation. The double pendulum and cart-pendulum are open-loop unstable, so their absolute errors are large for both methods. The single pendulum shows the clearest gap (1.0e-3 vs 2.9e-2).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/DRCL-USC__VI_discretized_TO.git
cd DRCL-USC__VI_discretized_TO
docker build --progress=plain -t osrr/drcl-usc__vi_discretized_to:demo .     # ~15 min (SymPy dynamics of the quadruped)
mkdir -p out && chmod 777 out
docker run --rm --cpus=3 -v "$PWD/out:/out" -e VITO_OUT=/out osrr/drcl-usc__vi_discretized_to:demo
# one example only (any upstream example folder name)
docker run --rm --cpus=3 osrr/drcl-usc__vi_discretized_to:demo /opt/vito/docker/run_demo.sh 1_SinglePendulum
```

On hosts whose default Docker runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`; no GPU is used. The outputs in `out/` are `<example>_<method>_q.csv` and `_tau.csv` (time, generalized coordinates or torques), the converted scripts and the generated dynamics functions.

## Limitations / notes

- MATLAB, the Symbolic Math Toolbox, Simulink and Simscape Multibody are proprietary and were not used. The paper's validation, which replays the TO results in the Simscape models (`SimulinkModels/*.slx`), **could not run**. The ode45 open-loop replay on the same Lagrangian is only a stand-in for it, with no contact model, so it applies to the contact-free examples only. The `animate_*` figures and plots are skipped.
- The dynamics come from a SymPy port, not from MATLAB. It is verified bit-for-bit-level (≤1e-15) against the bundled MATLAB-generated files for two systems. The quadruped's `VI_JointTermCon` uses the closed form M_jb·M_bb⁻¹·p_body instead of `solve`/`subs`; this is mathematically equal but was not checked against a MATLAB file. The quadruped functions are generated without `simplify`.
- IPOPT here is the CasADi 3.6.7 build with MUMPS; upstream used CasADi 3.4/3.5 MATLAB binaries, and on Windows an HSL path for MA27. Iteration counts may differ from the authors'.
- `3_CartPole` with VI does not converge (2000 iterations, restoration phase), while Euler does. The cause is unknown: it could be the different IPOPT/CasADi version or the problem itself. `4_SingleAcrobat`, `5_DoubleAcrobat`, `6_Hector_2D` (Hector has `res = 2`; its symbolic generation would also be slow) and the G1 work-in-progress example were not run. They can be passed to `run_demo.sh`, but they are untested.
- The image build has no CPU limit (`docker build` has no `--cpus`). The generation step uses one core.
