# Suspension CAD animation

This folder holds the CAD implementation of the Mono_ZF suspension damper and the loop that
moves it with the quarter-car simulation. It was contributed by Anna Murati (P5) on
24 December 2026. The source file names and comments are Italian; they are kept from the
contribution.

The package is a visualisation of the quarter-car suspension travel. It does not add a
structural, multibody or finite-element model to the study, and it does not change any
simulation result in the report.

![Mono_ZF damper CAD drawn by mostra_cad at mid-stroke](../../docs/guides/suspension-cad.png)

## Quick start

From the repository root in MATLAB:

```matlab
addpath(genpath('matlab'), 'models', 'tests')
cd('matlab/cad')
avvia_collegamento
```

Set `controllo` at the top of [avvia_collegamento.m](avvia_collegamento.m) to `'passivo'`,
`'PID'`, `'LQR'` or `'MPC'`. The default is LQR. Set `salva_video` to `true` to write
`ammortizzatore.mp4` in the current folder. The animation window covers 0.8–3 s of the
10 s bump run, at 25 fps and four times slower than real time.

The package assumes the `matlab/cad/` location. `addpath(genpath('matlab'))` (as used in
the root README) puts all its functions on the path.

The default LQR bump run prints:

```text
LQR: escursione max 31.5 mm, forza max 2000 N, accelerazione RMS 0.995 m/s^2
Ammortizzatore: da 14.4 a 32.5 mm di compressione su 47.5 mm
```

## Files

| File | Purpose |
|---|---|
| `avvia_collegamento.m` | Entry point: choose the controller, run the bump simulation, map travel to damper compression and start the animation. |
| `anima_ammortizzatore.m` | Draws the three meshes and four time histories (road, travel, force, body acceleration) with a moving cursor. |
| `scegli_controllo.m` | Builds the controller with the project functions `pid_design`, `lqr_design` and `mpc_design`. |
| `simula_controllo.m` | Independent RK4 closed-loop simulation on the shared plant, to feed the animation. |
| `passo_controllo.m` | One sample of the passive, filtered PID, LQR or MPC law; holds the same state conventions as `build_plant`. |
| `dati_ammortizzatore.m` | Damper stroke, equilibrium position and the travel-to-compression ratio. |
| `mostra_cad.m` | Draws the CAD from the Simulink model callback. |
| `prepara_simulink.m` | Sets the workspace variables used by the saved Simulink model. |
| `crea_modello_simulink.m` | Rebuilds `sospensione_cad.slx` from scratch (the file must not already exist). |
| `crea_modello_simscape.m` | Optional Simscape Multibody variant; **not verified** (Simscape Multibody is not installed). |
| `sospensione_cad.slx` | Saved Simulink model that runs the same closed loop and moves the CAD. |
| `ammortizzatore.urdf` | Two-link URDF with one prismatic joint for a Simscape Multibody import. |
| `geometria.mat` | Pre-tessellated geometry: `testa` (head), `stelo` (stem), `molla` (spring); each has `V` (vertices, mm) and `F` (faces). |
| `testa.stl`, `stelo.stl`, `molla.stl` | Original STL meshes of the damper head, stem and coil spring, in millimetres. |

Italian-to-English terms used in the source: `ammortizzatore` damper, `testa` head,
`stelo` stem, `molla` spring, `corsa` stroke, `equilibrio` equilibrium, `rapporto` ratio,
`escursione` suspension travel, `carico_gomma` tyre load.

## How the CAD is driven

The quarter-car state is the travel `x1 = zs - zu` from `params.m`. The damper compression is

```text
compression = equilibrio - rapporto * x1
```

with the values set in [dati_ammortizzatore.m](dati_ammortizzatore.m):

| Quantity | Value | Basis |
|---|---:|---|
| `corsa` (stroke) | 47.5 mm | Value stated in the source and used by the URDF joint limit; the source describes it as the CAD distance from the seal cap to the foot, excluding the bump stop. No measurement record is committed. |
| `equilibrio` | 23.75 mm | **Assumption:** static equilibrium is at mid-stroke. |
| `rapporto` | 0.296875 | **Assumption:** ±80 mm of quarter-car travel uses the full stroke, i.e. 23.75/80. It is not a measured linkage ratio. |

The spring is stretched or compressed only for display: the 130 mm CAD spring is scaled about
its upper seat. The animation does not model spring stiffness, bump stops, friction or the
linkage itself.

## Saved Simulink model

From the repository root:

```matlab
addpath(genpath('matlab'), 'models', 'tests')
cd('matlab/cad')
open_system('sospensione_cad')
```

Press **Run**. The model uses the saved `prepara_simulink` workspace, runs the same
quarter-car loop and calls `mostra_cad` every 10 ms. It runs a 3 s window with pacing at
0.25 × real time. `crea_modello_simulink.m` rebuilds the model and runs the first comparison
simulation; it stops if `sospensione_cad.slx` already exists, so delete or rename the saved
model first.

The Simulink model was saved in R2023a (win64) and opened and simulated in R2026b on macOS.
`crea_modello_simscape.m` requires Simscape and Simscape Multibody and has not been run on
this machine. No `sospensione_simscape.slx` is committed. Its saved model would call
`prepara_simulink` at load time; the builder now sets that callback, but the Simscape path
remains experimental.

## Checks made on 24 December 2026

MATLAB R2026b Update 1, base MATLAB only:

- `avvia_collegamento` (default LQR) completed and printed the values above.
- `simula_controllo` ran for passive, PID, LQR and MPC on the nominal bump. Its LQR travel
  and body acceleration agree with `run_test`/`compute_metrics` to within 4.2e-17 m and
  1.1e-14 m/s².
- The CAD loop is a demonstrator, not the common comparison bench. For PID it updates the
  filter once per millisecond instead of at every RK4 stage, so its peak travel differs by
  up to 0.066 mm and its peak force by up to 4 N from `run_test`. LQR and MPC match to
  roundoff.
- `sospensione_cad.slx` simulated 3001 samples and returned the four-state output.

## Important caveats

- The 47.5 mm stroke, the mid-stroke equilibrium and the 0.296875 ratio are inputs, not
  measurements of the real suspension. Check them before using the animation as design
  evidence.
- The STL meshes are a geometric representation of a damper only. The model is not a
  structural or fatigue analysis.
- The lever ratio is a single scalar: any real linkage ratio or motion ratio would need to
  replace it in `dati_ammortizzatore.m`.
