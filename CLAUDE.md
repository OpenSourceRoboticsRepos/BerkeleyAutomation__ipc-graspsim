# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

IPC-GraspSim (ICRA 2022, "Reducing the Sim2Real Gap for Parallel-Jaw Grasping with the
Incremental Potential Contact Model"): a parallel-jaw grasp simulator built on a modified copy
of IPC (https://ipc-sim.github.io/, C++17, libigl, Eigen, CHOLMOD/AMGCL/Eigen linear solvers,
exact CCD). Two deformable silicone YuMi gripper pads (`round_pad.msh`, or `mat20x20.msh` with
`--sharp`) are driven toward each other by Dirichlet boundary conditions while the object
(tet mesh) rests on a frictional ground. `TimeStepper/Optimizer.cpp` switches from closing to
lifting (2.5 units/s in +y) once the elastic energy of both pads exceeds 5e4; the final frame
decides grasp success. The paper
compares IPC predictions with physical YuMi grasp trials (Dex-Net "REACH" dataset).

## Layout

- `src/` IPC core (`main.cpp` = `IPC_bin`, `AnimScripter.cpp` with the `grasp` script
  (`AST_GRASP`), `TimeStepper/Optimizer.cpp`, `Energy/`, `CCD/`, `LinSysSolver/`).
- `cmake/IPCDownloadExternal.cmake` fetches libigl, OSQP, TBB, spdlog, CLI11, Catch2,
  exact-ccd, amgcl, ... at configure time (pinned commits).
- `batch.py` runs `build/IPC_bin <100|10> <scene.txt> t8 --output <dir>` (100 = offline).
- `tools/grasping/phys_grasp_ipc.py <obj> <grasp_ind>` reads
  `dexgrasp_data/phys_grasps_json/<obj>.json` (5 physical trials per grasp, `grasp_ind*5`),
  adds Gaussian pose noise (1 mm, 0.003 rad), backs the pads off until collision-free, writes
  `output/<dir>/<obj>_<ind>_<iso time>/grasp_config.txt` (everything scaled x100, object
  density from the `masses` table, pad E=--E (1e8), mu=--contact_mu (0.3), 2 s at dt 0.02)
  and calls `batch.py`. Output: per-frame surface OBJ files (object + 2 pads + 2 backings).
- `tools/grasping/compare_ipc_phys.py` success test `check_collision`: object within 1e-2 of
  both pads and the pads not touching each other; AP/AR vs physical labels. Stale: it asserts
  3 mesh components and indexes [2]/[4], while the output now has 5 (object, pad, backing,
  pad, backing); it also reads a hard-coded Isaac Gym results file under `~/cmk_deformable`.
- Known quirk: `batch.py` builds the binary path as `os.path.dirname(__file__)+'/build/IPC_bin'`,
  i.e. `/build/IPC_bin` when run as `python3 batch.py` (the demo image symlinks `/build`).
- `tools/grasping/augment_objs.py`, `render_grasp.py` (Blender) for visualization.
- `data.zip` -> `dexgrasp_data/` (only `cube_3cm` is bundled; other objects must be fetched
  from the REACH dataset and converted with `tools/convert_to_ipc_msh.py`).

## Build / run (upstream)

```bash
unzip data.zip
./docker/build.sh                 # docker build -t ipc-graspsim -f docker/Dockerfile .
./docker/run.sh cube_3cm 0        # bind-mounts tools/, output/, dexgrasp_data/
```

## Docker (replication)

`docker/Dockerfile` (upstream, untouched) builds IPC in `/IPC_sim/build`. `docker/Dockerfile.demo`
layers on it, adds `tools/`, the unzipped `dexgrasp_data/` and `docker/demo/run_grasps.py`
(runs a few cube_3cm grasps headless, evaluates them with `check_collision`, compares with
the physical trials, prints `[demo] RESULT: PASS|FAIL`).

```bash
docker build --progress=plain -t osrr/berkeleyautomation__ipc-graspsim:upstream -f docker/Dockerfile .
docker build --progress=plain -t osrr/berkeleyautomation__ipc-graspsim:demo -f docker/Dockerfile.demo .
docker run --rm --name osrr_ipcgrasp --cpus 6 osrr/berkeleyautomation__ipc-graspsim:demo
```

CPU only (no GPU code); `PYOPENGL_PLATFORM=osmesa` for the Python side, `IPC_bin` runs offline.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/berkeleyautomation__ipc-graspsim:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/berkeleyautomation__ipc-graspsim:demo osrr/berkeleyautomation__ipc-graspsim:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
