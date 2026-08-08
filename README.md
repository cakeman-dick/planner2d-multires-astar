# Multi-Resolution 2D Path Planning Experiments

This repository studies standard A* on a multi-resolution SearchCell graph for
a 540 m by 290 m golf-course map. The occupancy and final collision validation
resolution is 5 cm. The fixed benchmark uses 31 queries with random seed
`20260714`.

## Project Lineage

```text
planner2d_handoff_20260717 (reference Theta*/LOS implementation and map tools)
  -> planner2d_astar_baseline (adjacent-SearchCell standard A*)
       -> planner2d_experiment_b_edge_cache (static edge DDA cache)
            -> planner2d_experiment_d_overlay_adjacency (query overlay adjacency)
       -> planner2d_experiment_c_alt (8-landmark ALT experiment)

planner2d_experiment_comparison builds and benchmarks baseline/B/C/D together.
```

See [docs/PROVENANCE.md](docs/PROVENANCE.md) for the detailed origin of each
directory and [docs/GIT_WORKFLOW.md](docs/GIT_WORKFLOW.md) for repository rules.

## Prerequisites

- Windows PowerShell
- `g++` with C++17 support
- Python 3
- Python packages from `requirements.txt`

```powershell
python -m pip install -r requirements.txt
.\prepare_map.ps1
```

The map script regenerates the large `.ply` and `.pgm` files that are excluded
from Git. Existing local files are reused unless `-Force` is supplied.

## Run

Run one planner from its directory:

```powershell
cd planner2d_experiment_d_overlay_adjacency
.\run_pointcloud_batch.ps1
```

Run the controlled repeated comparison:

```powershell
cd planner2d_experiment_comparison
.\run_benchmark.ps1
```

Generated executables, `latest_results/`, reports, and large map products are
kept locally and ignored by Git. A regression passes only when all 31 queries
report `path_found=1` and `collision_free=1`.

## Publication Status

No open-source license has been assigned. Keep the GitHub repository private
until ownership of the handoff code, map material, and permission to publish
have been confirmed.

