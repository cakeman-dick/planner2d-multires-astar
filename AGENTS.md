# Repository Guidelines

## Project Structure & Module Organization

This workspace contains several standalone C++17 planner variants:

- `planner2d_handoff_20260717/`: original handoff, shared map data, and reference implementation.
- `planner2d_astar_baseline/`: standard adjacent-SearchCell A* baseline.
- `planner2d_experiment_b_edge_cache/`: baseline plus static edge-collision caching.
- `planner2d_experiment_c_alt/`: baseline plus the ALT landmark heuristic; query edges still use online DDA.
- `planner2d_experiment_d_overlay_adjacency/`: experiment B plus per-query endpoint-overlay adjacency precomputation.
- `planner2d_experiment_comparison/`: repeated benchmarking and cross-variant reports.
- `FN77*/`: separate system-planning research material in the Chinese-named directory.

Within each planner, public headers live in `include/planner2d/`, implementations in `src/`, and batch/report utilities in `tools/`. Map assets are under `planner2d_handoff_20260717/data/`. Treat `latest_results/`, `build/`, `output/`, and `pointcloud_batch.exe` as generated artifacts; do not hand-edit them.

## Build, Test, and Development Commands

Run commands from the planner variant being changed:

```powershell
.\run_pointcloud_batch.ps1
```

This compiles with `g++ -std=c++17 -O3`, runs the fixed 31-query batch on one CPU, refreshes `latest_results/`, and generates `query_viewer.html`.

For a quick compile-only check, use the `g++` command at the top of that script. Open `latest_results/query_viewer.html` to inspect SearchCells, closed/open nodes, parent chains, and paths.

## Coding Style & Naming Conventions

Follow the existing style: two-space C++ indentation, braces on the same line, `PascalCase` types, `camelCase` functions, `snake_case_` private members, and `kPascalCase` constants. Prefer fixed-width integer types for node IDs and counters. Python utilities use four spaces and `snake_case`. No formatter is configured, so keep patches focused and match neighboring code.

## Testing Guidelines

There is no separate unit-test framework. A change passes regression testing only when all 31 queries report `path_found=1` and `collision_free=1`. For single-variable experiments, compare `results_31_queries.csv` against the baseline for identical start/goal coordinates, path lengths, and expected closed-node behavior. Preserve the random seed `20260714`, map files, endpoint overlay rules, and final supercover DDA validation.

## Commit & Pull Request Guidelines

Keep history aligned with the lineage documented in `docs/PROVENANCE.md`. Use short imperative commits with scope, for example `astar: cache static edge collision states`. Pull requests should identify the baseline, state the single changed variable, include before/after timing and memory data, confirm 31/31 collision-free results, and attach a query-viewer screenshot when visualization changes.
