# Git Workflow

## Repository Model

Use one monorepo. Baseline, B, C, and D stay as parallel directories because
the comparison program builds all variants in the same working tree. Do not
move the experiments to long-lived branches or separate repositories.

Use `main` for verified work and short-lived branches such as:

```text
feature/indexed-heap
experiment/bidirectional-astar
fix/cache-invalidation
docs/weekly-report-20260809
```

## Commit Scope

Keep commits focused and imperative:

```text
handoff: import reference planner and map generators
astar: add adjacent-SearchCell baseline
experiment-b: cache static edge collision states
benchmark: report complete process peak memory
```

The initial import should be staged in lineage order instead of committing all
directories as one unexplained snapshot. Do not falsify historical commit
dates; the provenance document records the earlier file history.

## Verification

For a planner-specific change, run its `run_pointcloud_batch.ps1`. A regression
passes only when all 31 queries have `path_found=1` and `collision_free=1`.

For shared behavior or experiment comparisons, run:

```powershell
cd planner2d_experiment_comparison
.\run_benchmark.ps1
```

Preserve the map, random seed `20260714`, endpoint overlay rules, final 5 cm
supercover DDA validation, compiler flags, and single-core benchmark setup.

## GitHub Policy

Create the first remote as a private repository. Do not add a public license or
make the repository public until code ownership and map publication permission
are confirmed. Never commit PATs, `.env`, local Codex configuration, course
material, generated visualizations, or raw large point clouds.

