# Code Provenance

## Reference Snapshot

`planner2d_handoff_20260717.zip` is the original local handoff snapshot. Its
SHA-256 is:

```text
24CE89606DEFD08A638E6C061B6A1031C2B4B3F2BCC333A77CBF5FA473A5F21E
```

The archive is intentionally excluded from Git. The current
`planner2d_handoff_20260717/` directory preserves the archive's core
`include/` and `src/` files, while later work added the `real2` golf map,
generation scripts, reporting changes, and newer generated results.

The reference implementation uses multi-resolution Theta*/LOS behavior,
including parent inheritance and search-time line-of-sight logic. It remains a
historical reference and the shared location for map sources.

## Experiment Lineage

1. `planner2d_astar_baseline/` was copied from the handoff and converted to
   standard adjacent-SearchCell A*. It also contains the current map loading,
   endpoint overlay, full closed/open visualization, and timing instrumentation.
2. `planner2d_experiment_b_edge_cache/` was copied from baseline. Its single
   algorithm variable is eager caching of static base-to-base edge collision
   states computed by the same 5 cm supercover DDA.
3. `planner2d_experiment_c_alt/` was copied independently from baseline. It
   replaces the Euclidean-only heuristic with the maximum of Euclidean and an
   admissible 8-landmark ALT lower bound. It does not contain B's edge cache.
4. `planner2d_experiment_d_overlay_adjacency/` was copied from B. It builds
   query-local endpoint-overlay adjacency once, while retaining B's static
   cache and online DDA for dynamic edges.
5. `planner2d_experiment_comparison/` compiles all four variants with identical
   optimization flags and runs 5 warmups plus 30 measured repetitions of the
   same 31 queries on one CPU core.

## Non-Repository Material

`FN77移动机器人运动规划新版/` contains course videos, slides, and assignments.
It is separate reference material, is approximately 64 GB, and must never be
committed to this repository.

`latest_results/`, `output/`, executables, Word/PDF reports, and large map
products are generated or release artifacts. Preserve important published
results through a tagged GitHub Release rather than normal source commits.

