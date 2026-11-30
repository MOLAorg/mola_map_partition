# mola_map_partition - AI agent context guide

Live place partition of a MOLA keyframe map (mola_mapper). Private repo, GPL-3.0. Use
clang-format-14 (`scripts/formatter.sh`).

## Layout

```
module/include/mola_map_partition/
  PlacePartition.h      engine: nodes, signatures, overlap graph, active cut, id tracking, closed places
  PlaceVisualization.h  place colors (fixed per id) and one scene object per place
  MapPartition.h        the MOLA module: worker thread, CPU token bucket, GUI, places to the map
apps/mola-map-partition-replay.cpp  offline runs: a simplemap, or a recorded mapper input
mola-cli-launchs/map_partition.yaml the module, to load next to a mapper launch file
scripts/mola-map-partition-dataset  dataset profiles (as mola-mapper-gui-dataset) + the module
params/map-partition.yaml           every setting, with MOLA_MAP_PARTITION_* hooks
tools/partition_metrics.py          ARI/purity vs sm-cli or labels, CPU, churn
test/                               engine tests (synthetic rooms, a street), module vs a fake map
```

## Invariants

- The algorithm lives in mp2p_icp (`keyframe_overlap.h`, `graph_partition.h`,
  `simplemap_partition.h`): signatures, the overlap graph and the cut must stay the ones of
  `sm-cli partition`. With the same parameters and fixed poses, the live final partition must match
  `partition_simplemap()` (tested on the synthetic rooms).
- Input only through `SharedKeyframeMap::keyframe_map_snapshot()`; never hold a lock of ours while
  calling the map; nothing is fed back but the places, written as keyframe metadata. Observations are duplicated before the sm2mm pipeline
  (it loads/unloads them, and they are shared with the mapper threads).
- Closed places are not changed unless reopened (revisit: a new node's strongest link; their
  ncut grew `reopen_ncut_increase` above the threshold since closing; or, with `audit_boundaries`,
  their boundary with another place fails the clear-cut test). Id matching serves places that were
  closed first, so revisited places keep their ids.
- `PlacePartition` is single-threaded and deterministic for a given call sequence when updates get
  no CPU budget (the replay tool's default).
- Output: the `place` key of the "MOLA keyframe metadata" (docs page
  `simplemap-keyframe-metadata`), `{id, flags: [unpartitioned, closed], params_hash}`, through
  `SharedKeyframeMap::set_keyframe_metadata()`: the key registered when the map is found, then
  only keyframes whose place changed (counted as sent only if the map took them); once the map is
  final, the pending work in slices (each a write that extends the mapper's inactivity wait,
  outside the token budget), the final cut, and `lastValues=true`, which is sent whatever fails
  (`stop_writing()`); the worker loop gives up after repeated failures or `final_wait_timeout`.
  Per-keyframe facts only, and tools that rewrite keyframes keep the keys they do not know.
