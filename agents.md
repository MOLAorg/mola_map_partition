# mola_map_partition - AI agent context guide

Live place partition of a MOLA keyframe map (mola_mapper). Public repo, GPL-3.0. Use
clang-format-14 (`scripts/formatter.sh`).

- **CI and releases:** `develop` is protected by a ruleset (no deletion or force push; required checks
  `clang-format-check`, `jazzy testing` and `license/cla`; org admins bypass). Pushing a tag `X.Y.Z` runs
  `github-release.yml`: `scripts/release.py check` must agree with the tag, and the release notes are
  the CHANGELOG.rst entry (`scripts/release.py notes`). `release.py` is identical in all MOLAorg repos.

- **Compatibility gates:** when code is gated by a header check, feature macro or version test (`__has_include`, `*_HAS_*`, `MRPT_VERSION >= ...`) only so it builds against dependency versions already released in the active ROS 2 distros, add it to "Compatibility gates" below (gate, dependency, first version with it, date). About once a month, check whether every active (non-EOL) ROS 2 distro ships that version (`ros/rosdistro` `<distro>/distribution.yaml`, then the binary sync); once all do, delete the fallback code and the entry.

## Layout

```
module/include/mola_map_partition/
  PlacePartition.h      engine: nodes, signatures, overlap graph, active cut, id tracking, closed places
  PlaceVisualization.h  place colors (fixed per id, shaded by height above the sensor) and one scene object per place
  MapPartition.h        the MOLA module: worker thread, CPU token bucket, GUI, places to the map
apps/mola-map-partition-replay.cpp  offline runs: a simplemap, or a recorded mapper input
mola-cli-launchs/map_partition.yaml the module, next to launch files without it (mola_mapper > 0.1.0 has it: MOLA_WITH_MAP_PARTITION)
scripts/mola-map-partition-dataset  dataset profiles (as mola-mapper-gui-dataset) + the module
scripts/release.py                  release checks and notes (shared by MOLAorg repos)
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

## Compatibility gates

None. (`MOLA_KERNEL_SHARED_KEYFRAME_MAP_HAS_SNAPSHOT` and `MOLA_KERNEL_SHARED_KEYFRAME_MAP_HAS_METADATA`
in `MapPartition.h` are hard requirements (`#error` without them), with no fallback, not gates; so
are the mp2p_icp keyframe metadata and place APIs (`MP2P_ICP_HAS_KEYFRAME_METADATA`,
`MP2P_ICP_HAS_KEYFRAME_PLACES`), used without a check. `MOLA_MAP_PARTITION_HAS_MAPPER` is an optional
dependency of the replay tool.)
