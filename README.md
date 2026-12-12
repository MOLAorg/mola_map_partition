# mola_map_partition

<p align="center">
  <a href="https://docs.mola-slam.org/latest/">
    <img alt="Docs" src="https://img.shields.io/badge/docs-latest-brightgreen.svg?style=flat-square" />
  </a>
  <a href="https://github.com/MOLAorg/mola_map_partition/actions/workflows/build-ros.yml">
    <img alt="CI ROS" src="https://github.com/MOLAorg/mola_map_partition/actions/workflows/build-ros.yml/badge.svg?style=flat-square" />
  </a>
  <a href="https://github.com/MOLAorg/mola_map_partition/actions/workflows/check-clang-format.yml">
    <img alt="CI Check clang-format" src="https://github.com/MOLAorg/mola_map_partition/actions/workflows/check-clang-format.yml/badge.svg?style=flat-square" />
  </a>
  <a href="LICENSE">
    <img alt="License" src="https://img.shields.io/badge/license-GPL--3.0-blue?style=flat-square" />
  </a>
</p>

Live partition of a MOLA keyframe map into **places**: groups of keyframes that observe the same part
of the world, whenever they were visited. It follows the keyframes of a `mola_mapper` as they arrive
and as loop closures or GNSS move them, keeps one id per place as the map grows, draws the places in
the MOLA GUI and saves the place ids with the map, so offline tools reuse the same partition.

A place is a co-visibility place of `sm-cli partition` (mp2p_icp): keyframes sampled every 2 m (or
30 deg) are graph nodes, each node is a set of oriented 0.5 m voxels in the map frame, two nodes are
as similar as the voxels they share (Jaccard), and the graph is split by recursive normalized cuts.
No storeys, no room detection: where co-visibility has no clear boundary (a street, a field, a lap
around a block), the region stays **one place, flagged as unpartitioned**.

License: GPL-3.0 (see `LICENSE`).

## How it works

- `mola::map_partition::MapPartition` (MOLA module) finds the central map through the optional read
  access of `mola::SharedKeyframeMap` (`keyframe_map_snapshot()`, implemented by `mola_mapper`), and
  in a thread of its own, about once per second, takes the new keyframes and the current poses.
- `PlacePartition` (the engine, no MOLA module dependencies) computes the signatures of new nodes,
  recomputes them for nodes whose pose moved more than 0.15 m or 1 deg, links the other keyframes to
  their most similar nodes, then cuts the **active** part of the graph (open places and new nodes)
  and matches the new parts to the earlier places by shared nodes (greedy, places that were closed
  first, then largest overlap, at least half of the smaller one), so ids survive, and a revisited
  place keeps its id when the region the robot is in turns out to be the same place. Events: created, split, merged, closed, reopened.
- A place **closes** when no node has joined it for 30 s of data time. Closed places are never
  changed, unless a new node sees them more than anything else (a revisit) or their normalized cut
  against the rest of the graph grew by 0.05 above the threshold since they closed (a correction
  that brought other nodes onto them), or when their boundary with another place is no longer a clear
  cut by the test of the cut itself (e.g. two regions apart only because of a gap in the data, that
  later keyframes or corrections bridged): then they join the next cut again. The closed state is
  saved.
- The cut is mp2p_icp's `spectral_partition()`, warm-started from the previous update, with the
  **clear-cut test** on (`max_cut_contrast` 0.5): a split must also be clear, no edge across it
  stronger than half the typical strongest edge of a node (across a door or a wall the two sides
  share little; anywhere along a path in the open they share about as much as neighbors do); parts
  with low normalized cuts but no clear one are flagged unpartitioned. On the corpus, room and
  storey boundaries measured 0.23-0.51 and open areas 0.62-1.18; 0.5 is the conservative side.
- **Budget:** updates are paced by a CPU token bucket: 10 % of one core on average
  (`cpu_budget`), at most 0.5 s per update, up to 5 s saved for bursts (e.g. after a loop closure
  moves many nodes). The mapper's lock is only held by it to copy poses and observation pointers.
- **GUI:** one scene object per place through `VizInterface` only (both mola_viz and mola_viz_imgui):
  the voxels its nodes see, in a color that is a fixed function of the place id, closed places
  translucent, unpartitioned ones desaturated, and a label. Voxels are shaded by their height above
  the sensor that saw them, the LiDAR rather than the vehicle frame (darker low: floors, walls and
  furniture read apart), and those more than 1 m above it (ceilings, which hide the rooms) are not
  drawn. A "Places" window shows counts and CPU, and switches both.
- **Output:** the place of each keyframe goes into the mapper's keyframe metadata
  (`SharedKeyframeMap::set_keyframe_metadata()`, key `place`: `{id, flags: [unpartitioned,
  closed], params_hash}`), updated in memory as re-cuts change places, and the mapper writes the
  values current at its end into each keyframe's metadata comment of its `output_simplemap`, next
  to the odometry's entries ("MOLA keyframe metadata" in the MOLA docs). The key is registered as
  soon as the map is found; once the map is final, the work left is done in slices (each one a
  write that keeps the mapper waiting, outside the CPU budget), then the final cut, sent as the
  last values (`lastValues`), also if anything fails. If the map is not final within
  `final_wait_timeout`, the places as they are are sent as the last ones. `params_hash` is
  mp2p_icp's `partition_params_hash()`: the graph options only, the same as `sm-cli partition`'s
  with the same graph options, so `sm-cli level-walls <map> --by-submap` (with those options)
  reads the places without a note.

Nothing is fed back to the mapper or to any estimator.

## Usage

The mola_mapper launch files have the module block, disabled by default (mola_mapper newer than
0.1.0, MOLAorg/mola_mapper#43; with 0.1.0, add `map_partition.yaml` as a second file instead):

```bash
MOLA_WITH_MAP_PARTITION=true \
  mola-cli $(ros2 pkg prefix mola_mapper)/share/mola_mapper/mola-cli-launchs/lio_smoother_mapper_from_rosbag2.yaml
```

Any other launch file with a mola_mapper takes `mola-cli-launchs/map_partition.yaml` as a second
file (mola-cli merges the modules of all its files). Don't add it to a mola_mapper launch file run
with `MOLA_WITH_MAP_PARTITION=true`: the module would be there twice (a duplicated `name` error).

or on a dataset with a mola_lidar_odometry profile (as `mola-mapper-gui-dataset`):

```bash
MOLA_MAPPER_OUTPUT_SIMPLEMAP=map.simplemap mola-map-partition-dataset rosbag2 /path/to/bag
```

Settings: `params/map-partition.yaml` (`MOLA_MAP_PARTITION_*` variables). Per-update stats
(`MOLA_MAP_PARTITION_STATS=stats.csv`) and place events (`MOLA_MAP_PARTITION_EVENTS`).

Offline, reproducible: `mola-map-partition-replay OUT --simplemap map.simplemap` (keyframes in order,
final poses) or `--mapper-input mapper_input.bin mapper.yaml` (a recorded mapper input, replayed with
its pose updates): `places.csv` (place and flags of each keyframe), `--offline` for `sm-cli
partition`'s result on the final map (`offline.csv`), `--save-simplemap` for the final map with the
places in its keyframe metadata. A live run is scored from the simplemap the mapper saved:
`mola-map-partition-replay OUT --places-from map.simplemap` writes its `places.csv`. Then
`tools/partition_metrics.py` (agreement with `sm-cli partition`, with ground-truth labels, CPU and
churn; keyframes are matched by index).

## Status (v0.1, 2026-11-30)

Runs live with LIO + smoother + mola_mapper on the MVSim benchmark worlds, Newer College 2021,
Hilti 2022, GEODE, Oxford Spires and private hand-held / quadruped captures, and in deterministic
replays of recorded mapper inputs (Husky drives with GNSS, Oxford, MVSim). It uses 0.3-4 % of a
core on average, the final partition is close to `sm-cli partition` on the final map, paths in the
open stay one flagged region, and room boundaries with doors are found where co-visibility drops
(places are coarser than rooms in small, empty apartments).

Known limits: boundaries flicker while a place forms (15-20 % of the label changes are flip-backs);
on maps whose storeys collapse vertically (an odometry failure) places mix storeys; signatures take
20-120 MB on typical maps, more with long-range sensors (`overlap_max_range` bounds it).

## Dependencies

mola_kernel with `SharedKeyframeMap::keyframe_map_snapshot()` (MOLAorg/mola#306), mp2p_icp with the
live partition API (MOLAorg/mp2p_icp#174) and, at run time, a mola_mapper that implements the
snapshot (MOLAorg/mola_mapper#41). `dependencies.repos` lists the branches CI builds from source.

## Build status

<details>
<summary>ROS 2 build farm status (click to expand)</summary>

| Distro | Build dev | Release |
| --- | --- | --- |
| ROS 2 Humble (u22.04) | [![Build Status](https://build.ros2.org/job/Hdev__mola_map_partition__ubuntu_jammy_amd64/badge/icon)](https://build.ros2.org/job/Hdev__mola_map_partition__ubuntu_jammy_amd64/) | [![Version](https://img.shields.io/ros/v/humble/mola_map_partition)](https://index.ros.org/?search_packages=true&pkgs=mola_map_partition) |
| ROS 2 Jazzy (u24.04) | [![Build Status](https://build.ros2.org/job/Jdev__mola_map_partition__ubuntu_noble_amd64/badge/icon)](https://build.ros2.org/job/Jdev__mola_map_partition__ubuntu_noble_amd64/) | [![Version](https://img.shields.io/ros/v/jazzy/mola_map_partition)](https://index.ros.org/?search_packages=true&pkgs=mola_map_partition) |
| ROS 2 Lyrical (u26.04) | [![Build Status](https://build.ros2.org/job/Ldev__mola_map_partition__ubuntu_resolute_amd64/badge/icon)](https://build.ros2.org/job/Ldev__mola_map_partition__ubuntu_resolute_amd64/) | [![Version](https://img.shields.io/ros/v/lyrical/mola_map_partition)](https://index.ros.org/?search_packages=true&pkgs=mola_map_partition) |
| ROS 2 Rolling (u26.04) | [![Build Status](https://build.ros2.org/job/Rdev__mola_map_partition__ubuntu_resolute_amd64/badge/icon)](https://build.ros2.org/job/Rdev__mola_map_partition__ubuntu_resolute_amd64/) | [![Version](https://img.shields.io/ros/v/rolling/mola_map_partition)](https://index.ros.org/?search_packages=true&pkgs=mola_map_partition) |

Binary package build status per ROS 2 distro:

| Package | ROS 2 Humble <br/> (u22.04) | ROS 2 Jazzy <br/> (u24.04) | ROS 2 Lyrical <br/> (u26.04) | ROS 2 Rolling <br/> (u26.04) |
| --- | --- | --- | --- | --- |
| mola_map_partition | [![Build Status](https://build.ros2.org/job/Hbin_uJ64__mola_map_partition__ubuntu_jammy_amd64__binary/badge/icon)](https://build.ros2.org/job/Hbin_uJ64__mola_map_partition__ubuntu_jammy_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Hbin_ujv8_uJv8__mola_map_partition__ubuntu_jammy_arm64__binary/badge/icon)](https://build.ros2.org/job/Hbin_ujv8_uJv8__mola_map_partition__ubuntu_jammy_arm64__binary/) | [![Build Status](https://build.ros2.org/job/Jbin_uN64__mola_map_partition__ubuntu_noble_amd64__binary/badge/icon)](https://build.ros2.org/job/Jbin_uN64__mola_map_partition__ubuntu_noble_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Jbin_unv8_uNv8__mola_map_partition__ubuntu_noble_arm64__binary/badge/icon)](https://build.ros2.org/job/Jbin_unv8_uNv8__mola_map_partition__ubuntu_noble_arm64__binary/) <br> [![Build Status](https://build.ros2.org/job/Jbin_rhel_el964__mola_map_partition__rhel_9_x86_64__binary/badge/icon)](https://build.ros2.org/job/Jbin_rhel_el964__mola_map_partition__rhel_9_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Lbin_uR64__mola_map_partition__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Lbin_uR64__mola_map_partition__ubuntu_resolute_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Lbin_armv8_uRv8__mola_map_partition__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Lbin_armv8_uRv8__mola_map_partition__ubuntu_resolute_arm64__binary/) <br> [![Build Status](https://build.ros2.org/job/Lbin_rhel_el1064__mola_map_partition__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Lbin_rhel_el1064__mola_map_partition__rhel_10_x86_64__binary/) <br> [![Build Status](https://build.ros2.org/job/Lbin_fedora_fc4364__mola_map_partition__fedora_43_x86_64__binary/badge/icon)](https://build.ros2.org/job/Lbin_fedora_fc4364__mola_map_partition__fedora_43_x86_64__binary/) | [![Build Status](https://build.ros2.org/job/Rbin_uR64__mola_map_partition__ubuntu_resolute_amd64__binary/badge/icon)](https://build.ros2.org/job/Rbin_uR64__mola_map_partition__ubuntu_resolute_amd64__binary/) <br> [![Build Status](https://build.ros2.org/job/Rbin_unv8_uRv8__mola_map_partition__ubuntu_resolute_arm64__binary/badge/icon)](https://build.ros2.org/job/Rbin_unv8_uRv8__mola_map_partition__ubuntu_resolute_arm64__binary/) <br> [![Build Status](https://build.ros2.org/job/Rbin_rhel_el1064__mola_map_partition__rhel_10_x86_64__binary/badge/icon)](https://build.ros2.org/job/Rbin_rhel_el1064__mola_map_partition__rhel_10_x86_64__binary/) <br> [![Build Status](https://build.ros2.org/job/Rbin_fedora_fc4464__mola_map_partition__fedora_44_x86_64__binary/badge/icon)](https://build.ros2.org/job/Rbin_fedora_fc4464__mola_map_partition__fedora_44_x86_64__binary/) |

</details>
