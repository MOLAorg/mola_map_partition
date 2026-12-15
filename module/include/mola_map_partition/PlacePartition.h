/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola
 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/
/**
 * @file   PlacePartition.h
 * @brief  Live partition of a growing keyframe map into places, with stable ids.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */
#pragma once

#include <mp2p_icp_filters/graph_partition.h>
#include <mp2p_icp_filters/keyframe_overlap.h>
#include <mp2p_icp_filters/simplemap_partition.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/core/Clock.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/poses/CPose3D.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace mola::map_partition
{
/// Place id of nodes and keyframes not assigned yet
constexpr uint32_t NO_PLACE = std::numeric_limits<uint32_t>::max();

/// Parameters of PlacePartition
struct PlacePartitionParams
{
  /** Node sampling, keyframe signatures, the overlap graph and the cut: the
   *  ones of `sm-cli partition` (mp2p_icp). `partition.max_cut_contrast` is
   *  set by default here (0.5): a path in the open stays one place, flagged as
   *  unclear, instead of being cut into arbitrary segments. */
  mp2p_icp_filters::SimplemapPartitionParams partition = default_partition_params();

  /// A place closes when no node has joined it for this long [s] (data time)
  double close_after = 30.0;

  /** A closed place joins the cut again when its normalized cut against the
   *  rest of the graph has grown this much since it closed, and exceeds
   *  `partition.partition.max_ncut`: a revisit, or a pose correction that
   *  brought other nodes onto it. Otherwise closed places are never changed. */
  double reopen_ncut_increase = 0.05;

  /** Two closed places also join the cut again when their boundary is no
   *  longer a clear cut by the test of the cut itself
   *  (`partition.partition.max_cut_contrast`), e.g. two regions apart only
   *  because of a gap in the data that later keyframes or corrections
   *  bridged. */
  bool audit_boundaries = true;

  /// A node gets a new signature when its pose moved this much [m] since its
  /// current one was computed
  double resignature_distance = 0.15;
  /// ... or rotated this much [deg]
  double resignature_angle_deg = 1.0;

  /** A part of a new cut keeps the id of an earlier place if they share at
   *  least this fraction of the nodes of the smaller of the two (places that
   *  were closed before the cut first, then by shared nodes). */
  double min_match_fraction = 0.5;

  /** Link every keyframe that is not a node to its most similar nodes, as
   *  `sm-cli partition` does (one signature each). Otherwise such keyframes
   *  take the place of the closest node in the sequence. */
  bool link_keyframes = true;

  /// The defaults of partition: those of mp2p_icp, with the clear-cut test on
  [[nodiscard]] static mp2p_icp_filters::SimplemapPartitionParams default_partition_params();

  /// Sets the parameters present in a YAML map (the rest are left as they are)
  void load_from_yaml(const mrpt::containers::yaml & c);
};

/// One place: nodes of the overlap graph that observe the same part of the world
struct Place
{
  uint32_t id = NO_PLACE;

  /// Its nodes, sorted
  std::vector<uint32_t> nodes;

  /// No node has joined it for a while: kept as it is unless reopened
  bool closed = false;

  /// The cut found no clear boundary inside it: it may be several places
  /// (e.g. a path in the open)
  bool unclear = false;

  /// Time of the newest keyframe among its nodes
  mrpt::Clock::time_point last_seen;

  /// Its normalized cut against the rest of the graph when it closed
  double closed_ncut = 0;

  /// Changes whenever its nodes, their signatures or its flags change
  uint64_t revision = 0;
};

/// Something that happened to a place in an update
struct PlaceEvent
{
  enum class Type : uint8_t
  {
    Created,  ///< a new place
    Split,    ///< a new place from part of `other`
    Merged,   ///< `place` disappeared into `other`
    Closed,
    Reopened
  };

  Type type = Type::Created;
  mrpt::Clock::time_point t;
  uint32_t place = NO_PLACE;
  uint32_t other = NO_PLACE;
  std::size_t nodes = 0;
};

[[nodiscard]] const char * to_string(PlaceEvent::Type t);

/// What an update did
struct PlaceUpdateStats
{
  std::size_t new_nodes = 0;       ///< signatures of new nodes
  std::size_t new_signatures = 0;  ///< nodes whose signature was recomputed (pose changes)
  std::size_t keyframe_links = 0;  ///< keyframes linked to their nodes
  std::size_t pending = 0;         ///< work items left for later updates
  bool cut = false;                ///< whether the graph was cut again
  std::size_t active_nodes = 0;    ///< nodes in the cut (open places and new nodes)
  std::size_t reopened = 0;
  std::size_t node_label_changes = 0;      ///< nodes whose place changed
  std::size_t keyframe_label_changes = 0;  ///< keyframes whose place changed
  /// Of them, keyframes whose place had been closed (and reopened here)
  std::size_t closed_keyframe_label_changes = 0;
  /// Of them, keyframes back to the place they had before their previous change
  std::size_t keyframe_flip_backs = 0;
  /// Keyframes that got their first place in this update, and the data time
  /// since their arrival [s] (mean and max)
  std::size_t newly_placed = 0;
  double placement_delay_mean = 0;
  double placement_delay_max = 0;
  double work_seconds = 0;  ///< CPU time [s] in signatures and links
  double cut_seconds = 0;   ///< CPU time [s] in the cut and the tracking
};

/** A partition of a growing keyframe map into places (co-visibility submaps of
 *  `sm-cli partition`, mp2p_icp), kept up to date as keyframes arrive and as
 *  their poses change, with an id per place that stays as the map grows.
 *
 *  Keyframes are sampled into nodes (by distance and rotation), each with an
 *  oriented-voxel signature in the map frame; nodes are joined by their shared
 *  content (Jaccard) in an overlap graph. An update computes pending
 *  signatures (new nodes, nodes whose pose moved, links of other keyframes),
 *  within a CPU budget, then cuts the active part of the graph (open places
 *  and new nodes) with recursive normalized cuts and matches the parts to the
 *  earlier places by shared nodes, so ids survive. Places close when no node
 *  joins them for a while; closed places are kept as they are, unless the
 *  graph around them changes enough (a revisit, a correction), and then they
 *  join the cut again.
 *
 *  Not thread-safe: one thread feeds and updates it. Deterministic for a given
 *  sequence of calls, if updates are given no CPU budget.
 */
class PlacePartition
{
public:
  explicit PlacePartition(const PlacePartitionParams & params = {});

  [[nodiscard]] const PlacePartitionParams & parameters() const { return params_; }

  /** @name Input
   * @{ */

  /** Appends a keyframe (its id is keyframe_count() before the call). The
   *  observations are kept as shallow copies and duplicated before they are
   *  converted to points, so they may be shared with other threads. */
  void add_keyframe(
    const mrpt::obs::CSensoryFrame & observations, const mrpt::poses::CPose3D & pose,
    const mrpt::Clock::time_point & stamp);

  /** New pose estimates of the keyframes, by id (extra entries are ignored,
   *  missing ones keep their pose). */
  void set_poses(const std::vector<mrpt::poses::CPose3D> & poses);

  /** @} */

  /** @name Updates
   * @{ */

  /** Pending signatures and links, oldest first, while the CPU time of this
   *  thread spent in them stays below `maxWorkSeconds` (<= 0: no limit), then
   *  a new cut if the graph changed, then closes places not seen since `now -
   *  close_after`. */
  PlaceUpdateStats update(const mrpt::Clock::time_point & now, double maxWorkSeconds = 0);

  /// All the pending work, and a last cut: for the end of a run
  PlaceUpdateStats finish(const mrpt::Clock::time_point & now);

  /// Work items waiting for an update (signatures and links)
  [[nodiscard]] std::size_t pending() const;

  /** @} */

  /** @name Results
   * @{ */

  [[nodiscard]] std::size_t keyframe_count() const { return keyframes_.size(); }

  /// Nodes with a signature, i.e. in the overlap graph
  [[nodiscard]] std::size_t node_count() const { return graph_.node_count(); }

  /// Place of each keyframe (NO_PLACE until its first node is cut)
  [[nodiscard]] const std::vector<uint32_t> & keyframe_places() const { return kf_place_; }

  /// Places by id
  [[nodiscard]] const std::map<uint32_t, Place> & places() const { return places_; }

  /// Ids of the places gone since the last call (merged into others)
  [[nodiscard]] std::vector<uint32_t> take_removed_places();

  /// Events since the last call
  [[nodiscard]] std::vector<PlaceEvent> take_events();

  [[nodiscard]] const mp2p_icp_filters::KeyframeOverlapGraph & graph() const { return graph_; }

  /// Keyframe of a graph node
  [[nodiscard]] uint32_t node_keyframe(uint32_t node) const { return nodes_.at(node).kf; }

  /// Place of a graph node
  [[nodiscard]] uint32_t node_place(uint32_t node) const { return nodes_.at(node).place; }

  /// Current pose of a keyframe
  [[nodiscard]] const mrpt::poses::CPose3D & keyframe_pose(std::size_t kf) const
  {
    return keyframes_.at(kf).pose;
  }

  /** Where the voxels of a graph node were seen from, in the map frame: its
   *  sensor (the mean of the range sensors of its keyframe, or the keyframe
   *  itself if none is mounted off it), at the pose of its last signature. */
  [[nodiscard]] mrpt::math::TPoint3D node_signature_sensor(uint32_t node) const;

  /// Keyframes whose place changed at least once while it was closed (and then reopened)
  [[nodiscard]] std::size_t keyframes_changed_after_closed() const;

  /** The partition as `sm-cli partition` makes it: submaps are the places,
   *  numbered by their lowest node, with their ids (submap_ids) and flags
   *  (unclear, closed), e.g. for mp2p_icp_filters::write_keyframe_places().
   *  Nodes without a signature yet are left out. */
  [[nodiscard]] mp2p_icp_filters::SimplemapPartition to_simplemap_partition() const;

  /** @} */

private:
  PlacePartitionParams params_;
  mrpt::containers::yaml pipeline_;

  struct Keyframe
  {
    mrpt::obs::CSensoryFrame observations;  ///< shallow; released when not needed
    mrpt::poses::CPose3D pose;
    /// Its sensor in the keyframe frame, as the signatures take it
    mrpt::math::TPoint3D sensor_offset{0, 0, 0};
    mrpt::Clock::time_point stamp;
    int64_t node = -1;  ///< candidate node index, or -1
    /// Links to nodes (not for nodes), once computed
    std::optional<std::vector<std::pair<uint32_t, double>>> links;
    bool changed_after_closed = false;
    /// Place before the last change of its place
    uint32_t previous_place = NO_PLACE;
  };
  struct Node
  {
    uint32_t kf = 0;
    bool has_signature = false;
    mrpt::poses::CPose3D signature_pose;
    uint32_t place = NO_PLACE;
  };

  std::vector<Keyframe> keyframes_;
  /// Candidate nodes, in order; the first `graph_.node_count()` have a signature
  std::vector<Node> nodes_;
  std::optional<mrpt::poses::CPose3D> last_node_pose_;
  mp2p_icp_filters::KeyframeOverlapGraph graph_;
  /// Keyframes (not nodes) waiting for their links, in order
  std::vector<uint32_t> pending_links_;
  /// Nodes whose pose moved enough since their signature
  std::vector<uint32_t> dirty_nodes_;
  std::vector<bool> is_dirty_;
  bool graph_changed_ = false;

  std::map<uint32_t, Place> places_;
  uint32_t next_place_id_ = 0;
  std::vector<uint32_t> kf_place_;
  std::vector<uint32_t> removed_places_;
  std::vector<PlaceEvent> events_;
  mp2p_icp_filters::GraphPartitionWarmStart warm_;
  /// Pairs of places reopened by the boundary audit, with their strongest link then
  std::map<std::pair<uint32_t, uint32_t>, double> audited_;

  [[nodiscard]] mp2p_icp_filters::KeyframeSignature signature_of(uint32_t kf) const;
  void do_work(PlaceUpdateStats & st, double maxWorkSeconds, bool all);
  void cut(const mrpt::Clock::time_point & now, PlaceUpdateStats & st);
  void close_stale(const mrpt::Clock::time_point & now);
  void update_keyframe_places(
    PlaceUpdateStats & st, const std::vector<bool> & wasClosed,
    const mrpt::Clock::time_point & now);
  /// Normalized cut of each place against the rest of the graph
  [[nodiscard]] std::map<uint32_t, double> place_ncuts() const;
  [[nodiscard]] uint32_t keyframe_place_of(std::size_t kf) const;
};

}  // namespace mola::map_partition
