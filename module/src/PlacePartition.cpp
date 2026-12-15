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
 * @file   PlacePartition.cpp
 * @brief  Live partition of a growing keyframe map into places, with stable ids.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */

#include <mola_map_partition/PlacePartition.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/obs/CObservation.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CObservationRotatingScan.h>
#include <mrpt/obs/CObservationVelodyneScan.h>

#include <algorithm>
#include <cmath>
#include <ctime>
#include <numeric>
#include <set>
#include <tuple>

namespace mola::map_partition
{
namespace
{
double thread_cpu_seconds()
{
  timespec ts{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return static_cast<double>(ts.tv_sec) + 1e-9 * static_cast<double>(ts.tv_nsec);
}

double rotation_angle(const mrpt::poses::CPose3D & a, const mrpt::poses::CPose3D & b)
{
  const mrpt::poses::CPose3D d = b - a;
  const auto & R = d.getRotationMatrix();
  const double c = std::clamp(0.5 * (R(0, 0) + R(1, 1) + R(2, 2) - 1.0), -1.0, 1.0);
  return std::acos(c);
}

// The `maxCount` most similar links (ties: lower node), sorted by node, as
// sm-cli partition keeps them
void keep_best(std::vector<std::pair<uint32_t, double>> & links, std::size_t maxCount)
{
  if (links.size() > maxCount) {
    std::sort(links.begin(), links.end(), [](const auto & a, const auto & b) {
      return a.second > b.second || (a.second == b.second && a.first < b.first);
    });
    links.resize(maxCount);
  }
  std::sort(links.begin(), links.end());
}

// Copies of the observations, so the conversion to points does not touch the
// originals (shared with other threads)
mrpt::obs::CSensoryFrame duplicated(const mrpt::obs::CSensoryFrame & sf)
{
  mrpt::obs::CSensoryFrame out;
  for (const auto & o : sf) {
    if (o) {
      out.insert(std::dynamic_pointer_cast<mrpt::obs::CObservation>(o->duplicateGetSmartPtr()));
    }
  }
  return out;
}

// The sensor of a keyframe in its own frame, as mp2p_icp keyframe signatures
// take it: the mean of its range sensors mounted off the keyframe frame, or
// that frame if there are none (a cloud stored with an identity sensorPose is
// already in the vehicle frame and says nothing about the sensor)
mrpt::math::TPoint3D sensor_offset(const mrpt::obs::CSensoryFrame & sf)
{
  mrpt::math::TPoint3D sum(0, 0, 0);
  std::size_t count = 0;
  for (const auto & obs : sf) {
    if (
      !obs || !(IS_CLASS(*obs, mrpt::obs::CObservationPointCloud) ||
                IS_CLASS(*obs, mrpt::obs::CObservation3DRangeScan) ||
                IS_CLASS(*obs, mrpt::obs::CObservationRotatingScan) ||
                IS_CLASS(*obs, mrpt::obs::CObservationVelodyneScan) ||
                IS_CLASS(*obs, mrpt::obs::CObservation2DRangeScan))) {
      continue;
    }
    const auto t = obs->getSensorPose().translation();
    if (t.norm() > 1e-6) {
      sum += t;
      count++;
    }
  }
  return count == 0 ? sum : sum * (1.0 / static_cast<double>(count));
}

}  // namespace

const char * to_string(PlaceEvent::Type t)
{
  switch (t) {
    case PlaceEvent::Type::Created:
      return "created";
    case PlaceEvent::Type::Split:
      return "split";
    case PlaceEvent::Type::Merged:
      return "merged";
    case PlaceEvent::Type::Closed:
      return "closed";
    case PlaceEvent::Type::Reopened:
      return "reopened";
  }
  return "?";
}

mp2p_icp_filters::SimplemapPartitionParams PlacePartitionParams::default_partition_params()
{
  mp2p_icp_filters::SimplemapPartitionParams p;
  p.partition.max_cut_contrast = 0.5;
  return p;
}

void PlacePartitionParams::load_from_yaml(const mrpt::containers::yaml & c)
{
  const auto get = [&](const char * name, auto & v) {
    if (c.has(name)) {
      v = c[name].as<std::decay_t<decltype(v)>>();
    }
  };
  get("sample_distance", partition.sample_distance);
  get("sample_angle_deg", partition.sample_angle_deg);
  get("decimation_voxel", partition.decimation_voxel);
  get("overlap_voxel", partition.signature.voxel_size);
  get("overlap_max_range", partition.signature.max_range);
  get("min_similarity", partition.graph.min_similarity);
  get("max_ncut", partition.partition.max_ncut);
  get("max_cut_contrast", partition.partition.max_cut_contrast);
  get("min_place_nodes", partition.partition.min_part_size);
  get("max_keyframe_links", partition.max_keyframe_links);
  get("close_after", close_after);
  get("reopen_ncut_increase", reopen_ncut_increase);
  get("audit_boundaries", audit_boundaries);
  get("resignature_distance", resignature_distance);
  get("resignature_angle_deg", resignature_angle_deg);
  get("min_match_fraction", min_match_fraction);
  get("link_keyframes", link_keyframes);
}

PlacePartition::PlacePartition(const PlacePartitionParams & params)
: params_(params), graph_([&] {
    auto gp = params.partition.graph;
    gp.keep_signatures = true;
    return gp;
  }())
{
  ASSERT_GT_(params_.partition.max_keyframe_links, 1UL);
  ASSERT_GT_(params_.min_match_fraction, 0.0);
  ASSERT_GT_(params_.resignature_distance, 0.0);
  ASSERT_GT_(params_.resignature_angle_deg, 0.0);
  pipeline_ = params_.partition.pipeline.empty()
                ? mp2p_icp_filters::decimated_keyframes_pipeline(params_.partition.decimation_voxel)
                : params_.partition.pipeline;
}

void PlacePartition::add_keyframe(
  const mrpt::obs::CSensoryFrame & observations, const mrpt::poses::CPose3D & pose,
  const mrpt::Clock::time_point & stamp)
{
  const auto id = static_cast<uint32_t>(keyframes_.size());
  Keyframe k;
  k.observations = observations;
  k.pose = pose;
  k.sensor_offset = sensor_offset(observations);
  k.stamp = stamp;

  const bool isNode =
    nodes_.empty() ||
    mp2p_icp_filters::keyframe_is_node(keyframes_[nodes_.back().kf].pose, pose, params_.partition);
  if (isNode) {
    k.node = static_cast<int64_t>(nodes_.size());
    nodes_.push_back({id, false, {}, NO_PLACE});
    is_dirty_.push_back(false);
  } else if (params_.link_keyframes) {
    pending_links_.push_back(id);
  } else {
    k.observations.clear();
  }
  keyframes_.push_back(std::move(k));
  kf_place_.push_back(NO_PLACE);
}

void PlacePartition::set_poses(const std::vector<mrpt::poses::CPose3D> & poses)
{
  const std::size_t n = std::min(poses.size(), keyframes_.size());
  for (std::size_t i = 0; i < n; i++) {
    keyframes_[i].pose = poses[i];
  }
  const double maxAngle = mrpt::DEG2RAD(params_.resignature_angle_deg);
  for (uint32_t k = 0; k < graph_.node_count(); k++) {
    auto & nd = nodes_[k];
    if (is_dirty_[k] || nd.kf >= n) {
      continue;
    }
    const auto & p = keyframes_[nd.kf].pose;
    const bool moved =
      (p.translation() - nd.signature_pose.translation()).norm() > params_.resignature_distance ||
      rotation_angle(p, nd.signature_pose) > maxAngle;
    if (moved) {
      is_dirty_[k] = true;
      dirty_nodes_.push_back(k);
    }
  }
}

mp2p_icp_filters::KeyframeSignature PlacePartition::signature_of(uint32_t kf) const
{
  const auto & k = keyframes_.at(kf);
  return mp2p_icp_filters::keyframe_signature_from_observations(
    duplicated(k.observations), k.pose, pipeline_, params_.partition.signature);
}

mrpt::math::TPoint3D PlacePartition::node_signature_sensor(uint32_t node) const
{
  const auto & nd = nodes_.at(node);
  return nd.signature_pose.composePoint(keyframes_.at(nd.kf).sensor_offset);
}

std::size_t PlacePartition::pending() const
{
  return (nodes_.size() - graph_.node_count()) + pending_links_.size() + dirty_nodes_.size();
}

void PlacePartition::do_work(PlaceUpdateStats & st, double maxWorkSeconds, bool all)
{
  const double t0 = thread_cpu_seconds();
  // With a budget, each kind of work gets its share while the others wait,
  // so moved nodes are not starved by a steady flow of new keyframes; time a
  // kind does not use goes to the next ones.
  const bool unlimited = all || maxWorkSeconds <= 0;
  const auto withinBudget = [&](double share) {
    return unlimited || thread_cpu_seconds() - t0 < share * maxWorkSeconds;
  };
  const bool movedWaiting = !dirty_nodes_.empty();
  const bool linksWaiting = !pending_links_.empty();

  // New nodes, in order (the graph numbers them as they come):
  const double newShare = (movedWaiting || linksWaiting) ? 1.0 / 3 : 1.0;
  while (graph_.node_count() < nodes_.size() && withinBudget(newShare)) {
    const auto n = static_cast<uint32_t>(graph_.node_count());
    auto & nd = nodes_[n];
    graph_.add_node(signature_of(nd.kf));
    nd.has_signature = true;
    nd.signature_pose = keyframes_[nd.kf].pose;
    st.new_nodes++;
    graph_changed_ = true;
  }

  // Nodes whose pose moved, in the order they moved:
  const double movedShare = linksWaiting ? 2.0 / 3 : 1.0;
  std::vector<std::pair<uint32_t, mp2p_icp_filters::KeyframeSignature>> batch;
  std::size_t taken = 0;
  for (; taken < dirty_nodes_.size() && withinBudget(movedShare); taken++) {
    const uint32_t n = dirty_nodes_[taken];
    auto & nd = nodes_[n];
    batch.emplace_back(n, signature_of(nd.kf));
    nd.signature_pose = keyframes_[nd.kf].pose;
    is_dirty_[n] = false;
    if (nd.place != NO_PLACE) {
      places_.at(nd.place).revision++;
    }
  }
  dirty_nodes_.erase(dirty_nodes_.begin(), dirty_nodes_.begin() + taken);
  if (!batch.empty()) {
    graph_.update_nodes(batch);
    st.new_signatures += batch.size();
    graph_changed_ = true;
  }

  // Links of other keyframes, once a later node is in the graph (their most
  // similar node is often the next one):
  std::size_t done = 0;
  for (; done < pending_links_.size() && withinBudget(1.0); done++) {
    const uint32_t kf = pending_links_[done];
    const bool ready = all || (graph_.node_count() > 0 && nodes_[graph_.node_count() - 1].kf > kf);
    if (!ready) {
      break;
    }
    auto links = graph_.query(signature_of(kf));
    keep_best(links, params_.partition.max_keyframe_links);
    keyframes_[kf].links = std::move(links);
    keyframes_[kf].observations.clear();
    st.keyframe_links++;
  }
  pending_links_.erase(pending_links_.begin(), pending_links_.begin() + done);
  st.work_seconds += thread_cpu_seconds() - t0;
}

std::map<uint32_t, double> PlacePartition::place_ncuts() const
{
  std::map<uint32_t, double> vol;
  std::map<uint32_t, double> cutw;
  double total = 0;
  for (const auto & e : graph_.edges()) {
    const uint32_t pi = nodes_[e.i].place;
    const uint32_t pj = nodes_[e.j].place;
    vol[pi] += e.w;
    vol[pj] += e.w;
    total += 2 * e.w;
    if (pi != pj) {
      cutw[pi] += e.w;
      cutw[pj] += e.w;
    }
  }
  std::map<uint32_t, double> out;
  for (const auto & [id, p] : places_) {
    const double v = vol.count(id) ? vol.at(id) : 0.0;
    const double c = cutw.count(id) ? cutw.at(id) : 0.0;
    double ncut = 0;
    if (c > 0) {
      ncut = (v > 0 ? c / v : 0.0) + (total - v > 0 ? c / (total - v) : 0.0);
    }
    out[id] = ncut;
  }
  return out;
}

void PlacePartition::cut(const mrpt::Clock::time_point & now, PlaceUpdateStats & st)
{
  const double t0 = thread_cpu_seconds();
  const double maxNcut = params_.partition.partition.max_ncut;

  // Closed places join the cut again when a new node sees them more than
  // anything else (a revisit), or when their surroundings changed enough (a
  // correction that brought other nodes onto them):
  bool reopened = false;
  std::set<uint32_t> reopenedIds;
  {
    const auto reopen = [&](Place & p) {
      reopenedIds.insert(p.id);
      p.closed = false;
      p.revision++;
      reopened = true;
      st.reopened++;
      events_.push_back({PlaceEvent::Type::Reopened, now, p.id, NO_PLACE, p.nodes.size()});
    };
    std::map<uint32_t, std::pair<double, uint32_t>> strongest;  // new node -> (w, neighbor)
    for (const auto & e : graph_.edges()) {
      for (const auto & [a, b] : {std::make_pair(e.i, e.j), std::make_pair(e.j, e.i)}) {
        if (nodes_[a].place != NO_PLACE) {
          continue;
        }
        auto & best = strongest[a];
        if (e.w > best.first) {
          best = {e.w, b};
        }
      }
    }
    for (const auto & [n, best] : strongest) {
      const uint32_t pl = nodes_[best.second].place;
      if (pl != NO_PLACE && places_.at(pl).closed) {
        reopen(places_.at(pl));
      }
    }
    const auto ncuts = place_ncuts();
    for (auto & [id, p] : places_) {
      if (!p.closed) {
        continue;
      }
      const double ncut = ncuts.at(id);
      if (ncut > maxNcut && ncut > p.closed_ncut + params_.reopen_ncut_increase) {
        reopen(p);
      }
    }
    // Boundaries with a closed place that are not clear cuts any more, by the
    // test of the cut itself (e.g. two regions apart only because of a gap in
    // the data, that later keyframes or corrections bridged): both join the cut
    const double maxContrast = params_.partition.partition.max_cut_contrast;
    if (graph_changed_ && maxContrast > 0 && params_.audit_boundaries) {
      std::vector<std::vector<std::pair<uint32_t, double>>> adj(graph_.node_count());
      std::map<std::pair<uint32_t, uint32_t>, double> crossing;
      for (const auto & e : graph_.edges()) {
        adj[e.i].emplace_back(e.j, e.w);
        adj[e.j].emplace_back(e.i, e.w);
        const uint32_t a = nodes_[e.i].place;
        const uint32_t b = nodes_[e.j].place;
        if (a == NO_PLACE || b == NO_PLACE || a == b) {
          continue;
        }
        auto & c = crossing[{std::min(a, b), std::max(a, b)}];
        c = std::max(c, e.w);
      }
      for (const auto & [key, w] : crossing) {
        auto & A = places_.at(key.first);
        auto & B = places_.at(key.second);
        if (!A.closed || !B.closed) {
          // An open place is in the cut anyway, and a closed one next to it
          // rejoins on a revisit (above): only two frozen places are audited
          continue;
        }
        // The typical strongest edge of a node of the two, within the two:
        std::vector<double> nodeBest;
        for (const auto * pl : {&A, &B}) {
          for (const auto n : pl->nodes) {
            double best = 0;
            for (const auto & [m, wm] : adj[n]) {
              const uint32_t pm = nodes_[m].place;
              if (pm == key.first || pm == key.second) {
                best = std::max(best, wm);
              }
            }
            nodeBest.push_back(best);
          }
        }
        const auto mid = nodeBest.begin() + static_cast<std::ptrdiff_t>(nodeBest.size() / 2);
        std::nth_element(nodeBest.begin(), mid, nodeBest.end());
        if (w <= maxContrast * *mid) {
          continue;
        }
        // Once a cut kept the two apart, only a stronger link between them
        // reopens them again (the cut and this test look at different sets
        // of nodes, so they may disagree, and must not loop):
        if (const auto it = audited_.find(key); it != audited_.end() && w <= 1.05 * it->second) {
          continue;
        }
        audited_[key] = w;
        for (auto * pl : {&A, &B}) {
          if (pl->closed) {
            reopen(*pl);
          }
        }
      }
    }
  }
  if (!graph_changed_ && !reopened) {
    st.cut_seconds += thread_cpu_seconds() - t0;
    return;
  }
  graph_changed_ = false;

  // The active nodes: new ones, and those of open places
  const std::size_t nNodes = graph_.node_count();
  std::vector<int64_t> local(nNodes, -1);
  std::vector<uint32_t> active;
  for (uint32_t k = 0; k < nNodes; k++) {
    const uint32_t pl = nodes_[k].place;
    if (pl == NO_PLACE || !places_.at(pl).closed) {
      local[k] = static_cast<int64_t>(active.size());
      active.push_back(k);
    }
  }
  st.active_nodes = active.size();
  if (active.empty()) {
    st.cut_seconds += thread_cpu_seconds() - t0;
    return;
  }
  st.cut = true;

  std::vector<mp2p_icp_filters::WeightedEdge> edges;
  for (const auto & e : graph_.edges()) {
    if (local[e.i] >= 0 && local[e.j] >= 0) {
      edges.push_back({static_cast<uint32_t>(local[e.i]), static_cast<uint32_t>(local[e.j]), e.w});
    }
  }

  // The warm start is kept in graph node ids:
  mp2p_icp_filters::GraphPartitionWarmStart warm;
  for (const auto & [key, vec] : warm_.vectors) {
    const auto [first, depth] = key;
    if (first >= nNodes || local[first] < 0) {
      continue;
    }
    auto & out = warm.vectors[{static_cast<uint32_t>(local[first]), depth}];
    for (const auto & [node, value] : vec) {
      if (node < nNodes && local[node] >= 0) {
        out.emplace_back(static_cast<uint32_t>(local[node]), value);
      }
    }
  }
  std::vector<mp2p_icp_filters::GraphPartInfo> parts;
  const auto labels = mp2p_icp_filters::spectral_partition(
    active.size(), edges, params_.partition.partition, nullptr, &parts, &warm);
  warm_.vectors.clear();
  for (const auto & [key, vec] : warm.vectors) {
    auto & out = warm_.vectors[{active[key.first], key.second}];
    for (const auto & [node, value] : vec) {
      out.emplace_back(active[node], value);
    }
  }

  // Match the parts to the earlier places by shared nodes:
  const std::size_t nParts = parts.size();
  std::vector<std::size_t> partSize(nParts, 0);
  std::map<uint32_t, std::size_t> prevSize;
  std::map<std::pair<std::size_t, uint32_t>, std::size_t> overlap;
  for (std::size_t k = 0; k < active.size(); k++) {
    partSize[labels[k]]++;
    const uint32_t prev = nodes_[active[k]].place;
    if (prev != NO_PLACE) {
      prevSize[prev]++;
      overlap[{labels[k], prev}]++;
    }
  }
  std::vector<std::tuple<std::size_t, std::size_t, uint32_t>> pairs;  // (overlap, part, id)
  for (const auto & [key, ov] : overlap) {
    pairs.emplace_back(ov, key.first, key.second);
  }
  std::sort(pairs.begin(), pairs.end(), [](const auto & a, const auto & b) {
    if (std::get<0>(a) != std::get<0>(b)) {
      return std::get<0>(a) > std::get<0>(b);
    }
    if (std::get<1>(a) != std::get<1>(b)) {
      return std::get<1>(a) < std::get<1>(b);
    }
    return std::get<2>(a) < std::get<2>(b);
  });
  // A part keeps an earlier id if they share enough nodes. Places that were
  // closed before this cut go first, so their keyframes keep their id when
  // the region the robot is in turns out to be the same place:
  const auto eligible = [&](const auto & pr) {
    const auto & [ov, part, id] = pr;
    const double smaller = static_cast<double>(std::min(partSize[part], prevSize.at(id)));
    return static_cast<double>(ov) >= params_.min_match_fraction * smaller;
  };
  std::vector<uint32_t> partId(nParts, NO_PLACE);
  std::set<uint32_t> usedIds;
  for (const bool closedPass : {true, false}) {
    for (const auto & pr : pairs) {
      const auto & [ov, part, id] = pr;
      if (
        partId[part] != NO_PLACE || usedIds.count(id) ||
        (reopenedIds.count(id) > 0) != closedPass) {
        continue;
      }
      if (eligible(pr)) {
        partId[part] = id;
        usedIds.insert(id);
      }
    }
  }
  for (std::size_t part = 0; part < nParts; part++) {
    if (partId[part] != NO_PLACE) {
      continue;
    }
    partId[part] = next_place_id_++;
    // Where most of its earlier nodes were, if anywhere:
    uint32_t from = NO_PLACE;
    for (const auto & [ov, pp, id] : pairs) {
      if (pp == part) {
        from = id;
        break;
      }
    }
    events_.push_back(
      {from == NO_PLACE ? PlaceEvent::Type::Created : PlaceEvent::Type::Split, now, partId[part],
       from, partSize[part]});
  }
  // Earlier places without a part: merged into the one with most of their nodes
  for (const auto & [id, size] : prevSize) {
    if (usedIds.count(id)) {
      continue;
    }
    uint32_t into = NO_PLACE;
    for (const auto & [ov, part, pid] : pairs) {
      if (pid == id) {
        into = partId[part];
        break;
      }
    }
    events_.push_back({PlaceEvent::Type::Merged, now, id, into, size});
  }

  // Commit:
  std::map<uint32_t, std::vector<uint32_t>> members;
  for (std::size_t k = 0; k < active.size(); k++) {
    auto & nd = nodes_[active[k]];
    const uint32_t id = partId[labels[k]];
    if (nd.place != id) {
      st.node_label_changes++;
      nd.place = id;
    }
    members[id].push_back(active[k]);
  }
  // The earlier places in the cut that got no part are gone:
  for (const auto & [id, size] : prevSize) {
    if (!members.count(id)) {
      places_.erase(id);
      removed_places_.push_back(id);
    }
  }
  for (std::size_t part = 0; part < nParts; part++) {
    const uint32_t id = partId[part];
    auto & pl = places_[id];
    auto & nodes = members[id];
    std::sort(nodes.begin(), nodes.end());
    mrpt::Clock::time_point seen;
    for (const auto n : nodes) {
      seen = std::max(seen, keyframes_[nodes_[n].kf].stamp);
    }
    if (pl.id == NO_PLACE || pl.nodes != nodes || pl.unclear != parts[part].unclear) {
      pl.revision++;
    }
    pl.id = id;
    pl.nodes = std::move(nodes);
    pl.unclear = parts[part].unclear;
    pl.closed = false;
    pl.last_seen = std::max(pl.last_seen, seen);
  }
  for (auto it = audited_.begin(); it != audited_.end();) {
    if (!places_.count(it->first.first) || !places_.count(it->first.second)) {
      it = audited_.erase(it);
    } else {
      ++it;
    }
  }
  st.cut_seconds += thread_cpu_seconds() - t0;
}

void PlacePartition::close_stale(const mrpt::Clock::time_point & now)
{
  const auto closeAfter = std::chrono::duration_cast<mrpt::Clock::duration>(
    std::chrono::duration<double>(params_.close_after));
  std::optional<std::map<uint32_t, double>> ncuts;
  for (auto & [id, p] : places_) {
    if (p.closed || now - p.last_seen <= closeAfter) {
      continue;
    }
    if (!ncuts) {
      ncuts = place_ncuts();
    }
    p.closed = true;
    p.closed_ncut = ncuts->at(id);
    p.revision++;
    events_.push_back({PlaceEvent::Type::Closed, now, id, NO_PLACE, p.nodes.size()});
  }
}

uint32_t PlacePartition::keyframe_place_of(std::size_t kf) const
{
  const auto & k = keyframes_[kf];
  if (k.node >= 0) {
    return nodes_[static_cast<std::size_t>(k.node)].place;
  }
  if (k.links && !k.links->empty()) {
    const auto best = std::max_element(k.links->begin(), k.links->end(), [](auto & a, auto & b) {
      return a.second < b.second || (a.second == b.second && a.first > b.first);
    });
    return nodes_[best->first].place;
  }
  return NO_PLACE;  // resolved by the caller from its neighbors in the sequence
}

void PlacePartition::update_keyframe_places(
  PlaceUpdateStats & st, const std::vector<bool> & wasClosedByKf,
  const mrpt::Clock::time_point & now)
{
  const std::size_t N = keyframes_.size();
  std::vector<uint32_t> out(N, NO_PLACE);
  std::vector<bool> has(N, false);
  for (std::size_t k = 0; k < N; k++) {
    out[k] = keyframe_place_of(k);
    has[k] = out[k] != NO_PLACE;
  }
  // Without a place of their own: that of the closest keyframe in the
  // sequence that has one (the earlier one on ties)
  std::vector<int64_t> before(N, -1);
  std::vector<int64_t> after(N, -1);
  for (std::size_t k = 0; k < N; k++) {
    before[k] = has[k] ? static_cast<int64_t>(k) : (k > 0 ? before[k - 1] : -1);
  }
  for (std::size_t k = N; k-- > 0;) {
    after[k] = has[k] ? static_cast<int64_t>(k) : (k + 1 < N ? after[k + 1] : -1);
  }
  for (std::size_t k = 0; k < N; k++) {
    if (has[k]) {
      continue;
    }
    const auto ik = static_cast<int64_t>(k);
    if (before[k] >= 0 && (after[k] < 0 || ik - before[k] <= after[k] - ik)) {
      out[k] = out[static_cast<std::size_t>(before[k])];
    } else if (after[k] >= 0) {
      out[k] = out[static_cast<std::size_t>(after[k])];
    }
  }
  for (std::size_t k = 0; k < N; k++) {
    if (out[k] == kf_place_[k]) {
      continue;
    }
    if (kf_place_[k] == NO_PLACE) {
      const double delay = mrpt::Clock::toDouble(now) - mrpt::Clock::toDouble(keyframes_[k].stamp);
      st.newly_placed++;
      st.placement_delay_mean += delay;
      st.placement_delay_max = std::max(st.placement_delay_max, delay);
    } else {
      st.keyframe_label_changes++;
      if (out[k] == keyframes_[k].previous_place) {
        st.keyframe_flip_backs++;
      }
      keyframes_[k].previous_place = kf_place_[k];
      if (k < wasClosedByKf.size() && wasClosedByKf[k]) {
        st.closed_keyframe_label_changes++;
        keyframes_[k].changed_after_closed = true;
      }
    }
    kf_place_[k] = out[k];
  }
  if (st.newly_placed > 0) {
    st.placement_delay_mean /= static_cast<double>(st.newly_placed);
  }
}

PlaceUpdateStats PlacePartition::update(const mrpt::Clock::time_point & now, double maxWorkSeconds)
{
  PlaceUpdateStats st;
  // Whether the place of each keyframe was closed before this update:
  std::vector<bool> wasClosed(keyframes_.size(), false);
  for (std::size_t k = 0; k < keyframes_.size(); k++) {
    const auto it = places_.find(kf_place_[k]);
    wasClosed[k] = it != places_.end() && it->second.closed;
  }
  do_work(st, maxWorkSeconds, false);
  cut(now, st);
  close_stale(now);
  update_keyframe_places(st, wasClosed, now);
  st.pending = pending();
  return st;
}

PlaceUpdateStats PlacePartition::finish(const mrpt::Clock::time_point & now)
{
  PlaceUpdateStats st;
  std::vector<bool> wasClosed(keyframes_.size(), false);
  for (std::size_t k = 0; k < keyframes_.size(); k++) {
    const auto it = places_.find(kf_place_[k]);
    wasClosed[k] = it != places_.end() && it->second.closed;
  }
  do_work(st, 0, true);
  cut(now, st);
  close_stale(now);
  update_keyframe_places(st, wasClosed, now);
  st.pending = pending();
  return st;
}

std::vector<uint32_t> PlacePartition::take_removed_places()
{
  std::vector<uint32_t> out;
  out.swap(removed_places_);
  return out;
}

std::vector<PlaceEvent> PlacePartition::take_events()
{
  std::vector<PlaceEvent> out;
  out.swap(events_);
  return out;
}

std::size_t PlacePartition::keyframes_changed_after_closed() const
{
  return static_cast<std::size_t>(std::count_if(
    keyframes_.begin(), keyframes_.end(), [](const auto & k) { return k.changed_after_closed; }));
}

mp2p_icp_filters::SimplemapPartition PlacePartition::to_simplemap_partition() const
{
  mp2p_icp_filters::SimplemapPartition out;
  const std::size_t nNodes = graph_.node_count();
  const std::size_t N = keyframes_.size();

  // Submaps: the places, numbered by their lowest node
  std::vector<std::pair<uint32_t, uint32_t>> firstNode;  // (lowest node, id)
  for (const auto & [id, p] : places_) {
    if (!p.nodes.empty()) {
      firstNode.emplace_back(p.nodes.front(), id);
    }
  }
  std::sort(firstNode.begin(), firstNode.end());
  std::map<uint32_t, uint32_t> dense;
  for (const auto & [first, id] : firstNode) {
    const auto & p = places_.at(id);
    dense[id] = static_cast<uint32_t>(out.submap_ids.size());
    out.submap_ids.push_back(id);
    uint32_t flags = 0;
    if (p.unclear) {
      flags |= mp2p_icp_filters::SimplemapPartition::SUBMAP_UNCLEAR;
    }
    if (p.closed) {
      flags |= mp2p_icp_filters::SimplemapPartition::SUBMAP_CLOSED;
    }
    out.submap_flags.push_back(flags);
  }
  const auto denseOf = [&](uint32_t id) -> std::optional<uint32_t> {
    const auto it = dense.find(id);
    return it == dense.end() ? std::nullopt : std::optional<uint32_t>(it->second);
  };

  for (std::size_t n = 0; n < nNodes; n++) {
    out.node_keyframe.push_back(nodes_[n].kf);
    out.node_voxels.push_back(static_cast<uint32_t>(graph_.signature_sizes()[n]));
  }
  out.node_edges = graph_.edges();

  // Node submaps; nodes not cut yet take that of the closest node in the sequence
  std::vector<std::optional<uint32_t>> ns(nNodes);
  for (std::size_t n = 0; n < nNodes; n++) {
    ns[n] = denseOf(nodes_[n].place);
  }
  for (std::size_t n = 0; n < nNodes; n++) {
    if (ns[n]) {
      out.node_submap.push_back(*ns[n]);
      continue;
    }
    std::optional<uint32_t> s;
    for (std::size_t d = 1; d < nNodes && !s; d++) {
      if (n >= d && ns[n - d]) {
        s = ns[n - d];
      } else if (n + d < nNodes && ns[n + d]) {
        s = ns[n + d];
      }
    }
    out.node_submap.push_back(s.value_or(0));
  }

  // Keyframe links: nodes to their most similar nodes (and themselves)
  std::vector<std::vector<std::pair<uint32_t, double>>> nodeLinks(nNodes);
  for (const auto & e : graph_.edges()) {
    nodeLinks[e.i].emplace_back(e.j, e.w);
    nodeLinks[e.j].emplace_back(e.i, e.w);
  }
  out.keyframe_links.resize(N);
  out.keyframe_submap.assign(N, 0);
  for (std::size_t k = 0; k < N; k++) {
    const auto & kf = keyframes_[k];
    if (kf.node >= 0 && static_cast<std::size_t>(kf.node) < nNodes) {
      auto links = nodeLinks[static_cast<std::size_t>(kf.node)];
      keep_best(links, params_.partition.max_keyframe_links - 1);
      links.emplace_back(static_cast<uint32_t>(kf.node), 1.0);
      std::sort(links.begin(), links.end());
      out.keyframe_links[k] = std::move(links);
    } else if (kf.links) {
      out.keyframe_links[k] = *kf.links;
    }
    if (const auto s = denseOf(kf_place_[k]); s) {
      out.keyframe_submap[k] = *s;
    } else if (!out.node_submap.empty()) {
      // Not placed yet: the submap of the closest node in the sequence
      std::size_t best = 0;
      for (std::size_t n = 0; n < nNodes; n++) {
        const auto d = [&](std::size_t m) {
          return nodes_[m].kf > k ? nodes_[m].kf - k : k - nodes_[m].kf;
        };
        if (d(n) < d(best)) {
          best = n;
        }
      }
      out.keyframe_submap[k] = out.node_submap[best];
    }
  }
  return out;
}

}  // namespace mola::map_partition
