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
 * @file   MapPartition.cpp
 * @brief  MOLA module: live place partition of the keyframes of a central map.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */

#include <mola_kernel/GuiWidgetDescription.h>
#include <mola_kernel/interfaces/VizInterface.h>
#include <mola_map_partition/MapPartition.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/format.h>

#include <chrono>
#include <ctime>

namespace mola::map_partition
{
IMPLEMENTS_MRPT_OBJECT(MapPartition, mola::ExecutableBase, mola::map_partition)

namespace
{
double thread_cpu_seconds()
{
  timespec ts{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return static_cast<double>(ts.tv_sec) + 1e-9 * static_cast<double>(ts.tv_nsec);
}

double wall_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

const char * PLACE_OBJECT_PREFIX = "map_partition/place_";

}  // namespace

struct MapPartition::Gui
{
  mola::gui::LiveString::Ptr lbPlaces = std::make_shared<mola::gui::LiveString>(" ");
  mola::gui::LiveString::Ptr lbGraph = std::make_shared<mola::gui::LiveString>(" ");
  mola::gui::LiveString::Ptr lbCpu = std::make_shared<mola::gui::LiveString>(" ");
  std::atomic_bool show{true};
  std::atomic_bool show_labels{true};
  std::atomic_bool height_shading{true};
  std::atomic_bool hide_ceilings{true};
  std::atomic_bool style_changed{false};
  bool window_created = false;
  /// Revision of each place as drawn, and whether its object is visible
  std::map<uint32_t, uint64_t> drawn;
};

MapPartition::MapPartition()
{
  this->setLoggerName("MapPartition");
  ExecutableBase::setModuleInstanceName("MapPartition");
}

MapPartition::~MapPartition()
{
  stop_ = true;
  wakeup_cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
}

void MapPartition::initialize(const mrpt::containers::yaml & cfg)
{
  MRPT_START
  params_ = Parameters();
  mrpt::containers::yaml c = mrpt::containers::yaml::Map();
  if (cfg.has("params")) {
    c = mrpt::containers::yaml(cfg["params"]);
  }
  params_.partition.load_from_yaml(c);
  const auto get = [&](const char * name, auto & v) {
    if (c.has(name)) {
      v = c[name].as<std::decay_t<decltype(v)>>();
    }
  };
  get("update_period", params_.update_period);
  get("cpu_budget", params_.cpu_budget);
  get("max_update_cpu", params_.max_update_cpu);
  get("max_saved_cpu", params_.max_saved_cpu);
  get("map_module", params_.map_module);
  get("show_places", params_.show_places);
  get("final_wait_timeout", params_.final_wait_timeout);
  get("stats_file", params_.stats_file);
  get("events_file", params_.events_file);
  get("point_size", params_.visualization.point_size);
  get("show_labels", params_.visualization.show_labels);
  get("label_height", params_.visualization.label_height);
  get("show_path", params_.visualization.show_path);
  get("path_width", params_.visualization.path_width);
  get("height_shading", params_.visualization.height_shading);
  get("shade_height_min", params_.visualization.shade_height_min);
  get("shade_height_max", params_.visualization.shade_height_max);
  get("shade_min_brightness", params_.visualization.shade_min_brightness);
  get("hide_ceilings", params_.visualization.hide_ceilings);
  get("ceiling_height", params_.visualization.ceiling_height);
  ASSERT_GT_(params_.update_period, 0.0);
  ASSERT_GT_(params_.cpu_budget, 0.0);
  ASSERT_GT_(params_.max_update_cpu, 0.0);
  ASSERT_GT_(params_.max_saved_cpu, 0.0);
  ASSERT_GT_(params_.visualization.shade_height_max, params_.visualization.shade_height_min);

  partition_ = std::make_unique<PlacePartition>(params_.partition);
  params_hash_ = mp2p_icp_filters::partition_params_hash(params_.partition.partition);

  if (!params_.stats_file.empty()) {
    stats_.open(params_.stats_file);
    ASSERTMSG_(stats_.is_open(), "Cannot write stats_file: " + params_.stats_file);
    stats_ << "wall_time,data_time,keyframes,nodes,pending,places,open,closed,unclear,"
              "active_nodes,new_nodes,new_signatures,links,cut,reopened,node_changes,"
              "kf_changes,closed_kf_changes,flip_backs,placed,place_delay_mean,place_delay_max,"
              "work_ms,cut_ms,viz_ms,snapshot_ms,update_ms\n";
  }
  if (!params_.events_file.empty()) {
    events_.open(params_.events_file);
    ASSERTMSG_(events_.is_open(), "Cannot write events_file: " + params_.events_file);
    events_ << "wall_time,data_time,event,place,other,nodes\n";
  }

  worker_ = std::thread([this] { worker_loop(); });
  MRPT_END
}

void MapPartition::spinOnce() {}

bool MapPartition::find_source()
{
  for (const auto & m : findService<mola::SharedKeyframeMap>()) {
    if (!params_.map_module.empty() && m->getModuleInstanceName() != params_.map_module) {
      continue;
    }
    auto map = std::dynamic_pointer_cast<mola::SharedKeyframeMap>(m);
    if (!map) {
      continue;
    }
    if (!map->keyframe_map_snapshot(0)) {
      if (!warned_no_snapshot_from_.count(m->getModuleInstanceName())) {
        MRPT_LOG_WARN_STREAM(
          "The map module '" << m->getModuleInstanceName()
                             << "' gives no snapshot of its keyframes (no read access, or not "
                                "initialized yet)");
        warned_no_snapshot_from_.insert(m->getModuleInstanceName());
      }
      continue;
    }
    source_ = map;
    MRPT_LOG_INFO_STREAM("Partitioning the keyframes of '" << m->getModuleInstanceName() << "'");
    // Registers the key before the map becomes final, so it waits for the
    // last places at the end
    if (!source_->set_keyframe_metadata(mp2p_icp_filters::KEYFRAME_PLACE_KEY, {}, false)) {
      MRPT_LOG_WARN(
        "The map does not take keyframe metadata: the places will not be saved with it");
      warned_no_metadata_ = true;
    }
    return true;
  }
  return false;
}

void MapPartition::gui_initialize()
{
  if (!params_.show_places) {
    return;
  }
  const auto mods = findService<mola::VizInterface>();
  if (mods.empty()) {
    return;
  }
  visualizer_ = std::dynamic_pointer_cast<mola::VizInterface>(mods.front());
  if (!visualizer_) {
    return;
  }
  gui_ = std::make_shared<Gui>();
  gui_->show_labels = params_.visualization.show_labels;
  gui_->height_shading = params_.visualization.height_shading;
  gui_->hide_ceilings = params_.visualization.hide_ceilings;
}

double MapPartition::average_cpu_share() const
{
  const double span = last_update_wall_.load() - first_update_wall_.load();
  return span > 0 ? cpu_used_.load() / span : 0.0;
}

void MapPartition::draw_places(bool redrawAll)
{
  if (!visualizer_ || !gui_) {
    (void)partition_->take_removed_places();  // nobody draws them
    return;
  }
  auto & g = *gui_;
  if (!g.window_created) {
    using namespace mola::gui;
    WindowDescription desc;
    desc.title = "Places";
    desc.position = {360, 700};
    desc.size = {320, 0};
    Tab tab;
    tab.title = "Places";
    tab.widgets.emplace_back(Label{g.lbPlaces});
    tab.widgets.emplace_back(Label{g.lbGraph});
    tab.widgets.emplace_back(Label{g.lbCpu});
    tab.widgets.emplace_back(Separator{});
    auto gp = gui_;
    tab.widgets.emplace_back(CheckBox{"Show places", g.show.load(), [gp](bool v) {
                                        gp->show = v;
                                        gp->style_changed = true;
                                      }});
    tab.widgets.emplace_back(CheckBox{"Place labels", g.show_labels.load(), [gp](bool v) {
                                        gp->show_labels = v;
                                        gp->style_changed = true;
                                      }});
    tab.widgets.emplace_back(CheckBox{"Shade by height", g.height_shading.load(), [gp](bool v) {
                                        gp->height_shading = v;
                                        gp->style_changed = true;
                                      }});
    tab.widgets.emplace_back(CheckBox{"Hide ceilings", g.hide_ceilings.load(), [gp](bool v) {
                                        gp->hide_ceilings = v;
                                        gp->style_changed = true;
                                      }});
    desc.tabs.emplace_back(std::move(tab));
    visualizer_->create_subwindow_from_description(desc);
    g.window_created = true;
  }
  redrawAll = redrawAll || g.style_changed.exchange(false);

  auto vp = params_.visualization;
  vp.show_labels = g.show_labels;
  vp.height_shading = g.height_shading;
  vp.hide_ceilings = g.hide_ceilings;
  const auto & places = partition_->places();
  for (const auto id : partition_->take_removed_places()) {
    visualizer_->update_3d_object(
      PLACE_OBJECT_PREFIX + std::to_string(id), mrpt::viz::CSetOfObjects::Create());
    g.drawn.erase(id);
  }
  for (const auto & [id, place] : places) {
    const auto it = g.drawn.find(id);
    if (!redrawAll && it != g.drawn.end() && it->second == place.revision) {
      continue;
    }
    auto obj =
      g.show ? build_place_object(*partition_, place, vp) : mrpt::viz::CSetOfObjects::Create();
    visualizer_->update_3d_object(PLACE_OBJECT_PREFIX + std::to_string(id), obj);
    g.drawn[id] = place.revision;
  }
}

void MapPartition::write_stats(
  const PlaceUpdateStats & st, double updateCpu, double snapshotCpu, double vizCpu)
{
  std::size_t open = 0;
  std::size_t closed = 0;
  std::size_t unclear = 0;
  for (const auto & [id, p] : partition_->places()) {
    (p.closed ? closed : open)++;
    unclear += p.unclear ? 1 : 0;
  }
  if (gui_) {
    gui_->lbPlaces->set(mrpt::format(
      "Places: %zu (%zu open, %zu closed, %zu unpartitioned)", partition_->places().size(), open,
      closed, unclear));
    gui_->lbGraph->set(mrpt::format(
      "Keyframes: %zu, nodes: %zu, pending: %zu", partition_->keyframe_count(),
      partition_->node_count(), st.pending));
    gui_->lbCpu->set(mrpt::format(
      "CPU: %.1f%% of a core (last update %.0f ms)", 100.0 * average_cpu_share(), 1e3 * updateCpu));
  }
  if (stats_.is_open()) {
    stats_ << mrpt::format(
      "%.3f,%.3f,%zu,%zu,%zu,%zu,%zu,%zu,%zu,%zu,%zu,%zu,%zu,%d,%zu,%zu,%zu,%zu,%zu,%zu,%.3f,%.3f,%"
      ".3f,%.3f,"
      "%.3f,%.3f,%.3f\n",
      wall_seconds(), mrpt::Clock::toDouble(last_stamp_), partition_->keyframe_count(),
      partition_->node_count(), st.pending, partition_->places().size(), open, closed, unclear,
      st.active_nodes, st.new_nodes, st.new_signatures, st.keyframe_links, st.cut ? 1 : 0,
      st.reopened, st.node_label_changes, st.keyframe_label_changes,
      st.closed_keyframe_label_changes, st.keyframe_flip_backs, st.newly_placed,
      st.placement_delay_mean, st.placement_delay_max, 1e3 * st.work_seconds, 1e3 * st.cut_seconds,
      1e3 * vizCpu, 1e3 * snapshotCpu, 1e3 * updateCpu);
    stats_.flush();
  }
  for (const auto & e : partition_->take_events()) {
    MRPT_LOG_DEBUG_FMT(
      "Place %u %s (other: %d, %zu nodes)", e.place, to_string(e.type),
      e.other == NO_PLACE ? -1 : static_cast<int>(e.other), e.nodes);
    if (events_.is_open()) {
      events_ << mrpt::format(
        "%.3f,%.3f,%s,%u,%d,%zu\n", wall_seconds(), mrpt::Clock::toDouble(e.t), to_string(e.type),
        e.place, e.other == NO_PLACE ? -1 : static_cast<int>(e.other), e.nodes);
    }
  }
  if (events_.is_open()) {
    events_.flush();
  }
}

bool MapPartition::step(double cpuSlice, bool * mapIsFinal)
{
  const double t0 = thread_cpu_seconds();
  const auto snap = source_->keyframe_map_snapshot(partition_->keyframe_count());
  if (!snap) {
    return false;
  }
  *mapIsFinal = snap->is_final;
  const std::size_t n0 = partition_->keyframe_count();
  for (std::size_t i = 0; i < snap->observations.size(); i++) {
    const std::size_t id = snap->first_id + i;
    ASSERT_EQUAL_(id, partition_->keyframe_count());
    partition_->add_keyframe(snap->observations[i], snap->poses.at(id), snap->timestamps.at(id));
  }
  if (snap->poses_revision != last_revision_ || partition_->keyframe_count() != n0) {
    partition_->set_poses(snap->poses);
    last_revision_ = snap->poses_revision;
  }
  if (!snap->timestamps.empty()) {
    last_stamp_ = snap->timestamps.back();
  }
  const double t1 = thread_cpu_seconds();

  const auto st = partition_->update(last_stamp_, std::max(1e-4, cpuSlice - (t1 - t0)));
  last_work_done_ = st.new_nodes + st.new_signatures + st.keyframe_links;
  send_places(false);
  const double t2 = thread_cpu_seconds();
  draw_places(false);
  const double t3 = thread_cpu_seconds();
  const double used = t3 - t0;
  cpu_used_ = cpu_used_.load() + used;
  last_update_wall_ = wall_seconds();
  last_cpu_ = used;
  write_stats(st, used, t1 - t0, t3 - t2);
  return true;
}

void MapPartition::send_places(bool lastValues, bool always)
{
  const auto & kfPlace = partition_->keyframe_places();
  const auto & places = partition_->places();
  sent_.resize(kfPlace.size());
  std::map<SharedKeyframeMap::KeyFrameID, mrpt::containers::yaml> changes;
  std::vector<std::pair<std::size_t, std::optional<mp2p_icp_filters::KeyframePlace>>> updates;
  for (std::size_t k = 0; k < kfPlace.size(); k++) {
    std::optional<mp2p_icp_filters::KeyframePlace> now;
    if (const auto it = places.find(kfPlace[k]); it != places.end()) {
      mp2p_icp_filters::KeyframePlace p;
      p.id = kfPlace[k];
      p.flags = (it->second.unclear ? mp2p_icp_filters::SimplemapPartition::SUBMAP_UNCLEAR : 0U) |
                (it->second.closed ? mp2p_icp_filters::SimplemapPartition::SUBMAP_CLOSED : 0U);
      p.params_hash = params_hash_;
      now = p;
    }
    const auto & before = sent_[k];
    const bool same = before.has_value() == now.has_value() &&
                      (!now || (before->id == now->id && before->flags == now->flags));
    if (same) {
      continue;
    }
    // A null value removes the place of a keyframe that lost it
    changes[k] = now ? now->to_yaml() : mrpt::containers::yaml();
    updates.emplace_back(k, now);
  }
  if (changes.empty() && !lastValues && !always) {
    return;
  }
  if (source_->set_keyframe_metadata(mp2p_icp_filters::KEYFRAME_PLACE_KEY, changes, lastValues)) {
    // Only what the map took counts as sent
    for (const auto & [k, now] : updates) {
      sent_[k] = now;
    }
  } else if (!warned_no_metadata_) {
    MRPT_LOG_WARN(
      "The map did not take the places (it keeps no keyframe metadata, or it was already "
      "saved): they will not be saved with it");
    warned_no_metadata_ = true;
  }
}

void MapPartition::finish()
{
  const double t0 = thread_cpu_seconds();
  const auto st = partition_->finish(last_stamp_);
  send_places(true);
  draw_places(false);
  const double used = thread_cpu_seconds() - t0;
  write_stats(st, used, 0, 0);

  std::size_t unclear = 0;
  for (const auto & [id, p] : partition_->places()) {
    unclear += p.unclear ? 1 : 0;
  }
  MRPT_LOG_INFO_STREAM(
    "Final partition: " << partition_->places().size() << " places (" << unclear
                        << " unpartitioned), " << partition_->keyframe_count() << " keyframes, "
                        << partition_->node_count() << " nodes; CPU "
                        << mrpt::format("%.1f%%", 100.0 * average_cpu_share())
                        << " of a core on average; " << partition_->keyframes_changed_after_closed()
                        << " keyframes changed place after it closed");
}

void MapPartition::stop_writing()
{
  if (!source_) {
    return;
  }
  // Whatever happens, the map must hear that this writer is done:
  try {
    finish();
  } catch (const std::exception & e) {
    MRPT_LOG_ERROR_STREAM("Final update failed: " << mrpt::exception_to_str(e));
    try {
      send_places(true);
    } catch (const std::exception & e2) {
      MRPT_LOG_ERROR_STREAM("Could not send the last places: " << mrpt::exception_to_str(e2));
      try {
        source_->set_keyframe_metadata(mp2p_icp_filters::KEYFRAME_PLACE_KEY, {}, true);
      } catch (...) {
        // Nothing else can be done
      }
    }
  }
}

void MapPartition::worker_loop()
{
  double tokens = std::min(1.0, params_.max_saved_cpu);
  double lastWall = wall_seconds();
  bool warnedNoSnapshot = false;
  std::optional<double> finishingSince;
  bool mapIsFinal = false;
  int failures = 0;
  constexpr int MAX_FAILURES_AT_THE_END = 3;

  while (!stop_) {
    {
      std::unique_lock<std::mutex> lk(wakeup_mtx_);
      const double period =
        mapIsFinal ? 0.0
                   : (finishing_ ? std::min(0.25, params_.update_period) : params_.update_period);
      wakeup_cv_.wait_for(
        lk, std::chrono::duration<double>(period), [this] { return stop_.load(); });
    }
    if (stop_) {
      break;
    }
    // Checked outside the try: failures must not hold the end of the run
    const double now = wall_seconds();
    if (finishing_) {
      if (!finishingSince) {
        finishingSince = now;
      }
      if (now - *finishingSince > params_.final_wait_timeout) {
        MRPT_LOG_WARN("The map did not become final in time: sending the places as they are");
        stop_writing();
        break;
      }
    }
    try {
      if (!source_) {
        if (!find_source()) {
          if (!warnedNoSnapshot) {
            MRPT_LOG_WARN("No central map with read access (SharedKeyframeMap) yet: waiting");
            warnedNoSnapshot = true;
          }
          if (finishing_) {
            break;
          }
          continue;
        }
        gui_initialize();
        first_update_wall_ = wall_seconds();
      }

      // CPU budget: saved at cpu_budget per second of wall time, up to
      // max_saved_cpu; not at the end of the run, where the map waits for the
      // last places
      tokens = std::min(params_.max_saved_cpu, tokens + params_.cpu_budget * (now - lastWall));
      lastWall = now;
      const bool ending = mapIsFinal || finishing_;
      if (tokens > 0 || ending) {
        const double slice =
          ending ? params_.max_update_cpu : std::min(tokens, params_.max_update_cpu);
        bool finalNow = false;
        if (step(slice, &finalNow)) {
          tokens -= last_cpu_;
          mapIsFinal = mapIsFinal || finalNow;
        } else if (!ending) {
          continue;
        }
      }
      if (mapIsFinal) {
        // The work left in slices, each one telling the map this writer is
        // still busy (it waits until no write comes for a while), then the
        // final cut. Links of the last keyframes wait for a later node that
        // never comes: only finish() does them, so stop when a slice did
        // nothing.
        if (partition_->pending() > 0 && last_work_done_ > 0) {
          send_places(false, true);
          continue;
        }
        stop_writing();
        break;
      }
      failures = 0;
    } catch (const std::exception & e) {
      MRPT_LOG_ERROR_STREAM("Update failed: " << mrpt::exception_to_str(e));
      if ((finishing_ || mapIsFinal) && ++failures >= MAX_FAILURES_AT_THE_END) {
        MRPT_LOG_ERROR("Giving up the final updates: sending the places as they are");
        stop_writing();
        break;
      }
    }
  }
  finished_ = true;
}

void MapPartition::onQuit()
{
  finishing_ = true;
  wakeup_cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
}

}  // namespace mola::map_partition
