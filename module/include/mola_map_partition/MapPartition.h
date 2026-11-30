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
 * @file   MapPartition.h
 * @brief  MOLA module: live place partition of the keyframes of a central map.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */
#pragma once

#include <mola_kernel/interfaces/ExecutableBase.h>
#include <mola_kernel/interfaces/SharedKeyframeMap.h>
#include <mola_map_partition/PlacePartition.h>
#include <mola_map_partition/PlaceVisualization.h>

#include <atomic>
#include <condition_variable>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#if !defined(MOLA_KERNEL_SHARED_KEYFRAME_MAP_HAS_SNAPSHOT) || \
  !defined(MOLA_KERNEL_SHARED_KEYFRAME_MAP_HAS_METADATA)
#error \
  "mola_map_partition needs a mola_kernel with SharedKeyframeMap::keyframe_map_snapshot() and set_keyframe_metadata()"
#endif

namespace mola
{
class VizInterface;
}

namespace mola::map_partition
{
/** Live place partition of a central keyframe map (e.g. mola_mapper): finds
 *  the map through `SharedKeyframeMap::keyframe_map_snapshot()`, and in a
 *  thread of its own, about once per `update_period`, takes the new keyframes
 *  and the current poses, updates a PlacePartition within a CPU budget, draws
 *  the places through VizInterface (one stable color per place id), and keeps
 *  the place of each keyframe in the map's keyframe metadata
 *  (`SharedKeyframeMap::set_keyframe_metadata()`, key `place`: id, flags and
 *  a hash of the partition parameters), changed as re-cuts change places. The
 *  map saves the values current at its end: the final ones, sent once the map
 *  is final.
 *
 *  It never calls into the map with locks of its own held, and the map only
 *  holds its lock to copy, so it does not block the mapper. Nothing is fed
 *  back to the map or to any estimator.
 */
class MapPartition : public mola::ExecutableBase
{
  DEFINE_MRPT_OBJECT(MapPartition, mola::map_partition)

public:
  MapPartition();
  ~MapPartition() override;

  MapPartition(const MapPartition &) = delete;
  MapPartition & operator=(const MapPartition &) = delete;
  MapPartition(MapPartition &&) = delete;
  MapPartition & operator=(MapPartition &&) = delete;

  struct Parameters
  {
    PlacePartitionParams partition;
    PlaceVisualizationParams visualization;

    /// Wall time between updates [s]
    double update_period = 1.0;
    /// Average CPU of the updates, as a share of one core
    double cpu_budget = 0.10;
    /// CPU an update may take at most [s], when budget was saved before
    double max_update_cpu = 0.5;
    /// CPU budget that can be saved for later updates [s]
    double max_saved_cpu = 5.0;

    /// Name of the module with the map (empty: the first one offering read access)
    std::string map_module;

    /// Draw the places, if there is a visualizer
    bool show_places = true;

    /// Wait at most this long [s] at the end for the map to be final
    double final_wait_timeout = 900.0;

    /// Optional CSV with one line per update (timing, counts, label changes)
    std::string stats_file;
    /// Optional CSV with the place events (created, split, merged, closed, reopened)
    std::string events_file;
  };

  /** @name Module API
   * @{ */
  void initialize(const mrpt::containers::yaml & cfg) override;
  void spinOnce() override;
  /// Waits for the map to be final (bounded), then sends the final places.
  void onQuit() override;
  /** @} */

  [[nodiscard]] const Parameters & parameters() const { return params_; }

  /// Average CPU share of one core spent so far by the updates
  [[nodiscard]] double average_cpu_share() const;

  /// Whether the final places were sent (or the end was reached without a map)
  [[nodiscard]] bool finished() const { return finished_.load(); }

private:
  Parameters params_;
  std::unique_ptr<PlacePartition> partition_;  // only used by the worker thread

  std::shared_ptr<mola::SharedKeyframeMap> source_;
  std::shared_ptr<mola::VizInterface> visualizer_;

  std::thread worker_;
  std::mutex wakeup_mtx_;
  std::condition_variable wakeup_cv_;
  std::atomic_bool stop_{false};
  std::atomic_bool finishing_{false};
  std::atomic_bool finished_{false};

  /// CPU used by the updates and the wall time since the first one, for the average
  std::atomic<double> cpu_used_{0};
  std::atomic<double> first_update_wall_{0};
  std::atomic<double> last_update_wall_{0};

  struct Gui;
  std::shared_ptr<Gui> gui_;

  std::ofstream stats_;
  std::ofstream events_;

  // Worker thread only:
  mrpt::Clock::time_point last_stamp_;  ///< newest keyframe time (data time)
  uint64_t last_revision_ = std::numeric_limits<uint64_t>::max();
  double last_cpu_ = 0;  ///< CPU of the last update [s]
  /// Signatures and links the last update made (0: nothing a budgeted update can do)
  std::size_t last_work_done_ = 0;
  /// Place of each keyframe as last sent to the map's keyframe metadata
  std::vector<std::optional<mp2p_icp_filters::KeyframePlace>> sent_;
  uint32_t params_hash_ = 0;
  bool warned_no_metadata_ = false;
  std::set<std::string> warned_no_snapshot_from_;

  void worker_loop();
  bool find_source();
  /** One update: new keyframes and poses from the map, then the partition
   *  within `cpuSlice` [s] of work. Returns false if the map gave nothing. */
  bool step(double cpuSlice, bool * mapIsFinal);
  /// The last update, and the final places sent to the map
  void finish();
  /** finish(), and if it fails, at least the end of this writer
   *  (`lastValues`) to the map, so it does not wait for it */
  void stop_writing();
  /** Sends the keyframes whose place changed since the last call to the
   *  map's keyframe metadata; with `always`, also when nothing changed (the
   *  map waits for writers that keep writing). */
  void send_places(bool lastValues, bool always = false);
  void draw_places(bool redrawAll);
  void gui_initialize();
  void write_stats(
    const PlaceUpdateStats & st, double updateCpu, double snapshotCpu, double vizCpu);
};

}  // namespace mola::map_partition
