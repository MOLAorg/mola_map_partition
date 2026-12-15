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
 * @file   test-map-partition-module.cpp
 * @brief  The MOLA module against a fake central map: thread, budget, final save
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */

#include <mola_kernel/MinimalModuleContainer.h>
#include <mola_map_partition/MapPartition.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/system/filesystem.h>

#include <chrono>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <thread>

#include "synthetic_world.h"

namespace mmp_test
{
// A central map with read access, fed by the test
class FakeMap : public mola::ExecutableBase, public mola::SharedKeyframeMap
{
  DEFINE_MRPT_OBJECT(FakeMap, mmp_test)

public:
  void initialize(const mrpt::containers::yaml &) override {}
  void spinOnce() override {}

  std::optional<KeyFrameID> requestInsertKeyframe(const KeyframeInsertRequest & req) override
  {
    std::lock_guard<std::mutex> lck(mtx_);
    kfs_.push_back(req);
    return kfs_.size() - 1;
  }
  void set_final(const std::string & mapFile)
  {
    std::lock_guard<std::mutex> lck(mtx_);
    final_ = true;
    map_file_ = mapFile;
  }
  std::optional<KeyframeMapSnapshot> keyframe_map_snapshot(KeyFrameID firstId) const override
  {
    std::lock_guard<std::mutex> lck(mtx_);
    KeyframeMapSnapshot s;
    s.first_id = firstId;
    s.is_final = final_;
    s.map_file = map_file_;
    for (std::size_t i = 0; i < kfs_.size(); i++) {
      s.poses.push_back(kfs_[i].pose_in_source.mean);
      s.timestamps.push_back(kfs_[i].timestamp);
      if (i >= firstId) {
        s.observations.push_back(kfs_[i].observations);
      }
    }
    return s;
  }
  bool set_keyframe_metadata(
    const std::string & key, const std::map<KeyFrameID, mrpt::containers::yaml> & values,
    bool lastValues) override
  {
    std::lock_guard<std::mutex> lck(mtx_);
    // Contract violations are counted, not thrown (the module catches errors)
    if (last_ || key.empty()) {
      violations_++;
    }
    if (calls_ == 0 && !values.empty()) {
      violations_++;  // the key must be registered before any value
    }
    calls_++;
    if (!accept_) {
      return false;
    }
    for (const auto & [id, v] : values) {
      if (id >= kfs_.size()) {
        violations_++;
        continue;
      }
      if (v.isNullNode()) {
        metadata_[id].erase(key);
      } else {
        metadata_[id][key] = v;
      }
    }
    last_ = lastValues;
    return true;
  }
  /// The place of each keyframe in its metadata, if any
  std::vector<std::optional<mp2p_icp_filters::KeyframePlace>> places() const
  {
    std::lock_guard<std::mutex> lck(mtx_);
    std::vector<std::optional<mp2p_icp_filters::KeyframePlace>> out(kfs_.size());
    for (const auto & [id, entries] : metadata_) {
      mrpt::containers::yaml md = mrpt::containers::yaml::Map();
      for (const auto & [k, v] : entries) {
        md[k] = v;
      }
      out.at(id) = mp2p_icp_filters::KeyframePlace::FromMetadata(md);
    }
    return out;
  }
  bool last_ = false;
  std::size_t calls_ = 0;
  std::size_t violations_ = 0;
  bool accept_ = true;  ///< false: a map that keeps no keyframe metadata

private:
  mutable std::mutex mtx_;
  std::vector<KeyframeInsertRequest> kfs_;
  bool final_ = false;
  std::string map_file_;
  std::map<KeyFrameID, std::map<std::string, mrpt::containers::yaml>> metadata_;
};

}  // namespace mmp_test

IMPLEMENTS_MRPT_OBJECT(FakeMap, mola::ExecutableBase, mmp_test)

namespace
{
using mmp_test::FakeMap;

void test_module_end_to_end(bool mapAccepts)
{
  auto map = std::make_shared<FakeMap>();
  map->accept_ = mapAccepts;
  auto mod = std::make_shared<mola::map_partition::MapPartition>();
  mola::MinimalModuleContainer container({map, mod});

  const auto dir = mrpt::system::getTempFileName() + "_map_partition";
  mrpt::system::createDirectory(dir);
  const std::string mapFile = dir + "/map.simplemap";
  const std::string stats = dir + "/stats.csv";

  auto cfg = mrpt::containers::yaml::FromText(mrpt::format(
    R"(
params:
  update_period: 0.02
  cpu_budget: 0.5
  sample_distance: 1.0
  min_place_nodes: 3
  close_after: 20.0
  stats_file: '%s'
)",
    stats.c_str()));
  mod->setMinLoggingLevel(mrpt::system::LVL_WARN);
  mod->initialize(cfg);

  const auto kfs = synthetic::three_rooms();
  for (const auto & k : kfs) {
    mola::SharedKeyframeMap::KeyframeInsertRequest req;
    req.timestamp = mrpt::Clock::fromDouble(k.t);
    req.source_frame_id = "odom_kf";
    req.pose_in_source.mean = k.pose;
    req.observations = k.sf;
    map->requestInsertKeyframe(req);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  map->set_final(mapFile);
  mod->onQuit();
  ASSERT_(mod->finished());
  ASSERT_EQUAL_(map->violations_, 0UL);
  if (!mapAccepts) {
    // It still runs and quits; nothing is stored
    ASSERT_GE_(map->calls_, 1UL);
    std::cout << "Module with a map that keeps no metadata: OK\n";
    mrpt::system::deleteFilesInDirectory(dir, true);
    return;
  }

  // Every keyframe has its place in the map's keyframe metadata, sent with
  // the last values: three places, the first rooms closed by the end
  ASSERT_(map->last_);
  ASSERT_GT_(map->calls_, 1UL);
  const auto places = map->places();
  ASSERT_EQUAL_(places.size(), kfs.size());
  std::set<uint32_t> ids;
  std::set<uint32_t> closed;
  for (const auto & p : places) {
    ASSERT_(p.has_value());
    ASSERT_EQUAL_(
      p->params_hash,
      mp2p_icp_filters::partition_params_hash(mod->parameters().partition.partition));
    ids.insert(p->id);
    if (p->flags & mp2p_icp_filters::SimplemapPartition::SUBMAP_CLOSED) {
      closed.insert(p->id);
    }
  }
  ASSERT_EQUAL_(ids.size(), 3UL);
  ASSERT_GE_(closed.size(), 1UL);
  ASSERT_FILE_EXISTS_(stats);
  ASSERT_GT_(mod->average_cpu_share(), 0.0);
  std::cout << "Module end to end: OK (CPU " << 100.0 * mod->average_cpu_share()
            << " % of a core)\n";
  mrpt::system::deleteFilesInDirectory(dir, true);
}

// No map with read access: the module waits, and quits cleanly
void test_module_without_map()
{
  auto mod = std::make_shared<mola::map_partition::MapPartition>();
  mola::MinimalModuleContainer container({mod});
  mod->setMinLoggingLevel(mrpt::system::LVL_ERROR);
  mod->initialize(mrpt::containers::yaml::FromText("params:\n  update_period: 0.01\n"));
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  mod->onQuit();
  ASSERT_(mod->finished());
  std::cout << "Module without a map: OK\n";
}

// Shade heights in the wrong order are refused at start
void test_bad_shade_heights()
{
  auto mod = std::make_shared<mola::map_partition::MapPartition>();
  mola::MinimalModuleContainer container({mod});
  mod->setMinLoggingLevel(mrpt::system::LVL_ERROR);
  bool thrown = false;
  try {
    mod->initialize(mrpt::containers::yaml::FromText(
      "params:\n  shade_height_min: 1.0\n  shade_height_max: -2.0\n"));
  } catch (const std::exception &) {
    thrown = true;
  }
  ASSERT_(thrown);
  std::cout << "Shade heights in the wrong order refused: OK\n";
}

}  // namespace

int main()
{
  try {
    test_module_end_to_end(true);
    test_module_end_to_end(false);
    test_module_without_map();
    test_bad_shade_heights();
    std::cout << "All tests passed.\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
