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
 * @file   mola-map-partition-replay.cpp
 * @brief  Runs the live place partition over a recorded map, reproducibly.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */

#include <mola_map_partition/PlacePartition.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/math/CQuaternion.h>
#include <mrpt/system/filesystem.h>

#if defined(MOLA_MAP_PARTITION_HAS_MAPPER)
#include <mola_mapper/Mapper.h>
#include <mola_mapper/MapperReplay.h>
#include <tbb/global_control.h>
#endif

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using mola::map_partition::PlacePartition;
using mola::map_partition::PlacePartitionParams;
using mola::map_partition::PlaceUpdateStats;

namespace
{
void usage()
{
  std::cerr
    << "Usage: mola-map-partition-replay OUTPUT_DIR (--simplemap MAP | --mapper-input LOG "
       "MAPPER_YAML) [options]\n"
       "       mola-map-partition-replay OUTPUT_DIR --places-from MAP\n"
       "  The second form only writes OUTPUT_DIR/places.csv from the places stored in the\n"
       "  keyframe metadata of MAP (e.g. the simplemap of a live run, to score it).\n"
       "  Runs the live place partition over a map as it grows, in data time, and writes\n"
       "  OUTPUT_DIR/places.csv (keyframe, place id, flags), stats.csv (one line per update)\n"
       "  and events.csv.\n"
       "  --simplemap MAP       keyframes of a simple-map, in order, with their final poses\n"
       "  --mapper-input LOG Y  a recorded mola_mapper input (MOLA_MAPPER_RECORD_INPUT),\n"
       "                        replayed by a mapper with the parameters in Y: keyframes\n"
       "                        and pose updates (loop closures, GNSS) as in a live run\n"
       "Options:\n"
       "  --params FILE         partition parameters (the `params` of the module YAML)\n"
       "  --period S            data time between updates [s] (default: 1)\n"
       "  --budget S            CPU time for signatures per update [s] (default: 0, no limit)\n"
       "  --save-simplemap      also writes OUTPUT_DIR/map.simplemap: the final map, with the\n"
       "                        place of each keyframe in its metadata\n"
       "  --offline             also writes OUTPUT_DIR/offline.csv: sm-cli partition's result on\n"
       "                        the final map, with the same parameters\n"
       "  --threads N           threads of the mapper replay (default: 1, bit-exact)\n";
}

// Keyframe stamp: its first observation with a valid one
mrpt::Clock::time_point first_stamp(const mrpt::obs::CSensoryFrame & sf)
{
  for (const auto & o : sf) {
    if (o && o->timestamp != mrpt::Clock::time_point()) {
      return o->timestamp;
    }
  }
  return {};
}

// One line per keyframe: index, place (submap) id, flags
void write_places_csv(const mp2p_icp_filters::SimplemapPartition & p, const std::string & file)
{
  std::ofstream f(file);
  ASSERTMSG_(f.is_open(), "Cannot write " + file);
  f << "keyframe,place,flags\n";
  for (std::size_t k = 0; k < p.keyframe_count(); k++) {
    const auto s = p.keyframe_submap[k];
    f << k << "," << (p.submap_ids.empty() ? s : p.submap_ids.at(s)) << ","
      << (p.submap_flags.empty() ? 0U : p.submap_flags.at(s)) << "\n";
  }
}

// places.csv from the places stored in the keyframe metadata of a simplemap
int write_stored_places_csv(const std::string & mapFile, const std::string & file)
{
  mrpt::maps::CSimpleMap sm;
  ASSERTMSG_(sm.loadFromFile(mapFile), "Cannot read " + mapFile);
  std::ofstream f(file);
  ASSERTMSG_(f.is_open(), "Cannot write " + file);
  f << "keyframe,place,flags\n";
  std::size_t without = 0;
  for (std::size_t k = 0; k < sm.size(); k++) {
    const auto & sf = sm.get(k).sf;
    const auto p = sf ? mp2p_icp_filters::KeyframePlace::FromKeyframe(*sf) : std::nullopt;
    if (!p) {
      without++;
      continue;  // scored as unlabeled
    }
    f << k << "," << p->id << "," << p->flags << "\n";
  }
  std::cout << "Places of " << (sm.size() - without) << " of " << sm.size()
            << " keyframes written to " << file << "\n";
  return 0;
}

struct Stats
{
  std::ofstream file;
  std::size_t updates = 0;
  double cpuTotal = 0;
  std::vector<double> cpuPerUpdate;

  explicit Stats(const std::string & f) : file(f)
  {
    ASSERTMSG_(file.is_open(), "Cannot write " + f);
    file << "data_time,keyframes,nodes,pending,places,open,closed,unclear,active_nodes,"
            "new_nodes,new_signatures,links,cut,reopened,node_changes,kf_changes,"
            "closed_kf_changes,flip_backs,placed,place_delay_mean,place_delay_max,work_ms,cut_ms\n";
  }
  void add(const PlacePartition & p, double t, const PlaceUpdateStats & st)
  {
    std::size_t open = 0;
    std::size_t closed = 0;
    std::size_t unclear = 0;
    for (const auto & [id, pl] : p.places()) {
      (pl.closed ? closed : open)++;
      unclear += pl.unclear ? 1 : 0;
    }
    const double cpu = st.work_seconds + st.cut_seconds;
    cpuTotal += cpu;
    cpuPerUpdate.push_back(cpu);
    updates++;
    file << mrpt::format(
      "%.3f,%zu,%zu,%zu,%zu,%zu,%zu,%zu,%zu,%zu,%zu,%zu,%d,%zu,%zu,%zu,%zu,%zu,%zu,%.3f,%.3f,%.3f,%"
      ".3f\n",
      t, p.keyframe_count(), p.node_count(), st.pending, p.places().size(), open, closed, unclear,
      st.active_nodes, st.new_nodes, st.new_signatures, st.keyframe_links, st.cut ? 1 : 0,
      st.reopened, st.node_label_changes, st.keyframe_label_changes,
      st.closed_keyframe_label_changes, st.keyframe_flip_backs, st.newly_placed,
      st.placement_delay_mean, st.placement_delay_max, 1e3 * st.work_seconds, 1e3 * st.cut_seconds);
  }
};

void write_events(std::ofstream & f, PlacePartition & p)
{
  for (const auto & e : p.take_events()) {
    f << mrpt::format(
      "%.3f,%s,%u,%d,%zu\n", mrpt::Clock::toDouble(e.t), to_string(e.type), e.place,
      e.other == mola::map_partition::NO_PLACE ? -1 : static_cast<int>(e.other), e.nodes);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    if (argc < 3) {
      usage();
      return 1;
    }
    const std::string outDir = argv[1];
    std::string simplemapFile;
    std::string placesFrom;
    std::string mapperInput;
    std::string mapperYaml;
    std::string paramsFile;
    double period = 1.0;
    double budget = 0;
    bool saveSimplemap = false;
    bool offline = false;
    int threads = 1;
    for (int i = 2; i < argc; i++) {
      const std::string a = argv[i];
      if (a == "--simplemap" && i + 1 < argc) {
        simplemapFile = argv[++i];
      } else if (a == "--places-from" && i + 1 < argc) {
        placesFrom = argv[++i];
      } else if (a == "--mapper-input" && i + 2 < argc) {
        mapperInput = argv[++i];
        mapperYaml = argv[++i];
      } else if (a == "--params" && i + 1 < argc) {
        paramsFile = argv[++i];
      } else if (a == "--period" && i + 1 < argc) {
        period = std::stod(argv[++i]);
      } else if (a == "--budget" && i + 1 < argc) {
        budget = std::stod(argv[++i]);
      } else if (a == "--save-simplemap") {
        saveSimplemap = true;
      } else if (a == "--offline") {
        offline = true;
      } else if (a == "--threads" && i + 1 < argc) {
        threads = std::max(1, std::stoi(argv[++i]));
      } else {
        usage();
        return 1;
      }
    }
    std::filesystem::create_directories(outDir);
    const auto out = [&](const std::string & name) {
      return mrpt::system::pathJoin({outDir, name});
    };
    if (!placesFrom.empty()) {
      ASSERTMSG_(
        simplemapFile.empty() && mapperInput.empty(),
        "--places-from goes alone (no --simplemap or --mapper-input)");
      return write_stored_places_csv(placesFrom, out("places.csv"));
    }
    ASSERTMSG_(
      simplemapFile.empty() != mapperInput.empty(), "Give one of --simplemap or --mapper-input");

    PlacePartitionParams params;
    if (!paramsFile.empty()) {
      const auto y = mola::load_yaml_file(paramsFile);
      params.load_from_yaml(y.has("params") ? mrpt::containers::yaml(y["params"]) : y);
    }
    PlacePartition partition(params);
    Stats stats(out("stats.csv"));
    std::ofstream events(out("events.csv"));
    events << "data_time,event,place,other,nodes\n";

    std::optional<mrpt::Clock::time_point> lastUpdate;
    const auto maybeUpdate = [&](const mrpt::Clock::time_point & now) {
      if (lastUpdate && mrpt::Clock::toDouble(now) - mrpt::Clock::toDouble(*lastUpdate) < period) {
        return;
      }
      lastUpdate = now;
      const auto st = partition.update(now, budget);
      stats.add(partition, mrpt::Clock::toDouble(now), st);
      write_events(events, partition);
    };

    const auto wall0 = std::chrono::steady_clock::now();
    mrpt::Clock::time_point lastStamp;
    mrpt::maps::CSimpleMap finalMap;

    if (!simplemapFile.empty()) {
      ASSERTMSG_(finalMap.loadFromFile(simplemapFile), "Cannot read " + simplemapFile);
      // Keyframe times and poses (e.g. to look up ground truth labels):
      std::ofstream tum(out("keyframes.tum"));
      for (const auto & [pose, sf, twist] : finalMap) {
        ASSERT_(pose && sf);
        lastStamp = first_stamp(*sf);
        const auto p = pose->getMeanVal().asTPose();
        mrpt::math::CQuaternionDouble q;
        pose->getMeanVal().getAsQuaternion(q);
        tum << mrpt::format(
          "%.6f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n", mrpt::Clock::toDouble(lastStamp), p.x, p.y,
          p.z, q.x(), q.y(), q.z(), q.r());
        partition.add_keyframe(*sf, pose->getMeanVal(), lastStamp);
        maybeUpdate(lastStamp);
      }
    } else {
#if defined(MOLA_MAP_PARTITION_HAS_MAPPER)
      const tbb::global_control tbbThreads(
        tbb::global_control::max_allowed_parallelism, static_cast<std::size_t>(threads));
      if (threads == 1) {
        ::setenv("OMP_NUM_THREADS", "1", 0);
        ::setenv("LC_DETERMINISTIC", "true", 0);
      }
      auto cfg = mola::load_yaml_file(mapperYaml);
      ASSERTMSG_(cfg.has("params"), "The mapper YAML must have a `params` entry.");
      auto p = cfg["params"];
      p["enable_optimizer_thread"] = false;
      p["enable_loop_closure_thread"] = false;
      p["record_input"] = std::string();
      p["output_tum_trajectory"] = out("mapper.tum");
      p["output_loop_closures"] = out("loops.txt");
      p["output_simplemap"] = std::string();  // saved below, with the places
      p["output_georeference"] = std::string();
      p["output_graph_input"] = std::string();
      p["output_state_estimator_tum"] = std::string();
      p["output_state_estimator_georeference"] = std::string();
      mrpt::containers::yaml mapperCfg = mrpt::containers::yaml::Map();
      mapperCfg["params"] = p;
      mola::mapper::Mapper mapper;
      mapper.setMinLoggingLevel(mrpt::system::LVL_WARN);
      mapper.initialize(mapperCfg);

      std::uint64_t revision = std::numeric_limits<std::uint64_t>::max();
      const auto feed = [&]() {
        const auto snap = mapper.keyframe_map_snapshot(partition.keyframe_count());
        ASSERT_(snap);
        for (std::size_t i = 0; i < snap->observations.size(); i++) {
          const auto id = snap->first_id + i;
          partition.add_keyframe(
            snap->observations[i], snap->poses.at(id), snap->timestamps.at(id));
        }
        if (snap->poses_revision != revision || !snap->observations.empty()) {
          partition.set_poses(snap->poses);
          revision = snap->poses_revision;
        }
        if (!snap->timestamps.empty()) {
          lastStamp = snap->timestamps.back();
        }
        return snap->is_final;
      };
      mola::mapper::ReplayOptions opts;
      opts.on_keyframe = [&](std::size_t) {
        const auto snap = mapper.keyframe_map_snapshot(mapper.keyframe_count());
        if (!snap || snap->timestamps.empty()) {
          return;
        }
        const auto now = snap->timestamps.back();
        if (
          lastUpdate && mrpt::Clock::toDouble(now) - mrpt::Clock::toDouble(*lastUpdate) < period) {
          return;
        }
        feed();
        maybeUpdate(lastStamp);
      };
      const auto rs = mola::mapper::replay_mapper_input(mapper, mapperInput, opts);
      mapper.finalize();
      ASSERT_(feed());
      if (offline || saveSimplemap) {
        finalMap = mapper.simple_map();
      }
      std::cout << "Mapper replay: " << rs.keyframes << " keyframes, " << rs.solves << " solves, "
                << mapper.loop_closure_count() << " loops\n";
#else
      THROW_EXCEPTION("Built without mola_mapper: --mapper-input is not available");
#endif
    }

    if (offline && !finalMap.empty()) {
      write_places_csv(
        mp2p_icp_filters::partition_simplemap(finalMap, params.partition), out("offline.csv"));
    }
    const auto st = partition.finish(lastStamp);
    stats.add(partition, mrpt::Clock::toDouble(lastStamp), st);
    write_events(events, partition);
    const auto live = partition.to_simplemap_partition();
    write_places_csv(live, out("places.csv"));
    const double wall =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();

    if (saveSimplemap && !finalMap.empty()) {
      // As the module does through the map: the place of each keyframe in its metadata
      mp2p_icp_filters::write_keyframe_places(
        finalMap, live, mp2p_icp_filters::partition_params_hash(params.partition));
      ASSERT_(finalMap.saveToFile(out("map.simplemap")));
    }

    // Summary
    auto cpu = stats.cpuPerUpdate;
    cpu.pop_back();  // the final pass
    std::sort(cpu.begin(), cpu.end());
    const auto pct = [&](double q) {
      return cpu.empty() ? 0.0
                         : cpu[std::min(cpu.size() - 1, static_cast<std::size_t>(q * cpu.size()))];
    };
    double mean = 0;
    for (const auto c : cpu) {
      mean += c;
    }
    mean = cpu.empty() ? 0.0 : mean / static_cast<double>(cpu.size());
    std::size_t unclear = 0;
    std::size_t closed = 0;
    for (const auto & [id, p] : partition.places()) {
      unclear += p.unclear ? 1 : 0;
      closed += p.closed ? 1 : 0;
    }
    std::ofstream summary(out("summary.yaml"));
    summary << "keyframes: " << partition.keyframe_count() << "\n"
            << "nodes: " << partition.node_count() << "\n"
            << "places: " << partition.places().size() << "\n"
            << "places_unclear: " << unclear << "\n"
            << "places_closed: " << closed << "\n"
            << "updates: " << cpu.size() << "\n"
            << "cpu_mean_ms: " << 1e3 * mean << "\n"
            << "cpu_p50_ms: " << 1e3 * pct(0.5) << "\n"
            << "cpu_p99_ms: " << 1e3 * pct(0.99) << "\n"
            << "cpu_max_ms: " << 1e3 * (cpu.empty() ? 0.0 : cpu.back()) << "\n"
            << "cpu_final_ms: " << 1e3 * stats.cpuPerUpdate.back() << "\n"
            << "cpu_total_s: " << stats.cpuTotal << "\n"
            << "keyframes_changed_after_closed: " << partition.keyframes_changed_after_closed()
            << "\n"
            << "wall_s: " << wall << "\n";
    std::cout << "Places: " << partition.places().size() << " (" << unclear << " unpartitioned, "
              << closed << " closed), " << partition.keyframe_count() << " keyframes, "
              << partition.node_count() << " nodes; CPU per update mean " << 1e3 * mean
              << " ms, p99 " << 1e3 * pct(0.99) << " ms; outputs in " << outDir << "\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
