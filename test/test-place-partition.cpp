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
 * @file   test-place-partition.cpp
 * @brief  Unit tests of the live place partition
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */

#include <mola_map_partition/PlacePartition.h>
#include <mola_map_partition/PlaceVisualization.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/viz/CPointCloudColoured.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <vector>

#include "synthetic_world.h"

using namespace mola::map_partition;

namespace
{
PlacePartitionParams room_params()
{
  PlacePartitionParams p;
  p.partition.sample_distance = 1.0;
  p.partition.partition.min_part_size = 3;
  p.close_after = 20.0;
  return p;
}

// Feeds the keyframes one by one, updating after each
void feed(
  PlacePartition & pp, const std::vector<synthetic::Keyframe> & kfs, std::size_t first,
  std::size_t last)
{
  for (std::size_t k = first; k < last; k++) {
    pp.add_keyframe(kfs[k].sf, kfs[k].pose, mrpt::Clock::fromDouble(kfs[k].t));
    pp.update(mrpt::Clock::fromDouble(kfs[k].t));
  }
}

// The keyframes of each room share a place, and different rooms different places
void check_rooms(const PlacePartition & pp, const std::vector<int> & room, std::size_t n)
{
  std::map<int, std::set<uint32_t>> placesOfRoom;
  for (std::size_t k = 0; k < n; k++) {
    placesOfRoom[room[k]].insert(pp.keyframe_places()[k]);
  }
  std::set<uint32_t> all;
  for (const auto & [r, s] : placesOfRoom) {
    ASSERT_EQUAL_(s.size(), 1UL);
    ASSERT_(*s.begin() != NO_PLACE);
    all.insert(*s.begin());
  }
  ASSERT_EQUAL_(all.size(), placesOfRoom.size());
}

void test_rooms_live()
{
  std::vector<int> room;
  const auto kfs = synthetic::three_rooms(&room);
  PlacePartition pp(room_params());

  // Room A, then B: two places, A keeps its id
  feed(pp, kfs, 0, 15);
  ASSERT_EQUAL_(pp.places().size(), 1UL);
  const uint32_t idA = pp.keyframe_places()[0];
  feed(pp, kfs, 15, 30);
  check_rooms(pp, room, 30);
  ASSERT_EQUAL_(pp.keyframe_places()[0], idA);
  const uint32_t idB = pp.keyframe_places()[20];

  // Room C: A closes (left 20 s ago), B and C stay open
  feed(pp, kfs, 30, 45);
  check_rooms(pp, room, 45);
  ASSERT_(pp.places().at(idA).closed);
  ASSERT_EQUAL_(pp.keyframe_places()[20], idB);
  const uint32_t idC = pp.keyframe_places()[40];

  // Back to A after a pause: B and C closed, A opens again and keeps its id
  feed(pp, kfs, 45, 46);
  ASSERT_(pp.places().at(idB).closed);
  ASSERT_(pp.places().at(idC).closed);
  feed(pp, kfs, 46, kfs.size());
  check_rooms(pp, room, kfs.size());
  ASSERT_EQUAL_(pp.keyframe_places()[0], idA);
  ASSERT_EQUAL_(pp.keyframe_places()[50], idA);
  ASSERT_(!pp.places().at(idA).closed);
  ASSERT_EQUAL_(pp.places().size(), 3UL);
  for (const auto & [id, p] : pp.places()) {
    ASSERT_(!p.unclear);
  }

  // Events: three places created, A closed and reopened
  std::map<PlaceEvent::Type, std::size_t> count;
  for (const auto & e : pp.take_events()) {
    count[e.type]++;
  }
  ASSERT_EQUAL_(count[PlaceEvent::Type::Created], 3UL);
  ASSERT_GE_(count[PlaceEvent::Type::Reopened], 1UL);
  ASSERT_GE_(count[PlaceEvent::Type::Closed], 3UL);
  // Closed places were never changed while closed, so no keyframe changed place after it closed:
  ASSERT_EQUAL_(pp.keyframes_changed_after_closed(), 0UL);

  // The same partition as sm-cli partition on the final map (up to the names):
  const auto sm = synthetic::to_simplemap(kfs);
  auto offlineParams = room_params().partition;
  const auto offline = mp2p_icp_filters::partition_simplemap(sm, offlineParams);
  const auto live = pp.to_simplemap_partition();
  ASSERT_EQUAL_(live.keyframe_count(), offline.keyframe_count());
  ASSERT_EQUAL_(live.submap_count(), offline.submap_count());
  ASSERT_(live.keyframe_submap == offline.keyframe_submap);
  ASSERT_(live.node_keyframe == offline.node_keyframe);
  ASSERT_EQUAL_(live.submap_ids.size(), live.submap_count());
  ASSERT_EQUAL_(live.submap_ids[live.keyframe_submap[0]], idA);

  // Stored in the keyframe metadata and read back, with ids and flags:
  auto withPlaces = sm;
  mp2p_icp_filters::write_keyframe_places(withPlaces, live, 1234);
  const auto back = mp2p_icp_filters::simplemap_partition_from_places(withPlaces, offlineParams);
  ASSERT_EQUAL_(back.keyframe_count(), live.keyframe_count());
  for (std::size_t k = 0; k < live.keyframe_count(); k++) {
    ASSERT_EQUAL_(
      back.submap_ids[back.keyframe_submap[k]], live.submap_ids[live.keyframe_submap[k]]);
    ASSERT_EQUAL_(
      back.submap_flags[back.keyframe_submap[k]], live.submap_flags[live.keyframe_submap[k]]);
  }
  std::cout << "Rooms, live: OK (" << pp.places().size() << " places, " << pp.node_count()
            << " nodes)\n";
}

// Moving the whole map rigidly gives new signatures but the same places and ids
void test_rigid_pose_update()
{
  std::vector<int> room;
  const auto kfs = synthetic::three_rooms(&room);
  PlacePartition pp(room_params());
  feed(pp, kfs, 0, kfs.size());
  const auto before = pp.keyframe_places();

  const mrpt::poses::CPose3D T(5.0, -2.0, 0.3, mrpt::DEG2RAD(10.0), 0, 0);
  std::vector<mrpt::poses::CPose3D> poses;
  for (const auto & k : kfs) {
    poses.push_back(T + k.pose);
  }
  const std::size_t pendingLinks = pp.pending();  // the last keyframes, after the last node
  pp.set_poses(poses);
  ASSERT_EQUAL_(pp.pending(), pendingLinks + pp.node_count());
  const auto st = pp.update(mrpt::Clock::fromDouble(200.0));
  ASSERT_EQUAL_(st.new_signatures, pp.node_count());
  ASSERT_EQUAL_(pp.pending(), pendingLinks);
  ASSERT_(pp.keyframe_places() == before);
  ASSERT_EQUAL_(st.keyframe_label_changes, 0UL);

  // Small moves do not need new signatures:
  for (auto & p : poses) {
    p.x_incr(0.01);
  }
  pp.set_poses(poses);
  ASSERT_EQUAL_(pp.pending(), pendingLinks);
  std::cout << "Rigid pose update: OK\n";
}

// A CPU budget delays the work, but the result is the same in the end
void test_budget()
{
  std::vector<int> room;
  const auto kfs = synthetic::three_rooms(&room);
  PlacePartition pp(room_params());
  for (const auto & k : kfs) {
    pp.add_keyframe(k.sf, k.pose, mrpt::Clock::fromDouble(k.t));
  }
  const auto st = pp.update(mrpt::Clock::fromDouble(0.0), 1e-6);
  ASSERT_LE_(st.new_nodes, 2UL);
  ASSERT_GT_(st.pending, 0UL);
  pp.finish(mrpt::Clock::fromDouble(kfs.back().t));
  ASSERT_EQUAL_(pp.pending(), 0UL);
  check_rooms(pp, room, kfs.size());
  std::cout << "Budget: OK\n";
}

// A street: low normalized cuts everywhere but no clear one: one place, flagged
void test_street_one_unclear_place()
{
  const auto kfs = synthetic::street();
  PlacePartitionParams p;
  PlacePartition pp(p);
  feed(pp, kfs, 0, kfs.size());
  pp.finish(mrpt::Clock::fromDouble(kfs.back().t));
  std::cout << "Street: " << pp.places().size() << " places, " << pp.node_count() << " nodes\n";
  ASSERT_EQUAL_(pp.places().size(), 1UL);
  ASSERT_(pp.places().begin()->second.unclear);
  const auto part = pp.to_simplemap_partition();
  ASSERT_EQUAL_(part.submap_flags.size(), 1UL);
  ASSERT_(part.submap_flags[0] & mp2p_icp_filters::SimplemapPartition::SUBMAP_UNCLEAR);

  // Without the clear-cut test (as sm-cli partition by default): segments
  PlacePartitionParams p0;
  p0.partition.partition.max_cut_contrast = 0;
  PlacePartition pp0(p0);
  feed(pp0, kfs, 0, kfs.size());
  pp0.finish(mrpt::Clock::fromDouble(kfs.back().t));
  std::cout << "Street without the clear-cut test: " << pp0.places().size() << " places\n";
  ASSERT_GE_(pp0.places().size(), 2UL);
}

// The drawn voxels of each place, by place id, sorted: position [mm] and color
std::map<uint32_t, std::vector<std::array<long, 6>>> drawn(
  const PlacePartition & pp, const PlaceVisualizationParams & vp)
{
  std::map<uint32_t, std::vector<std::array<long, 6>>> out;
  for (const auto & [id, place] : pp.places()) {
    const auto cloud =
      build_place_object(pp, place, vp)->getByClass<mrpt::viz::CPointCloudColoured>();
    ASSERT_(cloud);
    auto & v = out[id];
    for (std::size_t i = 0; i < cloud->size(); i++) {
      const auto pt = cloud->getPoint3Df(i);
      const auto c = cloud->getPointColor(i);
      v.push_back(
        {std::lround(1e3 * pt.x), std::lround(1e3 * pt.y), std::lround(1e3 * pt.z), c.R, c.G, c.B});
    }
    std::sort(v.begin(), v.end());
  }
  return out;
}

// Every drawn voxel of each place is at most ceiling_height above `sensorZ`,
// the height of the sensors that saw it, and has the place color shaded for
// its height above them
void check_heights(const PlacePartition & pp, const PlaceVisualizationParams & vp, double sensorZ)
{
  ASSERT_GE_(pp.places().size(), 2UL);
  for (const auto & [id, place] : pp.places()) {
    const auto cloud =
      build_place_object(pp, place, vp)->getByClass<mrpt::viz::CPointCloudColoured>();
    ASSERT_(cloud && cloud->size() > 0);
    const auto color = place_color(place.id, place.unclear);
    double lowest = std::numeric_limits<double>::infinity();
    double highest = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < cloud->size(); i++) {
      const double h = cloud->getPoint3Df(i).z - sensorZ;
      ASSERT_LE_(h, vp.ceiling_height + 1e-4);
      const double f = height_shade(h, vp);
      const auto c = cloud->getPointColor(i);
      ASSERT_LE_(std::abs(c.R - color.R * f), 1.0);
      ASSERT_LE_(std::abs(c.G - color.G * f), 1.0);
      ASSERT_LE_(std::abs(c.B - color.B * f), 1.0);
      lowest = std::min(lowest, h);
      highest = std::max(highest, h);
    }
    ASSERT_LT_(lowest, -0.5);  // floors
    ASSERT_GT_(highest, 0.0);  // walls, up to the cut
  }
}

// Heights are measured from the sensor that saw each voxel, where it was then:
// in rooms at another height, with the keyframe frame on the floor and the
// sensor mounted above it, and after a pose change too small to compute the
// voxels again
void test_heights_from_sensor()
{
  constexpr std::size_t N = 30;
  const PlaceVisualizationParams vp;
  const auto run = [&](const std::vector<synthetic::Keyframe> & kfs) {
    auto pp = std::make_unique<PlacePartition>(room_params());
    feed(*pp, kfs, 0, N);
    return pp;
  };
  const auto base = run(synthetic::three_rooms());
  check_heights(*base, vp, 1.2);
  constexpr double dz = 5.0;
  check_heights(*run(synthetic::three_rooms(nullptr, dz)), vp, dz + 1.2);
  check_heights(*run(synthetic::three_rooms(nullptr, 0.0, 1.2)), vp, 1.2);

  const auto before = drawn(*base, vp);
  std::vector<mrpt::poses::CPose3D> poses;
  for (std::size_t k = 0; k < N; k++) {
    auto p = base->keyframe_pose(k);
    p.z_incr(0.1);
    poses.push_back(p);
  }
  const auto pendingBefore = base->pending();
  base->set_poses(poses);
  ASSERT_EQUAL_(base->pending(), pendingBefore);  // no node to compute again
  ASSERT_(drawn(*base, vp) == before);
  check_heights(*base, vp, 1.2);
  std::cout << "Heights from the sensor: OK\n";
}

void test_colors_and_objects()
{
  // Fixed per id, and distinct for neighbors:
  ASSERT_(place_color(3) == place_color(3));
  for (uint32_t id = 0; id < 50; id++) {
    const auto a = place_color(id);
    const auto b = place_color(id + 1);
    ASSERT_(a.R != b.R || a.G != b.G || a.B != b.B);
  }
  std::vector<int> room;
  const auto kfs = synthetic::three_rooms(&room);
  PlacePartition pp(room_params());
  feed(pp, kfs, 0, 30);
  for (const auto & [id, place] : pp.places()) {
    const auto obj = build_place_object(pp, place, {});
    ASSERT_EQUAL_(obj->size(), 3UL);  // cloud, path and label
  }

  // Shades: darkest at or below the lowest height, the full color at or above
  // the highest one, growing in between; none without height_shading
  PlaceVisualizationParams vp;
  ASSERT_NEAR_(height_shade(-5.0, vp), vp.shade_min_brightness, 1e-9);
  ASSERT_NEAR_(height_shade(5.0, vp), 1.0, 1e-9);
  ASSERT_NEAR_(height_shade(vp.shade_height_min, vp), vp.shade_min_brightness, 1e-9);
  ASSERT_NEAR_(height_shade(vp.shade_height_max, vp), 1.0, 1e-9);
  ASSERT_NEAR_(
    height_shade(0.5 * (vp.shade_height_min + vp.shade_height_max), vp),
    0.5 * (vp.shade_min_brightness + 1.0), 1e-9);
  ASSERT_LT_(height_shade(-1.0, vp), height_shade(0.0, vp));
  vp.height_shading = false;
  ASSERT_NEAR_(height_shade(-5.0, vp), 1.0, 1e-9);

  // Rooms 3 m high, keyframes at 1.2 m: ceilings hidden, floors darker
  PlaceVisualizationParams withCeilings;
  withCeilings.hide_ceilings = false;
  const PlaceVisualizationParams defaults;
  for (const auto & [id, place] : pp.places()) {
    const auto all =
      build_place_object(pp, place, withCeilings)->getByClass<mrpt::viz::CPointCloudColoured>();
    const auto cloud =
      build_place_object(pp, place, defaults)->getByClass<mrpt::viz::CPointCloudColoured>();
    ASSERT_(all && cloud);
    ASSERT_LT_(cloud->size(), all->size());
    std::size_t lowest = 0;
    std::size_t highest = 0;
    for (std::size_t i = 0; i < cloud->size(); i++) {
      const float z = cloud->getPoint3Df(i).z;
      ASSERT_LE_(z, 1.2f + defaults.ceiling_height);
      if (z < cloud->getPoint3Df(lowest).z) {
        lowest = i;
      }
      if (z > cloud->getPoint3Df(highest).z) {
        highest = i;
      }
    }
    const auto lo = cloud->getPointColor(lowest);
    const auto hi = cloud->getPointColor(highest);
    ASSERT_LT_(lo.R + lo.G + lo.B, hi.R + hi.G + hi.B);
  }
  std::cout << "Colors and scene objects: OK\n";
}

}  // namespace

int main()
{
  try {
    test_rooms_live();
    test_rigid_pose_update();
    test_budget();
    test_street_one_unclear_place();
    test_colors_and_objects();
    test_heights_from_sensor();
    std::cout << "All tests passed.\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
