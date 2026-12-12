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
 * @file   synthetic_world.h
 * @brief  Synthetic keyframes for the tests: rooms with doors, and a street.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */
#pragma once

#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DPDFGaussian.h>

#include <cmath>
#include <vector>

namespace synthetic
{
using Pts = std::vector<mrpt::math::TPoint3D>;

/// Surfaces of an axis-aligned box room, every 10 cm
inline Pts room(double x0, double x1, double y0, double y1, double z0, double z1)
{
  constexpr double step = 0.1;
  Pts pts;
  for (double x = x0; x <= x1 + 1e-9; x += step) {
    for (double y = y0; y <= y1 + 1e-9; y += step) {
      pts.emplace_back(x, y, z0);
      pts.emplace_back(x, y, z1);
    }
  }
  for (double z = z0 + step; z < z1 - 1e-9; z += step) {
    for (double x = x0; x <= x1 + 1e-9; x += step) {
      pts.emplace_back(x, y0, z);
      pts.emplace_back(x, y1, z);
    }
    for (double y = y0; y <= y1 + 1e-9; y += step) {
      pts.emplace_back(x0, y, z);
      pts.emplace_back(x1, y, z);
    }
  }
  return pts;
}

/// A floor patch, every 10 cm
inline Pts floor_patch(double x0, double x1, double y0, double y1, double z)
{
  Pts pts;
  for (double x = x0; x <= x1 + 1e-9; x += 0.1) {
    for (double y = y0; y <= y1 + 1e-9; y += 0.1) {
      pts.emplace_back(x, y, z);
    }
  }
  return pts;
}

/// A keyframe at `pose` seeing the points of `world` within `range` of its
/// sensor, mounted at `sensor` in the keyframe frame
inline mrpt::obs::CSensoryFrame keyframe(
  const Pts & world, const mrpt::poses::CPose3D & pose, double t, double range = 0,
  const mrpt::poses::CPose3D & sensor = mrpt::poses::CPose3D())
{
  const auto sensorInWorld = pose + sensor;
  auto pc = mrpt::maps::CSimplePointsMap::Create();
  for (const auto & w : world) {
    if (range > 0 && (w - sensorInWorld.translation()).norm() > range) {
      continue;
    }
    const auto l = sensorInWorld.inverseComposePoint(w);
    pc->insertPoint(static_cast<float>(l.x), static_cast<float>(l.y), static_cast<float>(l.z));
  }
  auto obs = mrpt::obs::CObservationPointCloud::Create();
  obs->timestamp = mrpt::Clock::fromDouble(t);
  obs->sensorLabel = "lidar";
  obs->sensorPose = sensor;
  obs->pointcloud = pc;
  mrpt::obs::CSensoryFrame sf;
  sf.insert(obs);
  return sf;
}

struct Keyframe
{
  mrpt::obs::CSensoryFrame sf;
  mrpt::poses::CPose3D pose;
  double t = 0;
};

/** Three rooms in a row (A, B, C: 8 x 6 m, 3 m high, the floor at `z`)
 *  joined by doors, whose floor patch is seen from both sides: walked A, B, C,
 *  then back to A after a pause, with the sensor 1.2 m above the floor and
 *  the keyframe frame `sensorMount` below it. Returns the keyframes and the
 *  room of each one (0, 1, 2). */
inline std::vector<Keyframe> three_rooms(
  std::vector<int> * roomOfKf = nullptr, double z = 0.0, double sensorMount = 0.0)
{
  const mrpt::poses::CPose3D sensor(0, 0, sensorMount, 0, 0, 0);
  const std::vector<Pts> rooms = {
    room(0.0, 8.0, 0.0, 6.0, z, z + 3.0), room(8.1, 16.0, 0.0, 6.0, z, z + 3.0),
    room(16.1, 24.0, 0.0, 6.0, z, z + 3.0)};
  const Pts doorAB = floor_patch(7.0, 9.0, 2.5, 3.5, z + 0.01);
  const Pts doorBC = floor_patch(15.0, 17.0, 2.5, 3.5, z + 0.01);
  std::vector<Keyframe> out;
  double t = 0;
  const auto walk = [&](int r, double x0, double x1, double y, int n) {
    for (int k = 0; k < n; k++, t += 1) {
      const double x = x0 + (x1 - x0) * k / (n - 1);
      Pts w = rooms[r];
      if (r <= 1) {
        w.insert(w.end(), doorAB.begin(), doorAB.end());
      }
      if (r >= 1) {
        w.insert(w.end(), doorBC.begin(), doorBC.end());
      }
      const mrpt::poses::CPose3D pose(x, y, z + 1.2 - sensorMount, 0, 0, 0);
      out.push_back({keyframe(w, pose, t, 0, sensor), pose, t});
      if (roomOfKf) {
        roomOfKf->push_back(r);
      }
    }
  };
  walk(0, 1.0, 7.0, 3.0, 15);
  walk(1, 9.0, 15.0, 3.0, 15);
  walk(2, 17.0, 23.0, 3.0, 15);
  t = 100;
  walk(0, 7.0, 1.0, 2.5, 15);
  return out;
}

/** A straight 120 m street between two facades, seen up to 15 m: no clear
 *  boundary anywhere. */
inline std::vector<Keyframe> street()
{
  Pts w;
  for (double x = -10.0; x <= 130.0; x += 0.1) {
    for (double h = 0.0; h <= 6.0; h += 0.1) {
      w.emplace_back(x, -5.0, h);
      w.emplace_back(x, 5.0, h);
    }
    for (double y = -5.0; y <= 5.0; y += 0.1) {
      w.emplace_back(x, y, 0.0);
    }
  }
  std::vector<Keyframe> out;
  double t = 0;
  for (double x = 0.0; x <= 120.0; x += 1.0, t += 1) {
    const mrpt::poses::CPose3D pose(x, 0.3 * std::sin(0.2 * x), 1.5, 0, 0, 0);
    out.push_back({keyframe(w, pose, t, 15.0), pose, t});
  }
  return out;
}

/// The keyframes as a simple-map
inline mrpt::maps::CSimpleMap to_simplemap(const std::vector<Keyframe> & kfs)
{
  mrpt::maps::CSimpleMap sm;
  for (const auto & k : kfs) {
    auto pdf = mrpt::poses::CPose3DPDFGaussian::Create();
    pdf->mean = k.pose;
    sm.insert(pdf, std::make_shared<mrpt::obs::CSensoryFrame>(k.sf));
  }
  return sm;
}

}  // namespace synthetic
