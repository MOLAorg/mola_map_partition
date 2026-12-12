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
 * @file   PlaceVisualization.cpp
 * @brief  3D scene objects of the places of a PlacePartition.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */

#include <mola_map_partition/PlaceVisualization.h>
#include <mrpt/core/format.h>
#include <mrpt/viz/CPointCloudColoured.h>
#include <mrpt/viz/CSetOfLines.h>
#include <mrpt/viz/CText.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

namespace mola::map_partition
{
namespace
{
uint8_t to_u8(double v) { return static_cast<uint8_t>(std::clamp(v, 0.0, 1.0) * 255.0 + 0.5); }

uint8_t scaled(uint8_t c, double f) { return to_u8(static_cast<double>(c) / 255.0 * f); }

// HSV in [0, 1] to RGB
mrpt::img::TColor hsv(double h, double s, double v)
{
  const double i = std::floor(h * 6.0);
  const double f = h * 6.0 - i;
  const double p = v * (1.0 - s);
  const double q = v * (1.0 - f * s);
  const double t = v * (1.0 - (1.0 - f) * s);
  // (r, g, b) for each sextant of the hue circle:
  const double rgb[6][3] = {{v, t, p}, {q, v, p}, {p, v, t}, {p, q, v}, {t, p, v}, {v, p, q}};
  const auto & c = rgb[static_cast<int>(i) % 6];
  return {to_u8(c[0]), to_u8(c[1]), to_u8(c[2]), 255};
}

}  // namespace

mrpt::img::TColor place_color(uint32_t id, bool unclear)
{
  // Golden-ratio steps in hue: consecutive ids are far apart on the wheel
  constexpr double GOLDEN = 0.61803398874989484820;
  const double h = std::fmod(0.11 + GOLDEN * static_cast<double>(id), 1.0);
  const double s = unclear ? 0.18 : (id % 2 == 0 ? 0.80 : 0.60);
  const double v = unclear ? 0.80 : (id % 3 == 0 ? 0.95 : 0.80);
  return hsv(h, s, v);
}

double height_shade(double height, const PlaceVisualizationParams & params)
{
  if (!params.height_shading) {
    return 1.0;
  }
  const double span = params.shade_height_max - params.shade_height_min;
  const double t = span > 0 ? std::clamp((height - params.shade_height_min) / span, 0.0, 1.0) : 1.0;
  const double darkest = std::clamp(params.shade_min_brightness, 0.0, 1.0);
  return darkest + (1.0 - darkest) * t;
}

std::shared_ptr<mrpt::viz::CSetOfObjects> build_place_object(
  const PlacePartition & partition, const Place & place, const PlaceVisualizationParams & params)
{
  auto obj = mrpt::viz::CSetOfObjects::Create();
  if (place.nodes.empty()) {
    return obj;
  }
  const double voxel = partition.parameters().partition.signature.voxel_size;
  const auto color = place_color(place.id, place.unclear);
  const uint8_t alpha = place.closed ? params.closed_alpha : 255;

  auto cloud = mrpt::viz::CPointCloudColoured::Create();
  std::unordered_set<uint64_t> seen;
  const auto & graph = partition.graph();
  double zTop = -std::numeric_limits<double>::infinity();
  mrpt::math::TPoint3D centroid(0, 0, 0);
  for (const auto n : place.nodes) {
    const auto & pose = partition.keyframe_pose(partition.node_keyframe(n));
    centroid += pose.translation();
    zTop = std::max(zTop, pose.z());
    // Heights are relative to the sensor that saw the voxels, where it was
    // then, so each storey and slope gets the same shades whatever the
    // vehicle frame and later pose corrections:
    const double sensorZ = partition.node_signature_sensor(n).z;
    for (const auto key : graph.node_signature(n)) {
      const auto c = mp2p_icp_filters::signature_voxel_center(key, voxel);
      const double height = c.z - sensorZ;
      if (params.hide_ceilings && height > params.ceiling_height) {
        continue;
      }
      // One point per voxel, whatever the direction bucket:
      const auto ix = static_cast<int64_t>(std::floor(c.x / voxel)) & 0x1FFFFF;
      const auto iy = static_cast<int64_t>(std::floor(c.y / voxel)) & 0x1FFFFF;
      const auto iz = static_cast<int64_t>(std::floor(c.z / voxel)) & 0x1FFFFF;
      const auto k = (static_cast<uint64_t>(ix) << 42) | (static_cast<uint64_t>(iy) << 21) |
                     static_cast<uint64_t>(iz);
      if (!seen.insert(k).second) {
        continue;
      }
      const double f = height_shade(height, params);
      cloud->insertPoint(
        {static_cast<float>(c.x), static_cast<float>(c.y), static_cast<float>(c.z),
         scaled(color.R, f), scaled(color.G, f), scaled(color.B, f), alpha});
    }
  }
  cloud->setPointSize(params.point_size);
  obj->insert(cloud);

  if (params.show_path) {
    // Consecutive keyframes of this place:
    auto path = mrpt::viz::CSetOfLines::Create();
    const auto & kfPlace = partition.keyframe_places();
    for (std::size_t k = 1; k < kfPlace.size(); k++) {
      if (kfPlace[k] != place.id || kfPlace[k - 1] != place.id) {
        continue;
      }
      const auto a = partition.keyframe_pose(k - 1).translation();
      const auto b = partition.keyframe_pose(k).translation();
      path->appendLine(a.x, a.y, a.z + params.path_lift, b.x, b.y, b.z + params.path_lift);
    }
    if (path->size() > 0) {
      path->setLineWidth(params.path_width);
      path->setColor_u8(color.R, color.G, color.B, alpha);
      obj->insert(path);
    }
  }

  if (params.show_labels) {
    centroid *= 1.0 / static_cast<double>(place.nodes.size());
    std::string text = mrpt::format("P%u", place.id);
    if (place.unclear) {
      text += " (unpartitioned)";
    }
    if (place.closed) {
      text += " (closed)";
    }
    auto label = mrpt::viz::CText::Create(text);
    label->setLocation(centroid.x, centroid.y, zTop + params.label_height);
    label->setColor_u8(color.R, color.G, color.B, 255);
    obj->insert(label);
  }
  return obj;
}

}  // namespace mola::map_partition
