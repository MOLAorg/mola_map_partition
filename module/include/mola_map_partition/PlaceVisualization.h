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
 * @file   PlaceVisualization.h
 * @brief  3D scene objects of the places of a PlacePartition.
 * @author Jose Luis Blanco Claraco
 * @date   Nov 30, 2026
 */
#pragma once

#include <mola_map_partition/PlacePartition.h>
#include <mrpt/img/TColor.h>
#include <mrpt/viz/CSetOfObjects.h>

#include <cstdint>
#include <memory>

namespace mola::map_partition
{
/// How places are drawn
struct PlaceVisualizationParams
{
  /// Point size of the place voxels [px]
  float point_size = 5.0f;
  /// Draw the path of the keyframes of each place, in its color
  bool show_path = true;
  /// Width of that path [px]
  float path_width = 4.0f;
  /// Height of the path above the keyframes [m]
  double path_lift = 0.3;
  /// Draw an id label above each place
  bool show_labels = true;
  /// Label height above the highest node [m]
  double label_height = 1.5;
  /// Alpha of the voxels of closed places, in [0, 255]
  uint8_t closed_alpha = 140;
  /** Shade the voxels by their height above the sensor that saw them
   *  (PlacePartition::node_signature_sensor()): darker low, the full place
   *  color high, so floors, walls and furniture read apart within a single
   *  color. */
  bool height_shading = true;
  /// Height above the sensor [m] at or below which voxels are darkest
  double shade_height_min = -2.0;
  /// Height above the sensor [m] at or above which voxels have the full
  /// color; must be above shade_height_min
  double shade_height_max = 1.0;
  /// Brightness of the darkest voxels, in [0, 1]
  double shade_min_brightness = 0.35;
  /** Do not draw voxels higher than ceiling_height above the sensor that saw
   *  them: ceilings, which hide the rooms below them. */
  bool hide_ceilings = true;
  /// Height above the sensor [m] of the ceiling cut
  double ceiling_height = 1.0;
};

/** The color of a place: a fixed function of its id, so a place keeps its
 *  color as the map grows and in every run. Places flagged as unclear (no
 *  clear boundary inside) are drawn in a desaturated version of it. */
[[nodiscard]] mrpt::img::TColor place_color(uint32_t id, bool unclear = false);

/** The brightness factor, in [shade_min_brightness, 1], of a voxel at
 *  `height` [m] above the sensor that saw it (1 without height_shading). */
[[nodiscard]] double height_shade(double height, const PlaceVisualizationParams & params);

/** One place as a scene object, in the map frame: the voxels its nodes see
 *  (the centers of their signature voxels, without repeats), in its color
 *  shaded by height, the path of its keyframes and a label with its id and
 *  state. */
[[nodiscard]] std::shared_ptr<mrpt::viz::CSetOfObjects> build_place_object(
  const PlacePartition & partition, const Place & place, const PlaceVisualizationParams & params);

}  // namespace mola::map_partition
