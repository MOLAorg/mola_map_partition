^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mola_map_partition
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.2.0 (2026-12-01)
------------------
* The place of each keyframe is stored in the map's keyframe metadata (SharedKeyframeMap::set_keyframe_metadata()) and saved by mola_mapper in its output simplemap, instead of a separate <map>.places.yaml file. (`#1 <https://github.com/MOLAorg/mola_map_partition/issues/1>`_)
* End of run: the pending work is finished, and the final places are sent to the map, without hanging at quit or losing places on errors. (`#1 <https://github.com/MOLAorg/mola_map_partition/issues/1>`_)
* mola-map-partition-replay: --places-from MAP writes places.csv from the places saved in a map; --save-simplemap writes the map with the places in its keyframes. (`#1 <https://github.com/MOLAorg/mola_map_partition/issues/1>`_)
* mola-map-partition-dataset enables the map_partition block of the mola_mapper launch files (MOLA_WITH_MAP_PARTITION=true), and only adds its own module file to launch files without that block. (`#2 <https://github.com/MOLAorg/mola_map_partition/issues/2>`_)
* Requires mola_kernel >= 3.7.0 and mp2p_icp_core >= 3.3.0.
* Contributors: Jose Luis Blanco-Claraco

0.1.0 (2026-11-30)
------------------
* First release: MapPartition MOLA module, a live partition of the mola_mapper keyframes into co-visibility places with stable place ids, under a CPU budget.
* Places close after a while without new keyframes, keep their ids on merges, and rejoin the cut on revisits, on corrections, or when their boundary is no longer clear.
* GUI: one colored voxel layer per place, with its label and path, and a "Places" window.
* mola-map-partition-replay (offline replay of a recorded map or mapper input) and mola-map-partition-dataset.
* Contributors: Jose Luis Blanco-Claraco
