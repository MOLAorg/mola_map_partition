# Unit tests:
mola_add_test(
  TARGET  test-place-partition
  SOURCES test-place-partition.cpp
  LINK_LIBRARIES
    mola::mola_map_partition
)

mola_add_test(
  TARGET  test-map-partition-module
  SOURCES test-map-partition-module.cpp
  LINK_LIBRARIES
    mola::mola_map_partition
)
