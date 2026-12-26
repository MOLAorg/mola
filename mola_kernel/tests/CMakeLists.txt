# Unit tests for mola_kernel

mola_add_test(
  TARGET  test-diagnostics-provider
  SOURCES test_diagnostics_provider.cpp
  LINK_LIBRARIES
    mola::mola_kernel
)

mola_add_test(
  TARGET  test-executable-base-diagnostics
  SOURCES test_executable_base_diagnostics.cpp
  LINK_LIBRARIES
    mola::mola_kernel
)

mola_add_test(
  TARGET  test-parallelism
  SOURCES test_parallelism.cpp
  LINK_LIBRARIES
    mola::mola_kernel
)

mola_add_test(
  TARGET  test-georeferencing
  SOURCES test_georeferencing.cpp
  LINK_LIBRARIES
    mola::mola_kernel
)

mola_add_test(
  TARGET  test-log-hub
  SOURCES test_log_hub.cpp
  LINK_LIBRARIES
    mola::mola_kernel
)

mola_add_test(
  TARGET  test-local-map-correction-source
  SOURCES test_local_map_correction_source.cpp
  LINK_LIBRARIES
    mola::mola_kernel
)

mola_add_test(
  TARGET  test-imu-bias-source
  SOURCES test_imu_bias_source.cpp
  LINK_LIBRARIES
    mola::mola_kernel
)

mola_add_test(
  TARGET  test-shared-keyframe-map
  SOURCES test_shared_keyframe_map.cpp
  LINK_LIBRARIES
    mola::mola_kernel
)

mola_add_test(
  TARGET  test-lidar-beam-correction
  SOURCES test_lidar_beam_correction.cpp
  LINK_LIBRARIES
    mola::mola_kernel
)

mola_add_test(
  TARGET  test-offline-replay
  SOURCES test_offline_replay.cpp
  LINK_LIBRARIES
    mola::mola_kernel
)

mola_add_test(
  TARGET  test-navstate-filter-defaults
  SOURCES test_navstate_filter_defaults.cpp
  LINK_LIBRARIES
    mola::mola_kernel
)
