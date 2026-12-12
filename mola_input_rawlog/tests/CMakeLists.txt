# Unit tests for mola_input_rawlog

mola_add_test(
  TARGET  test-rawlog-unload
  SOURCES test_rawlog_unload.cpp
  LINK_LIBRARIES
    mola_input_rawlog
    mola::mola_kernel
    mrpt::mrpt_maps
    mrpt::mrpt_obs
)
