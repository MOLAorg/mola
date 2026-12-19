Results of MOLA-LO with LiDAR data only (no IMU), as published in :cite:`blanco2025mola_lo`,
next to KISS-ICP run on the same data. They come from the version and configuration used
in the paper, which may differ from this profile's. ATE: absolute trajectory error (RMSE). Smaller is better.
Both use a single LiDAR, like this profile. LiDAR-inertial methods that use
the IMU do much better here: the paper cites LIO-SAM between 0.069 and 0.140 m.

.. list-table::
   :header-rows: 1

   * - Sequence
     - MOLA-LO
     - KISS-ICP
   * - eee_01
     - 1.484 m
     - 2.383 m
   * - eee_02
     - 1.639 m
     - 1.586 m
   * - eee_03
     - 1.046 m
     - 1.055 m
   * - nya_01
     - 0.746 m
     - 0.359 m
   * - nya_02
     - 1.256 m
     - diverged
   * - nya_03
     - 0.424 m
     - 1.389 m
   * - sbs_01
     - 0.361 m
     - 1.353 m
   * - sbs_02
     - 1.015 m
     - 1.435 m
   * - sbs_03
     - 1.066 m
     - 1.037 m
