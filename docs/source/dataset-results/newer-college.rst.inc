Results of MOLA-LO with LiDAR data only (no IMU), as published in :cite:`blanco2025mola_lo`,
next to KISS-ICP run on the same data. They come from the version and configuration used
in the paper, which may differ from this profile's. ATE: absolute trajectory error (RMSE). Smaller is better.
"+ loop closure" is the offline loop closure post-processing of the MOLA-LO map.
Sequences 01 and 02 are from the 2020 collection (OS1-64), the rest from 2021 (OS0-128).

.. list-table::
   :header-rows: 1

   * - Sequence
     - MOLA-LO
     - MOLA-LO + loop closure
     - KISS-ICP
   * - 01 (2020)
     - 0.68 m
     - 0.31 m
     - 0.61 m
   * - 02 (2020)
     - 0.54 m
     - 0.40 m
     - 1.78 m
   * - Cloister
     - 0.12 m
     - 0.19 m
     - 0.95 m
   * - Maths Easy
     - 0.06 m
     - 0.09 m
     - 0.07 m
   * - Maths Medium
     - 0.12 m
     - 0.13 m
     - 0.12 m
   * - Maths Hard
     - 0.11 m
     - 0.31 m
     - diverged
   * - Park
     - 0.90 m
     - 0.31 m
     - 1.54 m
   * - Quad Easy
     - 0.08 m
     - 0.09 m
     - 0.10 m
   * - Quad Medium
     - 0.08 m
     - 0.12 m
     - 0.19 m
   * - Quad Hard
     - 0.12 m
     - 0.16 m
     - 0.65 m
   * - Underground Easy
     - 0.07 m
     - 0.13 m
     - 0.26 m
   * - Underground Medium
     - 0.08 m
     - 0.13 m
     - 0.45 m
   * - Underground Hard
     - 0.09 m
     - 0.25 m
     - diverged
   * - Stairs
     - 0.11 m
     - 0.42 m
     - diverged
