^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mola_relocalization
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^


3.9.0 (2026-12-29)
------------------
* Merge pull request `#353 <https://github.com/MOLAorg/mola/issues/353>`_ from MOLAorg/feat/search-scan-in-map
  mola_relocalization: search_scan_in_map(), a coarse search of a scan in a map
* Merge pull request `#327 <https://github.com/MOLAorg/mola/issues/327>`_ from MOLAorg/fix/respect-build-testing
  Respect BUILD_TESTING in every package
* Contributors: Jose Luis Blanco-Claraco

3.8.0 (2026-12-11)
------------------

3.7.0 (2026-12-01)
------------------

3.6.0 (2026-11-20)
------------------

3.5.0 (2026-11-15)
------------------
* RelocalizationICP_SE2: optional abort_requested() callback, to stop a running search (e.g. on shutdown).
* Contributors: Jose Luis Blanco-Claraco

3.4.0 (2026-11-01)
------------------
* ICP candidates with their quality, ambiguity check, and per-mode refinement with a stricter ICP (`#244 <https://github.com/MOLAorg/mola/issues/244>`_)
* Contributors: Jose Luis Blanco-Claraco

3.3.2 (2026-10-09)
------------------

3.3.1 (2026-10-05)
------------------

3.3.0 (2026-09-23)
------------------
* Port to MRPT 3.x (`#220 <https://github.com/MOLAorg/mola/issues/220>`_)
* cmake: drop stale mrpt_slam dependency
* Contributors: Jose Luis Blanco-Claraco

3.2.1 (2026-09-15)
------------------

3.2.0 (2026-08-21)
------------------
* Merge remote-tracking branch 'origin/feat/map-frame-gauge-change' into feat/map-frame-gauge-change
* Merge branch 'develop' into feat/map-frame-gauge-change
* Contributors: Jose Luis Blanco-Claraco

3.1.1 (2026-08-10)
------------------

3.1.0 (2026-08-06)
------------------
* Merge pull request `#187 <https://github.com/MOLAorg/mola/issues/187>`_ from MOLAorg/feat/incremental-point-cloud-kdtree-bake
  Bake IncrementalPointCloud's k-d tree index (mm-ipc-bake-kdtree)
* changelog
* Contributors: Jose Luis Blanco-Claraco

3.0.0 (2026-07-17)
------------------

2.9.0 (2026-05-11)
------------------
* Merge pull request `#143 <https://github.com/MOLAorg/mola/issues/143>`_ from MOLAorg/bump-cmake-version
  bump min req cmake version to 3.22
* bump min req cmake version to 3.22
* Contributors: Jose Luis Blanco-Claraco

2.8.0 (2026-04-29)
------------------

2.7.0 (2026-04-22)
------------------

2.6.1 (2026-04-02)
------------------

2.6.0 (2026-03-12)
------------------
* Merge pull request `#107 <https://github.com/MOLAorg/mola/issues/107>`_ from MOLAorg/fix/viz-decay-clouds
  Fix/viz-decay-clouds
* fix clang-tidy warning: avoid std::endl
* Update coyright notes
* Contributors: Jose Luis Blanco-Claraco

2.5.0 (2026-02-14)
------------------
* Merge pull request `#100 <https://github.com/MOLAorg/mola/issues/100>`_ from MOLAorg/fix/remove-mrpt-deprecated-maps
  Remove use of mrpt deprecated maps
* Avoid use of deprecated mrpt::maps classes
* Contributors: Jose Luis Blanco-Claraco

2.4.0 (2025-12-28)
------------------

2.3.0 (2025-12-15)
------------------

2.2.1 (2025-11-08)
------------------

2.2.0 (2025-10-28)
------------------

2.1.0 (2025-10-20)
------------------

2.0.0 (2025-10-13)
------------------
* Remove old code that was needed to support very old MRPT versions
* Contributors: Jose Luis Blanco-Claraco

1.9.1 (2025-07-07)
------------------

1.9.0 (2025-06-06)
------------------

1.8.1 (2025-05-28)
------------------

1.8.0 (2025-05-25)
------------------
* Update copyright year
* Contributors: Jose Luis Blanco-Claraco

1.7.0 (2025-05-06)
------------------

1.6.4 (2025-04-23)
------------------
* modernize clang-format
* Contributors: Jose Luis Blanco-Claraco

1.6.3 (2025-03-15)
------------------

1.6.2 (2025-02-22)
------------------

1.6.1 (2025-02-13)
------------------

1.6.0 (2025-01-21)
------------------

1.5.1 (2024-12-29)
------------------

1.5.0 (2024-12-26)
------------------

1.4.1 (2024-12-20)
------------------

1.4.0 (2024-12-18)
------------------

1.3.0 (2024-12-11)
------------------

1.2.1 (2024-09-29)
------------------

1.2.0 (2024-09-16)
------------------
* Fix cmake warning on missing mola_test_datasets for non-test builds
* Contributors: Jose Luis Blanco-Claraco

1.1.3 (2024-08-28)
------------------
* Depend on new mrpt_lib packages (deprecate mrpt2)
* Contributors: Jose Luis Blanco-Claraco

1.1.2 (2024-08-26)
------------------

1.1.1 (2024-08-23)
------------------
* Test dataset pkg moved as <test_depend>
* Contributors: Jose Luis Blanco Claraco

1.1.0 (2024-08-18)
------------------
* Merge pull request `#62 <https://github.com/MOLAorg/mola/issues/62>`_ from MOLAorg/docs-fixes
  Docs fixes
* Fix ament_xmllint warnings in package.xml
* Contributors: Jose Luis Blanco-Claraco

1.0.8 (2024-07-29)
------------------
* BUGFIX: Add missing cmake dependency on mrpt-slam
* ament_lint_cmake: clean warnings
* Contributors: Jose Luis Blanco-Claraco

1.0.7 (2024-07-24)
------------------
* Fix GNSS typo
* Contributors: Jose Luis Blanco-Claraco

1.0.6 (2024-06-21)
------------------

1.0.5 (2024-05-28)
------------------

1.0.4 (2024-05-14)
------------------
* bump cmake_minimum_required to 3.5
* Move experimental methods to another branch, and update documentation.
* adjust feature options
* Relocalization: refactor in several .cpp files. Add new method from BEV point density
* Contributors: Jose Luis Blanco-Claraco

1.0.3 (2024-04-22)
------------------
* RelocalizationICP_SE2: work in multiple threads and provides a feedback functor
* Add new ICP-based relocalization method
* Fix package.xml website URL
* Contributors: Jose Luis Blanco-Claraco

1.0.2 (2024-04-04)
------------------
* Implement SE(2) relocalization grid method
* New package mola_relocalization
* Contributors: Jose Luis Blanco-Claraco

1.0.1 (2024-03-28)
------------------

1.0.0 (2024-03-19)
------------------

0.2.2 (2023-09-08)
------------------

0.2.1 (2023-09-02)
------------------
