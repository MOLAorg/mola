^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mola_launcher
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.9.0 (2026-12-29)
------------------
* Merge pull request `#323 <https://github.com/MOLAorg/mola/issues/323>`_ from MOLAorg/fix/mola-cli-init-failure-exit-code
  mola-cli: exit with code 1 if a module fails
* Merge pull request `#318 <https://github.com/MOLAorg/mola/issues/318>`_ from MOLAorg/feat/mola-cli-offline-replay
  mola-cli: offline replay mode (--offline-replay)
* Contributors: Jose Luis Blanco-Claraco

3.8.0 (2026-12-11)
------------------

3.7.0 (2026-12-01)
------------------

3.6.0 (2026-11-20)
------------------
* MolaDLL_Loader: load module libraries on macOS.
* Contributors: Dhruv Patel, Jose Luis Blanco-Claraco

3.5.0 (2026-11-15)
------------------

3.4.0 (2026-11-01)
------------------
* Do not destroy modules while other threads look them up (`#264 <https://github.com/MOLAorg/mola/issues/264>`_)
* Skip and retry module libraries that cannot be loaded; report the Windows loader error code (`#246 <https://github.com/MOLAorg/mola/issues/246>`_)
* mola-cli: cap TBB threads to the physical CPU cores (`#260 <https://github.com/MOLAorg/mola/issues/260>`_)
* Contributors: Jose Luis Blanco-Claraco

3.3.2 (2026-10-09)
------------------

3.3.1 (2026-10-05)
------------------
* Dataset_UI: do not warn about execution_rate for sources that replay at their own pace
* Restart the rate window while its check is skipped
* Contributors: Jose Luis Blanco-Claraco

3.3.0 (2026-09-23)
------------------
* Port to MRPT 3.x (`#220 <https://github.com/MOLAorg/mola/issues/220>`_)
* mola-cli: only warn on sustained execution rate losses (`#219 <https://github.com/MOLAorg/mola/issues/219>`_)
* Contributors: Jose Luis Blanco-Claraco

3.2.1 (2026-09-15)
------------------
* FIX: mola-cli ignored SIGTERM and never exited (`#215 <https://github.com/MOLAorg/mola/issues/215>`_)
  All x86_64 checks pass (humble/jazzy stable+testing, build-docs, clang-format, CLA), CodeRabbit review completed. arm64 checks have been stuck in queued state with nothing ahead of them in the queue since the PR was opened - the self-hosted Jetson runner is offline, not busy (confirmed: no in-progress or other queued runs on this repo). Infra unavailability, not a PR issue.
* Contributors: Jose Luis Blanco-Claraco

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
* Merge branch 'feat/imviz-metric-plots' into develop
* add findModulesOfType
* fix: user run-at-end functor was never called upon mola-cli dtor
* Merge pull request `#152 <https://github.com/MOLAorg/mola/issues/152>`_ from MOLAorg/feature/mola-cli-multi-yaml-cli11
  mola-cli: support multiple YAML files, switch to CLI11
* feat(mola_launcher): support multiple YAML config files in mola-cli, switch CLI parsing to CLI11
  mola-cli now accepts one or more YAML config files as positional arguments;
  each file keeps its existing self-contained `modules:` structure and all of
  them are merged into a single running system, in the order given.
  Also replaces the TCLAP-based CLI parsing in mola-cli and mola-yaml-parser
  with CLI11 (libcli11-dev), updating CMakeLists.txt and package.xml
  accordingly.
* Contributors: Jose Luis Blanco-Claraco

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
* Merge pull request `#122 <https://github.com/MOLAorg/mola/issues/122>`_ from MOLAorg/feat/ros2-bridge-multiple-odometries
  Add param 'odometry_as_robot_pose_observation' to switch OdometryMsg …
* FIX: mola-cli should not destroy modules too early to avoid race conditions
* Contributors: Jose Luis Blanco-Claraco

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
* Fix embedded FindFilesystem.cmake to avoid cmake warnings
* Contributors: Jose Luis Blanco-Claraco

2.2.0 (2025-10-28)
------------------

2.1.0 (2025-10-20)
------------------

2.0.0 (2025-10-13)
------------------
* Merge pull request `#93 <https://github.com/MOLAorg/mola/issues/93>`_ from MOLAorg/feature/better-lio
  Changes for new LIO
* mola_launcher init message: avoid split into several log lines
* Large clean up of unused code from older MOLA versions.
  In particular, all abstract definitions of factors, entities, and WorldModel have been removed.
  It seems more natural and efficient to keep them in the specific SLAM modules.
* do not run the ament version of clang_format test
* fix clang-format
* Modernize copyright notice
* Use ament linters
* Contributors: Jose Luis Blanco-Claraco

1.9.1 (2025-07-07)
------------------

1.9.0 (2025-06-06)
------------------
* Depend less on ament and more on pure cmake
* Contributors: Jose Luis Blanco-Claraco

1.8.1 (2025-05-28)
------------------
* Fix: Do not use the deprecated ament_target_dependencies()
* Contributors: Jose Luis Blanco-Claraco

1.8.0 (2025-05-25)
------------------
* Update copyright year
* Contributors: Jose Luis Blanco-Claraco

1.7.0 (2025-05-06)
------------------
* code clean up: remove useless dtors, and mark the required copy ctors as deleted
* Contributors: Jose Luis Blanco-Claraco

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
* Fix comment typo
* Contributors: Jose Luis Blanco-Claraco

1.5.0 (2024-12-26)
------------------

1.4.1 (2024-12-20)
------------------

1.4.0 (2024-12-18)
------------------
* Fix missing --ros-args too
* Forward --ros-args to BridgeROS2
* MOLA system yaml files: added "enabled" optional property for modules and rds visualizers
* Contributors: Jose Luis Blanco-Claraco

1.3.0 (2024-12-11)
------------------

1.2.1 (2024-09-29)
------------------

1.2.0 (2024-09-16)
------------------

1.1.3 (2024-08-28)
------------------
* Depend on new mrpt_lib packages (deprecate mrpt2)
* Contributors: Jose Luis Blanco-Claraco

1.1.2 (2024-08-26)
------------------

1.1.1 (2024-08-23)
------------------

1.1.0 (2024-08-18)
------------------
* Update clang-format style; add reformat bash script
* Merge pull request `#62 <https://github.com/MOLAorg/mola/issues/62>`_ from MOLAorg/docs-fixes
  Docs fixes
* Fix ament_xmllint warnings in package.xml
* Contributors: Jose Luis Blanco-Claraco

1.0.8 (2024-07-29)
------------------
* ament_lint_cmake: clean warnings
* Contributors: Jose Luis Blanco-Claraco

1.0.7 (2024-07-24)
------------------

1.0.6 (2024-06-21)
------------------

1.0.5 (2024-05-28)
------------------

1.0.4 (2024-05-14)
------------------
* bump cmake_minimum_required to 3.5
* Avoid global static objects
* Contributors: Jose Luis Blanco-Claraco

1.0.3 (2024-04-22)
------------------
* Fix package.xml website URL
* Contributors: Jose Luis Blanco-Claraco

1.0.2 (2024-04-04)
------------------
* BUGFIX: mola_launcher will not autoregister .so modules if installed via apt
* Contributors: Jose Luis Blanco-Claraco

1.0.1 (2024-03-28)
------------------
* code clean up.
* Contributors: Jose Luis Blanco-Claraco

1.0.0 (2024-03-19)
------------------
* ROS2 launch demos
* reorganize as monorepo
* Contributors: Jose Luis Blanco-Claraco

0.2.2 (2023-09-08)
------------------
* First complete public release
* Contributors: Jose Luis Blanco-Claraco

0.2.1 (2018-12-17)
------------------
* Initial commit
* Contributors: Jose Luis Blanco-Claraco
