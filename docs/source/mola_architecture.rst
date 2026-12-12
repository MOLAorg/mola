.. _concept_mola_architecture:
.. _concept_mola_arquitecture:

===================
MOLA architecture
===================

This page explains how a MOLA system is put together, for those who want to
compose their own systems or write new modules. How to write the system
configuration files is explained in :ref:`yaml_slam_cfg_file`.

.. contents::
   :depth: 1
   :local:
   :backlinks: none

|

Modules
---------

.. image:: imgs/mola-architecture.png

A MOLA system is a set of **modules**, each one an instance of a C++ class
implementing the ``mola::ExecutableBase`` interface. According to its role in
the system, a module also implements one or more of the virtual interfaces of
``mola_kernel``: a data source (``RawDataSourceBase``), a front end
(``FrontEndBase``), a state estimator (``NavStateFilter``), a map server
(``MapServer``), a visualizer (``VizInterface``), etc. These common interfaces
are what make modules reusable and interchangeable.

The system loader, :ref:`mola-cli <mola_cli>`, reads a
:ref:`system configuration file <yaml_slam_cfg_file>`, loads the required
libraries, creates the modules and runs their life cycle. Running modules find
each other by name or by the interface they implement, to exchange data and
signals directly.

|

.. _concepts_mola_paths:
.. _concepts_module_lib_dir:

How MOLA finds its modules
----------------------------

At start up, ``mola-cli`` loads every shared library whose file name contains ``mola``
(``*.so`` on Linux, ``*.dll`` on Windows) found in these directories, in this order:

1. The library output directory of the ``mola_launcher`` build (development builds).
2. The directories in the environment variable ``MOLA_MODULES_LIB_PATH``
   (``path1:path2:...``), for modules installed elsewhere.
3. The directories in ``LD_LIBRARY_PATH``. After sourcing a ROS 2 workspace
   (``source install/setup.bash``), it includes the ``lib`` directory of every installed
   package, so all MOLA modules are found with no further configuration.

Loading a library registers its classes, which can then be used as the ``type`` of a module
in a :ref:`system YAML file <yaml_slam_cfg_file>`. A library that cannot be loaded (e.g. a
missing dependency) is skipped with a warning.

To see the search paths and the modules found, and the classes they provide:

.. code-block:: bash

    mola-cli --list-modules
    mola-cli --rtti-list-all

To refer to a file installed by a ROS 2 package from a YAML file, use its share directory:
``$(ros2 pkg prefix <package>)/share/<package>/...`` (see :ref:`yaml_cmd`).

|

.. _concept_simulation_real_time:

Time: datasets and live sensors
---------------------------------

MOLA modules must work the same whether their inputs come from live sensors or
from a recorded dataset, including pausing it or changing the playback rate.
This makes it possible to debug front ends and back ends on recorded data, and
to run unit tests of complex SLAM systems on slow machines, e.g. build farms.

Hence, when writing a module:

- **Never** use the system clock for anything related to estimation, keyframe
  selection, etc.
- **Only** rely on the timestamps of the input observations. Every input is a
  class derived from ``mrpt::obs::CObservation``, whose ``timestamp`` field is
  the time at which the data was captured.

|

.. _concept_offline_replay:

Offline replay: writing modules that can run offline
------------------------------------------------------

The offline command-line tools (e.g. ``mola-lidar-odometry-cli``,
``mola-dlio-cli`` or ``mola-lidar-odometry-cli-kiss``) do not run a MOLA system
in real time: they replay a dataset as fast as the modules allow, without
dropping any input, so that two runs over the same data give the same result.
They all use the same driver, ``mola::OfflineReplay``
(``mola_kernel/utils/OfflineReplay.h``), which, for each dataset entry:

1. delivers its observations to each consumer (``mola::RawDataConsumer``), consumer by
   consumer, each one getting what its *selector* picks from the entry (by default, all of
   them, in order);
2. waits until every module that processes its input in the background reports it is idle;
3. moves on to the next entry, which was already read (and its lazy-load data loaded) on a
   background thread.

At the end of the input, it tells those modules that no more input will come.
``mola-cli --offline-replay`` runs a whole MOLA system from its launch files in
the same way, see :ref:`mola_cli_offline_replay`.

A module whose ``onNewObservation()`` only returns once the input has been fully
processed needs nothing else. A module that queues its input to its own threads
(or leaves it for its ``spinOnce()``) implements the optional mix-in
``mola::BusyStatusProvider`` (``mola_kernel/interfaces/BusyStatusProvider.h``)
and follows these rules:

- Never block inside ``onNewObservation()`` waiting for input that has not arrived
  yet: hold it back and retry when more input comes. The driver waits for the
  module to be idle before sending that input, so blocking would deadlock.
- ``isBusy()`` is true while there is accepted input the module can still finish
  **without receiving more input**. Input held back waiting for other input
  (e.g. a LiDAR scan waiting for the IMU readings covering its time span) does
  not count.
- ``onEndOfInput()``: no more input will come; process everything held back. It
  may return before that work finishes: the driver then waits for ``isBusy()``
  to become false. It may be called more than once, since a module flushed
  later can still send it input: each call processes what is held back then.
- Results must depend only on the input sequence: no wall-clock decisions
  (timeouts, rates) in the processing path.

.. code-block:: cpp

    class MyFrontEnd : public mola::FrontEndBase, public mola::BusyStatusProvider
    {
       public:
        void onNewObservation(const mrpt::obs::CObservation::ConstPtr& o) override;  // queues work
        bool isBusy() const override;   // queued or running work, not held-back input
        void onEndOfInput() override;   // process what is held back
    };

Modules that implement it already: ``mola::LidarOdometry``, ``mola::DlioOdometry``,
``mola::EllipseLioOdometry``, and every filter (``mola::FilterBase``, which filters one
observation at a time on a worker thread). To build against MOLA 3.8.0 or older too,
which lack this interface, check for its header with
``__has_include(<mola_kernel/interfaces/BusyStatusProvider.h>)``.

Using the driver from a program:

.. code-block:: cpp

    mola::OfflineReplay replay;
    replay.add_source(dataset);           // any mola::OfflineDatasetSource
    replay.add_consumer(frontEnd.get());  // all observations of each entry
    replay.add_consumer(other.get(),      // only one observation per entry
        mola::select_first_of_classes({CLASS_ID(mrpt::obs::CObservationPointCloud)}));
    replay.after_step = [&](const mola::ReplayStep& step) {
        // Runs once all modules are done with this entry. Return false to stop.
        return true;
    };
    replay.run();
