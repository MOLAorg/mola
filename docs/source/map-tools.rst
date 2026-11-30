.. _map-tools:

==========
Map tools
==========

MOLA's ``.mm`` metric map format comes with a full ecosystem of CLI tools for
viewing, converting, filtering, and georeferencing maps.
Simple-maps (``.simplemap``, the keyframes a map is built from) are handled by
``sm2mm`` and ``sm-cli``; the per-keyframe facts they carry are described in
:ref:`simplemap-keyframe-metadata`.

|

Viewer
-------
.. toctree::
   :maxdepth: 1

   app_mm-viewer
   app_mm-render

|

Inspection and filtering
--------------------------
.. toctree::
   :maxdepth: 1

   app_mm-info
   app_mm-filter
   app_mm-georef
   app_mm-merge

|

Import / export
----------------
.. toctree::
   :maxdepth: 1

   app_mm2las
   app_mm2ply
   app_mm2txt
   app_mm2grid
   app_mm2kml
   app_txt2mm
   app_kitti2mm

|

Simple-map tools
------------------
.. toctree::
   :maxdepth: 1

   app_sm2mm
   app_sm-cli
   simplemap-keyframe-metadata

|

ICP tools
----------
.. toctree::
   :maxdepth: 1

   app_icp-log-viewer
   app_icp-run

|

Python
-------
.. toctree::
   :maxdepth: 1

   mp2p_icp_python
   mola_metric_maps_python
