Heightmap importer
==================

Convert an occupancy image into USD terrain without a Kit instance. Pixels whose first channel is
below 127 become fixed-height collision cubes. A point instancer represents these cubes efficiently.
Pixel intensity selects occupied cells. It does not change their height.

Install ``isaacsim-asset``:

.. code-block:: bash

   pip install isaacsim-asset

Supply an explicit USD stage:

.. literalinclude:: snippets/create_heightmap.py
   :language: python
   :start-after: # [start-create]
   :end-before: # [end-create]

Cell size and cube height use meters. The importer generates terrain in the XY plane,
with Z as its vertical axis. By default, the importer sets a metric, Z-up stage and creates
a ground plane and distant light. The floor has an infinite collision plane and a finite
white mesh sized to the terrain bounds.

Adding terrain to an existing scene
-----------------------------------

To preserve stage metadata, use ``configure_stage_metadata=False``.
To preserve existing prims, use ``overwrite_existing=False``. Repeated calls then select a
free ``/World/occupancyMap_NN`` path, available through ``importer.terrain_path``.
You can disable ground plane and light creation independently. If overwriting is disabled,
the importer skips occupied floor and light paths.

Generation refuses to overwrite content that cannot be removed from the edit target,
including definitions in other or muted layers. The importer also protects hidden content below
inactive prims, instances, unloaded payloads, and unselected variants that can conflict. If you
preserve a Y-up stage, the importer does not rotate the Z-up terrain. Use a compatible stage or
transform the generated content explicitly.

The Kit panel supplies its current stage to this API. Scripts that migrate from the extension must
pass a stage to ``HeightmapImporter(stage)`` instead of calling ``HeightmapImporter()``. They must
import from ``isaacsim.asset.importer.heightmap`` instead of its former ``importer`` submodule.

.. toctree::
   :maxdepth: 1

   api_python
