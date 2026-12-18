URDF Export Extension [isaacsim.asset.exporter.urdf]
####################################################

URDF Exporter API
=================
The URDF exporter provides a Python API for converting USD articulated robots to URDF format.
Below is a sample demonstrating how to export a robot from an open USD stage.

Use ``root_prim_path`` to select the robot articulation or an ancestor that contains it.
Use ``variant_root_prim_path`` when the variant sets are authored on a different prim.
If you omit ``variant_root_prim_path``, the exporter uses ``root_prim_path`` when provided, then the stage default prim.

.. code-block:: python
    :linenos:

    import omni.usd
    from isaacsim.asset.exporter.urdf import UsdToUrdfConverter

    # Get the current stage.
    stage = omni.usd.get_context().get_stage()

    # Configure and export.
    converter = UsdToUrdfConverter(
        stage=stage,
        root_prim_path="/Asset/Robot",
        variant_root_prim_path="/Asset",
        variant_selections={"Configuration": "Franka"},
        mesh_dir_name="meshes",
        mesh_path_prefix="./",
    )

    output_path = converter.convert("my_robot.urdf")
    print(f"Exported URDF to: {output_path}")

.. autoclass:: isaacsim.asset.exporter.urdf.UsdToUrdfConverter
    :members:
    :undoc-members:
    :no-show-inheritance:
