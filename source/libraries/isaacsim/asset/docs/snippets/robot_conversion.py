# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Import a URDF robot with mesh decimation, then export it back to URDF with a temporary variant selection."""

import contextlib
import gc
import math
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from pxr import Sdf, Usd, UsdGeom

ROBOT = """<?xml version="1.0"?>
<robot name="robot">
  <link name="base">
    <inertial><mass value="1.0"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><mesh filename="ball.obj"/></geometry></visual>
    <collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision>
  </link>
  <link name="arm">
    <inertial><mass value="0.5"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><cylinder radius="0.05" length="0.4"/></geometry></visual>
    <collision><geometry><cylinder radius="0.05" length="0.4"/></geometry></collision>
  </link>
  <joint name="shoulder" type="revolute">
    <parent link="base"/><child link="arm"/><origin xyz="0 0 0.3"/><axis xyz="0 1 0"/>
    <limit lower="-1.5" upper="1.5" effort="10" velocity="1"/>
  </joint>
</robot>
"""


def ball_obj(rings: int = 48) -> str:
    """Return a dense UV sphere of radius 0.1 m as OBJ text, so decimation has faces to remove."""
    vertices, faces = [], []
    for i in range(rings + 1):
        theta = math.pi * i / rings
        for j in range(rings):
            phi = 2 * math.pi * j / rings
            x, y, z = math.sin(theta) * math.cos(phi), math.sin(theta) * math.sin(phi), math.cos(theta)
            vertices.append(f"v {0.1 * x:.6f} {0.1 * y:.6f} {0.1 * z:.6f}")
    for i in range(rings):
        for j in range(rings):
            a, b = i * rings + j + 1, i * rings + (j + 1) % rings + 1
            faces += [f"f {a} {a + rings} {b + rings}", f"f {a} {b + rings} {b}"]
    return "\n".join(vertices + faces) + "\n"


def mesh_faces(path: str) -> int:
    """Count the mesh faces that the stage at path composes, including instanced meshes."""
    stage = Usd.Stage.Open(path)
    prims = Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies())
    return sum(len(UsdGeom.Mesh(prim).GetFaceVertexCountsAttr().Get()) for prim in prims if prim.IsA(UsdGeom.Mesh))


SOURCE_FACES = 2 * 48 * 48

with contextlib.ExitStack() as cleanup:
    workspace = Path(cleanup.enter_context(tempfile.TemporaryDirectory()))
    cleanup.enter_context(contextlib.chdir(workspace))
    Path("ball.obj").write_text(ball_obj(), encoding="utf-8")
    Path("robot.urdf").write_text(ROBOT, encoding="utf-8")

    # [start-import]
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    config = URDFImporterConfig(
        urdf_path="robot.urdf",
        usd_path="output",
        decimate_meshes=True,
        mesh_decimation_max_mean_error_mm=1.0,
    )
    output_path = URDFImporter(config).import_urdf()
    # [end-import]

    assert 0 < mesh_faces(output_path) < SOURCE_FACES / 2

    # The importer writes robot.usda, with a Physics variant set, under output/robot.
    cleanup.enter_context(contextlib.chdir(Path(output_path).parent))

    # [start-export]
    from isaacsim.asset.exporter.urdf import UsdToUrdfConverter

    converter = UsdToUrdfConverter(
        "robot.usda",
        urdf_version="1.2",
        variant_root_prim_path="/robot",
        variant_selections={"Physics": "physx"},
    )
    converter.convert("robot.urdf")
    # [end-export]

    exported = ET.parse("robot.urdf").getroot()
    assert {link.get("name") for link in exported.findall("link")} >= {"base", "arm"}
    assert [joint.get("name") for joint in exported.findall("joint")] == ["shoulder"]

    # The converter's stage keeps the output layers open, and Windows cannot delete open files.
    del converter
    gc.collect()
    open_layers = [layer.realPath for layer in Sdf.Layer.GetLoadedLayers() if layer.realPath]
    assert not [path for path in open_layers if Path(path).resolve().is_relative_to(workspace.resolve())], open_layers
