# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Export UsdGeomMesh prims to OBJ files for URDF mesh references."""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
from collections.abc import Iterator
from dataclasses import dataclass as _dataclass
from typing import IO, Any

import numpy as np
from isaacsim.asset.exporter.urdf.converter.material_reader import (
    copy_texture_payload,
    get_texture_source_attribute,
    resolve_texture_paths,
    texture_reference_filename,
)
from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc
from numpy.typing import ArrayLike
from pxr import Gf, Usd, UsdGeom, UsdShade

from .transform_utils import get_prim_name, linear_to_srgb

_logger = Logger(__name__)


class MeshExporter:
    """Exports UsdGeomMesh prims to OBJ files, deduplicating by content hash.

    Args:
        mesh_dir: Directory where mesh files are written.
        mesh_prefix: Path prefix written into URDF mesh references.
    """

    def __init__(self, mesh_dir: str, mesh_prefix: str = "./") -> None:
        self._mesh_dir = mesh_dir
        self._mesh_prefix = mesh_prefix
        self._exported_by_path: dict[str, str] = {}
        # Entries [mesh arrays until hashed, content hash or None, URDF reference], grouped by _topology_key.
        self._exported_by_topology: dict[tuple[int, int, int], list[list]] = {}
        self._exported_by_proto_xf: dict[tuple[str, tuple[float, ...]], str] = {}

    @ovpc.profile(
        name="MeshExporter.export_mesh", category="isaacsim.asset.exporter.urdf", modes=ovpc.InstrumentationMode.NVTX
    )
    def export_mesh(self, prim: Usd.Prim, bake_transform: Gf.Matrix4d | None = None) -> str:
        """Export a UsdGeomMesh prim to an OBJ file.

        Args:
            prim: USD prim to read.
            bake_transform: Optional transform to bake into exported geometry.

        Returns:
            URDF-relative mesh filename.
        """
        prim_path = str(prim.GetPath())

        if prim_path in self._exported_by_path:
            return self._exported_by_path[prim_path]

        proto_xf_key = _make_proto_xf_key(prim, bake_transform)
        if proto_xf_key is not None and proto_xf_key in self._exported_by_proto_xf:
            urdf_ref = self._exported_by_proto_xf[proto_xf_key]
            self._exported_by_path[prim_path] = urdf_ref
            return urdf_ref

        arrays = _read_mesh_arrays(prim) if bake_transform is None else None
        group = self._exported_by_topology.setdefault(_topology_key(arrays), []) if arrays else None
        mesh_hash = None
        if group:
            mesh_hash = _hash_mesh_arrays(arrays)
            for entry in group:
                if entry[1] is None:
                    entry[1] = _hash_mesh_arrays(entry[0])
                    entry[0] = None
                if entry[1] == mesh_hash:
                    self._exported_by_path[prim_path] = entry[2]
                    return entry[2]

        mesh_name = _sanitize_filename(get_prim_name(prim))
        obj_filename = self._unique_filename(mesh_name, ".obj")
        obj_path = os.path.join(self._mesh_dir, obj_filename)

        os.makedirs(self._mesh_dir, exist_ok=True)

        _write_obj(prim, obj_path, bake_transform)

        urdf_ref = self._mesh_prefix + obj_filename
        self._exported_by_path[prim_path] = urdf_ref
        if proto_xf_key is not None:
            self._exported_by_proto_xf[proto_xf_key] = urdf_ref
        if group is not None:
            group.append([None if mesh_hash else arrays, mesh_hash, urdf_ref])
        return urdf_ref

    def export_cone(self, name: str, radius: float, height: float, axis: str = "Z", segments: int = 32) -> str:
        """Procedurally tessellate a cone and write it to an OBJ file.

        Args:
            name: Base filename for the OBJ.
            radius: Base radius of the cone.
            height: Total height of the cone.
            axis: Principal axis ("X", "Y", or "Z").
            segments: Number of circumferential segments.

        Returns:
            URDF-relative filename (with prefix).

        """
        obj_filename = self._unique_filename(_sanitize_filename(name), ".obj")
        obj_path = os.path.join(self._mesh_dir, obj_filename)
        os.makedirs(self._mesh_dir, exist_ok=True)
        _write_cone_obj(obj_path, radius, height, axis, segments)
        return self._mesh_prefix + obj_filename

    def _unique_filename(self, base: str, ext: str) -> str:
        candidate = f"{base}{ext}"
        counter = 1
        while os.path.exists(os.path.join(self._mesh_dir, candidate)):
            candidate = f"{base}_{counter}{ext}"
            counter += 1
        return candidate


def _write_cone_obj(obj_path: str, radius: float, height: float, axis: str = "Z", segments: int = 32) -> None:
    """Write a procedurally generated cone mesh to an OBJ file.

    The cone is centred at the origin with its principal axis along *axis*.
    Apex is at +height/2, base circle at -height/2.

    Args:
        obj_path: OBJ output file path.
        radius: Cone radius.
        height: Cone height.
        axis: Principal axis token.
        segments: Number of cone segments.
    """
    half_h = height / 2.0

    # Generate vertices in Z-up, remap at write time
    def _remap(x: float, y: float, z: float) -> tuple[float, float, float]:
        if axis == "X":
            return (z, x, y)
        elif axis == "Y":
            return (x, z, y)
        return (x, y, z)

    apex = _remap(0.0, 0.0, half_h)
    center = _remap(0.0, 0.0, -half_h)

    base_verts = []
    for i in range(segments):
        theta = 2.0 * math.pi * i / segments
        bx = radius * math.cos(theta)
        by = radius * math.sin(theta)
        base_verts.append(_remap(bx, by, -half_h))

    with open(obj_path, "w") as f:
        f.write("# Procedural cone mesh\n")
        f.write(f"v {apex[0]:.8f} {apex[1]:.8f} {apex[2]:.8f}\n")
        f.write(f"v {center[0]:.8f} {center[1]:.8f} {center[2]:.8f}\n")
        for v in base_verts:
            f.write(f"v {v[0]:.8f} {v[1]:.8f} {v[2]:.8f}\n")

        # Vertex indices: 1 = apex, 2 = center, 3..3+N-1 = base ring
        for i in range(segments):
            bi = i + 3
            bn = (i + 1) % segments + 3
            # Side face (apex, base[i], base[i+1])
            f.write(f"f 1 {bi} {bn}\n")
            # Base face (center, base[i+1], base[i]) — reversed for outward normal
            f.write(f"f 2 {bn} {bi}\n")


def _resolve_prototype_path(prim: Usd.Prim) -> str | None:
    """Return the prototype prim path for an instance proxy, or None.

    Walks up the prim tree via :meth:`Usd.Prim.GetParent` because
    ``Usd.Prim`` does not expose ``GetAncestorsRange`` in the Python
    bindings (only the C++ API does).

    Args:
        prim: USD prim to read.

    Returns:
        Prototype prim path, or None if the prim is not instanced.
    """
    if prim.IsInstanceProxy():
        proto = prim.GetPrimInPrototype()
        if proto and proto.IsValid():
            return str(proto.GetPath())
    ancestor = prim.GetParent()
    while ancestor and ancestor.IsValid() and not ancestor.IsPseudoRoot():
        if ancestor.IsInstanceProxy():
            proto = ancestor.GetPrimInPrototype()
            if proto and proto.IsValid():
                rel = prim.GetPath().MakeRelativePath(ancestor.GetPath())
                return str(proto.GetPath().AppendPath(rel))
        ancestor = ancestor.GetParent()
    return None


def _matrix4d_to_tuple(mat: Gf.Matrix4d) -> tuple[float, ...]:
    """Convert a Gf.Matrix4d to a hashable tuple of rounded floats.

    Precision of 6 decimals (~micrometer) is sufficient for dedup while
    absorbing floating-point noise from composed world-transform chains.

    Args:
        mat: Matrix to convert or material data to write.

    Returns:
        Hashable matrix tuple.
    """
    return tuple(round(mat[r][c], 6) for r in range(4) for c in range(4))


def _make_proto_xf_key(prim: Usd.Prim, bake_transform: Gf.Matrix4d | None) -> tuple[str, tuple[float, ...]] | None:
    """Build a dedup key from (prototype_path, bake_transform) for instances.

    Returns None for non-instanced prims (they use prim-path dedup instead).

    Args:
        prim: USD prim to read.
        bake_transform: Optional transform to bake into exported geometry.

    Returns:
        Prototype transform key, or None for non-instanced prims.
    """
    proto_path = _resolve_prototype_path(prim)
    if proto_path is None:
        return None
    xf_tuple = _matrix4d_to_tuple(bake_transform) if bake_transform is not None else ()
    return (proto_path, xf_tuple)


_CHUNK = 1 << 15


def _format_chunks(template: str, per_item: int, values: ArrayLike) -> Iterator[str]:
    """Yield ``template`` applied to each group of ``per_item`` values, in chunks."""
    flat = np.asarray(values).ravel()
    step = _CHUNK * per_item
    for start in range(0, len(flat), step):
        part = flat[start : start + step].tolist()
        yield template * (len(part) // per_item) % tuple(part)


def _format_coordinate_lines(prefix: str, values: ArrayLike) -> Iterator[str]:
    """Yield ``prefix %.8f ...`` OBJ lines, one per row of ``values``."""
    rows = np.asarray(values)
    for start in range(0, len(rows), _CHUNK):
        part = rows[start : start + _CHUNK]
        if (
            part.dtype != np.float32
            or part.size < 2048
            or not (scaled := np.abs(np.rint(part.astype(np.float64).ravel() * 1e8))).max() < 2.0**62
        ):
            yield from _format_chunks(prefix + " %.8f" * part.shape[1] + "\n", part.shape[1], part)
            continue
        # float32 times 1e8 is exact in float64, so `np.rint()` rounds as `%.8f` does.
        n = scaled.astype(np.int64)
        width = max(9, len(str(n.max())))
        digits = np.zeros((n.size, width), dtype=np.uint8)
        for k in range(width):
            digits[:, width - 1 - k] = np.where((n >= 10**k) | (k < 9), n // 10**k % 10 + ord("0"), 0)
        column = np.ones((n.size, 1), dtype=np.uint8)
        sign = np.where(np.signbit(part.ravel()), ord("-"), 0).astype(np.uint8)[:, None]
        fields = np.concatenate((column * ord(" "), sign, digits[:, :-8], column * ord("."), digits[:, -8:]), axis=1)
        keyword = np.broadcast_to(np.frombuffer(prefix.encode(), dtype=np.uint8), (len(part), len(prefix)))
        lines = np.concatenate(
            (keyword, fields.reshape(len(part), -1), column[: len(part)] * ord("\n")), axis=1
        ).ravel()
        yield lines[lines != 0].tobytes().decode()


def _read_mesh_arrays(prim: Usd.Prim) -> list[tuple]:
    """Return ``(points, face_indices, face_counts)`` for every mesh at or below ``prim``."""
    meshes = [prim] if prim.IsA(UsdGeom.Mesh) else [child for child in Usd.PrimRange(prim) if child.IsA(UsdGeom.Mesh)]
    return [
        (mesh.GetPointsAttr().Get(), mesh.GetFaceVertexIndicesAttr().Get(), mesh.GetFaceVertexCountsAttr().Get())
        for mesh in map(UsdGeom.Mesh, meshes)
    ]


def _topology_key(arrays: list[tuple]) -> tuple[int, int, int]:
    """Return total array lengths; meshes with equal hashes have equal keys."""
    return tuple(sum(len(mesh[i]) if mesh[i] is not None else 0 for mesh in arrays) for i in range(3))


def _hash_mesh_arrays(arrays: list[tuple]) -> str:
    """Return a content hash of mesh points and topology."""
    h = hashlib.sha256()
    for points, face_indices, face_counts in arrays:
        for template, per_item, values in (
            ("%.6f,%.6f,%.6f|", 3, points),
            ("%d,", 1, face_indices),
            ("%d;", 1, face_counts),
        ):
            if values is not None:
                for chunk in _format_chunks(template, per_item, values):
                    h.update(chunk.encode())
    return h.hexdigest()


def _write_obj(prim: Usd.Prim, obj_path: str, bake_transform: Gf.Matrix4d | None = None) -> None:
    """Write a UsdGeomMesh to a Wavefront OBJ file with MTL sidecar.

    Handles UsdGeomSubset children for per-face-group material assignment.
    If bake_transform is provided, all vertices and normals are transformed
    by it so the OBJ contains geometry in the URDF link frame.

    Args:
        prim: USD prim to read.
        obj_path: OBJ output file path.
        bake_transform: Optional transform to bake into exported geometry.
    """
    meshes = []
    if prim.IsA(UsdGeom.Mesh):
        meshes.append(prim)
    else:
        for child in Usd.PrimRange(prim):
            if child.IsA(UsdGeom.Mesh):
                meshes.append(child)

    if not meshes:
        _logger.warning(f"No mesh data found under {prim.GetPath()}")
        return

    mtl_basename = os.path.splitext(os.path.basename(obj_path))[0] + ".mtl"
    mtl_path = os.path.join(os.path.dirname(obj_path), mtl_basename)
    materials_to_write: dict[str, _MtlData] = {}
    udim_variants: dict[tuple[str, int], str] = {}

    # Reserve every authored material name before generating UDIM tile
    # variants, so a variant cannot claim a name used by a later mesh.
    for mesh_prim in meshes:
        for subset_prim, _ in _get_geom_subsets(mesh_prim):
            _collect_material(subset_prim, materials_to_write)
        _collect_material(mesh_prim, materials_to_write)

    with open(obj_path, "w") as f:
        f.write(f"# Exported from USD: {prim.GetPath()}\n")
        f.write(f"mtllib {mtl_basename}\n\n")

        vertex_offset = 0
        texcoord_offset = 0

        for mesh_prim in meshes:
            mesh = UsdGeom.Mesh(mesh_prim)
            group_name = mesh_prim.GetName()
            f.write(f"g {group_name}\n")

            points = mesh.GetPointsAttr().Get()
            face_counts = mesh.GetFaceVertexCountsAttr().Get()
            face_indices = mesh.GetFaceVertexIndicesAttr().Get()

            if points is None or face_counts is None or face_indices is None:
                _logger.warning(f"Mesh {mesh_prim.GetPath()} has incomplete topology")
                continue

            if bake_transform is not None:
                points = [bake_transform.Transform(Gf.Vec3d(float(p[0]), float(p[1]), float(p[2]))) for p in points]
            f.writelines(_format_coordinate_lines("v", points))

            texcoords, tc_indices, tc_interp = _get_texcoords_full(mesh_prim)
            has_texcoords = texcoords is not None and len(texcoords) > 0
            if has_texcoords:
                f.writelines(_format_coordinate_lines("vt", np.asarray(texcoords)[:, :2]))

            face_data = _FaceIndexData(
                face_counts=face_counts,
                face_indices=face_indices,
                v_off=vertex_offset,
                n_off=0,
                t_off=texcoord_offset,
                has_n=False,
                has_t=has_texcoords,
                tc_interp=tc_interp,
                tc_indices=tc_indices,
                texcoords=texcoords,
            )

            subsets = _get_geom_subsets(mesh_prim)

            if subsets:
                _write_faces_with_subsets(
                    f,
                    face_data,
                    subsets,
                    mesh_prim,
                    materials_to_write,
                    udim_variants,
                )
            else:
                mat_name = _collect_material(mesh_prim, materials_to_write)
                if mat_name:
                    _write_faces_with_material(
                        f,
                        face_data,
                        mat_name,
                        materials_to_write,
                        udim_variants,
                    )
                else:
                    _write_faces(f, face_data)

            vertex_offset += len(points)
            if has_texcoords:
                texcoord_offset += len(texcoords)

    if materials_to_write:
        _write_mtl(mtl_path, materials_to_write)


# --- Face writing ---


@_dataclass
class _FaceIndexData:
    """Collected indexing data for face writing."""

    face_counts: list
    face_indices: list
    v_off: int
    n_off: int
    t_off: int
    has_n: bool
    has_t: bool
    normal_interp: str = "faceVarying"
    tc_interp: str = "faceVarying"
    tc_indices: list | None = None
    texcoords: list | None = None


def _write_faces(f: IO[str], fd: _FaceIndexData) -> None:
    """Write face definitions for all faces.

    Args:
        f: Open OBJ file handle.
        fd: Face index data to write.
    """
    lines = _format_faces(fd)
    if lines is not None:
        f.writelines(lines)
        return
    idx = 0
    for face_index, count in enumerate(fd.face_counts):
        f.write("f")
        for _ in range(count):
            _write_face_vertex(f, fd, idx, face_index)
            idx += 1
        f.write("\n")


def _write_faces_with_material(
    f: IO[str],
    fd: _FaceIndexData,
    material_name: str,
    materials_dict: dict[str, _MtlData],
    udim_variants: dict[tuple[str, int], str],
) -> None:
    """Write faces using a conventional material or concrete UDIM tile variants.

    Args:
        f: Open OBJ file handle.
        fd: Face index data to write.
        material_name: Base material name.
        materials_dict: Material dictionary to update.
        udim_variants: Generated material name for each base material and tile.
    """
    texture_file = materials_dict[material_name].texture_file
    lines = None if texture_file and UsdShade.UdimUtils.IsUdimIdentifier(texture_file) else _format_faces(fd)
    if lines is not None:
        f.write(f"usemtl {material_name}\n")
        f.writelines(lines)
        return
    current_mat = None
    idx = 0
    for face_index, count in enumerate(fd.face_counts):
        face_mat = _resolve_face_material(
            material_name,
            materials_dict,
            udim_variants,
            fd,
            face_index,
            idx,
            int(count),
        )
        if face_mat != current_mat:
            f.write(f"usemtl {face_mat}\n")
            current_mat = face_mat

        f.write("f")
        for _ in range(count):
            _write_face_vertex(f, fd, idx, face_index)
            idx += 1
        f.write("\n")


def _write_faces_with_subsets(
    f: IO[str],
    fd: _FaceIndexData,
    subsets: list[tuple[Usd.Prim, list[int]]],
    mesh_prim: Usd.Prim,
    materials_dict: dict[str, _MtlData],
    udim_variants: dict[tuple[str, int], str],
) -> None:
    """Write faces grouped by GeomSubset material assignments.

    Args:
        f: Open OBJ file handle.
        fd: Face index data to write.
        subsets: GeomSubset face assignments.
        mesh_prim: Mesh prim to inspect.
        materials_dict: Material dictionary to update.
        udim_variants: Generated material name for each base material and tile.
    """
    face_to_subset_mat: dict[int, str] = {}
    for subset_prim, subset_indices in subsets:
        mat_name = _collect_material(subset_prim, materials_dict)
        if mat_name:
            for fi in subset_indices:
                face_to_subset_mat[int(fi)] = mat_name

    mesh_mat = _collect_material(mesh_prim, materials_dict)

    current_mat = None
    idx = 0
    for face_idx, count in enumerate(fd.face_counts):
        base_mat = face_to_subset_mat.get(face_idx, mesh_mat)
        mat = (
            _resolve_face_material(
                base_mat,
                materials_dict,
                udim_variants,
                fd,
                face_idx,
                idx,
                int(count),
            )
            if base_mat
            else None
        )
        if mat and mat != current_mat:
            f.write(f"usemtl {mat}\n")
            current_mat = mat

        f.write("f")
        for _ in range(count):
            _write_face_vertex(f, fd, idx, face_idx)
            idx += 1
        f.write("\n")


def _format_faces(fd: _FaceIndexData) -> Iterator[str] | None:
    """Return lazily formatted ``f`` lines matching ``_write_face_vertex()``, or None for the per-vertex path."""
    counts = np.asarray(fd.face_counts, dtype=np.int64)
    indices = np.asarray(fd.face_indices, dtype=np.int64)
    if not counts.size or counts.min() < 0 or counts.sum() != indices.size:
        return None
    ids = indices + 1 + fd.v_off
    vertex, width = " %d", 1
    if fd.has_t:
        if fd.tc_interp == "constant":
            tc = np.zeros_like(indices)
        elif fd.tc_interp == "uniform":
            tc = np.repeat(np.arange(counts.size), counts)
        elif fd.tc_interp in ("varying", "vertex"):
            tc = indices
        elif fd.tc_interp == "faceVarying":
            tc = np.arange(indices.size)
        else:
            return None
        if fd.tc_indices is not None:
            tc = np.asarray(fd.tc_indices, dtype=np.int64)[tc]
        ids = np.stack((ids, tc + 1 + fd.t_off), axis=1)
        vertex, width = " %d/%d", 2
    lines = {k: "f" + vertex * k + "\n" for k in set(counts.tolist())}
    templates = [lines[k] for k in counts.tolist()]
    bounds = np.concatenate(([0], np.cumsum(counts) * width)).tolist()
    values = ids.ravel()
    return (
        "".join(templates[start : start + _CHUNK])
        % tuple(values[bounds[start] : bounds[min(start + _CHUNK, counts.size)]].tolist())
        for start in range(0, counts.size, _CHUNK)
    )


def _get_texcoord_interpolation_index(fd: _FaceIndexData, face_vertex_index: int, face_index: int) -> int:
    """Return the texture-coordinate index at the primvar interpolation rate.

    Args:
        fd: Face indices and texture-coordinate interpolation data.
        face_vertex_index: Flattened face-vertex index.
        face_index: Index of the face containing the vertex.

    Returns:
        Index into the texture-coordinate values for the interpolation rate.

    Raises:
        ValueError: If the texture-coordinate interpolation is not constant, uniform, varying, vertex, or
            faceVarying.
    """
    if fd.tc_interp == "constant":
        return 0
    if fd.tc_interp == "uniform":
        return face_index
    if fd.tc_interp in ("varying", "vertex"):
        return int(fd.face_indices[face_vertex_index])
    if fd.tc_interp == "faceVarying":
        return face_vertex_index
    raise ValueError(f"Unsupported texture coordinate interpolation: {fd.tc_interp}")


def _write_face_vertex(f: IO[str], fd: _FaceIndexData, idx: int, face_index: int) -> None:
    """Write a single face vertex reference with correct indexing.

    Handles constant, uniform, varying, vertex, faceVarying, and indexed primvar
    interpolation modes.

    Args:
        f: Open OBJ file handle.
        fd: Face index data to write.
        idx: Face-vertex index to write.
        face_index: Face index containing the face vertex.
    """
    vi = fd.face_indices[idx] + 1 + fd.v_off

    if fd.has_n:
        if fd.normal_interp == "vertex":
            ni = fd.face_indices[idx] + 1 + fd.n_off
        else:
            ni = idx + 1 + fd.n_off
    else:
        ni = None

    if fd.has_t:
        tc_index_index = _get_texcoord_interpolation_index(fd, idx, face_index)
        if fd.tc_indices is not None:
            ti = fd.tc_indices[tc_index_index] + 1 + fd.t_off
        else:
            ti = tc_index_index + 1 + fd.t_off
    else:
        ti = None

    if ni is not None and ti is not None:
        f.write(f" {vi}/{ti}/{ni}")
    elif ni is not None:
        f.write(f" {vi}//{ni}")
    elif ti is not None:
        f.write(f" {vi}/{ti}")
    else:
        f.write(f" {vi}")


def _resolve_face_material(
    material_name: str,
    materials_dict: dict[str, _MtlData],
    udim_variants: dict[tuple[str, int], str],
    fd: _FaceIndexData,
    face_index: int,
    face_vertex_start: int,
    face_vertex_count: int,
) -> str:
    """Resolve a material name, specializing UDIM materials per concrete face tile.

    Args:
        material_name: Base material name.
        materials_dict: Material dictionary to update.
        udim_variants: Generated material name for each base material and tile.
        fd: Face index data containing texture coordinates.
        face_index: Index of the face being written.
        face_vertex_start: First face-vertex index.
        face_vertex_count: Number of vertices in the face.

    Returns:
        Base material name or a concrete UDIM tile variant name.

    Raises:
        ValueError: If the face has invalid UV data or its tile payload is unavailable.
    """
    data = materials_dict[material_name]
    if not data.texture_file or not UsdShade.UdimUtils.IsUdimIdentifier(data.texture_file):
        return material_name

    tile = _face_udim_tile(fd, face_index, face_vertex_start, face_vertex_count)
    group = hashlib.sha256(json.dumps([material_name, data.texture_payloads]).encode("utf-8")).hexdigest()[:16]
    variant_key = (material_name, tile)
    if variant_key in udim_variants:
        return udim_variants[variant_key]

    variant_base = _sanitize_filename(f"{material_name}_udim_{group}_{tile}")
    variant_name = _unique_material_name(variant_base, materials_dict)

    expected_name = os.path.basename(data.texture_file.replace("<UDIM>", str(tile)))
    payload = next(
        (candidate for candidate in data.texture_payloads if texture_reference_filename(candidate) == expected_name),
        None,
    )
    if payload is None:
        raise ValueError(f"UDIM tile {tile} required by material {material_name!r} has no resolved payload")

    variant = _MtlData()
    variant.kd = data.kd
    variant.ks = data.ks
    variant.ke = data.ke
    variant.ns = data.ns
    variant.metallic = data.metallic
    variant.roughness = data.roughness
    variant.opacity = data.opacity
    variant.texture_file = payload
    variant.texture_payloads = list(data.texture_payloads)
    pattern = re.escape(data.texture_file).replace(re.escape("<UDIM>"), r"([0-9]{4})")
    tiles = {}
    for source in data.texture_payloads:
        match = re.fullmatch(pattern, texture_reference_filename(source) or "")
        if match:
            tiles[match[1]] = source
    variant.source_udim = {"version": 1, "group": group, "name": material_name, "tile": tile, "tiles": tiles}
    materials_dict[variant_name] = variant
    udim_variants[variant_key] = variant_name
    return variant_name


def _unique_material_name(base_name: str, materials_dict: dict[str, _MtlData]) -> str:
    """Return a material name that does not collide with existing entries."""
    candidate = base_name
    suffix = 1
    while candidate in materials_dict:
        candidate = f"{base_name}_{suffix}"
        suffix += 1
    return candidate


def _face_udim_tile(fd: _FaceIndexData, face_index: int, face_vertex_start: int, face_vertex_count: int) -> int:
    """Return the one UDIM tile containing a face.

    Args:
        fd: Face index data containing texture coordinates.
        face_index: Index of the face being resolved.
        face_vertex_start: First face-vertex index.
        face_vertex_count: Number of vertices in the face.

    Returns:
        Concrete UDIM tile number.

    Raises:
        ValueError: If UV data is missing, invalid, or spans multiple tiles.
    """
    if not fd.has_t or fd.texcoords is None:
        raise ValueError("UDIM material requires complete texture coordinates")
    if face_vertex_count <= 0:
        raise ValueError("UDIM material requires at least one texture coordinate per face")
    if face_vertex_start < 0 or face_vertex_start + face_vertex_count > len(fd.face_indices):
        raise ValueError("UDIM face indices are outside the available topology")

    uvs: list[tuple[float, float]] = []
    for face_vertex_index in range(face_vertex_start, face_vertex_start + face_vertex_count):
        interpolation_index = _get_texcoord_interpolation_index(fd, face_vertex_index, face_index)
        if fd.tc_indices is not None:
            if interpolation_index < 0 or interpolation_index >= len(fd.tc_indices):
                raise ValueError(
                    f"UDIM texture coordinate index {interpolation_index} is outside "
                    f"the authored index range 0..{len(fd.tc_indices) - 1}"
                )
            texcoord_index = int(fd.tc_indices[interpolation_index])
        else:
            texcoord_index = interpolation_index
        if texcoord_index < 0 or texcoord_index >= len(fd.texcoords):
            raise ValueError(
                f"UDIM texture coordinate index {texcoord_index} is outside "
                f"the available range 0..{len(fd.texcoords) - 1}"
            )

        texcoord = fd.texcoords[texcoord_index]
        try:
            u = float(texcoord[0])
            v = float(texcoord[1])
        except (IndexError, TypeError, ValueError) as exc:
            raise ValueError("UDIM texture coordinates must contain numeric U and V values") from exc
        if not math.isfinite(u) or not math.isfinite(v):
            raise ValueError("UDIM texture coordinates must be finite")
        uvs.append((u, v))

    mean_u = sum(uv[0] for uv in uvs) / len(uvs)
    mean_v = sum(uv[1] for uv in uvs) / len(uvs)
    tile_u = math.floor(mean_u)
    tile_v = math.floor(mean_v)
    if tile_u < 0 or tile_u > 9 or tile_v < 0:
        raise ValueError(f"Unsupported UDIM tile coordinates: u={tile_u}, v={tile_v}")

    tolerance = 1e-6
    for u, v in uvs:
        if (
            u < tile_u - tolerance
            or u > tile_u + 1.0 + tolerance
            or v < tile_v - tolerance
            or v > tile_v + 1.0 + tolerance
        ):
            raise ValueError(
                "UDIM face crosses tile boundaries; deterministic OBJ material assignment "
                "requires each face to belong to one tile"
            )

    return 1001 + tile_u + 10 * tile_v


# --- GeomSubset handling ---


def _get_geom_subsets(mesh_prim: Usd.Prim) -> list[tuple[Usd.Prim, list[int]]]:
    """Get GeomSubset children with their face indices.

    Args:
        mesh_prim: Mesh prim to inspect.

    Returns:
        GeomSubset children and face indices.
    """
    subsets = []
    for child in mesh_prim.GetChildren():
        if not child.IsA(UsdGeom.Subset):
            continue
        subset = UsdGeom.Subset(child)
        indices_attr = subset.GetIndicesAttr()
        if not indices_attr:
            continue
        indices = indices_attr.Get()
        if indices is None:
            continue
        subsets.append((child, list(indices)))
    return subsets


# --- Material reading ---


class _MtlData:
    """Material data for MTL file output."""

    def __init__(self) -> None:
        self.kd: tuple[float, float, float] = (0.8, 0.8, 0.8)
        self.ks: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.ke: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.ns: float = 0.0
        self.metallic: float = 0.0
        self.roughness: float = 0.5
        self.opacity: float = 1.0
        self.texture_file: str | None = None
        self.texture_payloads: list[str] = []
        self.source_udim: dict | None = None


def _collect_material(prim: Usd.Prim, materials_dict: dict[str, _MtlData]) -> str | None:
    """Read material from a prim's binding and add to the materials dict.

    Searches the prim itself, then walks up ancestors to find inherited
    bindings. Handles instance proxies by also checking the non-instanced
    hierarchy.

    Args:
        prim: USD prim to read.
        materials_dict: Material dictionary to update.

    Returns:
        Material name, or None if no material is bound.
    """
    material = _find_bound_material(prim)
    if not material:
        return None

    mat_name = _sanitize_filename(get_prim_name(material.GetPrim()))

    if mat_name not in materials_dict:
        mtl_data = _read_material_data(material)
        materials_dict[mat_name] = mtl_data

    return mat_name


def _find_bound_material(prim: Usd.Prim) -> UsdShade.Material | None:
    """Find the bound material for a prim, handling instance proxies.

    Tries ComputeBoundMaterial first. If that fails (common with instance
    proxies), walks up the prim hierarchy checking each ancestor. Also
    checks material:binding relationships directly for MDL materials
    that may not be found by ComputeBoundMaterial.

    Args:
        prim: USD prim to read.

    Returns:
        Bound material, or None if absent.
    """
    binding_api = UsdShade.MaterialBindingAPI(prim)
    if binding_api:
        bound = binding_api.ComputeBoundMaterial()
        if bound and bound[0]:
            return bound[0]

    current = prim
    while current and current.IsValid() and not current.IsPseudoRoot():
        rel = current.GetRelationship("material:binding")
        if rel and rel.IsValid():
            targets = rel.GetTargets()
            if targets:
                mat_prim = current.GetStage().GetPrimAtPath(targets[0])
                if mat_prim and mat_prim.IsValid():
                    mat = UsdShade.Material(mat_prim)
                    if mat:
                        return mat

        current = current.GetParent()

    return None


def _read_material_data(material: UsdShade.Material) -> _MtlData:
    """Extract diffuse color, opacity, and texture from a UsdShadeMaterial.

    Supports multiple shader types by scanning all child shader prims
    for known diffuse color inputs. Works with UsdPreviewSurface, OmniPBR,
    and other MDL shaders.

    Args:
        material: USD shade material to read.

    Returns:
        Material data for MTL output.
    """
    data = _MtlData()

    mat_prim = material.GetPrim()

    # Strategy 1: scan all child shader prims for known color inputs
    for child in mat_prim.GetChildren():
        shader = UsdShade.Shader(child)
        if not shader:
            continue
        if _read_shader_color(shader, data):
            return data

    # Strategy 2: follow surface output connections
    for render_context in ("", "mdl", "ri"):
        surface_output = material.GetSurfaceOutput(render_context)
        if not surface_output:
            continue
        sources = _get_sources(surface_output)
        for src in sources or []:
            if not src.source:
                continue
            shader = UsdShade.Shader(src.source.GetPrim())
            if shader and _read_shader_color(shader, data):
                return data

    # Strategy 3: parse the .mdl source asset for parameters not authored as
    # USD shader inputs (otherwise the MTL would default to flat gray).
    for child in mat_prim.GetChildren():
        shader = UsdShade.Shader(child)
        if shader and _read_mdl_shader(shader, data):
            return data

    return data


def _read_shader_color(shader: UsdShade.Shader, data: _MtlData) -> bool:
    """Try to read diffuse color from a shader using known input names.

    Returns True if a color was found.

    Args:
        shader: USD shader to read.
        data: Material data to populate.

    Returns:
        True if a diffuse color was found, False otherwise.
    """
    _COLOR_INPUTS = [
        "diffuse_color_constant",
        "diffuseColor",
        "base_color",
        "albedo",
        "BaseColor",
    ]
    _OPACITY_INPUTS = ["opacity_constant", "opacity", "enable_opacity"]
    _TEXTURE_INPUTS = ["diffuse_texture", "albedo_texture"]

    found_color = False

    for name in _COLOR_INPUTS:
        inp = shader.GetInput(name)
        if not inp:
            continue
        # Check for texture connection first
        conn_sources = _get_sources(inp)
        if conn_sources:
            for cs in conn_sources:
                if cs.source:
                    tex_shader = UsdShade.Shader(cs.source.GetPrim())
                    if tex_shader:
                        _read_texture_from_shader(tex_shader, data)
                        fallback = tex_shader.GetInput("fallback")
                        if fallback and fallback.Get() is not None:
                            fb = fallback.Get()
                            if hasattr(fb, "__len__") and len(fb) >= 3:
                                data.kd = _linear_color_to_srgb(fb)
                                found_color = True
            if found_color:
                break

        val = _get_input_value(inp)
        if val is not None and hasattr(val, "__len__") and len(val) >= 3:
            data.kd = _linear_color_to_srgb(val)
            found_color = True
            break

    for name in _OPACITY_INPUTS:
        inp = shader.GetInput(name)
        if inp:
            val = _get_input_value(inp)
            if isinstance(val, (int, float)):
                data.opacity = float(val)
                break

    for name in _TEXTURE_INPUTS:
        inp = shader.GetInput(name)
        if inp:
            source_attribute = get_texture_source_attribute(inp)
            val = source_attribute.Get()
            if val is not None:
                _set_texture_data(val, shader.GetPrim(), source_attribute, data)

    _METALLIC_INPUTS = ["metallic_constant", "metallic"]
    for name in _METALLIC_INPUTS:
        inp = shader.GetInput(name)
        if inp:
            val = _get_input_value(inp)
            if isinstance(val, (int, float)):
                data.metallic = float(val)
                m = data.metallic
                data.ks = (m, m, m)
                data.ns = (1.0 - data.roughness) * 1000.0
                break

    _ROUGHNESS_INPUTS = ["reflection_roughness_constant", "roughness"]
    for name in _ROUGHNESS_INPUTS:
        inp = shader.GetInput(name)
        if inp:
            val = _get_input_value(inp)
            if isinstance(val, (int, float)):
                data.roughness = float(val)
                data.ns = (1.0 - data.roughness) * 1000.0
                break

    _EMISSIVE_COLOR_INPUTS = ["emissive_color", "emissiveColor"]
    for name in _EMISSIVE_COLOR_INPUTS:
        inp = shader.GetInput(name)
        if inp:
            val = _get_input_value(inp)
            if hasattr(val, "__len__") and len(val) >= 3:
                data.ke = _linear_color_to_srgb(val)
                break

    _EMISSIVE_INTENSITY_INPUTS = ["emissive_intensity"]
    for name in _EMISSIVE_INTENSITY_INPUTS:
        inp = shader.GetInput(name)
        if inp:
            input_value = _get_input_value(inp)
            if input_value is not None:
                val = float(input_value)
                if val > 0 and data.ke == (0.0, 0.0, 0.0):
                    data.ke = _linear_color_to_srgb((val, val, val))
                break

    return found_color


def _get_input_value(shader_input: UsdShade.Input, visited: set[str] | None = None) -> Any | None:
    """Get an authored input value through material-interface connections.

    Args:
        shader_input: Shader input whose value should be resolved.
        visited: Property paths already visited while resolving the connection.

    Returns:
        Direct or connected authored value, or None if unavailable.
    """
    if visited is None:
        visited = set()
    input_path = str(shader_input.GetAttr().GetPath())
    if input_path in visited:
        return None
    visited.add(input_path)

    sources = _get_sources(shader_input)
    for source in sources:
        if not source.source:
            continue
        source_input = source.source.GetInput(source.sourceName)
        if source_input:
            value = _get_input_value(source_input, visited)
            if value is not None:
                return value

    if sources:
        return None

    value = shader_input.Get()
    if value is not None:
        return value
    for attribute in shader_input.GetValueProducingAttributes():
        value = attribute.Get()
        if value is not None:
            return value
    return None


_MDL_PARAM_CACHE: dict[str, dict] = {}


def _resolve_mdl_asset_path(shader: UsdShade.Shader) -> str | None:
    """Resolve the absolute path of a shader's ``.mdl`` source asset.

    A relative asset path (e.g. ``@../Materials/Foo.mdl@``) must be anchored to
    the layer that authored it, not the stage root layer. The asset is commonly
    authored in a payload/reference sublayer (``payloads/materials.usda``), so
    anchoring to the root layer resolves to the wrong directory. The resolver's
    ``resolvedPath`` is preferred when populated, but it can be empty for
    instance-proxy/prototype shaders, so fall back to anchoring against the
    authoring layer.

    Args:
        shader: USD shader to read.

    Returns:
        Absolute ``.mdl`` path, or None if it cannot be resolved.
    """
    asset = shader.GetSourceAsset("mdl")
    if asset is not None and asset.resolvedPath:
        return asset.resolvedPath

    attr = shader.GetPrim().GetAttribute("info:mdl:sourceAsset")
    if not attr:
        return None
    value = attr.Get()
    raw = getattr(value, "path", None) if value is not None else None
    if not raw:
        return None
    if os.path.isabs(raw):
        return raw

    for spec in attr.GetPropertyStack(Usd.TimeCode.Default()):
        anchored = spec.layer.ComputeAbsolutePath(raw)
        if anchored and os.path.exists(anchored):
            return anchored
    return None


def _read_mdl_shader(shader: UsdShade.Shader, data: _MtlData) -> bool:
    """Recover OmniPBR-style parameters from a shader's ``.mdl`` source asset.

    USD-authored shader inputs take precedence over the values baked into the
    ``.mdl`` (an authored ``inputs:diffuse_tint`` overrides the MDL default).
    The effective diffuse color is ``diffuse_color_constant * diffuse_tint``.

    Args:
        shader: USD shader to read.
        data: Material data to populate.

    Returns:
        True if any usable parameter was recovered, False otherwise.
    """
    mdl_path = _resolve_mdl_asset_path(shader)
    if not mdl_path:
        return False
    params = _parse_mdl_params(mdl_path)
    if not params:
        return False

    found = False

    # USD-authored inputs override MDL defaults; effective diffuse =
    # diffuse_texture (averaged) * diffuse_color_constant * diffuse_tint.
    diffuse = _shader_input_color(shader, "diffuse_color_constant")
    if diffuse is None:
        diffuse = params.get("diffuse_color_constant")
    tint = _shader_input_color(shader, "diffuse_tint")
    if tint is None:
        tint = params.get("diffuse_tint")

    # Exported OBJs carry no UVs, so a diffuse texture cannot be mapped; bake its
    # average color into Kd instead so textured materials are not flat gray.
    tex_rel = params.get("diffuse_texture__tex")
    base = None
    if tex_rel:
        tex_path = os.path.normpath(os.path.join(os.path.dirname(mdl_path), tex_rel))
        base = _average_texture_color_linear(tex_path)
    if base is not None and diffuse is not None:
        base = (base[0] * diffuse[0], base[1] * diffuse[1], base[2] * diffuse[2])
    elif base is None:
        base = diffuse

    if base is not None:
        if tint is not None:
            base = (base[0] * tint[0], base[1] * tint[1], base[2] * tint[2])
        data.kd = _linear_color_to_srgb(base)
        found = True
    elif tint is not None:
        data.kd = _linear_color_to_srgb(tint)
        found = True

    roughness = params.get("reflection_roughness_constant")
    if isinstance(roughness, (int, float)):
        data.roughness = float(roughness)
        data.ns = (1.0 - data.roughness) * 1000.0
        found = True

    metallic = params.get("metallic_constant")
    if isinstance(metallic, (int, float)):
        data.metallic = float(metallic)
        m = data.metallic
        data.ks = (m, m, m)
        found = True

    if params.get("enable_emission") is True:
        emissive = params.get("emissive_color")
        intensity = params.get("emissive_intensity")
        if emissive is not None and isinstance(intensity, (int, float)) and intensity > 0:
            data.ke = _linear_color_to_srgb((emissive[0] * intensity, emissive[1] * intensity, emissive[2] * intensity))
            found = True

    opacity = params.get("opacity_constant")
    if isinstance(opacity, (int, float)):
        data.opacity = float(opacity)
        found = True

    return found


def _shader_input_color(shader: UsdShade.Shader, name: str) -> tuple[float, float, float] | None:
    """Read an authored color3f shader input, returning None if absent.

    Args:
        shader: USD shader to read.
        name: Input name.

    Returns:
        (r, g, b) tuple, or None if the input is not authored.
    """
    inp = shader.GetInput(name)
    if not inp:
        return None
    val = inp.Get()
    if val is None or not hasattr(val, "__len__") or len(val) < 3:
        return None
    return (float(val[0]), float(val[1]), float(val[2]))


def _parse_mdl_params(mdl_path: str) -> dict:
    """Parse OmniPBR constructor parameters from an ``.mdl`` source file.

    Extracts ``name: color(r, g, b)``, ``name: <scalar>`` and ``name: true|false``
    assignments from the material constructor. Results are cached per path.

    Args:
        mdl_path: Filesystem path to the ``.mdl`` file.

    Returns:
        Mapping of parameter name to value (tuple, float, or bool).
    """
    import re

    if mdl_path in _MDL_PARAM_CACHE:
        return _MDL_PARAM_CACHE[mdl_path]

    params: dict = {}
    try:
        with open(mdl_path, encoding="utf-8") as fh:
            text = fh.read()
    except OSError:
        _MDL_PARAM_CACHE[mdl_path] = params
        return params

    # Drop // line comments so commented-out texture/value hints are ignored.
    text = re.sub(r"//[^\n]*", "", text)

    num = r"[-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?f?"
    color_re = re.compile(rf"(\w+)\s*:\s*color\s*\(\s*({num})\s*,\s*({num})\s*,\s*({num})\s*\)")
    for m in color_re.finditer(text):
        params[m.group(1)] = (
            float(m.group(2).rstrip("f")),
            float(m.group(3).rstrip("f")),
            float(m.group(4).rstrip("f")),
        )

    tex_re = re.compile(r'(\w+)\s*:\s*texture_2d\s*\(\s*"([^"]+)"')
    for m in tex_re.finditer(text):
        params.setdefault(m.group(1) + "__tex", m.group(2))

    bool_re = re.compile(r"(\w+)\s*:\s*(true|false)\b")
    for m in bool_re.finditer(text):
        if m.group(1) not in params:
            params[m.group(1)] = m.group(2) == "true"

    scalar_re = re.compile(rf"(\w+)\s*:\s*({num})\s*[,)]")
    for m in scalar_re.finditer(text):
        name = m.group(1)
        if name not in params:
            params[name] = float(m.group(2).rstrip("f"))

    _MDL_PARAM_CACHE[mdl_path] = params
    return params


def _srgb_to_linear(c: float) -> float:
    """Convert a single sRGB color component to linear space.

    Args:
        c: sRGB color value in [0, 1].

    Returns:
        Linear color value in [0, 1].
    """
    if c <= 0.04045:
        return c / 12.92
    return ((c + 0.055) / 1.055) ** 2.4


def _average_texture_color_linear(path: str) -> tuple[float, float, float] | None:
    """Compute the average color of an image texture in linear space.

    Args:
        path: Filesystem path to the image.

    Returns:
        Average (r, g, b) in linear space, or None if the image cannot be read.
    """
    try:
        from PIL import Image
    except ImportError:
        return None
    try:
        with Image.open(path) as im:
            r, g, b = im.convert("RGB").resize((1, 1)).getpixel((0, 0))
    except (OSError, ValueError):
        return None
    return (_srgb_to_linear(r / 255.0), _srgb_to_linear(g / 255.0), _srgb_to_linear(b / 255.0))


def _linear_color_to_srgb(val: tuple[float, ...] | list[float]) -> tuple[float, float, float]:
    """Convert a linear RGB color to sRGB for MTL output.

    All USD shader color values (UsdPreviewSurface, OmniPBR, etc.) are
    stored in linear space. MTL Kd values are interpreted as sRGB.

    Args:
        val: Linear color values.

    Returns:
        sRGB color values.
    """
    return (
        linear_to_srgb(float(val[0])),
        linear_to_srgb(float(val[1])),
        linear_to_srgb(float(val[2])),
    )


def _read_texture_from_shader(shader: UsdShade.Shader, data: _MtlData) -> None:
    """Read texture file path from a texture shader node.

    Args:
        shader: USD shader to read.
        data: Material data to populate.
    """
    file_input = shader.GetInput("file")
    if not file_input:
        return
    source_attribute = get_texture_source_attribute(file_input)
    val = source_attribute.Get()
    if not val:
        return
    _set_texture_data(val, shader.GetPrim(), source_attribute, data)


def _set_texture_data(value: object, prim: Usd.Prim, source_property: object, data: _MtlData) -> None:
    """Record a portable texture reference plus every required payload.

    Args:
        value: Authored texture input value.
        prim: Shader prim owning the texture input.
        source_property: Property that authored the texture input.
        data: Material data to populate.
    """
    resolved_paths = resolve_texture_paths(value, prim, source_property)
    if not resolved_paths:
        return

    reference_filename = texture_reference_filename(value)
    if reference_filename and UsdShade.UdimUtils.IsUdimIdentifier(reference_filename):
        data.texture_file = reference_filename
        data.texture_payloads = resolved_paths
    else:
        data.texture_file = resolved_paths[0]
        data.texture_payloads = [resolved_paths[0]]


def _get_sources(connectable: UsdShade.ConnectableAPI) -> list:
    """Safely extract the sources list from GetConnectedSources().

    Args:
        connectable: Connectable USD shading object.

    Returns:
        Connected source information.
    """
    result = connectable.GetConnectedSources()
    if not result:
        return []
    if isinstance(result, tuple):
        return result[0] if result[0] else []
    return result


def _get_texcoords_full(prim: Usd.Prim) -> tuple:
    """Read 'st' primvar with interpolation mode and optional indices.

    Args:
        prim: USD prim to read.

    Returns:
        Texture coordinates, optional indices, and interpolation mode.
    """
    primvar_api = UsdGeom.PrimvarsAPI(prim)
    for name in ("st", "UVMap", "st0", "st_0"):
        st_primvar = primvar_api.GetPrimvar(name)
        if st_primvar and st_primvar.IsDefined():
            values = st_primvar.Get()
            if values is None or len(values) == 0:
                continue
            interp = str(st_primvar.GetInterpolation())
            indices = None
            if st_primvar.IsIndexed():
                indices = list(st_primvar.GetIndices())
            return values, indices, interp
    return None, None, "faceVarying"


# --- MTL output ---


def _write_mtl(mtl_path: str, materials: dict[str, _MtlData]) -> None:
    """Write a Wavefront MTL file with PBR-lite values.

    Maps USD/OmniPBR properties to MTL:
    - Kd: diffuse color (sRGB)
    - Ks: specular color (from metallic)
    - Ke: emissive color (sRGB)
    - Ns: specular exponent (from 1-roughness), for legacy Phong consumers
    - Pr: PBR roughness extension (what tinyobjloader/the URDF importer reads)
    - Pm: PBR metallic extension
    - d: opacity
    - map_Kd: diffuse texture

    Args:
        mtl_path: MTL output file path.
        materials: Material data to write.
    """
    delivered_by_source: dict[str, str] = {}
    for data in materials.values():
        sources = data.texture_payloads or ([data.texture_file] if data.texture_file else [])
        for source in sources:
            if source not in delivered_by_source:
                delivered_name = copy_texture_payload(source, os.path.dirname(mtl_path))
                if delivered_name:
                    delivered_by_source[source] = delivered_name

    with open(mtl_path, "w") as f:
        f.write("# Exported from USD\n\n")
        for mat_name, data in materials.items():
            if data.texture_file and UsdShade.UdimUtils.IsUdimIdentifier(data.texture_file):
                # OBJ/MTL consumers do not generally understand USD UDIM tokens.
                # Concrete per-tile variants are emitted and referenced by faces.
                continue
            f.write(f"newmtl {mat_name}\n")
            if data.source_udim and all(source in delivered_by_source for source in data.texture_payloads):
                metadata = dict(data.source_udim)
                metadata["tiles"] = {tile: delivered_by_source[source] for tile, source in metadata["tiles"].items()}
                f.write(f"# isaac:source_udim {json.dumps(metadata, sort_keys=True)}\n")
            f.write(f"Kd {data.kd[0]:.6f} {data.kd[1]:.6f} {data.kd[2]:.6f}\n")
            f.write("Ka 0.000000 0.000000 0.000000\n")
            f.write(f"Ks {data.ks[0]:.6f} {data.ks[1]:.6f} {data.ks[2]:.6f}\n")
            f.write(f"Ns {data.ns:.6f}\n")
            f.write(f"Pr {data.roughness:.6f}\n")
            f.write(f"Pm {data.metallic:.6f}\n")
            f.write(f"d {data.opacity:.6f}\n")
            if data.ke != (0.0, 0.0, 0.0):
                f.write(f"Ke {data.ke[0]:.6f} {data.ke[1]:.6f} {data.ke[2]:.6f}\n")
            f.write("illum 2\n")
            if data.texture_file:
                required_sources = data.texture_payloads or [data.texture_file]
                if all(source in delivered_by_source for source in required_sources):
                    delivered_name = delivered_by_source.get(data.texture_file)
                    if delivered_name:
                        f.write(f"map_Kd {delivered_name}\n")
            f.write("\n")


def _sanitize_filename(name: str) -> str:
    """Sanitize a string for use as a filename.

    Args:
        name: Name to use.

    Returns:
        Sanitized filename.
    """
    return "".join(c if c.isalnum() or c in ("_", "-", ".") else "_" for c in name)
