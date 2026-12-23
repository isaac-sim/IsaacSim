# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Deprecated object wrappers that preserve the experimental scalar-first quaternion contract.

Each class derives from its ``isaacsim.client`` counterpart and differs from it only in the component
order of the pose methods: ``wxyz``, as the deprecated ``isaacsim.core.experimental.objects`` classes documented
through the ``XformPrim`` they inherited, rather than the client ``xyzw``.

The concrete classes also keep the experimental create-or-wrap construction: prims at non-existing paths are
created through the client ``define`` method, and initialization arguments are accepted when wrapping existing prims.

Every class here derives from :class:`isaacsim.client.prims.Xform`, so every one of them has pose methods
to pin. ``Stage`` is the one name the deprecated module exports that does not, so it stays a plain alias in the
package ``__init__``.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

from isaacsim.client import prims as _client_prims
from isaacsim.client.prims import composites as _client_composites
from isaacsim.client.prims import lights as _client_lights
from isaacsim.client.prims import meshes as _client_meshes
from isaacsim.client.prims import shapes as _client_shapes
from isaacsim.core.experimental.prims.impl._context_arguments import preserve_context_free_statics
from isaacsim.core.experimental.prims.impl._definition_arguments import preserve_create_or_wrap
from isaacsim.core.experimental.prims.impl._scalar_first_poses import preserve_scalar_first_poses
from isaacsim.core.experimental.prims.impl._transform_arguments import preserve_transform_arguments

__all__ = [
    "Camera",
    "Capsule",
    "Cone",
    "Cube",
    "Cylinder",
    "CylinderLight",
    "DiskLight",
    "DistantLight",
    "DomeLight",
    "GroundPlane",
    "Light",
    "Mesh",
    "Plane",
    "RectLight",
    "Shape",
    "Sphere",
    "SphereLight",
]


def _specifications_alias(name: str) -> Callable[..., Any]:
    """Return a method that forwards to the client ``Mesh`` method ``name``.

    A plain class attribute alias would make the documentation repeat the native signature line of the client
    method under the experimental name, so the alias forwards instead and carries its own docstring.

    Args:
        name: Name of the client ``Mesh`` topology method.

    Returns:
        The forwarding method.
    """
    method = getattr(_client_meshes.Mesh, name)

    def alias(self: _client_meshes.Mesh, *args: Any, **kwargs: Any) -> Any:
        return method(self, *args, **kwargs)

    alias.__name__ = name.replace("_specifications", "_specs")
    alias.__qualname__ = f"Mesh.{alias.__name__}"
    alias.__doc__ = f"Experimental name of :meth:`isaacsim.client.prims.meshes.Mesh.{name}`."
    return alias


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap()
class Camera(_client_prims.Camera):
    """Deprecated camera wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(radii="set_radii", heights="set_heights", axes="set_axes", colors="set_display_colors")
class Capsule(_client_shapes.Capsule):
    """Deprecated capsule wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(radii="set_radii", heights="set_heights", axes="set_axes", colors="set_display_colors")
class Cone(_client_shapes.Cone):
    """Deprecated cone wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(sizes="set_sizes", colors="set_display_colors")
class Cube(_client_shapes.Cube):
    """Deprecated cube wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(radii="set_radii", heights="set_heights", axes="set_axes", colors="set_display_colors")
class Cylinder(_client_shapes.Cylinder):
    """Deprecated cylinder wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(radii="set_radii", lengths="set_lengths")
class CylinderLight(_client_lights.CylinderLight):
    """Deprecated cylinder light wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(radii="set_radii")
class DiskLight(_client_lights.DiskLight):
    """Deprecated disk light wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(angles="set_angles")
class DistantLight(_client_lights.DistantLight):
    """Deprecated distant light wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(
    radii="set_guide_radii", texture_files="set_texture_files", texture_formats="set_texture_formats"
)
class DomeLight(_client_lights.DomeLight):
    """Deprecated dome light wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(sizes=None, colors=None, axes=None)
class GroundPlane(_client_composites.GroundPlane):
    """Deprecated ground plane wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
class Light(_client_lights.Light):
    """Deprecated light base wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(primitives=None, colors="set_display_colors")
class Mesh(_client_meshes.Mesh):
    """Deprecated mesh wrapper whose pose methods order quaternions ``wxyz``.

    It also keeps the experimental ``*_specs`` names of the client ``*_specifications`` topology methods.
    """

    set_face_specs = _specifications_alias("set_face_specifications")
    get_face_specs = _specifications_alias("get_face_specifications")
    set_crease_specs = _specifications_alias("set_crease_specifications")
    get_crease_specs = _specifications_alias("get_crease_specifications")
    set_corner_specs = _specifications_alias("set_corner_specifications")
    get_corner_specs = _specifications_alias("get_corner_specifications")
    set_subdivision_specs = _specifications_alias("set_subdivision_specifications")
    get_subdivision_specs = _specifications_alias("get_subdivision_specifications")


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(widths="set_widths", lengths="set_lengths", axes="set_axes", colors="set_display_colors")
class Plane(_client_shapes.Plane):
    """Deprecated plane wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(widths="set_widths", heights="set_heights", texture_files="set_texture_files")
class RectLight(_client_lights.RectLight):
    """Deprecated rect light wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
class Shape(_client_shapes.Shape):
    """Deprecated shape base wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(radii="set_radii", colors="set_display_colors")
class Sphere(_client_shapes.Sphere):
    """Deprecated sphere wrapper whose pose methods order quaternions ``wxyz``."""


@preserve_context_free_statics
@preserve_transform_arguments
@preserve_scalar_first_poses
@preserve_create_or_wrap(radii="set_radii")
class SphereLight(_client_lights.SphereLight):
    """Deprecated sphere light wrapper whose pose methods order quaternions ``wxyz``."""
