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

"""Register Newton USD schemas and configure their property-widget compatibility."""

import omni.ext
import omni.kit.app
from pxr import Plug, Tf, Usd

# Register the codeless Newton schemas with USD before consuming them.
from .newton_usd_schemas import *  # noqa: F401, F403


def _get_non_authorable_schema_names() -> set[str]:
    """Identify registered Newton schemas that cannot have standalone property widgets.

    Returns:
        Names of schemas that are neither concrete prim types nor applied APIs.
    """
    plugin = Plug.Registry().GetPluginWithName("newton")
    registry = Usd.SchemaRegistry()
    return {
        name
        for schema_type in Tf.Type.Find(Usd.SchemaBase).GetAllDerivedTypes()
        if plugin.DeclaresType(schema_type)
        and (name := registry.GetSchemaTypeName(schema_type))
        and not registry.IsConcrete(schema_type)
        and not registry.IsAppliedAPISchema(schema_type)
    }


def _configure_physx_widgets(ext_id: str, _state: omni.ext.ExtensionStateChangeType) -> None:
    """Keep non-authorable schemas out of the pinned PhysX UI registration.

    Args:
        ext_id: Identifier of the extension being enabled.
        _state: State change supplied by the extension manager.
    """
    # Remove this compatibility hook once the pinned registrar filters schema kinds itself.
    if ext_id != "omni.physics.physx.ui-110.4.8":
        return

    # The PhysX UI extension depends on this schema extension. Its module is
    # importable here, but its on_startup has not called the widget registrar yet.
    from omni.physics.physxui.newton_schemas import NewtonPhysXUiDefinitions

    NewtonPhysXUiDefinitions.ignore.update(_get_non_authorable_schema_names())


class _NewtonSchemaExtension(omni.ext.IExt):
    """Configure the optional PhysX UI without loading it in schema-only apps."""

    def on_startup(self) -> None:
        """Install the compatibility hook before the PhysX UI can register widgets."""
        manager = omni.kit.app.get_app().get_extension_manager()
        self._physx_ui_hook: omni.ext.IHookHolder | None = manager.get_hooks().create_extension_state_change_hook(
            _configure_physx_widgets,
            omni.ext.ExtensionStateChangeType.BEFORE_EXTENSION_ENABLE,
            ext_name="omni.physics.physx.ui",
            hook_name="NewtonSchemaWidgetCompatibility",
        )

    def on_shutdown(self) -> None:
        """Release the PhysX UI compatibility hook."""
        self._physx_ui_hook = None
