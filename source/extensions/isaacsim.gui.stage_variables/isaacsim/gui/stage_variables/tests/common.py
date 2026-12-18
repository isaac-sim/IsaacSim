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

"""Share authored asset-path fixtures."""

from pxr import Sdf, Usd


def use_variables(stage: Usd.Stage, *names: str) -> None:
    """Author guarded asset paths without loading external files.

    Args:
        stage: Test stage to edit.
        *names: Variables to use in expressions.
    """
    prim = stage.DefinePrim("/VariableAssets")
    for name in names:
        prim.CreateAttribute(name, Sdf.ValueTypeNames.Asset).Set(
            Sdf.AssetPath(f'`if(defined("{name}"), if(${{{name}}}, "./optional.usda"))`')
        )
