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

"""Test the renderer library configuration."""

import pytest
from isaacsim.rendering.registration import ProviderConfig


def test_provider_config_names_its_library() -> None:
    """A configuration names a library by absolute path or file name, and requires the name."""
    assert ProviderConfig("/providers/libprovider.so").library == "/providers/libprovider.so"
    assert ProviderConfig("libprovider.so").library == "libprovider.so"
    with pytest.raises(TypeError):
        ProviderConfig()


def test_a_library_draws_selection_outlines_by_default() -> None:
    """A configuration without library settings offers selection outlines."""
    assert ProviderConfig("libprovider.so").supports_selection_outline is True
