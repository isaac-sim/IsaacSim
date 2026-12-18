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

"""LEAPP policy deployment into motion generation."""

from ._logging import configure_dependency_logging

configure_dependency_logging()

from .leapp_controller import LeappController as LeappController
from .leapp_spec import create_minimal_robot_spec as create_minimal_robot_spec

__all__ = ["LeappController", "create_minimal_robot_spec"]
