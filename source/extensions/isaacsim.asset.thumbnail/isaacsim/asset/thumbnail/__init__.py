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

"""Provide the asset thumbnail API and its Isaac Sim capture, worker and importer adapters."""

from isaacsim.asset.thumbnail.extension import *
from isaacsim.asset.thumbnail.impl import *
from isaacsim.asset.thumbnail.impl import __all__ as _core_all
from isaacsim.asset.thumbnail.impl.kit_capture import *
from isaacsim.asset.thumbnail.impl.kit_capture import __all__ as _capture_all
from isaacsim.asset.thumbnail.impl.kit_importer import *
from isaacsim.asset.thumbnail.impl.kit_importer import __all__ as _importer_all
from isaacsim.asset.thumbnail.impl.kit_worker import *
from isaacsim.asset.thumbnail.impl.kit_worker import __all__ as _worker_all

__all__ = [*_core_all, *_capture_all, *_importer_all, *_worker_all, "Extension"]
