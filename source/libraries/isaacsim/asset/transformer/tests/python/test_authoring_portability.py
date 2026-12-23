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

"""Enforce the module-wide Kit-independent authoring boundary."""

import subprocess
import sys
import unittest


class TestAuthoringPortability(unittest.TestCase):
    """Detect host dependencies even when hidden in a newly added submodule."""

    def test_every_core_submodule_imports_without_host(self) -> None:
        """Reject even optional host-import attempts across the complete core."""
        script = """
import importlib
import importlib.abc
import pkgutil
import sys

class RejectHost(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in {'omni', 'carb', 'kit'}:
            raise AssertionError('Core attempted a host import: ' + fullname)

sys.meta_path.insert(0, RejectHost())
import isaacsim.asset.transformer.authoring as authoring
modules = list(pkgutil.walk_packages(authoring.__path__, authoring.__name__ + '.'))
assert modules, 'No authoring modules were discovered'
for entry in modules:
    importlib.import_module(entry.name)
assert not any(name.split('.')[0] in {'omni', 'carb', 'kit'} for name in sys.modules)
print('Imported', len(modules), 'portable authoring modules')
"""
        result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=30, check=False)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("portable authoring modules", result.stdout)
