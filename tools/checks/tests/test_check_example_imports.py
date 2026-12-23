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
"""Tests for the example import check."""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

CHECKS_DIR = Path(__file__).resolve().parents[1]
if str(CHECKS_DIR) not in sys.path:
    sys.path.insert(0, str(CHECKS_DIR))

import check_example_imports  # noqa: E402

CASES = (
    (
        "import isaacsim.common.x\nif False:\n    from isaacsim.usd import Stage\n",
        "main.py:3 imports isaacsim.usd.Stage",
    ),
    ('import importlib.util\nif importlib.util.find_spec("isaacsim.usd"):\n    import isaacsim.usd.stage\n', ""),
    ('import isaacsim.usd\nfrom importlib.util import find_spec\nfind_spec("isaacsim.usd")\n', "main.py:1 imports"),
    (
        'def f():\n    import isaacsim.usd\nfrom importlib.util import find_spec\nfind_spec("isaacsim.usd")\n',
        "main.py:2",
    ),
    (
        "def setup(lite):\n    if lite:\n        import isaacsim.usd\ndef main():\n    import importlib.util\n"
        '    importlib.util.find_spec("isaacsim.usd")\n',
        "",
    ),
    ("try:\n    import isaacsim.usd\nexcept (ImportError, OSError):\n    pass\n", ""),
    ("try:\n    import isaacsim.usd\nexcept OSError:\n    pass\n", "main.py:2 imports isaacsim.usd"),
    ("try:\n    import isaacsim.usd\nexcept ImportError as error:\n    print(error)\n    raise\n", "main.py:2"),
    ("try:\n    import isaacsim.usd\nexcept ModuleNotFoundError:\n    import isaacsim.render\n", "main.py:4 imports"),
    ("import isaacsim.commonx\n", "main.py:1 imports isaacsim.commonx"),
    ("import isaacsim.common\nfrom isaacsim import common\nimport isaacsim.comm\n", "main.py:3 imports isaacsim.comm"),
)


class CheckExampleImportsTests(unittest.TestCase):
    """Check Isaac Sim imports against the modules that an example declares."""

    def test_imports_outside_the_owned_modules_fail(self) -> None:
        """Report required imports that the declared modules do not own."""
        for source, missing in CASES:
            with self.subTest(source=source), tempfile.TemporaryDirectory() as directory:
                (Path(directory) / "main.py").write_text(source)
                found = check_example_imports.unprovided(Path(directory), ("isaacsim.common.x",))
                self.assertEqual(len(found), int(bool(missing)))
                self.assertIn(missing, "\n".join(found))

    def test_manifest_dependencies_and_platforms(self) -> None:
        """Own the imports of module dependencies and target chains, skip nested targets and other platforms."""
        with (
            tempfile.TemporaryDirectory() as directory,
            mock.patch.object(check_example_imports, "REPO_ROOT", Path(directory)),
        ):
            root = Path(directory)
            for name, dependencies in (("isaacsim_common", []), ("isaacsim_usd", ["isaacsim_common"])):
                package = root / "build/packages" / name / "package.json"
                package.parent.mkdir(parents=True)
                imports = [name.replace("_", ".")]
                package.write_text(json.dumps({"dependencies": dependencies, "python_imports": imports}))
            for path, manifest, source in (
                ("cli", 'id = "tools.cli"\n', ""),
                ("benchmarks/cli", 'id = "cli_bench"\n[requirements]\ndepends = ["tools.cli"]\n', ""),
                ("examples/host", 'id = "host"\n[requirements]\nmodules = [{ name = "isaacsim_usd" }]\n', ""),
                ("examples/app", 'id = "app"\n[requirements]\ndepends = ["host"]\n', ""),
                ("examples/app/bench", 'id = "b"\n[requirements]\ndepends = ["app"]\n', "import isaacsim.common\n"),
                ("benchmarks/other", 'id = "o"\n[requirements]\nplatforms = ["none"]\n', ""),
                ("benchmarks/uses", 'id = "u"\n[requirements]\ndepends = ["o"]\n', "import isaacsim.x\n"),
            ):
                (root / "source" / path).mkdir(parents=True)
                (root / "source" / path / "isaacsim.toml").write_text(manifest)
                (root / "source" / path / "main.py").write_text(source)
            build = ["--build", str(root / "build")]
            self.assertEqual(check_example_imports.main(build), 0)
            (root / "source/examples/host/main.py").write_text("import isaacsim.viewer\n")
            self.assertEqual(check_example_imports.main(build), 1)


if __name__ == "__main__":
    unittest.main()
