# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Keep common USD backend declarations interchangeable, including unsupported operations."""

from __future__ import annotations

import re
import unittest
from pathlib import Path

_LIBRARIES = Path(__file__).resolve().parents[2]
# These facilities expose native OVStage lifetime, publication and population behavior, batched writes through a
# WorldState, a simulation's access to its stage and its run's command journal, the World State value layout, and the
# simulation stage convention as an OVStage stage holds it on its root prim, not common USD operations. OpenUSD's
# createStage() already authors the convention, and backend-neutral callers create stages through isaacsim.context.usd.
_NATIVE_HEADERS = {
    "ActivationScope.hpp",
    "BlockingWait.hpp",
    "MergedWrites.hpp",
    "RunAccess.hpp",
    "RunCommands.hpp",
    "StageConvention.hpp",
    "StageLayout.hpp",
    "UsdAnimation.hpp",
    "WorldState.hpp",
    "nanobind/BlockingWaitHook.hpp",
}
_NATIVE_FUNCTIONS = {
    "retainStage",
    "closeStageReleasingArrays",
    "registerBundledSchemas",
    "registerPopulation",
    "unregisterPopulation",
    "applyPopulation",
    "getAppliedPopulations",
}


def _public_headers(backend: str) -> dict[str, Path]:
    root = _LIBRARIES / "isaacsim" / "usd" / backend / "include" / "isaacsim" / "usd" / backend
    return {path.relative_to(root).as_posix(): path for path in root.rglob("*.hpp")}


def _functions(path: Path) -> dict[str, list[str]]:
    text = re.sub(r"/\*.*?\*/|//[^\n]*", "", path.read_text(encoding="utf-8"), flags=re.DOTALL)
    declarations = re.findall(r"ISAACSIM_USD_(?:OPENUSD|OVSTAGE)_API\s+([^;]+);", text)
    functions: dict[str, list[str]] = {}
    for declaration in declarations:
        name = re.search(r"\b(\w+)\s*\(", declaration)
        if name is None:
            raise AssertionError(f"Unrecognized public declaration in {path}: {declaration}")
        functions.setdefault(name.group(1), []).append(re.sub(r"\s+", "", declaration))
    return {name: sorted(overloads) for name, overloads in functions.items()}


class TestUsdBackendApi(unittest.TestCase):
    def test_public_headers_have_counterparts(self) -> None:
        openusd = _public_headers("openusd")
        ovstage = _public_headers("ovstage")
        self.assertTrue(openusd, "No OpenUSD public headers were found")
        self.assertTrue(ovstage, "No OVStage public headers were found")
        self.assertEqual(set(openusd), set(ovstage) - _NATIVE_HEADERS)

    def test_common_function_signatures_match(self) -> None:
        openusd = _public_headers("openusd")
        ovstage = _public_headers("ovstage")
        for name in sorted(set(openusd) & set(ovstage)):
            with self.subTest(header=name):
                expected = _functions(openusd[name])
                actual = {
                    key: value for key, value in _functions(ovstage[name]).items() if key not in _NATIVE_FUNCTIONS
                }
                self.assertEqual(expected, actual)


if __name__ == "__main__":
    unittest.main()
