# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Generate OVRTX schema names used by OVStage population selectors.

Registration makes definitions available, but generic population selects only
authored properties. Population.cpp uses these names to also select properties
declared by the packaged OVRTX schemas, including unauthored defaults and
multiple-apply instance properties. Read names from plugInfo.json to keep the
selectors aligned with the packaged resources without importing pxr. The header
contains names only; OVStage resolves schema definitions and values.
"""

import argparse
import json
from pathlib import Path


def generate(manifests: list[Path], output: Path) -> None:
    """Write applied API and concrete type names from the packaged manifests.

    Args:
        manifests: ``plugInfo.json`` files to read; lines starting with ``#`` are ignored.
        output: C++ header to write; its parent directories are created.

    Raises:
        ValueError: If the manifests declare no applied API schema or no concrete typed schema.

    """
    apis: set[str] = set()
    types: set[str] = set()
    for manifest in manifests:
        data = json.loads(
            "\n".join(line for line in manifest.read_text().splitlines() if not line.lstrip().startswith("#"))
        )
        for plugin in data["Plugins"]:
            for metadata in plugin["Info"]["Types"].values():
                kind = metadata.get("schemaKind")
                if kind not in ("singleApplyAPI", "multipleApplyAPI", "concreteTyped"):
                    continue
                name = metadata.get("schemaIdentifier") or metadata["alias"]["UsdSchemaBase"]
                (types if kind == "concreteTyped" else apis).add(name)
    if not apis or not types:
        raise ValueError("Expected OVRTX API and concrete typed schemas")
    lines = ["// Generated OVRTX schema names for population; do not edit."]
    for variable, names in (("g_kOvrtxApiSchemas", apis), ("g_kOvrtxTypedSchemas", types)):
        lines.extend(
            [
                f"static constexpr std::string_view {variable}[] = {{",
                *(f"    {json.dumps(name)}," for name in sorted(names)),
                "};",
            ]
        )
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--manifests", required=True, nargs="+", type=Path)
    args = parser.parse_args()
    generate(args.manifests, args.output)
