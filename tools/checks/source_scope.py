# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Select maintained source trees for repository code checks."""

from pathlib import Path

from repo_helpers import REPO_ROOT

CPP_SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx", ".inl", ".tpp"}
PYTHON_SUFFIXES = {".py"}
WEB_SUFFIXES = {".js", ".cjs", ".mjs", ".jsx", ".ts", ".cts", ".mts", ".tsx"}
CODE_SUFFIXES = CPP_SUFFIXES | PYTHON_SUFFIXES | WEB_SUFFIXES
# Client builds write generated JavaScript to dist/ and .client-build/; npm installs into node_modules/.
EXCLUDED_PARTS = {
    "packman",
    "repoman",
    "__pycache__",
    "_vendor",
    "_build",
    ".pixi",
    ".venv",
    "node_modules",
    "dist",
    ".client-build",
}
# Third-party source trees that formatting and linting leave unchanged.
EXCLUDED_TREES = (Path("source/libraries/isaacsim/rendering/lite/vk/source"),)
# Each excluded tree's last three path components, for tools that match patterns against paths below another root.
EXCLUDED_TREE_TAILS = tuple("/".join(tree.parts[-3:]) for tree in EXCLUDED_TREES)


def is_excluded(relative: Path) -> bool:
    """Check whether a repository-relative path is in a directory that code checks skip.

    Args:
        relative: Path relative to the repository root.

    Returns:
        Whether a part of the path is excluded by name, or the path lies in an excluded tree.
    """
    return bool(EXCLUDED_PARTS.intersection(relative.parts)) or any(
        relative == tree or tree in relative.parents for tree in EXCLUDED_TREES
    )


def is_excluded_path(path: Path, root: Path = REPO_ROOT) -> bool:
    """Check whether a file or directory of the repository lies in a directory that code checks skip.

    Args:
        path: Absolute path, or a path relative to the working directory.
        root: Repository root the excluded directories are relative to.

    Returns:
        False for a path outside the repository; otherwise whether ``is_excluded`` skips it.
    """
    # Most callers pass absolute paths below the already resolved root; resolve only when that fails.
    if path.is_absolute():
        try:
            return is_excluded(path.relative_to(root))
        except ValueError:
            pass
    try:
        return is_excluded(path.resolve().relative_to(root.resolve()))
    except ValueError:
        return False


def default_targets(root: Path = REPO_ROOT) -> list[Path]:
    """Select maintained libraries, examples, applications, benchmarks, CLI, and individual tooling roots.

    Args:
        root: Repository root to select from.

    Returns:
        Existing source roots, excluding dependency bootstrap tools.
    """
    roots = [
        root / "source/libraries",
        root / "source/examples",
        root / "source/applications",
        root / "source/benchmarks",
        root / "source/cli",
    ]
    tools = root / "tools"
    roots.extend(sorted(tools.iterdir()) if tools.is_dir() else [])
    return [
        path
        for path in roots
        if path.exists()
        and path.name not in EXCLUDED_PARTS
        and not path.name.startswith(".")
        and (path.is_dir() or path.suffix in CODE_SUFFIXES)
    ]


def is_source(
    path: Path,
    root: Path = REPO_ROOT,
) -> bool:
    """Check whether an automatically selected path belongs to maintained code.

    Args:
        path: Candidate source file.
        root: Repository root that defines the maintained source roots.

    Returns:
        Whether the file is in scope for code checks.
    """
    path = path.resolve()
    root = root.resolve()
    try:
        relative = path.relative_to(root)
    except ValueError:
        return False
    return (
        path.suffix in CODE_SUFFIXES
        and not is_excluded(relative)
        and any(path == target or target in path.parents for target in default_targets(root))
    )
