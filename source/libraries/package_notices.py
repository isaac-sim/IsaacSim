# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Collect attribution selected by package staging and wheel metadata."""

from __future__ import annotations

import hashlib
import io
import json
import os
import warnings
import zipfile
from copy import copy
from pathlib import Path

NOTICE_FILENAME = "THIRD-PARTY.txt"
SKIP_PACKAGE_NOTICES_ENV = "ISAACSIM_SKIP_PACKAGE_NOTICES"
_CUMOTION_LICENSES = Path("python/isaacsim/robot_motion/cumotion/_licenses")
_CUMOTION_NOTICE_PINS = Path(__file__).parents[2] / "tools/isaac/third_party_notice/cumotion_notice_pins.json"
_ELECTRON_LICENSES = Path("python/isaacsim/application_runtime/runtime/electron/ELECTRON-LICENSES.txt")
_LGPL_SOURCE_PINS = Path(__file__).parents[2] / "tools/isaac/third_party_notice/lgpl_source_pins.json"
_NODE_NOTICE_PINS = Path(__file__).parents[2] / "tools/isaac/third_party_notice/node_component_pins.json"
_CHROMIUM_MPL_SOURCE_PINS = Path(__file__).parents[2] / "tools/isaac/third_party_notice/chromium_mpl_source_pins.json"
_CHROMIUM_NATIVE_NOTICE_PINS = (
    Path(__file__).parents[2] / "tools/isaac/third_party_notice/chromium_native_notice_pins.json"
)
_SUPPLEMENT_SUFFIXES = {".htm", ".html", ".zip"}
_MDL_OPENJPH_REVIEW_LINE_SHA256 = "2a298194485e85d83c90cae79bc3ea94b4be71724cf3efa1db8234fe9801a59a"
_SUPPLIER_NOTICE_EDITS = Path(__file__).with_name("supplier_notice_edits.json")
_SUPPLIER_COMPONENT_PINS = (
    Path(__file__).parents[2] / "tools/isaac/third_party_notice/supplier_component_version_pins.json"
)
_USD_SDK_NOTICE_PINS = Path(__file__).parents[2] / "tools/isaac/third_party_notice/usd_sdk_notice_pins.json"
_OMNICLIENT_NOTICE_PINS = Path(__file__).parents[2] / "tools/isaac/third_party_notice/omniclient_notice_pins.json"
_BUNDLED_PYTHON_NOTICE_PINS = (
    Path(__file__).parents[2] / "tools/isaac/third_party_notice/bundled_python_notice_pins.json"
)
_RUNTIME_ATTRIBUTION_PINS = Path(__file__).parents[2] / "tools/isaac/third_party_notice/runtime_attribution_pins.json"
_VIEWPORTS_MSVC_NOTICE_PINS = (
    Path(__file__).parents[2] / "tools/isaac/third_party_notice/viewports_msvc_notice_pins.json"
)
_LICENSE_DIRECTORY = Path(__file__).with_name("licenses")
_APACHE_LICENSE = Path(__file__).with_name("Apache-2.0.txt")
SLANG_NOTICE_PATH = ("ovphysx-LICENSES.zip", "ovruntime_deps.release-rendering-LICENSES.zip", "slang-LICENSE.md")
_SUPPLIER_NOTICE_ARCHIVES = {
    "isaacsim_physics_engines_physx": {"ovphysx-LICENSES.zip", "OmniClient-LICENSES.zip"},
    "isaacsim_rendering_lite_gl": {"OmniClient-LICENSES.zip"},
    "isaacsim_usd": {"OmniClient-LICENSES.zip"},
}
_MAX_SUPPLIER_NOTICE_ARCHIVE_BYTES = 64 * 1024 * 1024


def complete_slang_notice(data: bytes, rules: dict | None = None) -> bytes | None:
    """Supply the full Apache text referenced by the reviewed Slang notice.

    Args:
        data: Original or previously supplemented supplier notice bytes.
        rules: Reviewed supplier notice edits, loaded from disk when omitted.

    Returns:
        The complete attribution, or None for an unreviewed notice.

    Raises:
        RuntimeError: The supplemented notice differs from its reviewed text.
    """
    if rules is None:
        rules = json.loads(_SUPPLIER_NOTICE_EDITS.read_text(encoding="utf-8"))
    receipts = rules["edits"]["slang"]
    digest = hashlib.sha256(data).hexdigest()
    receipt = receipts.get(digest)
    if receipt is None:
        return data if any(digest == entry["output_sha256"] for entry in receipts.values()) else None
    newline = b"\r\n" if data.endswith(b"\r\n") else b"\n"
    apache = _APACHE_LICENSE.read_text(encoding="utf-8").encode("utf-8")
    completed = data + newline + apache.replace(b"\n", newline)
    if hashlib.sha256(completed).hexdigest() != receipt["output_sha256"]:
        raise RuntimeError("Slang notice did not match its reviewed attribution")
    return completed


def read_electron_license_supplement(receipt: dict) -> bytes:
    """Read the complete license text recorded for a reviewed Electron component.

    Args:
        receipt: License filename and digest from the component receipt.

    Returns:
        Verified UTF-8 notice bytes with normalized line endings.

    Raises:
        RuntimeError: The license file differs from the reviewed text.
    """
    text = Path(__file__).with_name(receipt["file"]).read_text(encoding="utf-8").encode()
    if hashlib.sha256(text).hexdigest() != receipt["sha256"]:
        raise RuntimeError("Electron license supplement differs from the reviewed text")
    return text


def electron_ffmpeg_member(copies: list[dict]) -> tuple[str, str]:
    """Find the FFmpeg library in the reviewed application runtime wheel.

    Args:
        copies: Source records for one platform.

    Returns:
        Wheel member path and SHA-256 digest.

    Raises:
        ValueError: The records do not identify exactly one runtime wheel and one library.
    """
    (wheel,) = (
        item for item in copies if item["group"] == "isaacsim_application_runtime" and item["format"] == "wheel"
    )
    (member,) = wheel["members"].items()
    return member


def _electron_license_supplements(stage: Path) -> list[tuple[str, bytes]]:
    """Select the extra attributions for a matching staged Electron executable.

    Args:
        stage: Installed package staging directory.

    Returns:
        Verified supplemental notice names and bytes for the reviewed executable.
    """
    releases = json.loads(_NODE_NOTICE_PINS.read_text(encoding="utf-8"))["releases"]
    candidates = {
        (copy["path"], copy["sha256"]): (version, platform, pin)
        for version, pin in releases.items()
        for platform, copy in pin["executables"].items()
    }
    for relative in sorted({path for path, _ in candidates}):
        executable = stage / "python" / relative
        if not executable.is_file() or executable.is_symlink():
            continue
        with executable.open("rb") as binary:
            digest = hashlib.file_digest(binary, "sha256").hexdigest()
        if match := candidates.get((relative, digest)):
            version, platform, pin = match
            notices = [
                (component["name"], read_electron_license_supplement(receipt))
                for component in (*pin["components"], *pin["embedded_components"])
                if platform in component.get("platforms", pin["executables"])
                and (receipt := component.get("license_supplement"))
            ]
            if source := chromium_mpl_source_pins(version):
                source_lines = []
                for name, component in sorted(source["components"].items()):
                    if platform not in component.get("platforms", pin["executables"]):
                        continue
                    source_lines.append(f"{name} ({component['version']}): {component['source']}")
                    if receipt := component.get("license_supplement"):
                        notices.append((name, read_electron_license_supplement(receipt)))
                for name, component in sorted(source.get("resources", {}).items()):
                    copy = component["copies"].get(platform, {}).get("wheel")
                    receipt = component.get("license_supplement")
                    credit = component.get("credit_supplement")
                    bundle = component.get("component_notices")
                    if not copy or not (receipt or credit or bundle):
                        continue
                    resource = stage / "python" / copy["path"]
                    if resource.is_symlink() or not resource.is_file():
                        continue
                    with resource.open("rb") as payload:
                        digest = hashlib.file_digest(payload, "sha256").hexdigest()
                    if digest != copy["sha256"]:
                        continue
                    if receipt:
                        source_lines.append(f"{name} ({component['version']}): {component['source']}")
                        notices.append((name, read_electron_license_supplement(receipt)))
                    if credit:
                        notices.append((f"{name} additional attribution", read_electron_license_supplement(credit)))
                    if bundle:
                        entries = json.loads(read_electron_license_supplement(bundle))
                        sections = [
                            f"{entry['name']} {entry['version'] or ''}".rstrip() + "\n\n" + entry["notice"].rstrip()
                            for entry in entries
                        ]
                        notices.append((f"{name} dependencies", ("\n\n".join(sections) + "\n").encode()))
                notices.append(
                    ("Source code for MPL-licensed Chromium components", ("\n".join(source_lines) + "\n").encode())
                )
            lgpl = json.loads(_LGPL_SOURCE_PINS.read_text(encoding="utf-8"))
            if version == lgpl["electron_version"]:
                path, expected = electron_ffmpeg_member(lgpl["copies"][platform])
                library = stage / "python" / path
                if library.is_file() and not library.is_symlink():
                    with library.open("rb") as stream:
                        if hashlib.file_digest(stream, "sha256").hexdigest() == expected:
                            notices.append(("FFmpeg", read_electron_license_supplement(lgpl["ffmpeg_notice"])))
            native = chromium_native_notice_pins().get(version, {})
            if project_license := native.get("project_license"):
                notices.append(("Chromium", read_electron_license_supplement(project_license)))
            notices.extend(
                (f"{name} upstream notice", read_electron_license_supplement(receipt))
                for name, component in sorted(native.get("components", {}).items())
                if (receipt := component.get("license_supplement"))
            )
            notices.extend(
                (attribution["name"], read_electron_license_supplement(attribution))
                for _, component in sorted(native.get("components", {}).items())
                if platform in component.get("platforms", ()) and (attribution := component.get("source_attribution"))
            )
            return notices
    return []


def chromium_mpl_source_pins(electron_version: str) -> dict:
    """Return reviewed source locations and credits digests for an Electron release.

    Args:
        electron_version: Version of the reviewed Electron distribution.

    Returns:
        Source receipts for the identified revision, or an empty mapping.
    """
    return json.loads(_CHROMIUM_MPL_SOURCE_PINS.read_text(encoding="utf-8")).get(electron_version, {})


def chromium_native_notice_pins() -> dict:
    """Read source and attribution receipts for reviewed Electron releases.

    Returns:
        Reviewed native component receipts keyed by Electron version.
    """
    return json.loads(_CHROMIUM_NATIVE_NOTICE_PINS.read_text(encoding="utf-8"))


def _edit_supplier_notice(data: bytes, edit: str, rules: dict) -> bytes:
    """Apply the reviewed change for an exact supplier notice member.

    Args:
        data: Raw ZIP member contents.
        edit: Edit name selected by the member path.
        rules: Reviewed supplier notice paths and content receipts.

    Returns:
        Edited bytes, or the original bytes for a different version.

    Raises:
        RuntimeError: A reviewed edit does not reproduce the approved output.
    """
    if edit == "slang":
        return complete_slang_notice(data, rules) or data
    receipt = rules["edits"][edit].get(hashlib.sha256(data).hexdigest())
    if receipt is None:
        return data
    if edit == "catalog":
        catalog = json.loads(data)
        approval_field = rules["catalog_field"]
        for versions in catalog.values():
            for component in versions.values():
                del component[approval_field]
        data = (json.dumps(catalog, indent=2, ensure_ascii=False) + "\n").encode()
    else:
        size = receipt["size"]
        for offset in reversed(receipt["offsets"]):
            data = data[:offset] + data[offset + size :]
    if hashlib.sha256(data).hexdigest() != receipt["output_sha256"]:
        raise RuntimeError("Supplier notice edit did not match its reviewed output")
    return data


def _rewrite_supplier_archive(data: bytes, paths: dict[tuple[str, ...], str], rules: dict) -> bytes:
    """Apply notice edits at selected paths without extracting ZIP members.

    Args:
        data: ZIP bytes for a supplier notice archive.
        paths: Reviewed member paths relative to this archive.
        rules: Reviewed supplier notice paths and content receipts.

    Returns:
        ZIP bytes preserving member order, metadata and unchanged member contents.

    Raises:
        RuntimeError: The archive is ambiguous, exceeds its size limit, or fails a reviewed edit.
    """
    child_paths: dict[str, dict[tuple[str, ...], str]] = {}
    for (name, *remaining), edit in paths.items():
        child_paths.setdefault(name, {})[tuple(remaining)] = edit
    with zipfile.ZipFile(io.BytesIO(data)) as source:
        entries = source.infolist()
        names = set(source.namelist())
        if len(entries) != len(names):
            raise RuntimeError("Supplier notice ZIP has duplicate member names")
        if sum(entry.file_size for entry in entries) > _MAX_SUPPLIER_NOTICE_ARCHIVE_BYTES:
            raise RuntimeError("Expanded supplier notice ZIP exceeds the size limit")
        changed: dict[str, bytes] = {}
        for name, children in child_paths.items():
            if name not in names:
                continue
            original = source.read(name)
            if () in children:
                edited = _edit_supplier_notice(original, children[()], rules)
            else:
                edited = _rewrite_supplier_archive(original, children, rules)
            if edited != original:
                changed[name] = edited
        if not changed:
            return data
        buffer = io.BytesIO()
        with zipfile.ZipFile(buffer, "w") as output:
            output.comment = source.comment
            for entry in entries:
                contents = changed[entry.filename] if entry.filename in changed else source.read(entry)
                output.writestr(copy(entry), contents)
    return buffer.getvalue()


def _install_reviewed_cumotion_notices(stage: Path, pins: dict) -> None:
    """Install missing upstream notices alongside the matching cuMotion wheel payload.

    Args:
        stage: Installation staging directory.
        pins: Reviewed provider and notice digests.

    Raises:
        RuntimeError: A checked-in notice has changed or conflicts with a staged notice.
    """
    payload = stage / "python"
    digests = {}
    verified = {}
    for provider, copies in pins["providers"].items():
        for platform, packages in copies.items():
            pin = packages["wheel"]
            path = payload / pin["path"]
            if not path.is_file() or path.is_symlink():
                continue
            if path not in digests:
                with path.open("rb") as binary:
                    digests[path] = hashlib.file_digest(binary, "sha256").hexdigest()
            if digests[path] == pin["sha256"]:
                verified[provider] = platform
                break
    for filename, notice in pins["notices"].items():
        platform = verified.get(notice["provider"])
        if not notice.get("supplement") or platform is None or platform not in notice.get("platforms", (platform,)):
            continue
        source = Path(__file__).with_name("licenses") / filename
        data = source.read_bytes()
        if hashlib.sha256(data).hexdigest() != notice["sha256"]:
            raise RuntimeError(f"Reviewed cuMotion notice has changed: {filename}")
        directory = stage / _CUMOTION_LICENSES
        destination = directory / filename
        if (
            directory.is_symlink()
            or destination.is_symlink()
            or (destination.exists() and destination.read_bytes() != data)
        ):
            raise RuntimeError(f"Reviewed cuMotion notice conflicts with a staged file: {destination}")
        directory.mkdir(parents=True, exist_ok=True)
        if not destination.exists():
            destination.write_bytes(data)


def _install_reviewed_ovphysx_attributions(directory: Path) -> None:
    """Install upstream attributions alongside a matching OVPhysX bundle.

    Args:
        directory: Staged notice directory for the PhysX distribution.

    Raises:
        RuntimeError: An upstream attribution changed or conflicts with a staged file.
    """
    bundle = directory / "ovphysx-LICENSES.zip"
    if not bundle.is_file() or bundle.is_symlink() or bundle.stat().st_size > _MAX_SUPPLIER_NOTICE_ARCHIVE_BYTES:
        return
    review = json.loads(_SUPPLIER_COMPONENT_PINS.read_text(encoding="utf-8"))["ovphysx_build_notices"]
    with bundle.open("rb") as archive:
        if hashlib.file_digest(archive, "sha256").hexdigest() not in review["bundle_sha256"]:
            return
    for name, receipt in review["attributions"].items():
        notice = (_LICENSE_DIRECTORY / name).read_bytes()
        if hashlib.sha256(notice).hexdigest() != receipt["sha256"]:
            raise RuntimeError(f"OVPhysX upstream attribution differs from the reviewed text: {name}")
        destination = directory / name
        if destination.is_symlink() or (destination.exists() and destination.read_bytes() != notice):
            raise RuntimeError(f"OVPhysX upstream attribution conflicts with a staged file: {destination}")
        if not destination.exists():
            with destination.open("xb") as stream:
                stream.write(notice)


def read_reviewed_sdk_notice(receipt: dict) -> bytes:
    """Read the reviewed upstream attribution included with an SDK.

    Args:
        receipt: Upstream attribution filename and digest.

    Returns:
        Verified attribution bytes.

    Raises:
        RuntimeError: The checked-in attribution differs from the reviewed text.
    """
    notice = (_LICENSE_DIRECTORY / receipt["file"]).read_bytes()
    if hashlib.sha256(notice).hexdigest() != receipt["sha256"]:
        raise RuntimeError("SDK attribution differs from the reviewed text")
    return notice


def _usd_sdk_license_supplements(stage: Path) -> list[tuple[str, bytes]]:
    """Select upstream attributions for verified USD SDK components.

    Args:
        stage: Installed package staging directory after binary stripping.

    Returns:
        Supplemental notice titles and bytes for the matching staged inputs.

    Raises:
        RuntimeError: A checked-in attribution differs from its reviewed text.
    """
    pins = json.loads(_USD_SDK_NOTICE_PINS.read_text(encoding="utf-8"))
    release = pins["verified_ovstage_components"]
    bundle = stage / release["notice_member"]
    if bundle.is_symlink() or not bundle.is_file():
        return []
    with bundle.open("rb") as payload:
        if hashlib.file_digest(payload, "sha256").hexdigest() not in release["bundle_file_sha256"]:
            return []
    digests = {}
    notices = []
    for component in release["components"].values():
        supplements = component.get("embedded_components", [])
        if receipt := component.get("notice_supplement"):
            supplements = [receipt, *supplements]
        if not supplements:
            continue
        for platform, members in component["library"].items():
            for member in members:
                library = stage / member
                if library.is_symlink() or not library.is_file():
                    break
                if member not in digests:
                    with library.open("rb") as payload:
                        digests[member] = hashlib.file_digest(payload, "sha256").hexdigest()
                if digests[member] != pins["sdk_members"][platform][member]:
                    break
            else:
                notices.extend((entry["title"], read_reviewed_sdk_notice(entry)) for entry in supplements)
                break
    return notices


def _omniclient_rust_license_supplements(stage: Path, group: str) -> list[tuple[str, bytes]]:
    """Select Rust attributions for the exact OmniClient SDK library.

    Args:
        stage: Installed package staging directory after binary stripping.
        group: Distribution group owning the reviewed library member.

    Returns:
        Supplemental notice titles and bytes for the matching staged library.
    """
    pins = json.loads(_OMNICLIENT_NOTICE_PINS.read_text(encoding="utf-8"))
    digests = {}
    for platform, copies in pins["copies"].get(group, {}).items():
        pin = copies["sdk"]
        library = stage / pin["path"]
        if library.is_symlink() or not library.is_file():
            continue
        if library not in digests:
            with library.open("rb") as payload:
                digests[library] = hashlib.file_digest(payload, "sha256").hexdigest()
        if digests[library] == pin["sha256"]:
            return [
                (f"{component['name']} {component['version']}", read_reviewed_sdk_notice(component))
                for component in pins["rust_library"]
                if platform in component["platforms"]
            ]
    return []


def _viewports_msvc_notice(stage: Path) -> tuple[str, bytes] | None:
    """Read the Microsoft runtime attribution for a matching packaged DLL.

    Args:
        stage: Installed Viewports wheel or native archive staging directory.

    Returns:
        The notice title and bytes if the package carries a reviewed DLL.

    Raises:
        RuntimeError: The checked-in attribution differs from the reviewed text.
    """
    pins = json.loads(_VIEWPORTS_MSVC_NOTICE_PINS.read_text(encoding="utf-8"))
    for kind, copy in pins["copies"].items():
        directory = stage / "python" if kind == "wheel" else stage
        directory /= copy["directory"]
        for name, digest in pins["members"].items():
            library = directory / name
            if library.is_symlink() or not library.is_file():
                continue
            with library.open("rb") as payload:
                if hashlib.file_digest(payload, "sha256").hexdigest() == digest:
                    return f"{pins['name']} {pins['version']}", read_reviewed_sdk_notice(pins)
    return None


def _physx_schema_license_notice(stage: Path) -> bytes | None:
    """Select the file-level attribution for an exact staged PhysX USD schema payload.

    Args:
        stage: Installed package staging directory.

    Returns:
        The reviewed source declaration and Apache terms, or None for an unmatched payload.

    Raises:
        RuntimeError: The declaration or license terms differ from their reviewed text.
    """
    for anchor in stage.rglob("physx_usd_schemas/__init__.py"):
        package = anchor.parent
        if package.is_symlink() or package.parent.is_symlink():
            continue
        pin = json.loads(_BUNDLED_PYTHON_NOTICE_PINS.read_text(encoding="utf-8"))["packages"]["physx-usd-schemas"]
        root = package.parent
        files = {
            path.relative_to(root).as_posix(): path
            for path in package.rglob("*")
            if path.is_file() or path.is_symlink()
        }
        expected = pin["wheel_files"]
        if files.keys() != expected.keys():
            continue
        for name, path in files.items():
            if path.is_symlink():
                break
            with path.open("rb") as payload:
                if hashlib.file_digest(payload, "sha256").hexdigest() != expected[name]:
                    break
        else:
            break
    else:
        return None

    pins = json.loads(_RUNTIME_ATTRIBUTION_PINS.read_text(encoding="utf-8"))["packages"]
    attribution = next(
        entry for entry in pins if entry["name"] == "physx-usd-schemas" and entry["wheel_sha256"] == pin["wheel_sha256"]
    )
    header = next(header for header in attribution["headers"] if header["license_family"] == "Apache-2.0")
    sources = header["sources"]
    declarations = set()
    for source in sources:
        original = files[source["path"]].read_bytes()
        declaration = b"\n\n".join(
            original[span["offset"] : span["offset"] + span["bytes"]] for span in source["slices"]
        )
        declarations.add(declaration)
    terms = header["standard_terms"]
    license_text = terms["text"].encode("utf-8")
    if len(declarations) != 1:
        raise RuntimeError("PhysX USD schema files do not share one reviewed declaration")
    declaration = declarations.pop()
    if hashlib.sha256(declaration).hexdigest() != header["notice_sha256"] or (
        hashlib.sha256(license_text).hexdigest() != terms["sha256"]
    ):
        raise RuntimeError("PhysX USD schema attribution differs from the reviewed text")

    scope = f"Apache License 2.0 declarations for the following files in PhysX USD schemas {attribution['version']}\n\n"
    paths = "".join(f"- {source['path']}\n" for source in sources)
    return scope.encode("utf-8") + paths.encode("utf-8") + b"\n" + declaration + b"\n\n" + license_text


def write_project_license(stage: Path, group: str) -> bytes:
    """Stage the repository LICENSE at the distribution's installed license path.

    Args:
        stage: Staging directory that supplies the package payload.
        group: Distribution group that will carry this copy of the license.

    Returns:
        License bytes with normalized line endings.

    Raises:
        FileExistsError: A staged file already uses the distribution license path.
        OSError: The license could not be read or staged.
    """
    license_file = Path(__file__).resolve().parents[2] / "LICENSE"
    data = license_file.read_text(encoding="utf-8").encode("utf-8")
    destination = stage / "share" / "licenses" / group / "LICENSE"
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("xb") as stream:
        stream.write(data)
    return data


def package_notices_skipped() -> bool:
    """Report whether package notice generation is disabled for this build.

    Returns:
        Public exports skip notices by default. An explicit ``ISAACSIM_SKIP_PACKAGE_NOTICES``
        overrides the default. A non-empty value skips notices and an empty value enables them.
    """
    default = "1"
    return bool(os.environ.get(SKIP_PACKAGE_NOTICES_ENV, default))


def write_package_notices(stage: Path, group: str, wheel_licenses: dict[str, Path] | None = None) -> bytes | None:
    """Write one package's attribution from its staged notices.

    Args:
        stage: Staging directory that supplies the package payload.
        group: Distribution group whose declared CMake notices were installed.
        wheel_licenses: Wheel metadata license names and their source paths.

    Returns:
        The written bytes, or None if generation is disabled or there are no notice inputs.

    Raises:
        RuntimeError: A notice is invalid or a staged file already uses the output name.
    """
    if package_notices_skipped():
        if SKIP_PACKAGE_NOTICES_ENV not in os.environ:
            warnings.warn("Public source builds omit third-party notices. Do not redistribute these packages.")
        return None
    output = stage / "share" / "licenses" / group / NOTICE_FILENAME
    if output.is_symlink() or output.exists():
        raise RuntimeError(f"Package notice output conflicts with a staged file: {output}")

    if group == "isaacsim_robot_motion" and (stage / "python").is_dir():
        pins = json.loads(_CUMOTION_NOTICE_PINS.read_text(encoding="utf-8"))
        _install_reviewed_cumotion_notices(stage, pins)
    if group == "isaacsim_physics_engines_physx":
        _install_reviewed_ovphysx_attributions(output.parent)

    inputs: list[tuple[str, Path]] = []
    if output.parent.is_dir():
        inputs.extend(
            (path.relative_to(stage).as_posix(), path)
            for path in sorted(output.parent.iterdir())
            if path.is_file() or path.is_symlink()
        )
    inputs.extend(
        (path.relative_to(stage / "python").as_posix(), path)
        for path in sorted((stage / _CUMOTION_LICENSES).glob("*"))
        if path.is_file() or path.is_symlink()
    )
    electron = stage / _ELECTRON_LICENSES
    if electron.is_file() or electron.is_symlink():
        inputs.append((_ELECTRON_LICENSES.relative_to("python").as_posix(), electron))
    if wheel_licenses:
        inputs.extend((f"wheel .dist-info/licenses/{name}", path) for name, path in sorted(wheel_licenses.items()))
    schema_notice = _physx_schema_license_notice(stage)
    msvc_notice = _viewports_msvc_notice(stage) if group == "isaacsim_viewports" else None
    if not inputs and schema_notice is None and msvc_notice is None:
        return None

    document = [b"Third-party notices\n"]
    supplements = []
    for name, path in inputs:
        if path.is_symlink():
            raise RuntimeError(f"Package notice is a symbolic link: {path}")
        if path.suffix.lower() in _SUPPLEMENT_SUFFIXES:
            if path.parent == output.parent and path.name in _SUPPLIER_NOTICE_ARCHIVES.get(group, ()):
                if path.stat().st_size > _MAX_SUPPLIER_NOTICE_ARCHIVE_BYTES:
                    raise RuntimeError("Supplier notice ZIP exceeds the size limit")
                rules = json.loads(_SUPPLIER_NOTICE_EDITS.read_text(encoding="utf-8"))
                paths = {tuple(name.split("!")): edit for name, edit in rules["archives"][path.name].items()}
                before = path.read_bytes()
                after = _rewrite_supplier_archive(before, paths, rules)
                if after != before:
                    path.write_bytes(after)
            supplements.append(name)
            continue
        data = path.read_bytes()
        if name == "share/licenses/isaacsim_rendering_lite_vk/mdl-sdk-LICENSE_THIRDPARTY.md":
            # Omit the reviewed metadata line and retain the surrounding OpenJPH attribution unchanged.
            notice = b"".join(
                line
                for line in data.splitlines(keepends=True)
                if hashlib.sha256(line).hexdigest() != _MDL_OPENJPH_REVIEW_LINE_SHA256
            )
            if data != notice:
                path.write_bytes(notice)
                data = notice
        try:
            text = data.decode("utf-8-sig")
        except UnicodeDecodeError as error:
            raise RuntimeError(f"Package notice is not UTF-8 text: {path}") from error
        if not text.strip() or "\0" in text:
            raise RuntimeError(f"Package notice is empty or contains binary data: {path}")
        document.extend((f"\n--- {name} ---\n\n".encode(), data, b"\n"))
    if group == "isaacsim_application_runtime" and electron.is_file():
        for component, text in _electron_license_supplements(stage):
            document.extend((f"\n--- {component} ---\n\n".encode(), text, b"\n"))
    if group == "isaacsim_usd":
        for component, text in _usd_sdk_license_supplements(stage):
            document.extend((f"\n--- {component} ---\n\n".encode(), text, b"\n"))
    if group in {"isaacsim_usd", "isaacsim_rendering_lite_gl"}:
        for component, text in _omniclient_rust_license_supplements(stage, group):
            document.extend((f"\n--- {component} ---\n\n".encode(), text, b"\n"))
    if schema_notice is not None:
        document.extend((b"\n--- PhysX USD schema source attributions ---\n\n", schema_notice, b"\n"))
    if msvc_notice is not None:
        title, text = msvc_notice
        document.extend((f"\n--- {title} ---\n\n".encode(), text, b"\n"))
    if supplements:
        document.append(b"\nAdditional notices included with this distribution\n")
        document.extend(f"- {name}\n".encode() for name in supplements)
    data = b"".join(document)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("xb") as stream:
        stream.write(data)
    return data
