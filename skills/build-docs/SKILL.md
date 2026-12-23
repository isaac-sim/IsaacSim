---
name: build-docs
description: "Write, simplify, review, build, or preview Isaac Sim documentation. Use for readability, consistency, and accuracy checks across READMEs, guides, diagrams, API references, and the unified Catalog."
license: Apache-2.0
metadata:
  author: Sheikh Dawood Abdul Ajees <info@nvidia.com>
---

# Write, review, and build Isaac Sim documentation

## Purpose

Build the library and application guides, API reference, and unified Catalog with the locked
Pixi `docs` environment and public Sphinx, Doxygen, Breathe, Exhale, and NVIDIA theme packages. Authored pages live in
`docs/isaacsim_libraries`; the generator combines them with library-owned docs, application guides, and
manifest catalog data in `_build/docs/isaacsim-libraries/source`.

Links that start with `/` are relative to the repository root.

## Library authoring and migration

Follow the [documentation authoring guide](/docs/isaacsim_libraries/development/documentation.rst) for
canonical locations, README and page templates, and migration steps. Library READMEs are entry points;
architecture, build, testing, and diagnostic details belong in the guides. Short, self-contained runtime setup or recovery
instructions may also appear in a README; keep that limited duplication consistent with the built docs.

Follow the [documentation language policy](/.cursor/rules/documentation_policy.mdc#write-for-the-reader).

Write user and contributor guides without assuming employee access. Keep CI, private index, and
publication details in maintainer-only documentation outside the published site. Keep public
contributor procedures in the appropriate development page. Preserve licensing and contribution terms when reducing repository entry points.

Identify the owning distribution or module before writing. Integrate prose into its existing RST pages, or add a
needed topic and connect it to the local table of contents. Put shared library development guidance in the central
development section. For migrations, update incoming README section links and leave one canonical explanation.

In library docs, write each Python example as a runnable program in the page's `docs/snippets/` directory
and include a marked region of it. See "Test documentation snippets" in
[the testing guide](/docs/isaacsim_libraries/development/testing.rst).

In library, application, and example pages, explain existing behavior, architecture, options, commands, and tests.
Remove code-placement rules, directions to extend the repository with a particular feature, and implementation
checklists. Keep factual source maps and API usage examples where they help readers understand or use the component.
Repository contribution policies stay in shared guidance, not in component pages.

Use Sphinx references within the site and source-relative links in READMEs. Project documentation links
must work without a public hosting URL. Markdown links to RST sources omit section anchors.
Adding a module `docs/` directory changes the CMake catalog and requires the full build.

## Editorial review

For a review-only request, report findings with locations and suggested wording. For edits, apply
the same checks to the final diff. For a broad review, list the authored pages in scope, including
guides and READMEs that feed the site. Trace generated content to its source. Track what you reviewed
separately from what you edited.

1. **Purpose.** Read the opening as someone new to the component. Identify the task and expected result.
   For a reference page, check that readers can find a specific behavior or option.
2. **Organization.** Walk through the common case in order. Explain terms before readers need them.
   Place prerequisites and warnings before the relevant step. Link to shared setup instructions.
3. **Readability.** Replace abstract wording with concrete actions. For example, change "Installation of
   the CLI is optional" to "You can run the source scripts without installing the CLI" when that is the
   intended scope. Use the [style guide](/.cursor/rules/docs_style_guide.mdc#plain-english) for more examples.
   On a broad pass, revisit the densest passages across the full scope, including table cells and API guides.
4. **Consistency.** Compare terms, defaults, and examples across related pages. For a diagram, identify
   the question it answers and trace each arrow against the code. Check the labels, caption, and alternative
   text together. Distinguish what calls, schedules, owns, or sends data to another component.
5. **Accuracy.** Compare the original and revised claims with code and tests. Check the conditions in
   the language policy, especially exceptions. For example, if a write takes effect on the next step,
   explain what an immediate read returns. Preserve commands and examples during prose edits.
6. **Rendering.** Inspect the built pages, navigation, links, RST markup, headings, tables, and code
   blocks. Check changed diagrams at page width in light and dark themes. Follow "Draw diagrams" in the
   [authoring guide](/docs/isaacsim_libraries/development/documentation.rst) for generation and checks.

Report any gaps in source review, factual verification, or rendering separately. A successful build
cannot establish that a procedure works or that a technical claim is accurate.

## Application guides

Keep application-specific guides in `source/applications/apps/<app>/docs/` with an `index.rst` and local toctree.
The unified Catalog lists applications beside examples, benchmarks, and tools, and links to these existing guides.
Keep reusable host, client, and runtime contracts in library docs. Include canonical controls references rather than
maintaining duplicate keybinding tables.

## Library example authoring

Follow [the library example rules](/.cursor/rules/modules_docs.mdc#library-example-readmes-and-catalog-commands)
for concise Markdown, manifest-generated command tabs, and rendering checks. Run the focused tests in a docs environment with pytest,
Sphinx, and MyST: `./tools/pixi.sh run --locked -e docs -- python -m pytest tools/isaacsim_libraries/docs/tests/test_example_commands.py`.
They check generated commands and render the current READMEs without launching simulation. Regenerate docs sources
when example manifests change.

## Limitations

- Documentation generation is enabled only on Linux x86-64 in the Pixi `docs` feature.
  Library support for Windows and Linux aarch64 does not imply docs-build support.
- Full builds prepare native libraries and can take significant time.
- Incremental builds require previously prepared library inputs.

## Prerequisites

Run commands from the repository root. The preparation stage bootstraps the pinned
Pixi release and builds the libraries, SDK components, wheels, and catalogs needed
by the documentation. It does not require an Isaac Sim application build. Some
locked native dependencies require authorized package access; the public checkout
does not grant access to them.

## Build the documentation

```bash
# Linux: capture one build log and preserve the build exit code.
set -o pipefail
./tools/build_docs.sh 2>&1 | tee /tmp/libraries_docs_build.log
```

The wrapper launches the standalone docs driver through Pixi and forwards additional
arguments. Builds select the Sphinx worker count automatically.
Use `--jobs N` to override the worker count. Sphinx warnings fail the build by default; `--allow-warnings` is available
for investigation. `--no-build` restages an existing library build. The generated site is
`_build/docs/isaac-sim/<major.minor>/` (derived from `source/libraries/VERSION`). Review the command's exit code and warnings in the log.
Do not rerun a build just to filter its output.

## Rebuild authored pages

After a successful build, use the Sphinx-only command for central-guide changes under
`docs/isaacsim_libraries/` or application guides under `source/applications/apps/*/docs/`
that do not affect library inputs:

```bash
./tools/build_docs.sh --sphinx-only
```

This refreshes central and application pages, including their canonical controls references,
while reusing staged libraries, catalogs, and Doxygen XML.
Unchanged generated pages retain their timestamps so Sphinx can reuse its cache.
For edits inside an existing distribution or module `docs/` directory, use
`./tools/build_docs.sh --no-build` to restage the documentation first. The generator rejects
source library docs that differ from the installed copy, so `--sphinx-only` cannot render those edits.
Run the full build for new or moved module documentation directories or changed library/build inputs.

## Available Scripts

| Script | Purpose | Arguments |
|--------|---------|-----------|
| `scripts/serve_docs.sh` | Preview library docs on Linux | Optional `libraries` target and port |
| `scripts/serve_docs.bat` | Preview library docs on Windows | Optional `libraries` target and port |

Agent runtimes with script helpers can use
`run_script("scripts/serve_docs.sh", args=["8000"])`. Otherwise, invoke the helper
directly as shown below.

## Preview locally

```bash
# Linux: optional port, default 8000.
bash skills/build-docs/scripts/serve_docs.sh 8000
```

On Windows, first build on Linux x86-64 and copy the generated site into
`_build/docs/isaac-sim/<major.minor>/` in the matching Windows checkout. Then run
this command in Command Prompt. Keep the executable path quoted so its forward
slashes are treated as part of the path:

```bat
"skills/build-docs/scripts/serve_docs.bat" 8000
```

The helper serves `_build/docs/isaac-sim/<major.minor>/` (derived from `source/libraries/VERSION`). When running from an agent,
background the server so the terminal stays usable, then provide its URL.
The explicit `libraries 8000` argument form is also supported.

## Troubleshooting

| Problem | Action |
|---------|--------|
| Generated inputs or staged packages are missing | Run the normal build to prepare them. |
| A cross-reference or API import fails | Inspect the build log and fix the referenced page or library documentation. |
| Preview reports missing output | Confirm the docs build succeeded and produced `index.html`. |
