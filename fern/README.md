<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Isaac Sim documentation in Fern

Build the complete Isaac Sim 7 documentation site, including installation, tutorials,
applications, examples, benchmarks, library guides, Python APIs, C and C++ APIs, and
contributor guidance.

## Build and preview

Run these commands from the repository root on Linux x86-64 with Node 22 or newer:

```bash
npm ci --prefix fern
npm --prefix fern run build
npm --prefix fern run dev
```

The build uses the repository's locked Pixi environment and native dependencies. It
prepares the complete library runtime and catalogs, builds Sphinx, and exports resolved
pages to MDX. It validates page coverage, local links, anchors, and Fern syntax before
replacing the previous site. A failed conversion keeps the previous working site.

For guide-only changes after a successful build, use
`npm --prefix fern run build -- --sphinx-only`. Use `--no-build` to restage an existing
native build after library guide changes. Run the full build for API, module, or dependency
changes.

The preview command prints the local URL. Use the `overview` page to enter the site.
Fern's development preview does not provide production search.
Without Fern credentials, the shared NVIDIA theme is unavailable; local colors provide a
fallback. Loading it requires a Fern login or `FERN_TOKEN` authorized to read the shared theme
in the `nvidia-authed` organization. The credential must be available to the preview
process itself; a Docker container does not automatically inherit a host login.
The shared theme can override logo and stylesheet settings, so verify the home link and
sidebar styling after enabling authenticated theme loading.
Fern also displays inline-code markers in previous/next cards for qualified
C++ page names, although headings and signatures render correctly. Its current page
settings do not provide a separate pagination title.

## Edit documentation

Keep authored guides, examples, snippets, and API documentation in their existing owning
source files. The full-site exporter preserves includes, manifest-generated commands,
version substitutions, and cross-references. Do not edit the generated `site/` directory.

The exporter is stricter than the Sphinx HTML build. These fail the Fern build:

- Raw HTML, unresolved references, and links to documents outside the site.
- Design components other than tabs, dropdowns, and untitled cards without `:link:`. Grids,
  titled, linked, and image-overlay cards, and card carousels fail.
- Any other docutils or Sphinx node that the renderer does not support.

These render with less detail than in Sphinx HTML:

- Table-of-contents captions and external URL entries appear in the page body but not in the
  sidebar.
- Lettered and Roman-numeral lists use numbers.
- Tip, hint, important, and attention admonitions become notes. Caution, danger, and error
  admonitions become warnings.
- Image alignment and scale, abbreviation expansions, and the initial open state of dropdowns
  are not kept.

Edit `site-config.json` for site settings. The build combines these settings with the
ordered source navigation to produce `docs.yml`. Both `docs.yml` and `site/` are
generated and ignored by Git; build them before running the preview. `fern.config.json` and the package
lockfile pin the CLI used by the authenticated preview jobs.

The sidebar preserves the original section hierarchy and explicit menu labels. Sections
are collapsible, with the current page's ancestors expanded automatically.
The **Isaac Sim** title above the menu links to the landing page.
The navigation stylesheet hides only that page's sidebar row. Keeping it in the page
graph preserves Fern's full sidebar on the home page without marking the page as hidden
from search engines.

Generated evidence is in `site/manifest.json`: all source documents, published routes,
anchors, links, copied assets, and semantic node counts. Sphinx HTML remains available
under `_build/docs/isaac-sim/<major.minor>/` for comparison.

## Validate

```bash
npm --prefix fern test
npm --prefix fern run check
npm --prefix fern run check:browser -- http://localhost:3005/isaacsim
```

Install Playwright Chromium with `npx --prefix fern playwright install chromium`, or set
`PLAYWRIGHT_CHROMIUM_EXECUTABLE` to an existing Chromium executable. The browser audit
checks every generated page, internal link and anchor, images, tabs, and dropdowns.
It saves its report and screenshots under `artifacts/`.
