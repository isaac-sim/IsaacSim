..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-libraries-documentation-authoring:

============================================
Write library and application documentation
============================================

Use the documentation site to explain how to use, build, and test libraries and applications.
Describe each topic in one place and link to it from other pages.

Keep each library README short. Introduce the library and link to its guides. Include brief
setup or recovery steps if readers need them to run the library from a checkout.

.. _isaacsim-libraries-documentation-reader-goals:

Write around the reader's goal
================================

Use `ASD-STE100 Simplified Technical English <https://www.asd-ste100.org/>`_ for documentation
prose. Follow its writing rules and dictionary, including its provisions for technical names and
technical verbs. Keep API identifiers, commands, paths, UI labels, and quoted text exact. Use
consistent technical terms. Explain them when necessary.

Start a guide with the task and the result the reader can expect. Give prerequisites before
the steps that need them. Show the common case first. Put warnings before the action they
affect. In a reference, use headings that help readers find a specific option or behavior.

Name the action and the component that performs it. For example, replace "The simulation
owner coordinates participant activations" with "The simulation determines when each
participant runs."
If readers need the term *activation*, explain it when you first use it. An activation is
one run of a participant.

Give each paragraph one main idea. Two to four sentences often suffice. If a paragraph
exceeds 100 words, look for separate decisions or conditions. Use your judgment when a longer
paragraph keeps a condition with its consequence. Use numbered steps for a sequence, bullets
for independent options, and a table to compare the same operation in different states.

Keep the conditions that determine the result. For example, "The context updates the stage"
leaves out when a reader can see a write. Give a specific case and the expected result.

   Suppose a cube's ``size`` is 1.0. Pause the simulation after a step and use
   ``LocalContext.write()`` to set ``size`` to 4.0 without specifying a time. An immediate
   read returns 1.0. After the next step, the same read returns 4.0.

Check the example against the implementation or a test before applying it to another case.
See :ref:`Data sources by run state <isaacsim-context-local-run-states>` for related behavior.

.. _isaacsim-libraries-documentation-audience:

Separate public guidance from internal operations
===================================================

Write user and contributor guides for readers without access to employee-only procedures. The
instructions must be clear without access to private repositories or employee services. Keep
employee-only material in maintainer-only documentation outside the published site. This includes
internal CI scheduling, runner settings, private package indexes, publication procedures, and
private specification links. Do not include that material from a published page.

Library, application, and example pages explain what the component does and how to use, configure,
build, test, and diagnose it. Describe existing architecture and source structure as facts. Do not
give instructions about code locations, feature implementation, or files to change together. API
usage examples, supported extension interfaces, and runtime constraints remain part of these guides.
Library pages include Python examples from tested programs in ``docs/snippets``, as described in
:ref:`isaacsim-libraries-development-testing-doc-snippets`.
Keep repository contribution policies in the shared development guidance. Do not repeat them in
component pages.

Public build requirements, supported toolchains, source architecture, and local test commands belong
in the site even when they are primarily useful to contributors. A library's private implementation
or a dependency between Isaac Sim packages is not employee-only information. If a public artifact is
not available, state this. Offer a source-build alternative only if the reader can access its
dependency inputs. Do not invent a download URL. Do not suggest that the reader has access to a
restricted service.

.. _isaacsim-libraries-documentation-placement:

Choose the owning page
========================

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Content
     - Authored location
   * - Distribution purpose and scope
     - ``<distribution>/docs/index.rst``.
   * - Module overview, usage, configuration, and troubleshooting
     - ``<module>/docs/index.rst`` and linked topic pages.
   * - Module-specific architecture, build, testing, and diagnostics
     - ``<module>/docs/development.rst`` or linked development topics.
   * - Distribution-specific architecture, build, tests, and diagnostics
     - ``<distribution>/docs/development.rst``.
   * - Shared library build, CMake, testing, packaging, and contribution guides
     - ``docs/isaacsim_libraries/development/``.
   * - Application setup, workflows, controls, and troubleshooting
     - ``source/applications/apps/<app>/docs/index.rst`` and linked user guides.
   * - Application-specific architecture, build, tests, and diagnostics
     - ``source/applications/apps/<app>/docs/development.rst``.
   * - Example runner and manifest reference
     - ``docs/isaacsim_libraries/development/examples.rst``.
   * - Benchmark methodology and local measurement instructions
     - ``docs/isaacsim_libraries/benchmarks.rst``.
   * - Employee-only operations and private service references
     - Maintainer-only documentation, excluded from the published site.
   * - Architecture and runtime concepts that span libraries
     - ``docs/isaacsim_libraries/concepts/``.
   * - Product installation and workflows spanning libraries
     - Existing guides and tutorials under ``docs/isaacsim_libraries/``.
   * - Public API signatures and contracts
     - Public header Doxygen and Python or binding docstrings, rendered through
       ``api_c.rst``, ``api_cpp.rst``, and ``api_python.rst`` as appropriate.

Every distribution must have ``docs/index.rst``. Module documentation is optional. A module at
its distribution root shares the distribution ``docs/`` directory. It can author ``api_c.rst`` and
``api_cpp.rst`` guides there. If it exposes a Python API, it cannot author ``api_python.rst``
there, because the generated Python API page would replace it; document that API in docstrings.

When a module's Python package contains other modules of its distribution that have a Python API,
its generated ``api_python.rst`` page lists no members and links to those modules' pages instead.
Such a parent package may only re-export types that its child modules define, and references to
those types use the child module paths.

A generated Python API page leaves out the names that a module re-exports from another library
module whose page documents them, and names that module instead. An authored ``api_python.rst``
documents a name for this purpose only through an ``autoclass``, ``autofunction``,
``autoexception``, ``autodata``, or ``autoattribute`` directive that starts a line, names the fully
qualified ``<module>.<name>``, and does not set ``:no-index:`` or ``:no-index-entry:``.
``automodule`` does not count. When the generator cannot tell, it documents the name again.

When authored instructions are necessary for a module, create ``docs/index.rst`` as its first page.
Start with that page. When necessary, move large topics into separate pages. Put the local table of
contents in the index, without a separate overview page.

Use reStructuredText for these guides. Keep changelogs in Markdown. Generated stubs, manifests, and
API exports remain generated artifacts, not places for authored guides. Public header comments and
the public Python facade or binding docstrings are the source of truth for API contracts. Do not
duplicate complete API signatures in prose.

This convention covers all READMEs under ``source/libraries/``, including its root, CMake,
packaging, and testing directories. The example and benchmark collection READMEs and ``TESTING.md``
also point to their owning guides. Keep short build or test commands in root guides when they are
necessary to build or test without opening the site. Keep contribution terms and contribution scope
in ``CONTRIBUTING.md``. Link its technical procedures to the site. Keep necessary legal and
security documents such as ``LICENSE`` and ``SECURITY.md``.

The repository's ``CONTRIBUTING_PATHS.md`` policy applies to external pull requests. It currently
permits changes only under ``source/libraries/``. Contributors can update module docs there. If
changes to shared development guides are also necessary, describe them in the pull request. A
maintainer can then apply them through the maintainer workflow. Do not add a file outside the
permitted scope to the external pull request.

Leaf and series example READMEs follow their portable Markdown convention: their bodies are already
published in the example catalog with generated commands. A second copy in the central development
guides is not necessary.

.. _isaacsim-libraries-documentation-applications:

Document an application
==========================

Application documentation explains how to prepare dependencies, open a scene, use controls, and
diagnose failures for a specific app. Keep those guides beside the app under
``source/applications/apps/<app>/docs/``. Start with ``index.rst``. Add task pages as necessary.
Explain the app's architecture, source builds, tests, and diagnostics in a linked
``development.rst`` page. The app's README gives a short introduction and links to these exported
source pages.

Reusable framework behavior belongs to the owning library. For example, Python host services and
Electron client APIs belong in the ``isaacsim.application.host`` and ``isaacsim.application.client``
module guides. An application guide links to those contracts and describes only the choices and
workflows specific to the app.

The site stages application guides under ``applications/<app>/docs/``. Add every task page to the app's
``docs/index.rst`` toctree. A published ``isaacsim.toml`` registers the app with the runner and the unified
:ref:`Catalog <isaacsim-libraries-catalog>`, alongside examples and benchmarks. Its catalog page generates
launch commands and related-entry links and links to the existing guides rather than duplicating them.
Example tutorials remain separate from catalog entries.

Register public tools in ``source/tools/tools.toml`` with an ``id``, ``title``, and Python script ``path``
relative to ``source/tools``. Optional ``references`` list published Catalog IDs. The generator reads the
module docstring without importing the script and shows its ``--help`` command.

Keep one source for control descriptions. :ref:`Sim Viewer <isaacsim-app-sim-viewer>` keeps
``CONTROLS.md`` as its control reference. ``docs/controls.rst`` includes this file through the MyST
Markdown parser. When the site stages that file, it keeps the relative layout of the app.

To publish a Markdown file with the guide, put it directly in the app root and include it with an
``.. include::`` directive from an RST page under ``docs/``. The generator stages only these
included files and rejects includes of other files outside ``docs/``. Keep other guide content under ``docs/``
and add its pages to the app's toctree.

.. _isaacsim-libraries-documentation-readmes:

Keep READMEs minimal
======================

A library README contains its title, one short paragraph describing its purpose, and links to its
documentation. It can also contain short, self-contained setup or recovery instructions necessary to
run the library, such as enabling the Electron sandbox. These short instructions can also appear in
the built documentation. When the procedure changes, update both copies.

Keep general usage, API examples, configuration tables, architecture explanations, build procedures,
and test instructions in the owning guide. Apply the same exception to application READMEs. A
runtime error can link to a local README only if the installed package includes that file. Do not
assume that a wheel contains a README from the source checkout.

Use repository-relative links to authored source pages included in the reader's checkout. Within the
built site, use Sphinx references so links work in a local HTML copy or under any hosting path.
Links between project documentation pages must not depend on a public hosting URL. For READMEs
shipped in downloaded workspaces, link only to files included in that workspace. The central
``docs/isaacsim_libraries/`` tree is part of the public repository, so READMEs can link directly to
its RST sources. Use ``AUTOREMOVE`` blocks only for maintainer-only content that the export must
remove. Do not append Sphinx label anchors to Markdown links into RST files. Repository renderers
can fail to expose those anchors. Within the site, use Sphinx cross-references.

Link to existing pages only. A small module can link to the shared development guide instead of
creating a page that repeats the common build or test workflow.

For example, a module README with local user, API, and development guides is:

.. code-block:: markdown

   # Module name

   A short description of the capability this module provides.

   - [User guide](docs/index.rst)
   - [Python API](docs/api_python.rst)
   - [Development](docs/development.rst)

.. _isaacsim-libraries-documentation-pages:

Connect guides to the site
============================

The site assembles central guides, registered library documentation, application guides, generated
API references, and example catalog pages. Files under an arbitrary directory or README content are
not automatically published as library guides.

Use explicit, unique RST labels for page and section links. Use ``:ref:`` across documentation
owners and ``:doc:`` for nearby pages in the same documentation directory. Source-tree paths are not
the generated site's paths. Write source file locations relative to the repository root when a
source link is unnecessary. Use descriptive task titles and short, stable labels. Do not derive
labels from package names and punctuation in old README titles.

Wrap prose at approximately 100 columns. If possible, keep it within 120 columns. Do not wrap
executable commands, code blocks, URLs, and identifiers when wrapping would change their meaning.
RST does not nest inline markup: use double-backtick literals for code rather than putting a code
literal inside bold markup.

A module index with a longer usage guide and development page can contain:

.. code-block:: rst

   .. _isaacsim-example-module:

   Module name
   ===========

   Describe the module's purpose and the first useful action.

   .. toctree::
      :maxdepth: 1

      usage
      api_python
      development

Add topic pages to that local table of contents. Add shared development pages to
``docs/isaacsim_libraries/development/index.rst``. Write user instructions only about supported
behavior. Put source-build paths and implementation details in the linked development pages.

.. _isaacsim-libraries-documentation-diagrams:

Draw diagrams
=============

Draw architecture, data-flow, and sequence diagrams with the diagram generator so that every diagram
has the same look and a light and a dark theme. Do not draw diagrams as text in code blocks or commit
SVG files that were drawn by hand.

Choose one question for each diagram. For example, to show which component runs physics,
label the arrow from the simulation to the physics participant "schedules". A reader might
interpret a box below the simulation as a required dependency. If the boxes group components
by purpose, say so in the caption. Use separate diagrams or a clear key to distinguish
ownership, dependencies, data flow, and execution order.

Trace each arrow against the implementation. Use the same names in the diagram and the
guide. Give the main takeaway in the caption. Describe the important relationships in the
alternative text so readers can follow them without seeing the image.

Each diagram has a Python definition in ``docs/isaacsim_libraries/diagrams/``. The definition sets
``OUTPUT``, the SVG path relative to the repository root, and defines ``build()``, which returns a
diagram built with ``tools/isaacsim_libraries/docs/diagrams/sysdiag.py``. Put the SVG next to the
page that shows it: in ``docs/isaacsim_libraries/images/`` for central guides, or in the module's
``docs/images/`` directory. Show it with a ``figure`` directive that has ``:alt:``, ``:align:``, and
``:width:`` options.

Write or regenerate the SVG files from the repository root:

.. code-block:: bash

   ./tools/pixi.sh run --locked -e docs -- python -m tools.isaacsim_libraries.docs.diagrams.generate my_diagram
   ./tools/pixi.sh run --locked -e docs -- python -m tools.isaacsim_libraries.docs.diagrams.generate --preview /tmp/diagrams
   ./tools/pixi.sh run --locked -e docs -- python -m tools.isaacsim_libraries.docs.diagrams.generate --check

The generator reports text that does not fit its box, overlapping text, and connectors that cross
boxes. These checks use approximate text widths, so also look at the light and dark PNG previews
that ``--preview`` writes; they need Chrome or Chromium. Commit the definition with the SVG file, and
delete both together when you remove a diagram.

``--check`` compares each definition's SVG file with what the definition generates and writes
nothing. The documentation tool tests run the same check and fail when a file differs. An SVG file
without a definition is not checked.

.. _isaacsim-libraries-documentation-migration:

Move existing README content
==============================

1. Identify the distribution or module that owns each explanation. Move shared
   build and contribution instructions to the central development guides.
2. Integrate the content into existing RST topics, or create a topic when necessary. Keep useful
   instructions. Check commands and defaults against the current implementation.
3. Add navigation and stable labels. Update incoming links, including links to
   README section anchors, to their new destinations.
4. Replace the old README content with the short introduction and links. Keep
   one maintained explanation of each topic.
5. Render the pages. Check navigation, links, headings, code blocks, and tables. A passing render
   checks structure, not factual accuracy.

.. _isaacsim-libraries-documentation-validation:

Build and validate the documentation
====================================

Before you submit a documentation change:

1. Read the revised page in order. Check that it explains each technical term before the
   reader needs it. Compare names and behavior with related guides and examples.
2. Check changed claims against the implementation and tests. Verify commands, defaults,
   prerequisites, units, platform support, ownership, object lifetimes, timing, and error
   conditions where applicable. Check whether local and remote calls behave differently.
   When you shorten a passage, check that each exception still applies to the correct case.
3. Check RST headings, list indentation, literal blocks, and explicit labels. Confirm that each
   new page appears in its owner's table of contents. Confirm that the referenced source files
   exist.
4. Build the site on Linux x86-64. Inspect the affected pages, navigation, cross-references,
   tables, and generated API documentation. Check figures at the displayed page width in
   both light and dark themes. Look for clipped labels and arrows that are hard to follow.
5. Keep external pull requests within ``CONTRIBUTING_PATHS.md``. If shared guides are outside the
   contribution scope, describe the necessary updates in the pull request.

Run this command from the repository root on Linux x86-64:

.. code-block:: bash

   ./tools/build_docs.sh

The full build prepares library inputs and generates the HTML site under
``_build/docs/isaac-sim/<major.minor>/``. After a successful build, use ``--sphinx-only`` for
central or application guide edits. This mode reuses the staged libraries, catalogs, and Doxygen XML.
Use ``--no-build`` to restage edits in existing library documentation directories or regenerate the
example catalog after manifest edits. That mode requires a current library build and the library
wheels produced by the documentation build. Run the full build after changes to library build inputs,
including new or moved library documentation directories.

Check local links, anchors, and assets in the rendered HTML from the repository root.

.. code-block:: bash

   python3 -m tools.isaacsim_libraries.docs.validate_rendered_docs

To check a downloaded site, append the directory containing its top-level ``index.html``.
The checker reports duplicate anchors and the first page and line that reference each missing
file or anchor. It exits with a nonzero status on errors and skips external URLs.

For a build of the current checkout, add ``--tutorials`` to compare the rendered commands
with the named code blocks that the tutorial runner reads. This check requires Python 3.11
or later. It catches commands that went missing or changed during rendering.

Check external links after a successful build. The link check writes its own output and does not
replace the rendered pages.

.. code-block:: bash

   ./tools/build_docs.sh --sphinx-only --linkcheck
   grep -n "\[broken\]" _build/docs/isaacsim-libraries/linkcheck/output.txt

The command exits with a nonzero status when a link is broken. Some sites refuse automated
clients, so confirm a 403 or a timeout in a browser before you change the link.

Every build also fails on a link to the internal staging host of the Omniverse documentation,
including an ``<a href>`` in raw HTML. Readers outside NVIDIA receive a 403 from that host.
Link to the public documentation address instead.

If the build cannot resolve its dependencies, check source and links locally. Report the missing
inputs. Ask a maintainer to build and inspect the complete site.

A standalone RST preview can find syntax problems, but it cannot validate the site's Sphinx
references or generated content. Report source checks separately from site rendering. A successful
render also does not show that the instructions are correct. Review their behavior separately.
