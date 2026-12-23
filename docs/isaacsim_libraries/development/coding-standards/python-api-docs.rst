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

.. _isaacsim-libraries-coding-standards-python-api-docs:

=====================
Python API docstrings
=====================

Use these rules to write and update docstrings for Python functions, classes, properties, and
methods. The rules apply to Python source files and to the Python-visible documentation strings in
native binding definitions. In a C++ binding source, these rules apply only to the documentation
strings for Python. The surrounding code follows the C++ coding and Doxygen rules: see
:ref:`isaacsim-libraries-coding-standards-cpp` and
:ref:`isaacsim-libraries-coding-standards-cpp-api-docs`. For the general Python rules, see
:ref:`isaacsim-libraries-coding-standards-python`.

.. _isaacsim-libraries-coding-standards-python-api-docs-general:

Follow the general guidelines
=============================

Use the same format and scope for all docstrings.

- Use Google-style docstrings (``Args``, ``Returns``, and ``Raises`` sections).
- End docstring paragraphs and sentences with periods.
- Write docstrings for modules, classes, functions, and class methods.
- When you add or update documentation, do not add, change, refactor, or delete code.
- Document all functions and all class properties and methods in order. Do not omit any.
  Use a consistent style.

.. _isaacsim-libraries-coding-standards-python-api-docs-bindings:

Document native bindings
========================

Use these rules for docstrings that you write in native binding definitions.

- Set a short module docstring.
- Document every Python-visible class, enum, enum value, constructor, function, method, and
  property.
- Describe Python-visible behavior and names. Omit C++ implementation details and native type
  spellings.
- Keep docstrings consistent with the generated Python signatures and the ``.pyi`` stubs.
- Document ownership, lifetime, mutability, thread behavior, and Global Interpreter Lock (GIL)
  behavior when Python callers can observe them.
- Use raw string literals for multiline binding docstrings, and complete sentences for short
  descriptions.

.. _isaacsim-libraries-coding-standards-python-api-docs-types:

Keep types in signatures
========================

Types belong in function signatures only. Do not include types in docstrings. For the annotation
syntax rules (PEP 604, no quoted type names, and ``from __future__ import annotations``), see
:ref:`isaacsim-libraries-coding-standards-python-features`.

Annotate optional parameters consistently
-----------------------------------------

Include ``| None`` in the type annotation of a parameter only when one of these conditions is true:

1. The default value is ``None``, for example ``param: str | None = None``.
2. The function explicitly handles ``None`` as a valid input that is distinct from the default.

Do not use ``| None`` when the parameter has a non-``None`` default and ``None`` is not a supported
input.

.. code-block:: python

   # Wrong: implies that None is accepted, but it is not
   visibility: bool | None = False

   # Correct
   visibility: bool = False

If a parameter has a non-``None`` default but also accepts ``None`` for special behavior, document
this in the docstring, for example "Pass None to skip this step."

.. _isaacsim-libraries-coding-standards-python-api-docs-style:

Write the docstring in the standard layout
==========================================

Write each docstring in this order.

- Put a brief summary line just after the opening triple quotes.
- Write the summary line in the imperative mood (a command), not in the third-person present tense.
  This follows PEP 257: describe the effect of the function as a command ("Do this", "Return
  that"). For classes, a noun phrase is also acceptable.
- Add a long description only when it helps explain behavior, calling conventions, or edge cases.
  Put an empty line between the summary and the long description. See
  :ref:`isaacsim-libraries-coding-standards-python-api-docs-content`.
- List all parameters in the ``Args`` section. Do not include types, because the types are in the
  signature.
- Describe the return value in the ``Returns`` section. Do not include the type, because the type is
  in the signature. Do not use a colon (``:``) on the first line of the ``Returns`` description.
  Sphinx reads the text before the colon as a return type. Change the text to avoid the colon.
- List all raised exception types in the ``Raises`` section.
- For public functions and class properties and methods, add a usage example in the ``Example:``
  section with the ``.. code-block:: python`` directive. Separate the code from the ``Example:``
  header with an empty line.
- Example sections for deprecated methods are optional.

These examples show correct and incorrect summary lines:

.. code-block:: python

   # Correct (imperative)
   """Get the sensor frequency."""

   # Wrong (third-person)
   """Gets the sensor frequency."""

   # Correct (imperative)
   """Check if the sensor is paused."""

   # Wrong (third-person)
   """Checks if the sensor is paused."""

   # Correct (a noun phrase is acceptable for a class)
   """Set of USD Cube prims."""

.. _isaacsim-libraries-coding-standards-python-api-docs-content:

Describe the contract only
==========================

A docstring describes the contract of the code. It does not describe the implementation or its
history.

- Describe intent and scope only: what the code does, its inputs and outputs, and the information
  necessary for callers. Include side effects, raised exceptions, and edge cases that callers must
  know to use the code correctly.
- Do not include internal implementation details. Describe the internal implementation in inline
  comments in the body. Do not put this information in the docstring. Include behavior that the
  caller can observe and that affects the caller, for example "blocks until rendering completes"
  or "synchronizes the GPU".
- Do not include history or rationale. Never write "was previously", "refactored", "now uses", or
  "instead of X". Do not include performance comparisons or contrasts with alternatives. Use the
  ``.. deprecated:: <version>`` directive for deprecations. Everything else belongs in the commit or
  merge request.
- Use plain language. Remove internal jargon, and write as if the code has always had this behavior.
  Describe the current behavior, not the change that produced it.

.. _isaacsim-libraries-coding-standards-python-api-docs-verify:

Verify the docstring against the code
=====================================

A docstring that disagrees with the code is worse than no docstring. Lint tools check the format,
not the facts, so check each claim against the implementation when you write or change a
docstring. Read the callees that the claim depends on.

- **Raises:** list each exception that reaches the caller, with the type that is actually raised.
  Follow the exception through the callees. Do not list an exception that the function catches and
  handles. Do not guess a standard type. For example, ``Usd.Stage.Open`` raises
  ``pxr.Tf.ErrorException`` for a missing file, not ``ValueError``. For a binding, list the Python
  exception that the binding translates the native exception to.
- **Returns:** describe every return path, including failure values such as ``0``, ``False``, or an
  empty list, and each element of a returned tuple. Do not document a failure value that the code
  never returns, for example a flag that is always ``True`` because failures raise. Give array
  shapes as the code returns them, for example ``(N, 1)`` and not ``(N,)``. For a binding, name the
  Python object that the caller receives, for example a ``warp.array``, not the native type.
- **Args:** document every parameter. If the function ignores a parameter, say so, or deprecate the
  parameter. Describe what the code does with the value. For example, do not call an index a mask.
  Describe units, frames, and shapes as the code produces them, and state whether a shape or index
  refers to the selected prims or to all prims.
- **Behavior:** check each claim on every code path. Typical mistakes are an ordering claim ("must
  be called after X") that the callers do not follow, a cache that ignores later arguments, a write
  that silently replaces an earlier write, an undocumented change to the stage, a lifetime promise
  that another method breaks, and a lazy import that a module-level import defeats.
- **Shared contracts:** an override or a backend implementation that differs from its interface
  documents the difference. If the method is a stub, raises, or returns a "not supported" result,
  say so. Do not copy the interface docstring. When a native docstring and its binding docstring
  describe the same API, update both in the same change. Give each binding overload its own
  docstring.
- **Attribute comments:** put each ``#:`` comment above its attribute. A comment below an attribute
  documents the next attribute. See
  :ref:`isaacsim-libraries-coding-standards-python-api-docs-attributes`.
- **References:** name only modules, classes, functions, settings, and files that exist. Search the
  repository for each name. Do not cite plans, design notes, review findings, or tickets. They are
  history, see :ref:`isaacsim-libraries-coding-standards-python-api-docs-content`.
- **Examples:** write examples that run against the current API. The library's
  ``tests/python/test_docstrings.py`` runs the ``>>>`` examples and compares their output, see
  :ref:`isaacsim-libraries-development-testing-docstring-examples`. In a library without that file,
  run the example, or check each
  call against the current signature, including required arguments. Include each import, use the
  public import path and not a deprecated module or an Omniverse Kit module, and show output that
  matches the actual return type.
- **Changes:** when you change a signature, return value, raised exception, or behavior, search
  for docstrings and comments that describe it, including module docstrings and docstrings of
  callers. Update them in the same change.

.. _isaacsim-libraries-coding-standards-python-api-docs-classes:

Document classes
================

Put the constructor's ``Args`` and ``Raises`` sections in the class docstring. This keeps the
constructor documentation with the class description that Sphinx shows.

Do not document default values in ``Args`` descriptions. They are already visible in the function
signature.

.. code-block:: python

   class Cube(Shape):
       """Wrap one or more existing USD Cube prims.

       Args:
           context: Context that provides access to the stage.
           paths: A prim path or list of paths, optionally containing regular expressions.

       Raises:
           RuntimeError: If a path does not resolve or a resolved prim is not a USD Cube.
       """

       def __init__(self, context: IContext, paths: str | Sequence[str]) -> None:
           ...

.. _isaacsim-libraries-coding-standards-python-api-docs-attributes:

Document class attributes
=========================

Document each class attribute with a Sphinx-style ``#:`` comment on the line above the attribute.
Do not use an ``Attributes:`` section in the class docstring. This keeps the documentation close to
the code. Sphinx autodoc attaches a ``#:`` comment to the assignment that follows it. As a result,
a comment below an attribute documents the next attribute instead.

.. code-block:: python

   @dataclass(frozen=True)
   class NativeParticipant:
       """A native participant to attach to a new world."""

       #: Unique participant identity.
       identity: str
       #: The participant; a fresh instance per world.
       participant: Any
       #: Pipeline position; above the capture participant's to see its writes in the same frame.
       position: int
       #: Suspend and resume it with the simulation clock, as for physics; it must be fixed-rate.
       simulation: bool = False

For class attributes, follow these rules:

- Put the ``#:`` comment (Sphinx-style) directly above each attribute.
- Keep the description short. Use one line when possible.
- Do not include type information in the comment. The types are in the annotation.
- Do not document default values. They are visible in the assignment.

.. _isaacsim-libraries-coding-standards-python-api-docs-functions:

Document methods and functions
==============================

For methods and standalone functions, describe the parameters and return values without repeating
type information.

.. code-block:: python

   def attach_annotator(self, annotator_name: str, **kwargs: Any) -> None:
       """Attach an annotator to the sensor.

       Args:
           annotator_name: Name of the annotator to attach.
           **kwargs: Additional arguments to pass to the annotator.

       Raises:
           ValueError: If annotator_name is invalid.
       """
       pass

   def get_current_frame(self) -> dict:
       """Get the current frame data from the sensor.

       Returns:
           Dictionary containing the current frame data including rendering time
           and frame number.
       """
       pass

   def get_depth_range(self) -> tuple[float, float]:
       """Get the depth range of the sensor.

       Returns:
           Tuple of (min_depth, max_depth).
       """
       pass

Avoid colons in Returns descriptions
------------------------------------

Sphinx parses ``Returns:`` entries as ``type: description`` when the first line has a colon. Sphinx
reads all text before that colon as a return type without a warning. Change the text to remove the
colon. Do not escape the colon with a backslash. The Napoleon extension still splits the entry at
the colon and shows the backslash in the return type.

.. code-block:: python

   # BAD - Sphinx interprets "Dictionary with keys" as a return type
   def get_data(self) -> dict:
       """Get sensor data.

       Returns:
           Dictionary with keys: "time", "value", "status".
       """
       pass

   # GOOD - rephrased to avoid the colon
   def get_data(self) -> dict:
       """Get sensor data.

       Returns:
           Dictionary with "time", "value", and "status" keys.
       """
       pass

.. _isaacsim-libraries-coding-standards-python-api-docs-optional-returns:

Document optional return values
===============================

When a function can return ``None``, use ``T | None`` in the type annotation. The docstring
description must explain when the function returns ``None``.

.. code-block:: python

   def get_horizontal_fov(self) -> float | None:
       """Get the horizontal field of view of the sensor.

       Returns:
           The horizontal FOV value if available, None otherwise.
       """
       if self._is_initialized:
           return self._fov
       return None

   def get_render_product_path(self) -> str | None:
       """Get the path to the render product.

       Returns:
           Path to the render product, or None if not initialized.
       """
       return self._render_product_path

   def get_depth_range(self) -> tuple[float, float] | None:
       """Get the depth range of the sensor.

       Returns:
           Tuple of (min_depth, max_depth) if available, None otherwise.
       """
       pass

For optional return values, follow these rules:

1. Use ``T | None`` when the function can return ``None`` as a valid result.
2. Always explain the condition when the function returns ``None``, for example "if not
   initialized" or "if unavailable".
3. Do not return ``None`` to indicate an error. Raise an exception instead.

.. _isaacsim-libraries-coding-standards-python-api-docs-no-example:

Skip Example sections for framework-called methods
==================================================

Frameworks call the methods in the following categories. Users do not call them directly, so
``Example`` sections are not necessary for these methods.

Participant methods
   ``initialize``, ``get_next_activation_time``, ``execute``, and ``close`` in classes that
   implement a participant interface from ``isaacsim.common.interfaces``, such as
   ``IViewParticipant``. The orchestration runtime calls them.

Private methods
   Any method that starts with ``_``, for example ``_build_ui``, ``_on_click``, or
   ``_callback_fn``. They are for internal use only.

Library interface methods
   Methods that a library calls on a class that you register with it, for example ``process_rule()``
   in an asset transformer rule that implements ``RuleInterface``.

Callback functions
   Methods registered as event handlers, often named ``*_callback`` or
   ``*_callback_fn``. Event dispatchers call them.

Test methods and test files
   ``setUp``, ``tearDown``, and ``test_*`` methods. Test frameworks call them. Test helper functions
   in test files, for example ``_create_test_*`` and factory functions, have relaxed requirements.
   Ruff does not report missing docstrings (``D1xx``, ``D417``) or missing type annotations
   (``ANN``) in ``tests`` directories, ``test_*.py``, or ``conftest.py``. Docstrings that are
   present must still follow the style rules.

Deprecated methods
   Example sections are optional for deprecated methods. Include them only if they help the reader.

In the following participant, only the constructor and the ``count`` property have ``Example``
sections. The examples assume a ``simulation`` that the reader already created.

.. code-block:: python

   from isaacsim.common.interfaces import Cadence, ISimulationView, IViewParticipant, ParticipantActivation, RationalRate


   class CountingParticipant(IViewParticipant):
       """Count the activations that the orchestration runtime schedules.

       Args:
           rate: Activation frequency.

       Example:

       .. code-block:: python

           >>> participant = CountingParticipant(RationalRate(30, 1))
           >>> simulation.attach_participant("counter", participant, position=1)
       """

       def __init__(self, rate: RationalRate) -> None:
           super().__init__()
           self._cadence = Cadence(rate)
           self._view: ISimulationView | None = None
           self._count = 0

       @property
       def count(self) -> int:
           """Number of activations that ran.

           Example:

           .. code-block:: python

               >>> participant.count
               0
           """
           return self._count

       def initialize(self, view: ISimulationView) -> None:
           """Borrow the runtime's simulation view.

           Args:
               view: Activation-scoped simulation view supplied by the runtime.
           """
           self._view = view

       def get_next_activation_time(self) -> int:
           """Return the next activation time in nanoseconds.

           Returns:
               Time of the next activation on this participant's timeline.
           """
           return self._cadence.next_time()

       def execute(self, activation: ParticipantActivation) -> bool:
           """Count one scheduled activation.

           Args:
               activation: Timing assigned by the scheduler.

           Returns:
               Whether the participant ran.
           """
           self._cadence.accept(activation.time)
           self._count += 1
           return True

       def close(self) -> None:
           """Release the borrowed simulation view."""
           self._view = None

.. _isaacsim-libraries-coding-standards-python-api-docs-examples:

Write Example sections
======================

Follow these practices when you write ``Example`` sections.

Put an empty line after imports
-------------------------------

In example code blocks, place an empty line after the import statements. This follows
the same convention as the repository's Python formatter. The following example assumes an
open USD context and explains how to read a cube's size.

.. code-block:: python

   def get_sizes(self) -> Array:
       """Get the edge lengths of the selected cubes.

       Returns:
           Edge lengths, one row per cube.

       Example:

       .. code-block:: python

           >>> from isaacsim.client.prims.shapes import Cube

           >>> cubes = Cube.define(context, "/World/Cube", sizes=1.0)
           >>> cubes.get_sizes().numpy()
           array([[1.]])
       """
       pass

Print or display results for verification
-----------------------------------------

Display the result so users can see its type, value, and format. In interactive examples, call
the method without an assignment or print the stored result. Run the example to check that
the output matches.

.. code-block:: python

   # BAD - result is silently stored, no verification or output shown
   >>> sizes = cubes.get_sizes()

   # GOOD - result is displayed, showing expected type and value
   >>> cubes.get_sizes().numpy()
   array([[1.]])

   # GOOD - result is stored and printed, useful when the variable is needed later
   >>> sizes = cubes.get_sizes().numpy()
   >>> print(sizes[0, 0])
   1.0

Instantiate the class only in the class example
-----------------------------------------------

Create the instance once in the ``Example`` section of the class or its ``__init__`` method.
Each method example can then show just the call and its result.

The docstring test runs the class example first, then the method examples in definition order.
They share a namespace. Each method example must work independently of the other methods'
examples. Do not create a prim at a path the class example already used.

This simplified example of ``Cube`` in ``isaacsim.client.prims.shapes`` assumes the reader
has an open USD context with a cube at ``/World/Cube``.

.. code-block:: python

   class Cube(Shape):
       """Wrap one or more existing USD Cube prims.

       Args:
           context: Context that provides access to the stage.
           paths: A prim path or list of paths, optionally containing regular expressions.

       Example:

       .. code-block:: python

           >>> from isaacsim.client.prims.shapes import Cube

           >>> cubes = Cube(context, "/World/Cube")
       """

       def set_sizes(self, sizes: float) -> None:
           """Set the edge lengths of the selected cubes.

           Args:
               sizes: Edge length to apply to every selected cube.

           Example:

           .. code-block:: python

               >>> cubes.set_sizes(2.0)
           """
           pass

       def get_sizes(self) -> Array:
           """Get the edge lengths of the selected cubes.

           Returns:
               Edge lengths, one row per cube.

           Example:

           .. code-block:: python

               >>> cubes.get_sizes().numpy()
               array([[2.]])
           """
           pass

.. _isaacsim-libraries-coding-standards-python-api-docs-comments:

Write inline comments
=====================

Use backticks around source identifiers in inline comments and ``#:`` attribute comments. This
includes variable, function, class, and parameter names, prim paths, and other source identifiers.
The documentation then shows the identifier as code. Backticks also make the identifier easy to
see in the source.

.. code-block:: python

   # BAD - identifier blends in with prose
   # Step simulation and monitor cube_2 state
   x = position[0]  # Extract x from position

   # GOOD - identifier is backtick-quoted
   # Step simulation and monitor `cube_2` state
   x = position[0]  # Extract `x` from `position`

This rule also applies to Sphinx-style ``#:`` class attribute comments:

.. code-block:: python

   #: Activation frequency used when the caller passes no `rate`.
   _default_rate: RationalRate = RationalRate(60, 1)

Use backticks for these items:

- Variable and attribute names, for example ``self._stage`` and ``cube_2``.
- Function and method names, for example ``get_world_poses()`` and ``initialize()``.
- Class names, for example ``RigidBody`` and ``LocalContext``.
- Parameter names that are referenced outside their ``Args`` section, for example ``prim_path``.
- USD prim paths and property names, for example ``/World/Cube`` and ``xformOp:translate``.
- Constants and enum members, for example ``MAX_RETRIES`` and ``StatusCode.NOT_FOUND``.

Do not use backticks for these items:

- Common English words that match a name by chance. Use your judgment.
- Types that you refer to in general terms. For example, backticks are not necessary for
  "returns a dictionary".

.. _isaacsim-libraries-coding-standards-python-api-docs-summary:

Review the key rules
====================

This list summarizes the rules that this page describes.

1. Args format: write ``param_name: Description.`` Do not include types, because the types are in
   the signature.
2. Returns format: write ``Description.`` Do not include a type prefix, because the type is in the
   signature. Avoid a colon on the first line of the description. Sphinx parses the text before
   ``:`` as a return type. Change the text to remove the colon.
3. Raises format: write ``ExceptionType: Description.``
4. Never use the ``param`` prefix. Write ``param_name:``, not ``param param_name:``.
5. Put the constructor ``Args`` in the class docstring, not in the ``__init__`` method.
6. Multi-line descriptions: indent continuation lines by 4 spaces.
7. Do not document default values. Default values are visible in function signatures and API docs.
   Repeated defaults in docstrings make updates necessary when the defaults change.
8. Optional returns: use ``T | None`` when ``None`` is a valid return value, and explain when the
   function returns ``None``.
9. Type annotation style: for PEP 604 syntax, no quoted type names, and
   ``from __future__ import annotations``, see
   :ref:`isaacsim-libraries-coding-standards-python-features`.
10. No Example sections for framework methods. Example sections are not necessary for these methods:

    - Participant methods: ``initialize``, ``get_next_activation_time``, ``execute``, and ``close``
    - Private methods: ``_*`` (any method that starts with an underscore)
    - Library interface methods, for example ``process_rule()`` in asset transformer rules
    - Callbacks: ``*_callback`` and ``*_callback_fn``
    - Tests: ``setUp``, ``tearDown``, and ``test_*``

11. Empty line after imports in examples: separate import statements from code with a blank line.
12. Display results in examples: do not store results without output. Show the expected output for
    verification.
13. Instantiate the class once: create the instance in the class (or ``__init__``) example. The
    other methods assume that it exists.
14. Backtick identifiers in comments: wrap variable, function, class, parameter, and prim path names
    in backticks when you refer to them in inline comments or ``#:`` attribute comments.
15. Imperative mood for summary lines: write "Get the value", not "Gets the value". Class summaries
    can use noun phrases.
16. Verify each claim against the code: the raised types, every return path, the parameters that
    the code uses, and the names that the docstring refers to. See
    :ref:`isaacsim-libraries-coding-standards-python-api-docs-verify`.

.. _isaacsim-libraries-coding-standards-python-lint-settings:

Check docstrings with lint tools
================================

Use the lint entry point that the owning build provides. The tools pydoclint and Ruff can enforce
these guidelines. The commands in this section show the repository workflow. A standalone package
can run the same tools directly. For the general formatting and lint workflow, see
:ref:`run formatting and lint checks <isaacsim-libraries-policy-lint>`. Ruff settings are in the
repository ``pyproject.toml``; pydoclint settings are in ``tools/checks/run_python_linting.py``.

Enforce types in signatures with pydoclint
------------------------------------------

pydoclint validates that docstrings match function signatures and that types are not in docstrings.

.. code-block:: bash

   ./lint_code.sh --pydoclint --path source/libraries/isaacsim/client

The configuration uses these settings:

.. list-table::
   :header-rows: 1
   :widths: 50 50

   * - Setting
     - Reason
   * - ``--style=google``
     - Google-style docstrings.
   * - ``--arg-type-hints-in-docstring=false``
     - Types must not be in docstrings.
   * - ``--arg-type-hints-in-signature=true``
     - Types must be in function signatures.
   * - ``--check-return-types=false``
     - pydoclint does not check return types in docstrings. Types belong in signatures.
   * - ``--check-yield-types=false``
     - pydoclint does not check yield types in docstrings.
   * - ``--require-return-section-when-returning-nothing=false``
     - A ``Returns`` section is not necessary for void functions.
   * - ``--skip-checking-short-docstrings=true``
     - A summary-only docstring passes. If a docstring has any section, it must document every
       argument and the return value.
   * - ``--skip-checking-raises=true``
     - Ruff ``DOC501`` checks for missing ``Raises`` entries instead, because Ruff honors
       ``# noqa`` comments. No tool reports stale ``Raises`` entries.
   * - ``--check-class-attributes=false``
     - pydoclint does not enforce class attribute documentation.

pydoclint does not check files under ``_vendor`` directories. It also skips three deprecated
prim shims in ``isaacsim_deprecated`` whose nested functions are bound as methods; the pydoclint
command line does not honor ``# noqa`` comments.

Check attribute comment placement
---------------------------------

The ``attribute-comments`` check reports each ``#:`` comment block that is not directly above an
assignment that Sphinx documents: a module or class variable, or a ``self.<name>`` assignment in
``__init__``. Sphinx attaches the block to the assignment on the next line, so a block below its
attribute documents the next attribute. The check reports the last block of a class whose comments
sit below their attributes; move every comment in that class. See
:ref:`isaacsim-libraries-coding-standards-python-api-docs-attributes`.

.. code-block:: bash

   ./lint_code.sh --attribute-comments --path source/libraries/isaacsim/client

The pre-merge validation command runs this check with Ruff and pydoclint.

Enforce docstring style, annotations, naming, and code quality with Ruff
------------------------------------------------------------------------

Ruff checks the docstring style (Google convention), modern Python type annotations, naming
conventions, and code quality. It uses the native ``D`` rules of Ruff instead of the standalone
pydocstyle tool. These rules are faster and more consistent.

.. code-block:: bash

   # Check for issues (default rules, including the cleanup rules)
   ./lint_code.sh --ruff --path source/libraries/isaacsim/client

   # Auto-fix issues
   ./lint_code.sh --ruff --fix --path source/libraries/isaacsim/client

   # Exclude the cleanup rules (unused imports, unnecessary pass)
   ./lint_code.sh --ruff --no-ruff-clean --path source/libraries/isaacsim/client

Ruff enforces these default rules:

.. list-table::
   :header-rows: 1
   :widths: 20 80

   * - Rule
     - Check
   * - ``D`` (pydocstyle)
     - Docstring style (Google convention). See the ignored rules below.
   * - ``ANN001``
     - Missing type annotation for a function argument.
   * - ``ANN002``
     - Missing type annotation for ``*args``.
   * - ``ANN003``
     - Missing type annotation for ``**kwargs``.
   * - ``ANN201``
     - Missing return type annotation for a public function (including ``-> None``).
   * - ``ANN202``
     - Missing return type annotation for a private function.
   * - ``ANN204``
     - Missing return type annotation for a special (dunder) method.
   * - ``ANN205``
     - Missing return type annotation for a ``staticmethod``.
   * - ``ANN206``
     - Missing return type annotation for a ``classmethod``.
   * - ``UP006``
     - ``List[X]`` becomes ``list[X]``, ``Dict[K, V]`` becomes ``dict[K, V]``, and ``Set[X]``
       becomes ``set[X]``.
   * - ``UP007``
     - ``Union[X, Y]`` becomes ``X | Y``.
   * - ``UP008``
     - ``super(__class__, self)`` becomes ``super()``.
   * - ``UP015``
     - Redundant open mode parameters.
   * - ``UP018``
     - Unnecessary ``str()``, ``int()``, and ``float()`` calls.
   * - ``UP031``, ``UP032``
     - Use f-strings instead of ``%`` or ``.format()``.
   * - ``UP034``
     - Extraneous parentheses.
   * - ``UP035``
     - Deprecated ``typing`` module imports.
   * - ``UP039``
     - Extraneous parentheses after a class definition.
   * - ``E711``
     - Comparison to ``None``. Use ``is`` or ``is not``.
   * - ``E712``
     - Comparison to ``True`` or ``False``. Use ``if x:``.
   * - ``E722``
     - Bare ``except``. Catch specific exceptions.
   * - ``B006``
     - Mutable default arguments.
   * - ``B007``
     - Loop variable unused in the loop body. Rename it with a leading underscore or iterate
       ``.values()``.
   * - ``B009``, ``B010``
     - ``getattr`` or ``setattr`` with a constant name. Use attribute access.
   * - ``B011``
     - ``assert False``, which ``python -O`` removes. Raise ``AssertionError``.
   * - ``B904``
     - ``raise`` inside ``except`` without ``from``. Chain with ``from err``, or use ``from None``
       to hide the original exception.
   * - ``B905``
     - ``zip()`` without ``strict=``. Use ``strict=True`` when the inputs must have equal lengths,
       ``strict=False`` only when truncation is intended, or ``itertools.pairwise``.
   * - ``F541``
     - f-string without placeholders.
   * - ``F811``
     - A name redefined before it is used, usually a dead import or duplicate definition.
   * - ``F821``
     - Undefined name, including names used only in annotations. Import them under
       ``TYPE_CHECKING``.
   * - ``F841``
     - Local variable assigned but never used. Keep handles that must stay alive, such as event
       subscriptions, in an underscore-prefixed name.
   * - ``PIE807``
     - ``lambda: []`` instead of ``list``.
   * - ``PIE810``
     - Repeated ``startswith`` or ``endswith`` calls. Pass a tuple.
   * - ``RUF013``
     - ``x: T = None`` without ``| None``.
   * - ``RUF015``
     - ``[...][0]`` to take the first match. Use ``next(...)``.
   * - ``N801``
     - Class names must use PascalCase.
   * - ``N802``
     - Function names must use lowercase letters. Use snake_case as required by the
       :ref:`Python naming conventions <isaacsim-libraries-coding-standards-python-naming>`.
   * - ``C4``
     - Comprehension simplifications.
   * - ``RET501``, ``RET502``
     - Return statement checks.
   * - ``SIM101``
     - Merge duplicate ``isinstance`` calls.
   * - ``SIM110``
     - Use ``any()`` or ``all()`` instead of a for-loop.
   * - ``SIM115``
     - Open files with a context handler.
   * - ``SIM118``
     - Use ``key in dict`` instead of ``key in dict.keys()``.
   * - ``SIM201``
     - Use ``!=`` instead of ``not ... ==``.
   * - ``SIM300``
     - Yoda conditions.
   * - ``W605``
     - Invalid escape sequence in a string.
   * - ``DOC501``
     - An exception that the body raises is missing from the ``Raises`` section. The rule also
       applies to summary-only docstrings. ``DOC501`` sees only ``raise`` statements in the body,
       so check exceptions from callees by hand, see
       :ref:`isaacsim-libraries-coding-standards-python-api-docs-verify`. If the function catches
       the exception itself, or raises the result of a helper call such as
       ``raise _error(...)`` and documents the real exception type, put ``# noqa: DOC501`` after
       the closing quotes of the docstring. ``DOC501`` is a Ruff preview rule. Preview mode also
       turns on the preview behavior of the other selected rules, so check for new findings when
       the pinned Ruff version changes.

The cleanup rules ``F401`` (unused import) and ``PIE790`` (unnecessary ``pass``) also run by
default. Use ``--no-ruff-clean`` to exclude them.

The Ruff configuration intentionally ignores these ``D`` rules:

.. list-table::
   :header-rows: 1
   :widths: 20 80

   * - Rule
     - Reason for the ignore
   * - ``D104``
     - Missing docstring in a public package. The repository does not require package
       docstrings in ``__init__.py`` files.
   * - ``D107``
     - Missing docstring in ``__init__``. The constructor ``Args`` go in the class docstring for
       Sphinx.
   * - ``D412``
     - No blank lines between a section header and its content. The ``Example`` sections use the
       ``.. code-block:: python`` reStructuredText directive. A blank line is necessary for this
       directive.

Test files (``tests`` directories, ``test_*.py``, and ``conftest.py``) also skip the ``D1xx``,
``D417``, ``ANN``, ``F811``, and ``DOC501`` rules. Test modules can import pytest fixtures for
discovery and use the same names as test parameters.

Python programs under ``docs/snippets`` skip ``D1xx``, ``D417``, ``ANN``, ``DOC501``, ``F401``, and
``PIE790``. An import can have a side effect such as registering a schema. A shown excerpt can
use ``...`` as a placeholder. See :ref:`isaacsim-libraries-development-testing-doc-snippets`.
