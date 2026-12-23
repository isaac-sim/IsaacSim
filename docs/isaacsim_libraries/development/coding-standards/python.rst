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

.. _isaacsim-libraries-coding-standards-python:

=================
Python code style
=================

Use these rules when you write or change Python code. They apply to Python 3.12, the supported
runtime, with type annotations. To format and lint your changes, see :ref:`run formatting and lint
checks <isaacsim-libraries-policy-lint>`. For docstrings, comments, and API documentation, see
:ref:`isaacsim-libraries-coding-standards-python-api-docs`.

.. _isaacsim-libraries-coding-standards-python-style:

Write clear, idiomatic code
===========================

Follow PEP 8 and write code that is short and easy to read.

- Follow PEP 8 style guidelines.
- Write short Python code that follows standard Python patterns. Give accurate examples.
- Use object-oriented, procedural, or functional programming patterns as appropriate.
- Use built-in functions and standard library modules for common operations.
- Use descriptive variable and function names, for example ``is_user_signed_in`` or
  ``calculate_total``.
- Put code in modules and packages so that each module and package has a clear purpose.
- Use US English for all names.
- Avoid unclear abbreviations. Common abbreviations, such as ``id``, ``url``, and ``uid``, are
  allowed.
- Start function names with verbs.
- Avoid trivial get and set wrappers. Use direct access, or properties when necessary.
- Use ``compute``, ``read``, and ``write`` in the names of complex operations.
- Use names that describe states for booleans, for example ``enabled`` or ``is_initialized``.
- Avoid repeated information in function names.
- End each file with a newline.
- Limit the line length to 120 characters.
- Use 4 spaces for indentation. Never use tabs.

.. _isaacsim-libraries-coding-standards-python-naming:

Name identifiers consistently
=============================

Use these naming conventions for all Python identifiers.

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Identifier
     - Convention
   * - Modules
     - ``snake_case.py``
   * - Packages (directory names)
     - ``snake_case``
   * - Classes
     - ``PascalCase``
   * - Exceptions
     - ``PascalCase``. The name should end with ``Error`` or ``Exception``.
   * - Constants
     - ``SCREAMING_SNAKE_CASE``
   * - Enum members
     - ``SCREAMING_SNAKE_CASE``
   * - Public functions
     - ``snake_case()``
   * - Private functions
     - ``_snake_case()``
   * - Public methods
     - ``snake_case()``
   * - Private methods
     - ``_snake_case()``
   * - Public attributes
     - ``snake_case``
   * - Private attributes
     - ``_snake_case``
   * - Local variables
     - ``snake_case``
   * - Function parameters
     - ``snake_case``
   * - Type variables
     - ``PascalCase``, for example ``T``, ``KeyType``, or ``ValueType``

.. _isaacsim-libraries-coding-standards-python-features:

Use modern Python features
==========================

Use the modern features of the language, and annotate every signature and class attribute.

- Use modern Python features, such as type hints, f-strings, and the walrus operator where
  appropriate.
- Use type annotations for all function signatures and class attributes.
- Always annotate the return type, including ``-> None`` for functions that do not return a value.
  Ruff enforces this with the ANN2xx rules (ANN201, ANN202, ANN204, ANN205, and ANN206).
- Use dataclasses or named tuples for data-only classes.
- Use ``Enum`` for enumerated types.
- Use context managers (``with`` statements) for resource management.
- Use generators and iterators for memory-efficient iteration.
- Use list, dict, and set comprehensions where they make code easier to read.
- Prefer ``pathlib.Path`` over ``os.path`` for file path operations.
- Use ``typing.Protocol`` for structural subtyping instead of abstract base classes where
  appropriate.

Use modern annotation syntax (PEP 604):

- Use ``X | Y`` instead of ``Union[X, Y]``.
- Use ``X | None`` instead of ``Optional[X]``.
- Use ``list[T]`` instead of ``List[T]``.
- Use ``dict[K, V]`` instead of ``Dict[K, V]``.
- Use ``set[T]`` instead of ``Set[T]``.
- Use ``tuple[T, ...]`` instead of ``Tuple[T, ...]``.

Do not quote type names in annotations. Put ``from __future__ import annotations`` at the top of the
file to enable postponed evaluation (PEP 563). This makes all annotations strings at runtime.
As a result, quotes are not necessary for forward references. This applies to all type contexts:
parameters, return types, variable annotations, and generic arguments.

.. code-block:: python

   # Wrong
   def foo(prim: "Usd.Prim") -> "np.ndarray": ...

   # Correct (with "from __future__ import annotations")
   def foo(prim: Usd.Prim) -> np.ndarray: ...

   # Wrong
   def bar(paths: str | "Usd.Prim" | list[str | "Usd.Prim"]) -> None: ...

   # Correct
   def bar(paths: str | Usd.Prim | list[str | Usd.Prim]) -> None: ...

.. _isaacsim-libraries-coding-standards-python-classes:

Organize classes
================

Put the parts of a class in this order:

1. Class docstring
2. Class-level constants and type annotations
3. ``__slots__`` (if used)
4. ``__init__`` method
5. Other dunder methods (``__str__``, ``__repr__``, ``__eq__``, and so on)
6. Class methods (``@classmethod``)
7. Static methods (``@staticmethod``)
8. Properties (``@property``)
9. Public methods
10. Private methods (prefixed with ``_``)

Also follow these rules:

- Use ``@property`` for computed attributes and controlled access.
- Prefer composition over inheritance.
- Use ``__slots__`` for classes with fixed attributes to reduce memory usage.

.. _isaacsim-libraries-coding-standards-python-modules:

Organize modules and packages
=============================

Keep the top of each module in a fixed order and keep package files small.

- Place an empty line between the license header block and the module docstring.
- Place imports at the top of the file, after the module docstring.
- Group imports in this order, and separate the groups with blank lines:

  1. Standard library imports
  2. Third-party imports
  3. Local or project imports

- Sort imports alphabetically within each group.
- Use relative imports (``from .module import name`` or ``from ..module import name``) only within
  the same library. Import other libraries by their absolute name.
- Avoid circular imports. Restructure the code or use late imports.
- Use ``__all__`` to define the public API of a module.
- Keep ``__init__.py`` files minimal. Use them mainly for re-exports.

.. _isaacsim-libraries-coding-standards-python-formatting:

Format code
===========

Let the formatter control the layout of the code.

- Format code with Black at a line length of 120, and sort imports with isort using the Black
  profile. Run them through the entry point that the owning build provides.
- Do not override the formatting that Black controls. This includes quotes, trailing commas,
  bracket positions, and whitespace. Let the formatter decide.
- Use parentheses for line continuation instead of backslashes.

.. _isaacsim-libraries-coding-standards-python-errors:

Handle errors and validate input
================================

Raise specific errors, keep their context, and report them with the logging facility of the
component.

- Use specific exception types, for example ``ValueError``, ``TypeError``, and ``RuntimeError``.
- Create custom exceptions for domain-specific errors.
- Use ``raise ... from ...`` to chain exceptions and keep the context.
- Validate inputs at function boundaries.
- Prefer explicit validation over silent failures.
- Use ``try``, ``except``, ``else``, and ``finally`` blocks appropriately.
- Never use bare ``except:`` clauses. Catch specific exceptions.
- Use the logging facility that the owning component selects. Use ``print`` only for intentional
  command-line or result-style output.
- Under ``source/libraries``, production module diagnostics use
  ``isaacsim.common.logging.Logger``. Library Python must not import ``carb``. The logging bootstrap
  implementation and build and packaging tools are narrow exceptions.
- Use ``assert`` only for debugging. Never use it for runtime validation.
- Start print and log messages with a capital letter and continue in normal sentence case, for
  example ``print("Loading completed")`` or ``logger.info("Simulation started successfully")``.
  If necessary, an identifier whose correct spelling starts with a lowercase letter can start the
  message.

.. _isaacsim-libraries-coding-standards-python-performance:

Optimize performance
====================

Measure first, then use the efficient built-in tools of the language.

- Profile before you optimize. Use ``cProfile`` or ``line_profiler``.
- Use built-in functions and methods (implemented in C) where possible.
- Avoid repeated attribute lookups in loops. Cache them in local variables.
- Use ``collections.deque`` for efficient queue operations.
- Use ``set`` or ``frozenset`` for membership tests.
- Use ``dict.get()`` when a default is appropriate. Use explicit access when a missing key is an
  error.
- Use ``itertools`` for efficient iteration patterns.
- Consider ``functools.lru_cache`` for memoization.
- Prefer NumPy for numerical computations when it is already a dependency and performance matters.

.. _isaacsim-libraries-coding-standards-python-conventions:

Follow common conventions
=========================

Use these conventions for function signatures, return values, and shared state.

- Use ``None`` as a sentinel value. Do not use mutable default arguments.
- Make the default of a mutable argument ``None``, and initialize it in the function body.
- Use ``*args`` and ``**kwargs`` sparingly. Document them clearly.
- Prefer explicit keyword arguments for functions with more than 3 parameters.
- Use ``@staticmethod`` for utility functions for which class or instance state is not necessary.
- Use ``@classmethod`` for factory methods and alternative constructors.
- Remove trailing ``return`` statements at the end of a function when they have no effect.
- Return ``None`` explicitly only when it improves clarity in complex branches.
- Avoid global variables. Use module-level constants or class attributes.
- Use ``copy.deepcopy()`` when independent copies of mutable objects are necessary.

.. _isaacsim-libraries-coding-standards-python-testing:

Write tests
===========

Name tests by behavior and keep them independent of each other.

- Use the test framework that the owning component selects.
- Use descriptive test function names in the form ``test_<function_name>_<scenario>``.
- Mock external dependencies with ``unittest.mock``.
- Aim for high test coverage of critical code paths.
- Keep tests isolated and independent.

.. _isaacsim-libraries-coding-standards-python-security:

Write secure code
=================

Treat all external input as untrusted.

- Never use ``eval()`` or ``exec()`` with untrusted input.
- Sanitize all user inputs.
- Use the ``secrets`` module for cryptographic randomness.
- Avoid sensitive information in source code. Use environment variables.
- Validate file paths to prevent directory traversal attacks.
- Use parameterized queries for database operations.

.. _isaacsim-libraries-coding-standards-python-documentation:

Document code
=============

Document all public code, and keep comments accurate. For the detailed docstring rules, see
:ref:`isaacsim-libraries-coding-standards-python-api-docs`.

- Use Google-style docstrings.
- Document all public modules, classes, functions, and methods.
- Put the constructor parameters (``Args``) and ``Raises`` in the class docstring, not in
  ``__init__``. A separate docstring for the ``__init__`` method is not necessary.
- Document class attributes with Sphinx-style ``#:`` comments on the line above each attribute. Do
  not use an ``Attributes:`` section in the class docstring.
- Include type annotations in function signatures, not in docstrings.
- Add inline comments for complex logic.
- Keep comments up to date with code changes.
- When a comment refers to an identifier (a variable, function, class, parameter, prim path, or
  constant), wrap the identifier in backticks, as in this example. For more details, see
  :ref:`isaacsim-libraries-coding-standards-python-api-docs`.

  .. code-block:: python

     # Monitor `cube_2` state
     # Called by `initialize()`
