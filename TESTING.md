# Omniverse Isaac Sim Testing

This document covers running and writing tests for Isaac Sim 6.x. See the
[contribution guidelines](CONTRIBUTING.md#validate-your-change) for validation requirements.

## Running Tests

[Build your checkout](README.md#2-build) first to generate the test launchers.
Run the commands below from `_build/<platform>/release`, where `<platform>` is
`linux-x86_64`, `linux-aarch64`, or `windows-x86_64`.

The examples use Linux syntax. On Windows, use the corresponding `.bat` file
in PowerShell, for example: `.\tests\tests-isaacsim.core.nodes.bat`.

### Startup Tests

Startup tests check that Kit starts and runs with the extensions specified in
an application configuration. For example, run the main application's startup test:

```bash
./tests/tests-startup.main.sh
```

### Unit Tests

Unit tests are defined by each extension's authors. The test launcher loads
the extension and executes the tests specified by its configuration.
For example, run the `isaacsim.core.nodes` suite, replacing the name with your extension:

```bash
./tests/tests-isaacsim.core.nodes.sh
```

To select a Python test module, append `-f "*test_time_splitter.*"`; for one
method, use `-f "*TestTimeSplitter.test_time_splitter"`. These filters match
[test IDs](source/extensions/isaacsim.core.nodes/python/tests/test_time_splitter.py).
Confirm that the expected tests ran. Use the generated launchers so tests run
in Kit's Python environment.

### Python Sample Tests

Python sample tests exercise standalone Python workflows under
`source/standalone_examples/`. Samples are registered using `python_sample_test`
in [`premake5-tests.lua`](premake5-tests.lua), which generates their test launchers.
For example, run the `isaacsim.simulation_app/hello_world.py` sample with:

```bash
./tests/tests-nativepython-isaacsim.simulation_app.hello_world.sh
```

## Writing Unit Tests

Writing unit tests involves three steps:

1. Create a Python file with tests in the extension's existing test package.
2. Make sure the test module is discoverable and the test package is registered.
3. Run the tests locally and confirm that the expected tests execute.

### 1. Creating a python file with tests

Follow the directory structure of the extension you are modifying. For example,
`isaacsim.core.nodes` keeps its Python tests in:

```text
source/extensions/isaacsim.core.nodes/
    config/
        extension.toml
    python/
        tests/
            __init__.py
            test_time_splitter.py
```

Other extensions may place their tests under their `isaacsim/...` Python
package. Use the existing layout rather than creating a second test package.

A `test_extension.py` module can use the following structure. Import the API
under test through its public module path, as another extension would.
Replace the `pass` statements with fixture setup, cleanup, and assertions:

```python
import omni.kit.test


# A module-level AsyncTestCase subclass provides asynchronous Kit tests.
class TestFoo(omni.kit.test.AsyncTestCase):
    # Before running each test.
    async def setUp(self) -> None:
        pass

    # After running each test.
    async def tearDown(self) -> None:
        pass

    # Tests can await Kit updates or other asynchronous operations.
    async def test_something(self) -> None:
        pass

    async def test_something_else(self) -> None:
        pass
```

Follow neighboring tests when the extension uses a more specific base class.
For a complete example, see
[`test_time_splitter.py`](source/extensions/isaacsim.core.nodes/python/tests/test_time_splitter.py).

### 2. Loading the test into the extension

Tests can be structured into multiple Python files. Follow the test package's
existing discovery pattern in `__init__.py`:

- Packages using explicit imports must import the new test module or classes.
- Packages using `scan_for_test_modules = True` let Kit discover files whose
  names start with `test_`. For an example, see
  [`isaacsim.core.nodes/python/tests/__init__.py`](source/extensions/isaacsim.core.nodes/python/tests/__init__.py).

The test package must also be registered in the extension configuration.
For example, `isaacsim.core.nodes` already declares its test package as a
`[[python.module]]` named `isaacsim.core.nodes.tests` in
[`config/extension.toml`](source/extensions/isaacsim.core.nodes/config/extension.toml).
Its `[[test]]` entries configure the test runs and their dependencies.

If your test needs new registration, dependencies, or assets, consult the
[contribution scope](CONTRIBUTING.md#contribution-scope) before changing those files.

### 3. Running your tests

Run your test using the [extension launcher](#unit-tests) above, or Kit's Test
Runner UI when available. Confirm that the new test appears in the results.
