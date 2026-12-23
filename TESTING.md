# Testing Isaac Sim libraries

Run tests through the build script so CTest uses the dependencies and environment from
your build. Run this command from the repository root.

```bash
./build.sh libraries -r --test
```

Use `.\build.bat libraries` with the same arguments on Windows. To test an existing build, use
`--test-only`. Select a suite with `--test-regex`, for example:

```bash
./build.sh libraries -r --test-only --test-regex '^tests-python-isaacsim-common-logging$'
```

Keep tests with their module under `tests/c`, `tests/cpp`, or `tests/python`. Test public APIs and
behavior. See the module documentation for applicable checks. Before you commit, run the
[formatting and lint checks](docs/isaacsim_libraries/development/policy.rst#run-formatting-and-lint-checks).
Record the commands and results in the pull request. Also record the checks that you could not run.

- [Library tests and installation checks](docs/isaacsim_libraries/development/testing.rst)
- [Example tests and runner options](docs/isaacsim_libraries/development/examples.rst)
- [Code style and contribution policy](docs/isaacsim_libraries/development/policy.rst)
