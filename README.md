# Isaac Sim

Isaac Sim has standalone libraries for robotics simulation, scene and asset processing, rendering,
and sensors. The libraries have C, C++, and Python APIs.

## Quick start

### Run Hello World with the prebuilt CLI

You need Python 3.12, pip and Git. On Windows, install the
[Visual C++ runtime](docs/isaacsim_libraries/installation.rst) first.

In a Python 3.12 virtual environment, install the CLI from NVIDIA PyPI and run the example
in a new folder.

```console
python -m pip install --extra-index-url https://pypi.nvidia.com "isaacsim-cli==7.0.0a2"
mkdir my-examples
cd my-examples
isaacsim-cli run hello_world.python
```

When prompted, confirm that the CLI can use `my-examples`. It downloads the example,
installs its dependencies and prints `Hello World from Python.`

See the [CLI guide](docs/isaacsim_libraries/installation/cli.rst) to find and run other examples.

### Build from source

To build Isaac Sim 7.0.0a2, you need Git, Git LFS, and access to the
[build dependencies](docs/isaacsim_libraries/installation.rst) for this release.
Enable Git LFS before cloning the release tag so Git downloads the assets during checkout.

```bash
git lfs install
git clone --branch v7.0.0a2 https://github.com/isaac-sim/IsaacSim.git isaacsim
cd isaacsim
```

Build all libraries and source examples from the repository root:

```bash
./build.sh -r
```

On Windows:

```powershell
.\build.bat -r
```

The launcher downloads the version of Pixi specified by the repository if it is missing
from the cache. It uses the locked dependencies, CMake, and Ninja to build the libraries
first, then the examples.

- Use `-d` for Debug or `-r -d` for both Release and Debug.
- Run `./build.sh libraries` to build only the libraries.
- Run `./build.sh cli` to package the CLI.

On Windows, use `build.bat` with the same targets and options.

See the [library build guide](docs/isaacsim_libraries/development/build.rst)
for supported profiles, platform requirements, dependency configuration, and build options.

## Tests and examples

Build the libraries. Then run their tests:

```bash
./build.sh libraries -r --test
```

Use `.\build.bat libraries` with the same arguments on Windows. See [TESTING.md](TESTING.md)
for test guidance and [source examples](source/examples/README.md) for example entry points. List
the available examples or run a small Python example:

```bash
./isaacsim-cli.sh list
./isaacsim-cli.sh run hello_world.python
```

On Windows, use `.\isaacsim-cli.bat` with the same arguments.

See the [example runner guide](docs/isaacsim_libraries/development/examples.rst)
to find and run examples.

## Use Isaac Sim in your application

To use the logging library in your Python 3.12 application, install `isaacsim-common` from NVIDIA PyPI.

```console
python -m pip install --extra-index-url https://pypi.nvidia.com "isaacsim-common==7.0.0a2"
```

See [Use libraries in your application](docs/isaacsim_libraries/installation/libraries.rst) for Python, C and C++ examples.

The command-line interface source is in [source/cli](source/cli).

## Documentation and development

To build and validate Python wheels and SDKs, see the [packaging guide](docs/isaacsim_libraries/development/packaging.rst).

The [documentation sources](docs/isaacsim_libraries/index.rst) include the library
guides and tutorials. Build the complete site, including API references and the
Catalog of examples, benchmarks, applications, and tools, on Linux x86-64 from the repository root:

```bash
./tools/build_docs.sh
bash skills/build-docs/scripts/serve_docs.sh
```

The build prepares native libraries and dependencies with the locked Pixi `docs`
environment. Authorized package access is necessary for some native dependencies.
The public checkout does not grant this access. Open http://localhost:8000 to preview
the generated site. After a successful build, use `./tools/build_docs.sh --sphinx-only`
to refresh authored pages with the prepared libraries and API inputs. See the
[documentation workflow](skills/build-docs/SKILL.md) for build options and troubleshooting.

- [Library architecture, builds, and module development](docs/isaacsim_libraries/development/index.rst)
- [Examples](docs/isaacsim_libraries/development/examples.rst)
- [Testing](TESTING.md)
- [Agent workflows](AGENTS.md)

Before you commit, run the
[formatting and lint checks](docs/isaacsim_libraries/development/policy.rst#run-formatting-and-lint-checks).

## Support

Use [GitHub Discussions](https://github.com/isaac-sim/IsaacSim/discussions) for questions and
feature proposals. Use the instructions in [SECURITY.md](SECURITY.md) to report a security
vulnerability.

## License

See the [License File](LICENSE) for the license terms.

See the [library source notices](source/libraries/licenses/) for third-party source included with
the libraries. The [generated third-party inventory](THIRD_PARTY_NOTICE.md) covers the packaged
dependencies listed there.

## Citation

To cite Isaac Sim, open the [Isaac Sim GitHub repository](https://github.com/isaac-sim/IsaacSim)
page. In the right sidebar, click "Cite this repository". Select a citation entry.

## Contributing

Isaac Sim accepts a limited set of external code and documentation contributions. Before you open a
pull request, read the [contribution guidelines](CONTRIBUTING.md). They give the contribution terms,
supported scope, validation requirements, and pull request process.
