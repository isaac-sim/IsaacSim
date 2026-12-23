# Contributing to Isaac Sim

Isaac Sim accepts a limited set of external code and documentation contributions. Before you open a
pull request, read these contribution terms. Also read the [external contribution path
policy](CONTRIBUTING_PATHS.md). A pull request that changes a path outside this policy is out of
scope and will be closed.

Use [GitHub Discussions](https://github.com/isaac-sim/IsaacSim/discussions) for questions and
feature proposals. Use GitHub Issues only for work with an agreed, executable scope.
Do not report security vulnerabilities through GitHub. Use the instructions in
[SECURITY.md](SECURITY.md).

## Contribution terms

By intentionally submitting a contribution to this repository, you confirm that:

- You submit the contribution under the repository's
  [Apache License 2.0](LICENSE), without additional terms or conditions.
- You certify the [Developer Certificate of Origin 1.1](https://developercertificate.org/)
  for every commit in the contribution.
- You wrote the contribution or otherwise have the right and authority to
  submit it, including any authorization required by your employer.
- Your contribution does not knowingly contain confidential information,
  trade secrets, or third-party material that you lack permission to submit.
- You disclose third-party code and its license in the pull request. New
  dependencies and vendored code are outside the initial contribution scope.
- You preserve existing copyright, license, and attribution notices. For a new
  file, identify the actual copyright holder and include
  `SPDX-License-Identifier: Apache-2.0` using the comment syntax for its
  language. Do not identify NVIDIA as the copyright holder unless NVIDIA owns
  that copyright.
- Submission does not guarantee acceptance. NVIDIA maintainers may reject a
  contribution based on scope, quality, compatibility, security, legal, release,
  or maintenance concerns.

For example, a new Python file uses this header with the actual year and copyright holder:

```python
# SPDX-FileCopyrightText: Copyright (c) <year> <copyright holder>
# SPDX-License-Identifier: Apache-2.0
```

## Sign off every commit

Add a DCO sign-off with your real name and an email address that identifies you:

```text
Signed-off-by: Your Name <your.email@example.com>
```

Git can add the line when you create a commit:

```bash
git commit -s -m "Describe the change"
```

If you amend or rebase a pull request, keep a valid sign-off on every commit.

## Contribution scope

External pull requests may change only Python, C, C++, CUDA, Markdown, and reStructuredText files
under `source/libraries/`. CI evaluates the machine-readable policy in
[`tools/github/ci/path_filter.yml`](tools/github/ci/path_filter.yml).
[CONTRIBUTING_PATHS.md](CONTRIBUTING_PATHS.md) presents that policy for contributors and is
generated from the machine-readable policy.

The initial scope does not include manifests, build files, dependencies, workflows, generated files,
assets, or binaries. If you must change one of these files, open an Issue or Discussion for a
maintainer before you write the change.

NVIDIA maintainers make necessary changes to prohibited metadata, such as shared release metadata,
in a separate internal change. Do not include such files in an external pull request.

The external contribution path policy excludes shared development guides. If a guide update is
necessary for your change, describe the update in the pull request. A maintainer can apply it.
Module documentation under `source/libraries/` remains eligible under the path policy.

## Validate your change

See the [root README](README.md) for build commands. See [TESTING.md](TESTING.md) for test
selection. See the changed module documentation for applicable checks. Before you commit, run the
[formatting and lint checks](docs/isaacsim_libraries/development/policy.rst#run-formatting-and-lint-checks).
The detailed [coding standards](docs/isaacsim_libraries/development/coding-standards/index.rst)
cover C++, C, Python, and CMake.

Use the [testing guide](docs/isaacsim_libraries/development/testing.rst) for the checks
applicable to your change. The [source-build guide](docs/isaacsim_libraries/installation/source.rst)
explains how to prepare the build.

Record the commands and results in the pull request. If you cannot run an applicable test, give the
reason so that maintainers can identify the necessary test coverage.

## Pull request process

1. Before you implement a feature or public API change, get a public comment from an NVIDIA
   maintainer. This comment must explicitly confirm that the proposed scope is suitable for
   contribution. Prior approval is not necessary for a focused bug fix.
2. Create a topic branch from the public `develop` branch.
3. Keep the change within the external contribution path policy.
4. Add or update tests when you can write them in allowed source files. Complete the validation
   steps above.
5. Sign off every commit. Open the pull request against `develop`.
6. Respond to public review and continuous integration feedback. Push a new
   revision when a maintainer requests a change.

An NVIDIA employee must approve the use of NVIDIA-hosted test capacity. NVIDIA maintainers arrange
the internal integration of an eligible pull request. The exact pull request revision must pass the
necessary internal integration, security, and review gates before merge. A new commit makes the
previous result invalid. The new revision must pass validation again.

Other than the name and email necessary for your DCO sign-off, do not include credentials,
unnecessary personal or sensitive information, internal URLs, or private logs in a pull request,
commit, test output, or public discussion.
