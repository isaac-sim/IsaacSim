# Contributing to Isaac Sim 6.x

Isaac Sim 6.x accepts a limited set of external code and documentation
contributions under the terms and scope below.

Use [GitHub Discussions](https://github.com/isaac-sim/IsaacSim/discussions) for
questions and feature proposals. Use GitHub Issues only for work with an agreed,
executable scope. Do not report security vulnerabilities through GitHub; follow
[SECURITY.md](SECURITY.md) instead.

## Choose the target branch

Create your topic branch from `release/6.3` and select it as the PR's **base**
branch in `isaac-sim/IsaacSim`. After cloning your fork:

```bash
git remote add upstream https://github.com/isaac-sim/IsaacSim.git
git fetch upstream release/6.3
git switch -c fix/my-change upstream/release/6.3
```

Skip `git remote add` if `upstream` is already configured. If a maintainer directs
you to another 6.x branch, follow its guidelines and use it for your checkout,
PR base, and Git comparison commands.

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

For example, a new Python file uses this header with the actual year and
copyright holder:

```python
# SPDX-FileCopyrightText: Copyright (c) <year> <copyright holder>
# SPDX-License-Identifier: Apache-2.0
```

## Sign off every commit

Add a DCO sign-off using your real name and an email address that identifies
you:

```text
Signed-off-by: Your Name <your.email@example.com>
```

Git can add the line when you create a commit:

```bash
git commit -s -m "Describe the change"
```

If you amend or rebase a pull request, retain a valid sign-off on every commit.

## Contribution scope

Changes must follow the [external contribution path policy](CONTRIBUTING_PATHS.md);
PRs outside that policy will be closed. If your change needs prohibited files,
discuss it with a maintainer before implementation. Maintainers handle required
metadata or build changes separately.

## AI-generated and AI-assisted contributions

AI assistance is allowed. You must review and understand
all submitted code, tests, and documentation, validate correctness and security,
and have the right to submit the material. The same contribution terms, testing,
and review requirements apply, including DCO certification.

## Coding conventions

Follow the [coding style guidelines](docs/overview/guidelines.rst) and existing
code conventions. From the repository root, run:

```bash
./format_code.sh
./format_code.sh --verify
git diff --check
```

On Windows, use `.\format_code.bat` with the same arguments. The formatter edits
C/C++ and Python files; `--verify` checks without editing. Review the diff and
avoid unrelated formatting changes. No `pre-commit` configuration is provided.
For committed changes, run `git diff --check upstream/release/6.3...HEAD` too.

## Validate your change

For code changes, [build](README.md#2-build) and run the affected tests on **at
least one supported platform**; both Windows and Linux are recommended. See
[TESTING.md](TESTING.md) for commands and test authoring. Add regression tests
for behavior changes, or explain why they cannot be included. Broader tests
and related examples are recommended where relevant. For UI changes, include
manual reproduction steps and the observed result.

For documentation-only changes, review content, links, and rendering; runtime
tests can be marked not applicable. Record results and reasons for skipped
checks or platforms in the [PR template](.github/PULL_REQUEST_TEMPLATE.md#local-validation).
Maintainers assess missing coverage before merge. Rerun affected checks after
updating the PR.

## Pull request process

External contributions must target the repository's current default branch.
Contributions targeting other branches are not currently accepted unless
requested by an NVIDIA maintainer. You can find the current default branch on
the [repository home page](https://github.com/isaac-sim/IsaacSim).

`develop` tracks the next major release, currently 7.0. Versioned branches such
as `release/6.3` track their respective release lines.

1. Before implementing a feature or public API change, obtain a public comment
   from an NVIDIA maintainer explicitly confirming that the proposed scope is
   suitable for contribution. A focused bug fix may proceed without prior
   approval.
2. Create a topic branch from the repository's current default branch.
3. Keep the change within the external contribution path policy.
4. Add or update tests when they can be expressed in allowed source files, and
   complete the validation steps above.
5. Sign off every commit and open the pull request against that same branch.
   Fill in the automatically populated [PR template](.github/PULL_REQUEST_TEMPLATE.md),
   or copy it into the description if your PR creation tool does not populate it.
6. Respond to public review and continuous integration feedback. Push a new
   revision when a maintainer requests a change.

An NVIDIA employee must approve the use of NVIDIA-hosted test capacity. NVIDIA
maintainers arrange the internal integration of an eligible pull request. The
exact pull request revision must pass the required internal integration,
security, and review gates before merge. Pushing a new commit invalidates the
result, and the new revision must be validated again.

Other than the name and email required for your DCO sign-off, do not include
credentials, unnecessary personal or sensitive information, internal URLs, or
private logs in a pull request, commit, test output, or public discussion.
