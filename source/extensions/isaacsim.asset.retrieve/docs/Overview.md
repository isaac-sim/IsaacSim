# Isaac Sim Asset Retrieval

This extension provides `isaacsim.asset.retrieve.fetch`, an asynchronous API for downloading assets
from SimReady Central and optionally deriving optimized copies. The Full application includes it
on Linux x86-64 and Windows x86-64. In Isaac Sim 6.3, the bundled USD Ingest version requires x86-64.
Windows on Arm is unsupported in this release.

On Linux Arm64, download the published asset package directly from SimReady Central
and open it in Isaac Sim. The Static Warehouse Assets tutorial covers manual download and
includes a Script Editor example for x86-64.

The call starts a headless Kit worker using this extension's `data/worker.kit` experience, waits without
blocking the interactive application, and returns the local USD path. Cancellation and timeouts stop the worker.
Hugging Face authentication uses the inherited `HF_TOKEN` environment variable or the user's cached login.
The original downloaded package remains unchanged when a profile is requested.

## Runtime isolation

This extension stages pinned public SimReady releases at build time through
`deps/pip_simready_retrieve.toml`. It performs no runtime pip installation. Its dependencies must be
cached with the application; the worker does not download extensions on demand.

The worker experience declares the native dependencies and enables worker mode. Only that process
adds this extension's `pip_prebundle` to its Python path. The interactive app loads the async client
without importing the bundled SimReady packages. Both parts ship in `isaacsim.asset.retrieve`.

SimReady initialization resets its process's validation registries, and background validation can
notify registry listeners. Keeping that work in a separate process preserves the interactive app's
Asset Validator UI, sensor validators, and existing SimReady tier versions. No compatibility patches
are applied to upstream profile classes or UI models.

The prebundle uses public SimReady 2026.10.0 and USD Ingest 0.2.7 releases. Retrieve includes the
`simready.derive` implementation used for profile conversion. Dependency installation remains disabled
because Retrieve still declares Derive as a separate distribution in its metadata.
