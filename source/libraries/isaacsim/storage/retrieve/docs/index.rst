..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

.. _isaacsim-storage-retrieve:

=========================
isaacsim.storage.retrieve
=========================

Use ``isaacsim.storage.retrieve.fetch`` to download a SimReady asset and return its local USD path.
Pin the dataset commit in the URI to retrieve the same source revision on each run. Pass a profile
such as ``Asset-Optimization@1.1.0`` to derive and validate a separate copy for that profile. The
original download remains unchanged. Omit the profile to download the asset without derivation.

Retrieval runs in a separate Python process, without Kit. The worker environment must contain
SimReady Retrieve and the tiers that supply the selected profile; the client does not install
packages. Without ``python_executable``, the worker uses the current Python interpreter and inherits
the caller's environment, so SimReady shares the Isaac Sim environment: both use USD Exchange 3.1.0
and USD Optimize 1.4.0. To isolate SimReady, install it into another environment and pass that
environment's interpreter as ``python_executable``. An explicit worker interpreter runs without the
caller's ``PYTHONPATH``, ``PYTHONHOME``, ``LD_LIBRARY_PATH``, ``DYLD_LIBRARY_PATH``,
``VIRTUAL_ENV``, and user site-packages.

Install SimReady
----------------

Install the ``retrieve`` extra into the Python 3.12 environment that runs Isaac Sim:

.. code-block:: bash

   pip install "isaacsim-storage[retrieve]"

The extra installs SimReady Retrieve, Package, and Validate with the Isaac and Newton foundation
tiers, which supply the optimization profile. It pins USD Exchange and USD Optimize to the releases
that ``isaacsim-asset`` uses, so SimReady and the asset tools can share one environment. On its own,
the extra downloads about 200 MB; in an environment that already has ``isaacsim-asset``, it adds
about 90 MB and upgrades ``usd-validation-nvidia`` to 1.23.0 or newer. SimReady uses the
``physx-usd-schemas`` 25.11.1 release that Isaac Sim also uses.

SimReady's ingestion runtime ships only for Linux x86-64 and Windows x64, so on other platforms the
extra installs nothing and ``fetch`` reports that SimReady Retrieve is not installed. SimReady
Retrieve requires ``boto3`` older than 1.40.62, which limits ``botocore``, ``aiobotocore``, and
``aioboto3`` to releases compatible with that bound; packages in the same environment that require a
newer AWS SDK conflict with the extra. Do not install SimReady's ``[usd]`` or ``[deps]`` extras: they
can install a second OpenUSD distribution alongside USD Exchange.

Run retrieval
-------------

The following program accepts an asset URI, applies the optimization profile, and prints
``Asset saved to:`` followed by the resulting USD path. ``--python`` optionally selects a separate
worker interpreter. Without ``--uri``, it prints usage help:

.. literalinclude:: snippets/retrieve_asset.py
   :language: python
   :start-after: # [start-retrieve]
   :end-before: # [end-retrieve]

To download and optimize a pinned cardboard box asset, run:

.. code-block:: bash

   python retrieve_asset.py \
       --uri hf://nvidia/simready-assets/box_cardboard_a01@7879e0e50423290300ac20ecd6e727325f680b60

The returned file can be opened in a standalone viewer or referenced by a scene. Retrieval does not
open or replace a stage. Use ``derive_cache_path`` to select a cache for derived results and
``timeout`` to limit the worker's run time. Cancelling the awaiting task, reaching the timeout, or
finishing the request stops the worker. On Linux and macOS, it also stops the processes the worker
started that remain in its process group, giving them up to five seconds to exit before they are
killed. On Windows, it stops the worker's process tree while the worker runs; processes that outlive
a finished worker are not stopped. The worker also exits once the calling process, and any process
it forked without starting a new program after starting the request (for example, a
``multiprocessing`` fork worker), has exited; a caller killed this way leaves its temporary request
files behind. Hugging Face authentication uses the worker's inherited ``HF_TOKEN`` or cached login.

.. toctree::
    :maxdepth: 1

    api_python
