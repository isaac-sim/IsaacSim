# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Execute migrated scene examples with a live native context."""

import doctest
import inspect
import textwrap
import unittest

from isaacsim.client.prims import Xform
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.robot_motion.motion_generation import ObstacleStrategy
from isaacsim.robot_motion.motion_generation.impl.utils.scene_validation import find_all_invalid_ancestors


class TestDocumentedSceneExamples(unittest.TestCase):
    """Keep documentation aligned with context ownership and prim creation APIs."""

    def test_sphere_configuration_examples(self) -> None:
        """Both examples author their sphere before querying or overriding its configuration."""
        for method in (ObstacleStrategy.set_configuration_overrides, ObstacleStrategy.get_obstacle_configuration):
            with self.subTest(method=method.__name__):
                context = make_usd_context(Backend.OPENUSD)
                context.create()
                try:
                    test = doctest.DocTestParser().get_doctest(
                        inspect.getdoc(method), {"context": context}, method.__name__, inspect.getfile(method), 0
                    )
                    result = doctest.DocTestRunner().run(test)
                    self.assertGreater(result.attempted, 0)
                    self.assertEqual(result.failed, 0)
                finally:
                    context.close()

    def test_ancestor_validation_example(self) -> None:
        """The published validation snippet supplies the required stage context."""
        context = make_usd_context(Backend.OPENUSD)
        context.create()
        try:
            Xform.define(context, "/World/Parent/Child")
            example = textwrap.dedent(inspect.getdoc(find_all_invalid_ancestors).split(".. code-block:: python", 1)[1])
            namespace = {"context": context}
            exec(compile(example, inspect.getfile(find_all_invalid_ancestors), "exec"), namespace)
            self.assertEqual(namespace["invalid"], [])
        finally:
            context.close()
