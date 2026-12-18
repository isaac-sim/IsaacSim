# SPDX-FileCopyrightText: Copyright (c) 2021-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for the ML archive pip package imports."""

import ctypes
import sys
import unittest
from pathlib import Path

import omni.kit.app
import omni.kit.test


class TestPipArchive(omni.kit.test.AsyncTestCase):
    """Test case for verifying ML archive pip package imports."""

    async def test_import_all(self) -> None:
        """Verify that all ML archive pip dependencies can be imported successfully."""
        import filelock
        import fsspec
        import mpmath
        import networkx
        import sympy
        import torch
        import torchaudio
        import torchvision

        self.assertIsNotNone(torch)
        self.assertIsNotNone(torchvision)
        self.assertIsNotNone(torchaudio)
        self.assertIsNotNone(filelock)
        self.assertIsNotNone(fsspec)
        self.assertIsNotNone(mpmath)
        self.assertIsNotNone(networkx)
        self.assertIsNotNone(sympy)

    @unittest.skipUnless(sys.platform == "win32", "Windows Torch prebundle")
    async def test_torch_cudnn_convolution_without_zlibwapi(self) -> None:
        """Exercise the bundled cuDNN after removing the separate zlib DLL."""
        module_handle = ctypes.WinDLL("kernel32.dll").GetModuleHandleW
        module_handle.argtypes = (ctypes.c_wchar_p,)
        module_handle.restype = ctypes.c_void_p
        self.assertFalse(module_handle("zlibwapi.dll"), "A zlibwapi.dll is already loaded")

        import torch

        manager = omni.kit.app.get_app().get_extension_manager()
        extension_path = Path(manager.get_extension_path_by_module("omni.isaac.ml_archive"))
        bundled_torch = extension_path / "pip_prebundle" / "torch"
        self.assertEqual(Path(torch.__file__).resolve(), (bundled_torch / "__init__.py").resolve())
        self.assertFalse((bundled_torch / "lib" / "zlibwapi.dll").exists())
        self.assertTrue(torch.cuda.is_available(), "CUDA is required to exercise cuDNN")
        self.assertTrue(torch.backends.cudnn.is_available(), "The bundled cuDNN is unavailable")

        image = torch.linspace(0, 1, 2 * 3 * 16 * 16).reshape(2, 3, 16, 16)
        weights = torch.linspace(-1, 1, 4 * 3 * 3 * 3).reshape(4, 3, 3, 3)
        actual = torch.ops.aten.cudnn_convolution.default(
            image.to("cuda:0"), weights.to("cuda:0"), [1, 1], [1, 1], [1, 1], 1, False, True, False
        )
        expected = torch.nn.functional.conv2d(image, weights, padding=1)
        torch.testing.assert_close(actual.cpu(), expected, atol=1e-4, rtol=1e-4)

        self.assertFalse(module_handle("zlibwapi.dll"), "Torch must run without a loaded zlibwapi.dll")

    @unittest.skipUnless(sys.platform == "win32", "Windows torchvision native image extension")
    async def test_torchvision_image_uses_host_python(self) -> None:
        """Exercise the image extension after removing the bundled interpreter DLL."""
        import torch
        import torchvision

        self.assertFalse(Path(torchvision.__file__).with_name("python312.dll").exists())
        image = torch.zeros((3, 2, 2), dtype=torch.uint8)
        self.assertTrue(torch.equal(torchvision.io.decode_png(torchvision.io.encode_png(image)), image))
