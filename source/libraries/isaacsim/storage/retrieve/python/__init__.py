# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Retrieve assets and derive profile-specific copies in a standalone worker."""

from .impl.client import fetch

__all__ = ["fetch"]
