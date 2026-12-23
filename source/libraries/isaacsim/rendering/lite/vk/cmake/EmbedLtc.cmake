# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

cmake_minimum_required(VERSION 3.26...4.3)

# Embeds the unmodified LTC tables, so installed renderers need no data path. Run with -DINPUT=<tables> -DOUTPUT=<header>.

file(WRITE "${OUTPUT}" "// Pinned LTC lookup data; see docs/licenses/LTC.txt.\n")
foreach(index 1 2)
  file(READ "${INPUT}/ltc_${index}.dds" data HEX)
  string(REGEX REPLACE "(..)" "0x\\1," data "${data}")
  file(APPEND "${OUTPUT}" "static constexpr unsigned char ltc_${index}[] = {${data}};\n")
endforeach()
