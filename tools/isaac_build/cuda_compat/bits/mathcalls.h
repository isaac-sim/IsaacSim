// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// glibc includes this file once per scalar type. Do not add an include guard.
// CUDA 12.8 declares sinpi, cospi, rsqrt and their float variants without
// noexcept. Hide glibc 2.43's conflicting C23 declarations only while NVCC
// reads mathcalls.h, then restore the feature selection for other headers.
#if defined(__CUDACC__) && defined(__cplusplus) && defined(__x86_64__) && __CUDACC_VER_MAJOR__ == 12 &&                \
    __CUDACC_VER_MINOR__ == 8 && __GLIBC__ == 2 && __GLIBC_MINOR__ == 43
#    pragma push_macro("__GLIBC_USE_IEC_60559_FUNCS_EXT_C23")
#    undef __GLIBC_USE_IEC_60559_FUNCS_EXT_C23
#    define __GLIBC_USE_IEC_60559_FUNCS_EXT_C23 0
#    include_next <bits/mathcalls.h>
#    pragma pop_macro("__GLIBC_USE_IEC_60559_FUNCS_EXT_C23")
#else
#    include_next <bits/mathcalls.h>
#endif
