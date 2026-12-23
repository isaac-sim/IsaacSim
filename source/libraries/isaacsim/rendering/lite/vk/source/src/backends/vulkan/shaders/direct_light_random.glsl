// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

uint directHash(uint x) {
    x^=x>>16; x*=0x7feb352du; x^=x>>15; x*=0x846ca68bu; return x^(x>>16);
}
float directRandom(inout uint state) {
    state+=0x9e3779b9u;
    return float(directHash(state)>>8)*(1.0/16777216.0);
}
