#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail

case "$target_platform" in
    linux-64) configure_target=linux-x86_64 ;;
    linux-aarch64) configure_target=linux-aarch64 ;;
    *) printf 'Unsupported target %s\n' "$target_platform" >&2; exit 1 ;;
esac

perl Configure "$configure_target" --prefix="$PREFIX" --openssldir="$PREFIX/ssl" \
    --libdir=lib shared threads enable-ktls enable-legacy no-fips no-module no-zlib
make -s -j"${CPU_COUNT:-8}"
if [ "$target_platform" = "$build_platform" ]; then
    make -s test HARNESS_JOBS="${CPU_COUNT:-8}" TESTS='test_sslapi test_quicapi test_sslextension test_ssl_new test_dtls test_x509'
fi
make -s install_sw install_ssldirs
rm "$PREFIX/lib/libssl.a" "$PREFIX/lib/libcrypto.a"
