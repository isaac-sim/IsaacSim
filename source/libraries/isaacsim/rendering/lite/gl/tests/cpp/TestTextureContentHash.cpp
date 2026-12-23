// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <doctest/doctest.h>
#include <murmurhash3/MurmurHash3.h>

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <vector>

namespace
{

using HashFunction = void (*)(const void*, size_t, uint64_t, HashState&);
static_assert(std::is_same_v<decltype(&MurmurHash3_x64_128), HashFunction>);

struct HashVector
{
    size_t size;
    uint64_t first;
    uint64_t second;
};

// Digests from the original renderer implementations for bytes `(index * 131 + 17) & 255`, with seed zero.
constexpr HashVector g_kVectors[] = {
    { 0, 0x0000000000000000ULL, 0x0000000000000000ULL },
    { 1, 0x32cf4c3151706afaULL, 0x845641b200d31edeULL },
    { 2, 0x94b2f90d817e393aULL, 0xf1b52a285a9d1994ULL },
    { 3, 0x9ed3fe3af12196f8ULL, 0xd925e894964f478fULL },
    { 4, 0x5a818b457d958721ULL, 0xadb7a01f174362ecULL },
    { 5, 0x2edf06afb7a04a56ULL, 0xeb489d9879a31717ULL },
    { 6, 0x31189b4c84371a32ULL, 0xf7cd9391a27e59c9ULL },
    { 7, 0xec0a4333b1152c95ULL, 0x316b8bf06b001b60ULL },
    { 8, 0xa32727f51de86e41ULL, 0xfbce06a9e7e6074aULL },
    { 9, 0x32484304ba4fcec7ULL, 0x832086795e887b3bULL },
    { 10, 0x79570a98cfad2d7dULL, 0xb80e2d3fcee1e05bULL },
    { 11, 0xddcd99f5c5b1e5cfULL, 0x90edb82bdcf113c5ULL },
    { 12, 0x9f99283c66471b77ULL, 0xdda13bda20d41b1fULL },
    { 13, 0x9002dac9f3a13bcaULL, 0x88b11f8aecb1c40eULL },
    { 14, 0x7ef5f3fe2e59e61dULL, 0x516f975fde38947bULL },
    { 15, 0xffbf8d773cfd14a4ULL, 0x6f883f2d2adb1675ULL },
    { 16, 0x025c538a2368ec2aULL, 0x19b67f7f1f6147e7ULL },
    { 17, 0xfad4db7e41a7451eULL, 0x82d69d6f86e4f6a6ULL },
    { 18, 0xb68e6446b50d36f8ULL, 0x7ea81b52895537eaULL },
    { 19, 0xaae75246e7c2073bULL, 0xa92d6ef67bf44ef5ULL },
    { 20, 0x682da003e465f93eULL, 0xbb83cfdd055b67e9ULL },
    { 21, 0xb7dcfc0b3c6a4c86ULL, 0x33faa35428303971ULL },
    { 22, 0xef7d9885b2659cd4ULL, 0x398a2d6fdf083be2ULL },
    { 23, 0x35de5efb4ee30f7bULL, 0x998ae00a70c67a00ULL },
    { 24, 0x9804fa90cfef2c4dULL, 0x819eb4e8f3a78766ULL },
    { 25, 0x151398e11883cf54ULL, 0x1b7ac5acfdc7c7ffULL },
    { 26, 0xd11d4a51d071d88fULL, 0xe40e1ae528a4a322ULL },
    { 27, 0x38bb90a729c434c4ULL, 0x8cc65afb08f7eb50ULL },
    { 28, 0x36b7e6683545542aULL, 0x82ff5a14e3b91a3dULL },
    { 29, 0xea152c9211126cbfULL, 0x1cf053932e322590ULL },
    { 30, 0x979a0ef3fb7edfdfULL, 0xe05a73f909e48c82ULL },
    { 31, 0xf1837036de766f13ULL, 0x3c607bd8cc2151f8ULL },
    { 4096, 0xe687f658ab2e9175ULL, 0xb414665cdbc88a32ULL },
    { 65536, 0xb179486e7a31e477ULL, 0xfd0f4c1de85b33d0ULL },
    { 1048591, 0x5448151a07aef6d3ULL, 0xd116f8d3324bebcfULL },
    { 8388611, 0x0897be000a0f31ecULL, 0x4ff04b946a04b59eULL },
};

} // namespace

TEST_CASE("Pixi MurmurHash3 preserves renderer texture digests for unaligned and large inputs")
{
    constexpr size_t largestInput = 8388611;
    std::vector<uint8_t> storage(largestInput + 31);
    for (size_t offset = 0; offset < 32; ++offset)
    {
        for (size_t index = 0; index < largestInput; ++index)
        {
            storage[offset + index] = static_cast<uint8_t>(index * 131 + 17);
        }
        for (const auto& vector : g_kVectors)
        {
            INFO("size=" << vector.size << ", offset=" << offset);
            HashState hash{};
            MurmurHash3_x64_128(storage.data() + offset, vector.size, 0, hash);
            CHECK(hash.h1 == vector.first);
            CHECK(hash.h2 == vector.second);
        }
    }
}
