// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

#include "../DecoderBufferUtils.h"

#include <gtest/gtest.h>

namespace android::decoder {

TEST(DecoderBufferUtils, RequirePositiveRepresentableDimensions) {
    EXPECT_TRUE(validDimensions(1920, 1080));
    EXPECT_TRUE(validDimensions(3840, 2176));
    EXPECT_FALSE(validDimensions(-1, -1));
    EXPECT_FALSE(validDimensions(-1, 480));
    EXPECT_FALSE(validDimensions(640, 0));
    EXPECT_FALSE(validDimensions(0, 1080));
    EXPECT_FALSE(validDimensions(UINT32_MAX, 1080));
    EXPECT_FALSE(validDimensions(1920, UINT32_MAX));
}

TEST(DecoderBufferUtils, CountOffsetsAndPrefixesWithoutOverflow) {
    EXPECT_TRUE(rangeFits(0, 4096, 4096));
    EXPECT_TRUE(rangeFits(1024, 3072, 4096));
    EXPECT_FALSE(rangeFits(1024, 3073, 4096));
    EXPECT_FALSE(rangeFits(4097, 0, 4096));
    EXPECT_FALSE(rangeFits(SIZE_MAX, 1, SIZE_MAX));
    EXPECT_FALSE(rangeFits(1, SIZE_MAX, SIZE_MAX));
    EXPECT_TRUE(rangeFits(SIZE_MAX - 1, 1, SIZE_MAX));
}

TEST(DecoderBufferUtils, DistinguishValidClientSubrangeFromPlaneOverflow) {
    constexpr size_t kPlane = 7077888;
    constexpr size_t kCapacity = 16 * 1024 * 1024;
    EXPECT_TRUE(rangeFits(kPlane, 1024, kCapacity));
    EXPECT_FALSE(rangeFits(kPlane, 1024, kPlane));
    EXPECT_TRUE(rangeFits(0, 1024, kPlane));
    EXPECT_FALSE(rangeFits(kPlane, kCapacity, kCapacity));
}

}  // namespace android::decoder
