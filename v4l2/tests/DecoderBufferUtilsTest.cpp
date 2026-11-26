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

}  // namespace android::decoder
