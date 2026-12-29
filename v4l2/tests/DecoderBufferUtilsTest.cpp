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

TEST(DecoderBufferUtils, RecoverPictureWhenCaptureFormatResetsCrop) {
    const v4l2_rect picture = {0, 0, 1920, 1080};
    const v4l2_rect storage = {0, 0, 1920, 1088};
    EXPECT_EQ(1080u, selectCrop(1920, 1088, picture, storage, 0, 0).height);
    EXPECT_EQ(1088u, selectCrop(1920, 1088, storage, storage, 0, 0).height);
    EXPECT_EQ(1088u, selectCrop(1920, 1088, std::nullopt, storage, 0, 0).height);
    EXPECT_EQ(1080u, selectCrop(1920, 1088, picture, std::nullopt, 0, 0).height);
}

TEST(DecoderBufferUtils, RequireEvidenceOfResetInsidePaddedStorage) {
    const v4l2_rect picture = {0, 0, 640, 360};
    const v4l2_rect coded = {0, 0, 640, 368};
    EXPECT_EQ(360u, selectCrop(640, 384, picture, coded, 640, 368).height);
    EXPECT_EQ(368u, selectCrop(640, 384, picture, coded, 0, 0).height);
    EXPECT_EQ(368u, selectCrop(640, 384, picture, coded, 640, 384).height);
    EXPECT_EQ(360u, selectCrop(640, 384, coded, picture, 640, 368).height);
}

TEST(DecoderBufferUtils, PreferSpecificPostFormatCropAndKeepOrigin) {
    const v4l2_rect picture = {8, 4, 1904, 1080};
    const v4l2_rect full = {0, 0, 1920, 1088};
    const auto chosen = selectCrop(1920, 1088, picture, full, 0, 0);
    EXPECT_EQ(8, chosen.left);
    EXPECT_EQ(4, chosen.top);
    EXPECT_EQ(1904u, chosen.width);
    EXPECT_EQ(1080u, chosen.height);
    EXPECT_EQ(8, selectCrop(1920, 1088, full, picture, 1904, 1080).left);
    const v4l2_rect uhd = {0, 0, 3840, 2160};
    EXPECT_EQ(2160u, selectCrop(3840, 2176, full, uhd, 0, 0).height);
}

TEST(DecoderBufferUtils, IgnoreBadSelectionsAndUseNegotiatedFallback) {
    constexpr auto invalid = static_cast<CropExtent>(UINT32_MAX);
    for (const v4l2_rect crop : {v4l2_rect{-1, 0, 640, 360}, {0, -2, 640, 360},
                                 {0, 0, 0, 360}, {0, 0, 640, 0}, {2, 0, 640, 360},
                                 {0, 0, invalid, 360}, {0, INT32_MAX, 640, invalid}}) {
        EXPECT_FALSE(cropFits(crop, 640, 384));
        const auto chosen = selectCrop(640, 384, crop, crop, 0, 0);
        EXPECT_EQ(0, chosen.left);
        EXPECT_EQ(0, chosen.top);
        EXPECT_EQ(640u, chosen.width);
        EXPECT_EQ(384u, chosen.height);
    }
}

}  // namespace android::decoder
