// SPDX-License-Identifier: BSD-3-Clause

#include <v4l2_codec2/components/DecodeInterface.h>

#include <memory>
#include <vector>

#include <gtest/gtest.h>

namespace android {
namespace {

TEST(Vp9DecodeInterfaceTest, ContainerColorAspectsAndSizeFallback) {
    SupportedCapabilities caps{};
    caps.codec = VideoCodec::VP9;
    caps.supportedProfiles.push_back(
            {C2Config::PROFILE_VP9_0, ui::Size(16, 16), ui::Size(3840, 2160)});
    caps.supportedLevels = {C2Config::LEVEL_VP9_5};
    DecodeInterface intf("c2.v4l2.vp9.decoder", std::make_shared<C2ReflectorHelper>(), caps);
    ASSERT_EQ(C2_OK, intf.status());

    auto check = [&intf](const std::vector<C2Param*>& params,
                         const C2ColorAspectsStruct& expected) {
        std::vector<std::unique_ptr<C2SettingResult>> failures;
        ASSERT_EQ(C2_OK, intf.config(params, C2_MAY_BLOCK, &failures));
        ASSERT_TRUE(failures.empty());
        std::shared_ptr<C2StreamColorAspectsInfo::output> color;
        ASSERT_EQ(C2_OK, intf.queryColorAspects(&color));
        ASSERT_NE(nullptr, color);
        EXPECT_EQ(expected.range, color->range);
        EXPECT_EQ(expected.primaries, color->primaries);
        EXPECT_EQ(expected.transfer, color->transfer);
        EXPECT_EQ(expected.matrix, color->matrix);
    };

    // Choose tags that differ from the SD fallback in every field.
    C2StreamPictureSizeInfo::output sd(0u, 640, 480);
    C2StreamColorAspectsTuning::output tags(0u, C2Color::RANGE_FULL, C2Color::PRIMARIES_BT709,
                                            C2Color::TRANSFER_SRGB, C2Color::MATRIX_BT709);
    check({&sd, &tags}, {C2Color::RANGE_FULL, C2Color::PRIMARIES_BT709, C2Color::TRANSFER_SRGB,
                         C2Color::MATRIX_BT709});
    tags.range = C2Color::RANGE_LIMITED;
    check({&tags}, {C2Color::RANGE_LIMITED, C2Color::PRIMARIES_BT709, C2Color::TRANSFER_SRGB,
                    C2Color::MATRIX_BT709});

    C2StreamColorAspectsTuning::output defaults(0u);
    defaults.range = C2Color::RANGE_FULL;
    check({&defaults}, {C2Color::RANGE_FULL, C2Color::PRIMARIES_BT601_525, C2Color::TRANSFER_170M,
                        C2Color::MATRIX_BT601});
    defaults.range = C2Color::RANGE_UNSPECIFIED;
    check({&defaults}, {C2Color::RANGE_LIMITED, C2Color::PRIMARIES_BT601_525,
                        C2Color::TRANSFER_170M, C2Color::MATRIX_BT601});
    C2StreamPictureSizeInfo::output hd(0u, 1280, 720);
    check({&hd}, {C2Color::RANGE_LIMITED, C2Color::PRIMARIES_BT709, C2Color::TRANSFER_170M,
                  C2Color::MATRIX_BT709});
}

}  // namespace
}  // namespace android
