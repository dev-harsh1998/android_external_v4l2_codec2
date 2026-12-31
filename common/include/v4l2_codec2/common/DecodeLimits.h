// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

#ifndef ANDROID_V4L2_CODEC2_COMMON_DECODE_LIMITS_H
#define ANDROID_V4L2_CODEC2_COMMON_DECODE_LIMITS_H

#include <cutils/properties.h>
#include <string.h>
#include <v4l2_codec2/common/Common.h>

namespace android::decoder {

constexpr int32_t kMaxWidth = 7680;
constexpr int32_t kMaxHeight = 4320;

static inline bool isNabu() {
    static const bool nabu = [] {
        char device[PROPERTY_VALUE_MAX];
        return property_get("ro.product.vendor.device", device, "") && !strcmp(device, "nabu");
    }();
    return nabu;
}

constexpr bool supportsLargePictures(std::optional<VideoCodec> codec, C2Config::profile_t profile) {
    return (codec == VideoCodec::H264 && profile == C2Config::PROFILE_AVC_HIGH) ||
           (codec == VideoCodec::HEVC && profile == C2Config::PROFILE_HEVC_MAIN) ||
           (codec == VideoCodec::VP9 && profile == C2Config::PROFILE_VP9_0);
}

static inline bool isLarge(const ui::Size& size) {
    return size.width > 4096 || size.height > 4096;
}

// Preserve the dynamic-resolution memory guard (b/157113946). On Iris1 the
// HFI OUTPUT2 stride limit is 8192 bytes, so only NV12 can exceed 4096 pixels.
constexpr bool outputFits(int32_t width, int32_t height, std::optional<VideoCodec> codec,
                          bool linear8Bit, bool nabu) {
    if (width <= 0 || height <= 0) return false;
    if (!nabu) return int64_t(width) * height <= 4096 * 4096;
    if (width <= 4096 && height <= 4096) return true;
    return linear8Bit && width <= kMaxWidth && height <= kMaxHeight &&
           (codec == VideoCodec::H264 || codec == VideoCodec::HEVC || codec == VideoCodec::VP9);
}

static inline bool outputFits(const ui::Size& size, std::optional<VideoCodec> codec, bool linear8Bit) {
    return outputFits(size.width, size.height, codec, linear8Bit, isNabu());
}

// AVC level 6.x allows 696320 DPB macroblocks. Above this threshold at most
// eight pictures fit. It is also above half of HEVC level 6.x MaxLumaPs
// (35651584), where HEVC permits at most eight DPB pictures (Annex A).
constexpr uint32_t reorderDelay(uint32_t width, uint32_t height) {
    return uint64_t(width) * height > 696320u * 256u / 8u ? 8u : 16u;
}

// Bound the combined CAPTURE and split DPB picture area to the largest
// tested Nabu configuration: 17 linear slots plus 11 VP9 reference buffers.
// This is a picture budget; firmware scratch and metadata are additional.
constexpr bool poolFits(uint32_t width, uint32_t height, size_t capture, size_t dpb) {
    if (!width || !height || width > kMaxWidth || height > kMaxHeight) return false;
    constexpr uint64_t kPixels = uint64_t(kMaxWidth) * kMaxHeight * (17 + 11);
    const uint64_t maxPictures = kPixels / (width * height);
    return capture && capture <= maxPictures && dpb && dpb <= maxPictures - capture;
}

}  // namespace android::decoder

#endif  // ANDROID_V4L2_CODEC2_COMMON_DECODE_LIMITS_H
