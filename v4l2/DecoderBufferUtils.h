// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

#ifndef ANDROID_V4L2_CODEC2_V4L2_DECODER_BUFFER_UTILS_H
#define ANDROID_V4L2_CODEC2_V4L2_DECODER_BUFFER_UTILS_H

#include <stddef.h>
#include <stdint.h>
#include <time.h>
#include <linux/videodev2.h>

#include <optional>

namespace android::decoder {

// Both signed ui::Size hints and unsigned V4L2 replies must fit an Android Rect.
constexpr bool validDimensions(int64_t width, int64_t height) {
    return width > 0 && height > 0 && width <= INT32_MAX && height <= INT32_MAX;
}

// V4L2 bytesused includes data_offset. Check before adding the two values.
constexpr bool rangeFits(size_t offset, size_t size, size_t capacity) {
    return offset <= capacity && size <= capacity - offset;
}

inline bool cropFits(const v4l2_rect& r, uint32_t width, uint32_t height) {
    return r.left >= 0 && r.top >= 0 && validDimensions(r.width, r.height) &&
           rangeFits(r.left, r.width, width) && rangeFits(r.top, r.height, height);
}

// Older Linux host sysroots use signed extents; Android uses unsigned ones.
using CropExtent = decltype(v4l2_rect::width);

// On source change Iris may replace the firmware crop with the coded OUTPUT
// size. That size can itself be smaller than the aligned CAPTURE allocation.
inline v4l2_rect selectCrop(CropExtent width, CropExtent height,
                            const std::optional<v4l2_rect>& before,
                            const std::optional<v4l2_rect>& after,
                            CropExtent sourceWidth, CropExtent sourceHeight) {
    const v4l2_rect full = {0, 0, width, height};
    const bool haveBefore = before && cropFits(*before, width, height);
    if (!after || !cropFits(*after, width, height)) {
        return haveBefore ? *before : full;
    }
    if (haveBefore && after->left == 0 && after->top == 0 &&
        ((after->width == width && after->height == height) ||
         (after->width == sourceWidth && after->height == sourceHeight)) &&
        cropFits(*before, after->width, after->height)) {
        return *before;
    }
    return *after;
}

}  // namespace android::decoder

#endif  // ANDROID_V4L2_CODEC2_V4L2_DECODER_BUFFER_UTILS_H
