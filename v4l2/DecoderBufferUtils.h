// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

#ifndef ANDROID_V4L2_CODEC2_V4L2_DECODER_BUFFER_UTILS_H
#define ANDROID_V4L2_CODEC2_V4L2_DECODER_BUFFER_UTILS_H

#include <stddef.h>
#include <stdint.h>

namespace android::decoder {

// Both signed ui::Size hints and unsigned V4L2 replies must fit an Android Rect.
constexpr bool validDimensions(int64_t width, int64_t height) {
    return width > 0 && height > 0 && width <= INT32_MAX && height <= INT32_MAX;
}

// V4L2 bytesused includes data_offset. Check before adding the two values.
constexpr bool rangeFits(size_t offset, size_t size, size_t capacity) {
    return offset <= capacity && size <= capacity - offset;
}

}  // namespace android::decoder

#endif  // ANDROID_V4L2_CODEC2_V4L2_DECODER_BUFFER_UTILS_H
