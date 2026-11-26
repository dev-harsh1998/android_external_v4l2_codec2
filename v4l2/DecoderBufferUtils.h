// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

#ifndef ANDROID_V4L2_CODEC2_V4L2_DECODER_BUFFER_UTILS_H
#define ANDROID_V4L2_CODEC2_V4L2_DECODER_BUFFER_UTILS_H

#include <stdint.h>

namespace android::decoder {

// Both signed ui::Size hints and unsigned V4L2 replies must fit an Android Rect.
constexpr bool validDimensions(int64_t width, int64_t height) {
    return width > 0 && height > 0 && width <= INT32_MAX && height <= INT32_MAX;
}

}  // namespace android::decoder

#endif  // ANDROID_V4L2_CODEC2_V4L2_DECODER_BUFFER_UTILS_H
