// Copyright 2020 The Chromium Authors. All rights reserved.
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

//#define LOG_NDEBUG 0
#define ATRACE_TAG ATRACE_TAG_VIDEO
#define LOG_TAG "V4L2Decoder"

#include <v4l2_codec2/v4l2/V4L2Decoder.h>

#include <errno.h>
#include <fcntl.h>
#include <linux/dma-buf.h>
#include <stdint.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <vector>

#ifndef DMA_HEAP_IOC_MAGIC
#define DMA_HEAP_IOC_MAGIC 'H'
struct dma_heap_allocation_data {
    uint64_t len;
    uint32_t fd;
    uint32_t fd_flags;
    uint64_t heap_flags;
};
#define DMA_HEAP_IOCTL_ALLOC _IOWR(DMA_HEAP_IOC_MAGIC, 0x0, struct dma_heap_allocation_data)
#endif

#include <base/bind.h>
#include <base/files/scoped_file.h>
#include <base/memory/ptr_util.h>
#include <base/posix/eintr_wrapper.h>
#include <log/log.h>
#include <utils/Trace.h>

#include <v4l2_codec2/common/Common.h>
#include <v4l2_codec2/common/DecodeLimits.h>
#include <v4l2_codec2/common/Fourcc.h>
#include <v4l2_codec2/common/H264NalParser.h>
#include <v4l2_codec2/common/HEVCNalParser.h>
#include <v4l2_codec2/plugin_store/DmabufHelpers.h>

#include "DecoderBufferUtils.h"

namespace android {
namespace {

// Extra buffers for transmitting in the whole video pipeline.
constexpr size_t kNumExtraOutputBuffers = 4;

bool hasInbandParameterSet(const uint8_t* data, size_t len, std::optional<VideoCodec> codec) {
    if (!data || len < 4 || !codec) return false;
    const size_t scanLen = std::min(len, static_cast<size_t>(512));
    for (size_t i = 0; i + 3 < scanLen; ++i) {
        if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1) {
            const uint8_t hdr = data[i + 3];
            if (*codec == VideoCodec::H264) {
                if ((hdr & 0x1f) == 7) return true;  // H.264 SPS
            } else if (*codec == VideoCodec::HEVC) {
                const uint8_t nalType = (hdr >> 1) & 0x3f;
                if (nalType == 32 || nalType == 33) return true;  // HEVC VPS/SPS
            }
        }
    }
    return false;
}

bool syncInput(int fd, uint64_t flags) {
    struct dma_buf_sync sync = {flags};
    if (HANDLE_EINTR(ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync)) == 0) return true;
    ALOGE("Failed to synchronize input DMA buffer: %s", strerror(errno));
    return false;
}

bool beginInputRead(int fd) {
    // CCodec may have just filled a still-imported input from the CPU without
    // cache maintenance. On arm64 a READ start invalidates those cache lines.
    // First finish the producer's writes, as queueDMABuf does for direct QBUF.
    return syncInput(fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE) &&
           syncInput(fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE) &&
           syncInput(fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ);
}

int allocInputStagingDmaBuf(const std::vector<uint8_t>& csd, const uint8_t* frameData,
                            size_t frameSize, size_t planeSize) {
    if (!decoder::rangeFits(csd.size(), frameSize, planeSize) || planeSize > SIZE_MAX - 4095u) {
        ALOGE("CSD (%zu) and AU (%zu) do not fit input plane (%zu)", csd.size(), frameSize,
              planeSize);
        return -1;
    }
    const size_t allocLen = (planeSize + 4095u) & ~static_cast<size_t>(4095u);

    int heapFd = open("/dev/dma_heap/system", O_RDONLY | O_CLOEXEC);
    if (heapFd < 0) {
        heapFd = open("/dev/dma_heap/system-uncached", O_RDONLY | O_CLOEXEC);
    }
    if (heapFd < 0) {
        ALOGE("Failed to open dma_heap for input staging: %s", strerror(errno));
        return -1;
    }

    struct dma_heap_allocation_data alloc = {};
    alloc.len = allocLen;
    alloc.fd_flags = O_RDWR | O_CLOEXEC;
    if (ioctl(heapFd, DMA_HEAP_IOCTL_ALLOC, &alloc) < 0) {
        ALOGE("DMA_HEAP_IOCTL_ALLOC(%zu) failed: %s", allocLen, strerror(errno));
        close(heapFd);
        return -1;
    }
    close(heapFd);

    int dmabufFd = static_cast<int>(alloc.fd);
    void* map = mmap(nullptr, allocLen, PROT_READ | PROT_WRITE, MAP_SHARED, dmabufFd, 0);
    if (map == MAP_FAILED) {
        ALOGE("mmap input staging dmabuf failed: %s", strerror(errno));
        close(dmabufFd);
        return -1;
    }

    uint8_t* dst = static_cast<uint8_t*>(map);
    bool synced = syncInput(dmabufFd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE);
    if (synced) {
        if (!csd.empty()) memcpy(dst, csd.data(), csd.size());
        memcpy(dst + csd.size(), frameData, frameSize);
        synced = syncInput(dmabufFd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
    }
    munmap(map, allocLen);
    if (!synced) {
        close(dmabufFd);
        return -1;
    }
    return dmabufFd;
}

bool waitForDRC(const C2ConstLinearBlock& input, std::optional<VideoCodec> codec) {
    C2ReadView view = input.map().get();
    if (view.error() != C2_OK || !view.data() || !view.capacity()) return false;
    const uint8_t* pos = view.data();
    // frame type takes the (2) position in first byte of VP9  uncompressed header
    const uint8_t kVP9FrameTypeMask = 0x4;
    // frame type takes the (0) position in first byte of VP8 uncompressed header
    const uint8_t kVP8FrameTypeMask = 0x1;

    switch (*codec) {
    case VideoCodec::H264: {
        H264NalParser parser(view.data(), view.capacity());
        return parser.locateIDR();
    }
    case VideoCodec::HEVC: {
        HEVCNalParser parser(view.data(), view.capacity());
        return parser.locateIDR();
    }
    // For VP8 and VP9 it is assumed that the input buffer contains a single
    // frame that is not fragmented.
    case VideoCodec::VP9:
        // 0 - key frame; 1 - interframe
        return ((pos[0] & kVP9FrameTypeMask) == 0);
    case VideoCodec::VP8:
        // 0 - key frame; 1 - interframe;
        return ((pos[0] & kVP8FrameTypeMask) == 0);
    case VideoCodec::AV1:
        // This is not easily checked and is not breaking to ignore
        break;
    }

    return false;
}

}  // namespace

// static
std::unique_ptr<VideoDecoder> V4L2Decoder::Create(
        uint32_t debugStreamId, const VideoCodec& codec, const size_t inputBufferSize,
        const ui::Size& initialSize, const size_t minNumOutputBuffers, GetPoolCB getPoolCb,
        OutputCB outputCb, ErrorCB errorCb,
        scoped_refptr<::base::SequencedTaskRunner> taskRunner, bool isSecure) {
    std::unique_ptr<V4L2Decoder> decoder =
            ::base::WrapUnique<V4L2Decoder>(new V4L2Decoder(debugStreamId, taskRunner));
    if (!decoder->start(codec, inputBufferSize, initialSize, minNumOutputBuffers,
                        std::move(getPoolCb), std::move(outputCb), std::move(errorCb), isSecure)) {
        return nullptr;
    }
    return decoder;
}

V4L2Decoder::V4L2Decoder(uint32_t debugStreamId,
                         scoped_refptr<::base::SequencedTaskRunner> taskRunner)
      : mDebugStreamId(debugStreamId), mTaskRunner(std::move(taskRunner)) {
    ALOGV("%s()", __func__);
}

V4L2Decoder::~V4L2Decoder() {
    ALOGV("%s()", __func__);
    closeDevice();
}

bool V4L2Decoder::closeDevice() {
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    mWeakThisFactory.InvalidateWeakPtrs();
    // Stop polling before STREAMOFF, but keep the frame pool alive until the
    // queues have stopped: freeing IGBA buffers while the client still owns
    // them crashes the client bufferpool during teardown.
    const bool pollStopped = !mDevice || mDevice->stopPolling();
    const auto stopQueue = [](const scoped_refptr<V4L2Queue>& queue) {
        if (!queue) return true;
        if ((queue->isStreaming() || queue->queuedBuffersCount()) && !queue->streamoff()) {
            return false;
        }
        return queue->deallocateBuffers();
    };
    // Streamoff OUTPUT first so Iris1 issues HFI_FLUSH_ALL before CAPTURE
    // triggers SESSION_STOP + RELEASE_RESOURCES + SESSION_END.
    const bool inputStopped = stopQueue(mInputQueue);
    const bool outputStopped = stopQueue(mOutputQueue);
    const bool stopped = pollStopped && inputStopped && outputStopped;
    if (!stopped) {
        ALOGE("Decoder shutdown failed; closing the device before releasing frames");
        mDevice->abortQueues();
    }
    mInputQueue = nullptr;
    mOutputQueue = nullptr;
    mDevice = nullptr;
    mFrameAtDevice.clear();
    mReuseFrameQueue = {};
    mBlockIdToV4L2Id.clear();
    mVideoFramePool.reset();
    mNextInputBufferId = 0;
    mPendingDRC = false;
    mRefreshCropAfterFlush = false;
    mDeliveredFrame = false;
    mInitialEosBuffer = nullptr;
    return stopped;
}

bool V4L2Decoder::start(const VideoCodec& codec, const size_t inputBufferSize,
                        const ui::Size& initialSize, const size_t minNumOutputBuffers,
                        GetPoolCB getPoolCb, OutputCB outputCb, ErrorCB errorCb, bool isSecure) {
    ATRACE_CALL();
    ALOGV("%s(codec=%s, inputBufferSize=%zu, minNumOutputBuffers=%zu)", __func__,
          VideoCodecToString(codec), inputBufferSize, minNumOutputBuffers);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    // ui::Size() is (-1, -1). Keep a valid stream hint, otherwise request the
    // driver's default instead of converting a negative dimension to UINT_MAX.
    mInitialSize = decoder::validDimensions(initialSize.width, initialSize.height)
                           ? initialSize
                           : ui::Size(0, 0);
    mMinNumOutputBuffers = minNumOutputBuffers;
    mGetPoolCb = std::move(getPoolCb);
    mOutputCb = std::move(outputCb);
    mErrorCb = std::move(errorCb);
    mCodec = codec;
    mIsSecure = isSecure;
    mRequestedInputSize = inputBufferSize;
    if (decoder::isNabu() && !mInitialSize.isEmpty() &&
        !decoder::outputFits(mInitialSize, mCodec, !mIsSecure)) {
        ALOGE("Unsupported initial size %s", toString(mInitialSize).c_str());
        return false;
    }
    return openDevice();
}

bool V4L2Decoder::openDevice() {
    if (mState == State::Error) {
        ALOGE("Ignore due to error state.");
        return false;
    }

    mWeakThis = mWeakThisFactory.GetWeakPtr();
    mDevice = V4L2Device::create(mDebugStreamId);

    const uint32_t inputPixelFormat = V4L2Device::videoCodecToPixFmt(mCodec);
    if (!mDevice->open(V4L2Device::Type::kDecoder, inputPixelFormat)) {
        ALOGE("Failed to open device for %s", VideoCodecToString(mCodec));
        return false;
    }
    if (decoder::isNabu() && decoder::isLarge(mInitialSize) &&
        !mDevice->supportsNabu8K(inputPixelFormat)) {
        ALOGE("Decoder does not support the configured size %s", toString(mInitialSize).c_str());
        return false;
    }

    if (!mDevice->hasCapabilities(V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING)) {
        ALOGE("Device does not have VIDEO_M2M_MPLANE and STREAMING capabilities.");
        return false;
    }

    if (!tryV4L2DecoderCmd(false)) {
        ALOGE("Device does not support flushing (V4L2_DEC_CMD_STOP)");
        return false;
    }

    // Subscribe to the resolution change event.
    struct v4l2_event_subscription sub;
    memset(&sub, 0, sizeof(sub));
    sub.type = V4L2_EVENT_SOURCE_CHANGE;
    if (mDevice->ioctl(VIDIOC_SUBSCRIBE_EVENT, &sub) != 0) {
        ALOGE("ioctl() failed: VIDIOC_SUBSCRIBE_EVENT: V4L2_EVENT_SOURCE_CHANGE");
        return false;
    }

    // Create Input/Output V4L2Queue, and setup input queue.
    mInputQueue = mDevice->getQueue(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
    mOutputQueue = mDevice->getQueue(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
    if (!mInputQueue || !mOutputQueue) {
        ALOGE("Failed to create V4L2 queue.");
        return false;
    }
    if (!setupInputFormat(inputPixelFormat, mRequestedInputSize)) {
        ALOGE("Failed to setup input format.");
        return false;
    }
    /* Iris1/VPU5 rejects a CAPTURE STREAMON that happens before the first
     * input AU is queued (firmware session error 0x1004 / Err_Fatal), so
     * defer the CAPTURE buffers and STREAMON until the first SOURCE_CHANGE.
     * The CAPTURE *format* must be negotiated before OUTPUT STREAMON: the
     * driver's initial HFI config at STREAMON OUTPUT describes both planes
     * (fmt_src and fmt_dst) and queries buffer requirements from it. */
    if (!setupMinimalOutputFormat()) {
        ALOGE("Failed to set the initial CAPTURE format.");
        return false;
    }

    if (mInputQueue->allocateBuffers(kNumInputBuffers, V4L2_MEMORY_DMABUF) == 0) {
        ALOGE("Failed to allocate input buffer.");
        return false;
    }
    if (!mInputQueue->streamon()) {
        ALOGE("Failed to streamon input queue.");
        return false;
    }

    if (!mDevice->startPolling(mTaskRunner,
                               ::base::BindRepeating(&V4L2Decoder::serviceDeviceTask, mWeakThis),
                               ::base::BindRepeating(&V4L2Decoder::onError, mWeakThis))) {
        ALOGE("Failed to start polling V4L2 device.");
        return false;
    }

    setState(State::Idle);
    return true;
}

bool V4L2Decoder::setupInputFormat(const uint32_t inputPixelFormat, const size_t inputBufferSize) {
    ALOGV("%s(inputPixelFormat=%u, inputBufferSize=%zu)", __func__, inputPixelFormat,
          inputBufferSize);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    // Check if the format is supported.
    std::vector<uint32_t> formats =
            mDevice->enumerateSupportedPixelformats(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
    if (std::find(formats.begin(), formats.end(), inputPixelFormat) == formats.end()) {
        ALOGE("Input codec s not supported by device.");
        return false;
    }

    // Setup the input format.
    auto format = mInputQueue->setFormat(inputPixelFormat, mInitialSize, inputBufferSize, 0);
    if (!format) {
        ALOGE("Failed to call IOCTL to set input format.");
        return false;
    }
    ALOG_ASSERT(format->fmt.pix_mp.pixelformat == inputPixelFormat);
    mInputBufferSize = format->fmt.pix_mp.plane_fmt[0].sizeimage;

    return true;
}

bool V4L2Decoder::setupInitialOutput() {
    ATRACE_CALL();
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    if (!setupMinimalOutputFormat()) {
        ALOGE("Failed to set minimal resolution for initial output buffers");
        return false;
    }

    if (!startOutputQueue(1, V4L2_MEMORY_DMABUF)) {
        ALOGE("Failed to start initialy output queue");
        return false;
    }

    std::optional<V4L2WritableBufferRef> eosBuffer = mOutputQueue->getFreeBuffer();
    if (!eosBuffer) {
        ALOGE("Failed to acquire initial EOS buffer");
        return false;
    }

    mInitialEosBuffer =
            new GraphicBuffer(mCodedSize.getWidth(), mCodedSize.getHeight(),
                              static_cast<PixelFormat>(HalPixelFormat::YCBCR_420_888),
                              GraphicBuffer::USAGE_HW_VIDEO_ENCODER, "V4L2DecodeComponent");

    if (mInitialEosBuffer->initCheck() != NO_ERROR) {
        return false;
    }

    std::vector<int> fds;
    for (size_t i = 0; i < mInitialEosBuffer->handle->numFds; i++) {
        fds.push_back(mInitialEosBuffer->handle->data[i]);
    }

    if (!std::move(*eosBuffer).queueDMABuf(fds)) {
        ALOGE("Failed to queue initial EOS buffer");
        return false;
    }

    return true;
}

bool V4L2Decoder::setupMinimalOutputFormat() {
    ui::Size minResolution, maxResolution;

    for (const uint32_t& pixfmt :
         mDevice->enumerateSupportedPixelformats(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)) {
        if (std::find(kSupportedOutputFourccs.begin(), kSupportedOutputFourccs.end(), pixfmt) ==
            kSupportedOutputFourccs.end()) {
            ALOGD("Pixel format %s is not supported, skipping...", fourccToString(pixfmt).c_str());
            continue;
        }

        mDevice->getSupportedResolution(pixfmt, &minResolution, &maxResolution);
        if (!decoder::validDimensions(minResolution.width, minResolution.height)) {
            minResolution.set(128, 128);
        }

        const ui::Size initialSize = mInitialSize.isEmpty() ? minResolution : mInitialSize;
        if (mOutputQueue->setFormat(pixfmt, initialSize, 0) != std::nullopt) {
            return true;
        }
    }

    ALOGE("Failed to find supported pixel format");
    return false;
}

bool V4L2Decoder::startOutputQueue(size_t minOutputBuffersCount, enum v4l2_memory memory) {
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    const std::optional<struct v4l2_format> format = getFormatInfo();
    std::optional<size_t> numOutputBuffers = getNumOutputBuffers();
    if (!format || !numOutputBuffers) {
        return false;
    }
    const size_t firmwareMinimum = *numOutputBuffers - kNumExtraOutputBuffers;
    *numOutputBuffers = std::max(*numOutputBuffers, minOutputBuffersCount);

    // SOURCE_CHANGE describes the new picture before CAPTURE S_FMT can reset
    // the compose rectangle. Never carry a crop across source-change events.
    const auto& original = format->fmt.pix_mp;
    auto before = getVisibleRect();
    if (mOutputQueue->isStreaming() && !mOutputQueue->streamoff()) return false;
    if (mOutputQueue->allocatedBuffersCount() && !mOutputQueue->deallocateBuffers()) return false;

    const ui::Size codedSize(format->fmt.pix_mp.width, format->fmt.pix_mp.height);
    const bool allowLarge = decoder::isLarge(mInitialSize) && !mIsSecure &&
                            original.pixelformat == V4L2_PIX_FMT_NV12 &&
                            original.field != V4L2_FIELD_INTERLACED;
    if (!decoder::outputFits(codedSize, mCodec, allowLarge)) {
        ALOGE("Unsupported SOURCE_CHANGE %s, format %s", toString(codedSize).c_str(),
              fourccToString(original.pixelformat).c_str());
        return false;
    }
    if (!setupOutputFormat(codedSize, format->fmt.pix_mp.pixelformat)) {
        return false;
    }

    const std::optional<struct v4l2_format> adjustedFormat = getFormatInfo();
    if (!adjustedFormat) {
        return false;
    }
    const auto& pix = adjustedFormat->fmt.pix_mp;
    const bool tenBit = pix.pixelformat == V4L2_PIX_FMT_P010 ||
                        pix.pixelformat == V4L2_PIX_FMT_QC10C;
    const unsigned bytesPerPixel = tenBit ? 2 : 1;
    const unsigned strideBytes =
            pix.plane_fmt[0].bytesperline ? pix.plane_fmt[0].bytesperline
                                          : pix.width * bytesPerPixel;
    const size_t rowBytes = static_cast<size_t>(strideBytes) * 3 / 2;
    unsigned bufferHeight = pix.height;
    // For NV12, Iris already aligns pix.height. Treating the trailing padding
    // in sizeimage as extra luma rows shifts gralloc's UV offset.
    if (pix.pixelformat != V4L2_PIX_FMT_NV12 && rowBytes &&
        pix.plane_fmt[0].sizeimage > rowBytes * bufferHeight) {
        bufferHeight = (pix.plane_fmt[0].sizeimage + rowBytes - 1) / rowBytes;
    }
    mCodedSize.set(strideBytes / bytesPerPixel, bufferHeight);

    // Check the actual capture layout before REQBUFS/STREAMON configures
    // firmware and allocates the DPB. Don't expand a small session to 8K.
    if (!decoder::outputFits(mCodedSize, mCodec,
                             allowLarge && pix.pixelformat == V4L2_PIX_FMT_NV12)) {
        ALOGE("Unsupported CAPTURE layout %s stride %u", toString(mCodedSize).c_str(), strideBytes);
        return false;
    }
    const bool large = decoder::isNabu() && decoder::isLarge(mCodedSize);
    if (large) {
        if (strideBytes < pix.width || strideBytes > ((unsigned(mInitialSize.width) + 127) & ~127u) ||
            pix.height > ((unsigned(mInitialSize.height) + 31) & ~31u) ||
            !decoder::poolFits(strideBytes, bufferHeight, *numOutputBuffers, firmwareMinimum)) {
            ALOGE("CAPTURE exceeds configured size or picture budget");
            return false;
        }
        ALOGI("NV12 CAPTURE %ux%u, stride %u, sizeimage %u, minimum %zu", pix.width, pix.height,
              strideBytes, pix.plane_fmt[0].sizeimage, firmwareMinimum);
    }

    if (original.width != pix.width || original.height != pix.height ||
        original.pixelformat != pix.pixelformat) {
        before.reset();
    }
    const auto after = getVisibleRect();
    if (before && after) {
        ALOGI("CAPTURE compose before/after S_FMT: (%d,%d) %ux%u -> (%d,%d) %ux%u",
              before->left, before->top, before->width, before->height, after->left, after->top,
              after->width, after->height);
    }
    uint32_t sourceWidth = 0, sourceHeight = 0;
    if (before && after && after->left == 0 && after->top == 0 &&
        (after->width != pix.width || after->height != pix.height) &&
        (after->width != before->width || after->height != before->height)) {
        // Confirm a reset to the current bitstream dimensions, e.g. 368
        // coded lines in a 384-line allocation. A configured hint can be stale.
        const auto source = mInputQueue->getFormat().first;
        if (source) {
            sourceWidth = source->fmt.pix_mp.width;
            sourceHeight = source->fmt.pix_mp.height;
        }
    }
    const auto crop = decoder::selectCrop(pix.width, pix.height, before, after, sourceWidth,
                                          sourceHeight);
    mVisibleRect = Rect(crop.left, crop.top, crop.left + crop.width, crop.top + crop.height);
    mRefreshCropAfterFlush = false;

    ALOGI("Need %zu output buffers. coded size: %s, visible rect: %s", *numOutputBuffers,
          toString(mCodedSize).c_str(), toString(mVisibleRect).c_str());
    if (isEmpty(mCodedSize)) {
        ALOGE("Failed to get resolution from V4L2 driver.");
        return false;
    }

    mFrameAtDevice.clear();
    mBlockIdToV4L2Id.clear();
    while (!mReuseFrameQueue.empty()) {
        mReuseFrameQueue.pop();
    }

    const size_t adjustedNumOutputBuffers =
            mOutputQueue->allocateBuffers(*numOutputBuffers, memory);
    if (adjustedNumOutputBuffers == 0) {
        ALOGE("Failed to allocate output buffer.");
        return false;
    }
    if (large && (adjustedNumOutputBuffers < *numOutputBuffers ||
                  !decoder::poolFits(strideBytes, bufferHeight, adjustedNumOutputBuffers,
                                     firmwareMinimum))) {
        ALOGE("Invalid adjusted CAPTURE count %zu", adjustedNumOutputBuffers);
        return false;
    }
    // Keep the slots required by CCodec. On large Iris pictures each eager
    // fetch costs up to 47.5 MiB. Replenish on dequeue instead of filling
    // every spare slot; keep the driver minimum and normal extra buffers.
    mCaptureQueueDepth = large ? firmwareMinimum + kNumExtraOutputBuffers : 0;

    ALOGV("Allocated %zu output buffers.", adjustedNumOutputBuffers);
    if (!mOutputQueue->streamon()) {
        ALOGE("Failed to streamon output queue.");
        return false;
    }

    return true;
}

void V4L2Decoder::decode(std::unique_ptr<ConstBitstreamBuffer> buffer, DecodeCB decodeCb) {
    ATRACE_CALL();
    ALOGV("%s(id=%d)", __func__, buffer->id);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());
    if (mState == State::Error) {
        ALOGE("Ignore due to error state.");
        mTaskRunner->PostTask(FROM_HERE, ::base::BindOnce(std::move(decodeCb),
                                                          VideoDecoder::DecodeStatus::kError));
        return;
    }

    if (!buffer->size || !decoder::rangeFits(buffer->offset, buffer->size,
                                              buffer->dmabuf.capacity())) {
        ALOGE("Invalid input range (%zu, %zu)", buffer->offset, buffer->size);
        onError();
        return;
    }

    // Buffer standalone Annex-B CSD (SPS/PPS/VPS) and prepend it to the first
    // VCL access unit; Iris1/VPU5 rejects CSD-only ETBs.
    if (!mIsSecure && buffer->codecConfig &&
        (mCodec == VideoCodec::H264 || mCodec == VideoCodec::HEVC)) {
        C2ReadView view = buffer->dmabuf.map().get();
        if (view.error() != C2_OK || !view.data() || view.capacity() < buffer->size) {
            ALOGE("Cannot read complete CSD (%zu bytes)", buffer->size);
            onError();
            return;
        }
        if (mCsdConsumed) {
            // A fresh CSD series supersedes the copy re-armed by flush.
            mPendingCsd.clear();
            mSavedCsd.clear();
            mCsdConsumed = false;
        }
        if (!decoder::rangeFits(mSavedCsd.size(), buffer->size, mInputBufferSize)) {
            ALOGE("Accumulated CSD exceeds input plane");
            onError();
            return;
        }
        const int fd = buffer->dmabuf.handle()->data[0];
        if (!beginInputRead(fd)) {
            onError();
            return;
        }
        mSavedCsd.insert(mSavedCsd.end(), view.data(), view.data() + buffer->size);
        mPendingCsd.insert(mPendingCsd.end(), view.data(), view.data() + buffer->size);
        if (!syncInput(fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ)) {
            onError();
            return;
        }
        ALOGI("Buffered %zu bytes CSD (total %zu bytes)", buffer->size, mPendingCsd.size());
        mTaskRunner->PostTask(
                FROM_HERE,
                ::base::BindOnce(std::move(decodeCb), VideoDecoder::DecodeStatus::kOk));
        return;
    }

    if (mState == State::Idle) {
        setState(State::Decoding);
    }

    /* The output format is not negotiated until the first SOURCE_CHANGE
     * when the initial CAPTURE setup is deferred; changeResolution() creates
     * the frame pool as soon as the driver reports the coded size. */
    if (!mVideoFramePool && mOutputQueue->isStreaming()) {
        if (!setupFramePool()) {
            mTaskRunner->PostTask(FROM_HERE,
                                  ::base::BindOnce(std::move(decodeCb),
                                                   VideoDecoder::DecodeStatus::kError));
            onError();
            return;
        }
    }

    // To determine if the DRC is pending, the access to the frame data is
    // required. It's not possible to access the frame directly for the secure
    // playback, so this check must be skipped. b/279834186
    if (!mIsSecure && mInitialEosBuffer && !mPendingDRC)
        mPendingDRC = waitForDRC(buffer->dmabuf, mCodec);

    mDecodeRequests.push(DecodeRequest(std::move(buffer), std::move(decodeCb)));
    pumpDecodeRequest();
}

void V4L2Decoder::drain(DecodeCB drainCb) {
    ATRACE_CALL();
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    switch (mState) {
    case State::Idle:
        ALOGV("Nothing need to drain, ignore.");
        mTaskRunner->PostTask(
                FROM_HERE, ::base::BindOnce(std::move(drainCb), VideoDecoder::DecodeStatus::kOk));
        return;

    case State::Decoding:
        mDecodeRequests.push(DecodeRequest(nullptr, std::move(drainCb)));
        pumpDecodeRequest();
        return;

    case State::Draining:
    case State::Error:
        ALOGE("Ignore due to wrong state: %s", StateToString(mState));
        mTaskRunner->PostTask(FROM_HERE, ::base::BindOnce(std::move(drainCb),
                                                          VideoDecoder::DecodeStatus::kError));
        return;
    }
}

void V4L2Decoder::pumpDecodeRequest() {
    ATRACE_CALL();
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    if (mState != State::Decoding) return;

    while (!mDecodeRequests.empty()) {
        // Drain the decoder.
        if (mDecodeRequests.front().buffer == nullptr) {
            ALOGV("Get drain request.");
            // Send the flush command after all input buffers are dequeued. This makes
            // sure all previous resolution changes have been handled because the
            // driver must hold the input buffer that triggers resolution change. The
            // driver cannot decode data in it without new output buffers. If we send
            // the flush now and a queued input buffer triggers resolution change
            // later, the driver will send an output buffer that has
            // V4L2_BUF_FLAG_LAST. But some queued input buffer have not been decoded
            // yet. Also, V4L2VDA calls STREAMOFF and STREAMON after resolution
            // change. They implicitly send a V4L2_DEC_CMD_STOP and V4L2_DEC_CMD_START
            // to the decoder.
            if (mInputQueue->queuedBuffersCount() > 0) {
                ALOGV("Wait for all input buffers dequeued.");
                return;
            }

            // If output queue is not streaming, then device is unable to notify
            // whenever draining is finished. (EOS frame cannot be dequeued).
            // This is likely to happen in the event of that the first resolution
            // change event wasn't dequeued before the drain request.
            if (!mOutputQueue->isStreaming()) {
                ALOGV("Wait for output queue to start streaming");
                return;
            }

            auto request = std::move(mDecodeRequests.front());
            mDecodeRequests.pop();

            // There is one more case that EOS frame cannot be dequeued because
            // the first resolution change event wasn't dequeued before - output
            // queues on the host are not streaming but ARCVM has no knowledge about
            // it. Check if first resolution change event was received and if there
            // was no previously sent non-empty frame (other than SPS/PPS/EOS) that
            // may trigger config from host side.
            // Drain can only be finished if we are sure there was no stream = no
            // single frame in the stack.
            if (mInitialEosBuffer && !mPendingDRC) {
                ALOGV("Terminate drain, because there was no stream");
                mTaskRunner->PostTask(FROM_HERE, ::base::BindOnce(std::move(request.decodeCb),
                                                                  VideoDecoder::DecodeStatus::kOk));
                return;
            }

            if (!sendV4L2DecoderCmd(false)) {
                std::move(request.decodeCb).Run(VideoDecoder::DecodeStatus::kError);
                onError();
                return;
            }
            mDrainCb = std::move(request.decodeCb);
            setState(State::Draining);
            return;
        }

        auto dma_buf_id = getDmabufId(mDecodeRequests.front().buffer->dmabuf.handle()->data[0]);
        if (!dma_buf_id) {
            ALOGE("Failed to get dmabuf id");
            onError();
            return;
        }

        std::optional<V4L2WritableBufferRef> inputBuffer;
        size_t targetIndex = 0;

        // vb2 keeps an import until its slot is reused. Prefer a free staging
        // slot for out-of-plane inputs before displacing a client import.
        const auto& next = *mDecodeRequests.front().buffer;
        if (!decoder::rangeFits(next.offset, next.size, mInputBufferSize)) {
            for (size_t i = 0; i < mNextInputBufferId && !inputBuffer; ++i) {
                if (!mLastDmaBufferId[i]) inputBuffer = mInputQueue->getFreeBuffer(i);
            }
        }

        // If there's an existing input buffer for this dma buffer, use it.
        for (; !inputBuffer && targetIndex < mNextInputBufferId; targetIndex++) {
            if (mLastDmaBufferId[targetIndex] == dma_buf_id) break;
        }
        if (!inputBuffer && targetIndex < kNumInputBuffers) {
            // If we didn't find a buffer and there is an unused buffer, use that one.
            if (targetIndex == mNextInputBufferId) {
                mNextInputBufferId++;
            }

            inputBuffer = mInputQueue->getFreeBuffer(targetIndex);
        }

        // If we didn't find a reusable/unused input buffer, clobber a free one.
        if (!inputBuffer) {
            inputBuffer = mInputQueue->getFreeBuffer();
        }

        // Pause if no free input buffer. We resume decoding after dequeueing input buffers.
        if (!inputBuffer) {
            ALOGV("There is no free input buffer.");
            return;
        }

        mLastDmaBufferId[inputBuffer->bufferId()] = *dma_buf_id;

        auto request = std::move(mDecodeRequests.front());
        mDecodeRequests.pop();

        const int32_t bitstreamId = request.buffer->id;
        ALOGV("QBUF to input queue, bitstreadId=%d", bitstreamId);
        inputBuffer->setTimeStamp({.tv_sec = bitstreamId});
        const size_t planeSize = inputBuffer->getPlaneSize(0);
        size_t offset = request.buffer->offset;
        size_t size = request.buffer->size;
        const bool needsRebase = !decoder::rangeFits(offset, size, planeSize);
        if (size > planeSize || (needsRebase && mIsSecure)) {
            ALOGE("Input range (%zu, %zu) cannot be queued in plane of size %zu", offset, size,
                  planeSize);
            onError();
            return;
        }

        // A valid subrange of a large client block can start beyond the V4L2
        // plane. map() already applies the block offset. Reuse the CSD staging
        // path to move the payload to byte zero, without mapping protected data.
        ::base::ScopedFD stagingFd;
        if (!mIsSecure && (needsRebase || !mPendingCsd.empty())) {
            C2ReadView view = request.buffer->dmabuf.map().get();
            if (view.error() != C2_OK || !view.data() || view.capacity() < size) {
                ALOGE("Cannot read complete AU (%zu bytes)", size);
                onError();
                return;
            }
            const int fd = request.buffer->dmabuf.handle()->data[0];
            if (!beginInputRead(fd)) {
                onError();
                return;
            }
            if (!mPendingCsd.empty() && hasInbandParameterSet(view.data(), size, mCodec)) {
                ALOGI("First AU already has in-band SPS; dropping %zu bytes buffered CSD",
                      mPendingCsd.size());
                mPendingCsd.clear();
                mCsdConsumed = true;
            }
            const bool stage = needsRebase || !mPendingCsd.empty();
            if (stage) {
                stagingFd.reset(allocInputStagingDmaBuf(mPendingCsd, view.data(), size, planeSize));
            }
            if (!syncInput(fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ) ||
                (stage && !stagingFd.is_valid())) {
                onError();
                return;
            }
            if (stage) {
                offset = 0;
                size += mPendingCsd.size();  // Checked before allocation.
                mLastDmaBufferId[inputBuffer->bufferId()] = 0;
                if (!mPendingCsd.empty()) {
                    ALOGI("Prepended %zu bytes CSD to bitstreamId=%d (total=%zu)",
                          mPendingCsd.size(), bitstreamId, size);
                    mPendingCsd.clear();
                    mCsdConsumed = true;
                }
            }
        }

        ALOGV("Set bytes_used=%zu, offset=%zu", offset + size, offset);
        inputBuffer->setPlaneDataOffset(0, offset);
        inputBuffer->setPlaneBytesUsed(0, offset + size);
        std::vector<int> fds = {stagingFd.is_valid() ? stagingFd.get()
                                                     : request.buffer->dmabuf.handle()->data[0]};
        if (!std::move(*inputBuffer).queueDMABuf(fds)) {
            ALOGE("%s(): Failed to QBUF to input queue, bitstreamId=%d", __func__, bitstreamId);
            onError();
            return;
        }
        mPendingDecodeCbs.insert(std::make_pair(bitstreamId, std::move(request.decodeCb)));
    }
}

void V4L2Decoder::flush() {
    ATRACE_CALL();
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    // A saturated OUTPUT queue or pending source change may leave decode
    // and drain requests waiting outside V4L2. STREAMOFF cannot cancel them.
    while (!mDecodeRequests.empty()) {
        auto cb = std::move(mDecodeRequests.front().decodeCb);
        mDecodeRequests.pop();
        std::move(cb).Run(VideoDecoder::DecodeStatus::kAborted);
    }

    if (mState == State::Idle) {
        // A flush can arrive after standalone CSD but before the first AU.
        // Retain it for replay, replacing it on a fresh configuration.
        if (!mPendingCsd.empty()) mCsdConsumed = true;
        ALOGV("Nothing need to flush, ignore.");
        return;
    }
    if (mState == State::Error) {
        ALOGE("Ignore due to error state.");
        return;
    }

    // Call all pending callbacks.
    for (auto& item : mPendingDecodeCbs) {
        std::move(item.second).Run(VideoDecoder::DecodeStatus::kAborted);
    }
    mPendingDecodeCbs.clear();
    if (mDrainCb) {
        std::move(mDrainCb).Run(VideoDecoder::DecodeStatus::kAborted);
    }

    // Replay saved parameter sets unless the client supplies fresh CSD.
    if (!mSavedCsd.empty()) {
        mPendingCsd = mSavedCsd;
        mCsdConsumed = true;
    }

    // A flush during startup can race the first source-change event and
    // CAPTURE setup. Reopening discards that session's events and posted
    // frame fetches, and defers CAPTURE until the new stream has headers.
    if (!mDeliveredFrame) {
        ALOGI("Reopening decoder after flush before first picture");
        if (!closeDevice() || !openDevice()) onError();
        return;
    }
    mDeliveredFrame = false;

    // Streamoff both V4L2 queues to drop input and output buffers.
    const bool isOutputStreaming = mOutputQueue->isStreaming();
    if (!mDevice->stopPolling()) {
        onError();
        return;
    }
    // Stop OUTPUT before CAPTURE so Iris1 runs HFI_FLUSH_ALL before teardown.
    const bool inputStopped = mInputQueue->streamoff();
    const bool outputStopped = !isOutputStreaming || mOutputQueue->streamoff();
    if (!inputStopped || !outputStopped) {
        ALOGE("Failed to stop decoder queues during flush");
        onError();
        return;
    }

    // Extract currently enqueued output picture buffers to be queued later first.
    // See b/270003218 and b/297228544.
    for (auto& [v4l2Id, frame] : mFrameAtDevice) {
        // Find corresponding mapping block ID (DMABUF ID) to V4L2 buffer ID.
        // The buffer was enqueued to device therefore such mapping have to exist.
        auto blockIdIter =
                std::find_if(mBlockIdToV4L2Id.begin(), mBlockIdToV4L2Id.end(),
                             [v4l2Id = v4l2Id](const auto& el) { return el.second == v4l2Id; });

        ALOG_ASSERT(blockIdIter != mBlockIdToV4L2Id.end());
        size_t blockId = blockIdIter->first;
        mReuseFrameQueue.push(std::make_pair(blockId, std::move(frame)));
    }
    mFrameAtDevice.clear();

    // Streamon both V4L2 queues.
    mRefreshCropAfterFlush = isOutputStreaming;
    if (!mInputQueue->streamon() || (isOutputStreaming && !mOutputQueue->streamon())) {
        ALOGE("Failed to restart decoder queues during flush");
        onError();
        return;
    }

    // If there is no free buffer at mOutputQueue, tryFetchVideoFrame() should be triggerred after
    // a buffer is DQBUF from output queue. Now all the buffers are dropped at mOutputQueue, we
    // have to trigger tryFetchVideoFrame() here.
    if (mVideoFramePool) {
        tryFetchVideoFrame();
    }

    if (!mDevice->startPolling(mTaskRunner,
                               ::base::BindRepeating(&V4L2Decoder::serviceDeviceTask, mWeakThis),
                               ::base::BindRepeating(&V4L2Decoder::onError, mWeakThis))) {
        ALOGE("Failed to start polling V4L2 device.");
        onError();
        return;
    }

    setState(State::Idle);
}

void V4L2Decoder::serviceDeviceTask(bool event) {
    ATRACE_CALL();
    ALOGV("%s(event=%d) state=%s InputQueue(%s):%zu+%zu/%zu, OutputQueue(%s):%zu+%zu/%zu", __func__,
          event, StateToString(mState), (mInputQueue->isStreaming() ? "streamon" : "streamoff"),
          mInputQueue->freeBuffersCount(), mInputQueue->queuedBuffersCount(),
          mInputQueue->allocatedBuffersCount(),
          (mOutputQueue->isStreaming() ? "streamon" : "streamoff"),
          mOutputQueue->freeBuffersCount(), mOutputQueue->queuedBuffersCount(),
          mOutputQueue->allocatedBuffersCount());

    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());
    if (mState == State::Error) return;

    // Dequeue output and input queue.
    bool inputDequeued = false;
    while (mInputQueue->queuedBuffersCount() > 0) {
        bool success;
        V4L2ReadableBufferRef dequeuedBuffer;
        std::tie(success, dequeuedBuffer) = mInputQueue->dequeueBuffer();
        if (!success) {
            ALOGE("Failed to dequeue buffer from input queue.");
            onError();
            return;
        }
        if (!dequeuedBuffer) break;

        inputDequeued = true;

        // Run the corresponding decode callback.
        int32_t id = dequeuedBuffer->getTimeStamp().tv_sec;
        ALOGV("DQBUF from input queue, bitstreamId=%d", id);
        auto it = mPendingDecodeCbs.find(id);
        if (it == mPendingDecodeCbs.end()) {
            ALOGW("Callback is already abandoned.");
            continue;
        }
        std::move(it->second).Run(VideoDecoder::DecodeStatus::kOk);
        mPendingDecodeCbs.erase(it);
    }

    bool outputDequeued = false;
    while (mOutputQueue->queuedBuffersCount() > 0) {
        bool success;
        V4L2ReadableBufferRef dequeuedBuffer;
        std::tie(success, dequeuedBuffer) = mOutputQueue->dequeueBuffer();
        if (!success) {
            ALOGE("Failed to dequeue buffer from output queue.");
            onError();
            return;
        }
        if (!dequeuedBuffer) break;

        outputDequeued = true;

        const size_t bufferId = dequeuedBuffer->bufferId();
        const int32_t bitstreamId = static_cast<int32_t>(dequeuedBuffer->getTimeStamp().tv_sec);
        const size_t bytesUsed = dequeuedBuffer->getPlaneBytesUsed(0);
        const bool isLast = dequeuedBuffer->isLast();
        ALOGV("DQBUF from output queue, bufferId=%zu, bitstreamId=%d, bytesused=%zu, isLast=%d",
              bufferId, bitstreamId, bytesUsed, isLast);

        // Get the corresponding VideoFrame of the dequeued buffer.
        auto it = mFrameAtDevice.find(bufferId);
        if (it == mFrameAtDevice.end() && isLast) continue;
        ALOG_ASSERT(it != mFrameAtDevice.end(), "buffer %zu is not found at mFrameAtDevice",
                    bufferId);
        auto frame = std::move(it->second);
        mFrameAtDevice.erase(it);

        if (bytesUsed > 0) {
            mDeliveredFrame = true;
            // On a compatible restart Iris may resume CAPTURE without a
            // SOURCE_CHANGE. Only in that case, sample the new stream's
            // compose rectangle once, after the firmware parsed its headers.
            if (mRefreshCropAfterFlush) {
                mRefreshCropAfterFlush = false;
                const auto crop = getVisibleRect();
                if (crop && decoder::cropFits(*crop, mCodedSize.width, mCodedSize.height)) {
                    mVisibleRect = Rect(crop->left, crop->top, crop->left + crop->width,
                                        crop->top + crop->height);
                    ALOGI("CAPTURE compose after flush: %s", toString(mVisibleRect).c_str());
                }
            }
            ALOGV("Send output frame(bitstreamId=%d) to client", bitstreamId);
            frame->setBitstreamId(bitstreamId);
            frame->setVisibleRect(mVisibleRect);
            mOutputCb.Run(std::move(frame));
        } else {
            // Workaround(b/168750131): If the buffer is not enqueued before the next drain is done,
            // then the driver will fail to notify EOS. So we recycle the buffer immediately.
            ALOGV("Recycle empty buffer %zu back to V4L2 output queue.", bufferId);
            dequeuedBuffer.reset();
            auto outputBuffer = mOutputQueue->getFreeBuffer(bufferId);
            ALOG_ASSERT(outputBuffer, "V4L2 output queue slot %zu is not freed.", bufferId);

            if (!std::move(*outputBuffer).queueDMABuf(frame->getFDs())) {
                ALOGE("%s(): Failed to recycle empty buffer to output queue.", __func__);
                onError();
                return;
            }
            mFrameAtDevice.insert(std::make_pair(bufferId, std::move(frame)));
        }

        if (mDrainCb && isLast) {
            ALOGV("All buffers are drained.");
            sendV4L2DecoderCmd(true);
            std::move(mDrainCb).Run(VideoDecoder::DecodeStatus::kOk);
            setState(State::Idle);
        }
    }

    // Handle resolution change event.
    if (event && dequeueResolutionChangeEvent()) {
        if (!changeResolution()) {
            onError();
            return;
        }
    }

    // We freed some input buffers, continue handling decode requests.
    if (inputDequeued) {
        mTaskRunner->PostTask(FROM_HERE,
                              ::base::BindOnce(&V4L2Decoder::pumpDecodeRequest, mWeakThis));
    }
    // We free some output buffers, try to get VideoFrame.
    if (outputDequeued) {
        mTaskRunner->PostTask(FROM_HERE,
                              ::base::BindOnce(&V4L2Decoder::tryFetchVideoFrame, mWeakThis));
    }
}

bool V4L2Decoder::dequeueResolutionChangeEvent() {
    ATRACE_CALL();
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    struct v4l2_event ev;
    memset(&ev, 0, sizeof(ev));
    while (mDevice->ioctl(VIDIOC_DQEVENT, &ev) == 0) {
        if (ev.type == V4L2_EVENT_SOURCE_CHANGE &&
            ev.u.src_change.changes & V4L2_EVENT_SRC_CH_RESOLUTION) {
            return true;
        }
    }
    return false;
}

bool V4L2Decoder::setupFramePool() {
    ATRACE_CALL();
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    if (mVideoFramePool) return true;

    const std::optional<struct v4l2_format> format = getFormatInfo();
    if (!format) {
        ALOGE("Failed to get output format for frame pool");
        return false;
    }
    HalPixelFormat outputFormat = format->fmt.pix_mp.pixelformat == V4L2_PIX_FMT_P010
                                          ? HalPixelFormat::YCBCR_P010
                                          : HalPixelFormat::YCBCR_420_888;
    mVideoFramePool =
            mGetPoolCb.Run(mCodedSize, outputFormat, mOutputQueue->allocatedBuffersCount());
    if (!mVideoFramePool) {
        ALOGE("Failed to get block pool with size: %s", toString(mCodedSize).c_str());
        return false;
    }

    tryFetchVideoFrame();
    return true;
}

bool V4L2Decoder::changeResolution() {
    ATRACE_CALL();
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    if (mInitialEosBuffer) {
        mInitialEosBuffer = nullptr;
    }

    if (!startOutputQueue(mMinNumOutputBuffers, V4L2_MEMORY_DMABUF)) {
        ALOGE("Failed to start output queue during DRC.");
        return false;
    }

    // If drain request is pending then it means that previous call to pumpDecodeRequest
    // stalled the request, bacause there was no way of notifing the component that
    // drain has finished. Send this request the drain to device.
    if (!mDecodeRequests.empty() && mDecodeRequests.front().buffer == nullptr) {
        mTaskRunner->PostTask(FROM_HERE,
                              ::base::BindOnce(&V4L2Decoder::pumpDecodeRequest, mWeakThis));
    }

    // Release the previous VideoFramePool before getting a new one to guarantee only one pool
    // exists at the same time.
    mVideoFramePool.reset();
    return setupFramePool();
}

bool V4L2Decoder::setupOutputFormat(const ui::Size& size, const uint32_t requestedpixfmt) {
    if (requestedpixfmt != 0) {
        if (std::find(kSupportedOutputFourccs.begin(), kSupportedOutputFourccs.end(),
                      requestedpixfmt) != kSupportedOutputFourccs.end()) {
            if (mOutputQueue->setFormat(requestedpixfmt, size, 0) != std::nullopt) {
                return true;
            }
        }
        ALOGD("Decoder requested pixel format %s is not supported, skipping...",
              fourccToString(requestedpixfmt).c_str());
    }

    for (const uint32_t& pixfmt :
         mDevice->enumerateSupportedPixelformats(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)) {
        if (std::find(kSupportedOutputFourccs.begin(), kSupportedOutputFourccs.end(), pixfmt) ==
            kSupportedOutputFourccs.end()) {
            ALOGD("Pixel format %s is not supported, skipping...", fourccToString(pixfmt).c_str());
            continue;
        }

        if (mOutputQueue->setFormat(pixfmt, size, 0) != std::nullopt) {
            return true;
        }
    }

    ALOGE("Failed to find supported pixel format");
    return false;
}

void V4L2Decoder::tryFetchVideoFrame() {
    ATRACE_CALL();
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    if (!mVideoFramePool) {
        ALOGE("mVideoFramePool is null, failed to get the instance after resolution change?");
        onError();
        return;
    }

    if (mOutputQueue->freeBuffersCount() == 0) {
        ALOGV("No free V4L2 output buffers, ignore.");
        return;
    }
    if (mCaptureQueueDepth && mFrameAtDevice.size() >= mCaptureQueueDepth) return;

    if (mReuseFrameQueue.empty()) {
        if (!mVideoFramePool->getVideoFrame(
                    ::base::BindOnce(&V4L2Decoder::onVideoFrameReady, mWeakThis))) {
            ALOGV("%s(): Previous callback is running, ignore.", __func__);
        }

        return;
    }

    // Reuse output picture buffers that were abandoned after STREAMOFF first.
    // NOTE(b/270003218 and b/297228544): This avoids issues with lack of
    // ability to return all picture buffers on STREAMOFF from VDA and
    // saves on IPC with BufferQueue increasing overall responsiveness.
    uint32_t blockId = mReuseFrameQueue.front().first;
    std::unique_ptr<VideoFrame> frame = std::move(mReuseFrameQueue.front().second);
    mReuseFrameQueue.pop();

    // Avoid recursive calls
    mTaskRunner->PostTask(FROM_HERE, ::base::BindOnce(&V4L2Decoder::onVideoFrameReady, mWeakThis,
                                                      std::make_pair(std::move(frame), blockId)));
}

void V4L2Decoder::onVideoFrameReady(
        std::optional<VideoFramePool::FrameWithBlockId> frameWithBlockId) {
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    if (!frameWithBlockId) {
        ALOGE("Got nullptr VideoFrame.");
        onError();
        return;
    }

    // Unwrap our arguments.
    std::unique_ptr<VideoFrame> frame;
    uint32_t blockId;
    std::tie(frame, blockId) = std::move(*frameWithBlockId);

    std::optional<V4L2WritableBufferRef> outputBuffer;
    // Find the V4L2 buffer that is associated with this block.
    auto iter = mBlockIdToV4L2Id.find(blockId);
    if (iter != mBlockIdToV4L2Id.end()) {
        // If we have met this block in the past, reuse the same V4L2 buffer.
        outputBuffer = mOutputQueue->getFreeBuffer(iter->second);
        if (!outputBuffer) {
            // NOTE(b/281477122): There is a bug in C2BufferQueueBlock. Its buffer queue slots
            // cache is inconsistent when MediaSync is used and a buffer with the same dmabuf id
            // can be returned twice despite being already in use by V4L2Decoder. We drop the
            // buffer here in order to prevent unwanted errors. It is safe, bacause its allocation
            // will be kept alive by the C2GraphicBlock instance.
            ALOGW("%s(): The frame have been supplied again, despite being already enqueued",
                  __func__);
            tryFetchVideoFrame();
            return;
        }
    } else {
        // This is a newly allocated block (e.g., BASIC_GRAPHIC). Grab any free
        // V4L2 slot and evict its stale owner so the map stays 1:1 and bounded
        // by allocatedBuffersCount().
        outputBuffer = mOutputQueue->getFreeBuffer();
        if (outputBuffer) {
            const size_t v4l2BufferId = outputBuffer->bufferId();
            for (auto it = mBlockIdToV4L2Id.begin(); it != mBlockIdToV4L2Id.end();) {
                if (it->second == v4l2BufferId) {
                    it = mBlockIdToV4L2Id.erase(it);
                } else {
                    ++it;
                }
            }
            mBlockIdToV4L2Id[blockId] = v4l2BufferId;
        }
    }

    if (!outputBuffer) {
        ALOGE("V4L2 buffer not available. blockId=%u", blockId);
        onError();
        return;
    }

    uint32_t v4l2Id = outputBuffer->bufferId();
    ALOGV("QBUF to output queue, blockId=%u, V4L2Id=%u", blockId, v4l2Id);

    if (!std::move(*outputBuffer).queueDMABuf(frame->getFDs())) {
        ALOGE("%s(): Failed to QBUF to output queue, blockId=%u, V4L2Id=%u", __func__, blockId,
              v4l2Id);
        onError();
        return;
    }
    if (mFrameAtDevice.find(v4l2Id) != mFrameAtDevice.end()) {
        ALOGE("%s(): V4L2 buffer %d already enqueued.", __func__, v4l2Id);
        onError();
        return;
    }
    mFrameAtDevice.insert(std::make_pair(v4l2Id, std::move(frame)));

    tryFetchVideoFrame();
}

std::optional<size_t> V4L2Decoder::getNumOutputBuffers() {
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    struct v4l2_control ctrl;
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.id = V4L2_CID_MIN_BUFFERS_FOR_CAPTURE;
    if (mDevice->ioctl(VIDIOC_G_CTRL, &ctrl) != 0) {
        ALOGE("ioctl() failed: VIDIOC_G_CTRL");
        return std::nullopt;
    }
    ALOGV("%s() V4L2_CID_MIN_BUFFERS_FOR_CAPTURE returns %u", __func__, ctrl.value);

    return ctrl.value + kNumExtraOutputBuffers;
}

std::optional<struct v4l2_format> V4L2Decoder::getFormatInfo() {
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    struct v4l2_format format;
    memset(&format, 0, sizeof(format));
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (mDevice->ioctl(VIDIOC_G_FMT, &format) != 0) {
        ALOGE("ioctl() failed: VIDIOC_G_FMT");
        return std::nullopt;
    }
    if (!decoder::validDimensions(format.fmt.pix_mp.width, format.fmt.pix_mp.height)) {
        ALOGE("Invalid CAPTURE dimensions %ux%u", format.fmt.pix_mp.width, format.fmt.pix_mp.height);
        return std::nullopt;
    }

    return format;
}

std::optional<v4l2_rect> V4L2Decoder::getVisibleRect() {
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    v4l2_selection selection = {};
    selection.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    selection.target = V4L2_SEL_TGT_COMPOSE;
    if (mDevice->ioctl(VIDIOC_G_SELECTION, &selection) == 0) {
        return selection.r;
    }
    v4l2_crop crop = {};
    crop.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (mDevice->ioctl(VIDIOC_G_CROP, &crop) == 0) {
        return crop.c;
    }
    ALOGW("Cannot query CAPTURE compose rectangle");
    return std::nullopt;
}

bool V4L2Decoder::sendV4L2DecoderCmd(bool start) {
    ALOGV("%s(start=%d)", __func__, start);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    struct v4l2_decoder_cmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd = start ? V4L2_DEC_CMD_START : V4L2_DEC_CMD_STOP;
    if (mDevice->ioctl(VIDIOC_DECODER_CMD, &cmd) != 0) {
        ALOGE("ioctl() VIDIOC_DECODER_CMD failed: start=%d", start);
        return false;
    }

    return true;
}

bool V4L2Decoder::tryV4L2DecoderCmd(bool start) {
    ALOGV("%s(start=%d)", __func__, start);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    struct v4l2_decoder_cmd cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd = start ? V4L2_DEC_CMD_START : V4L2_DEC_CMD_STOP;
    if (mDevice->ioctl(VIDIOC_TRY_DECODER_CMD, &cmd) != 0) {
        return false;
    }

    return true;
}

void V4L2Decoder::onError() {
    ALOGV("%s()", __func__);
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    setState(State::Error);
    mErrorCb.Run();
}

void V4L2Decoder::setState(State newState) {
    ALOGV("%s(%s)", __func__, StateToString(newState));
    ALOG_ASSERT(mTaskRunner->RunsTasksInCurrentSequence());

    if (mState == newState) return;
    if (mState == State::Error) {
        ALOGV("Already in Error state.");
        return;
    }

    switch (newState) {
    case State::Idle:
        break;
    case State::Decoding:
        break;
    case State::Draining:
        if (mState != State::Decoding) newState = State::Error;
        break;
    case State::Error:
        break;
    }

    ALOGI("Set state %s => %s", StateToString(mState), StateToString(newState));
    mState = newState;
}

// static
const char* V4L2Decoder::StateToString(State state) {
    switch (state) {
    case State::Idle:
        return "Idle";
    case State::Decoding:
        return "Decoding";
    case State::Draining:
        return "Draining";
    case State::Error:
        return "Error";
    }
}

}  // namespace android
