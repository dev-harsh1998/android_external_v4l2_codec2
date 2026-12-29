// SPDX-License-Identifier: BSD-3-Clause

#include <v4l2_codec2/components/DecodeComponent.h>

#include <base/message_loop/message_loop.h>
#include <base/run_loop.h>
#include <gtest/gtest.h>

namespace android {
namespace {

class DeferredDecoder final : public VideoDecoder {
public:
    void decode(std::unique_ptr<ConstBitstreamBuffer>, DecodeCB) override { FAIL(); }
    void drain(DecodeCB cb) override { completions.push(std::move(cb)); }
    // Simulate a completion already posted to the task runner at flush time.
    void flush() override {}

    std::queue<DecodeCB> completions;
};

class RecordingListener final : public C2Component::Listener {
public:
    void onWorkDone_nb(std::weak_ptr<C2Component>,
                       std::list<std::unique_ptr<C2Work>> works) override {
        done.splice(done.end(), works);
    }
    void onError_nb(std::weak_ptr<C2Component>, uint32_t error) override {
        ASSERT_NE(0u, expectedError);
        EXPECT_EQ(expectedError, error);
        expectedError = 0;
    }
    void onTripped_nb(std::weak_ptr<C2Component>,
                      std::vector<std::shared_ptr<C2SettingResult>>) override { FAIL(); }

    std::list<std::unique_ptr<C2Work>> done;
    uint32_t expectedError = 0;
};

// Drive the decoder sequence synchronously to exercise both sides of a flush
// without relying on scheduler timing or a physical V4L2 device.
class TestComponent final : public DecodeComponent {
public:
    TestComponent(::base::MessageLoop& loop, std::shared_ptr<RecordingListener> listener)
          : DecodeComponent(0, "c2.v4l2.vp9.decoder", 0,
                            std::make_shared<DecodeInterface>(
                                    "c2.v4l2.vp9.decoder", std::make_shared<C2ReflectorHelper>(),
                                    SupportedCapabilities{.codec = VideoCodec::VP9})) {
        mDecoderTaskRunner = loop.task_runner();
        mWeakThis = mWeakThisFactory.GetWeakPtr();
        mDecoder = std::make_unique<DeferredDecoder>();
        mListener = std::move(listener);
        mComponentState.store(ComponentState::RUNNING);
    }

    void startTask(c2_status_t*, ::base::WaitableEvent*) override { FAIL(); }
    void flushNow() {
        ++mPendingFlushes;
        flushTask();
    }

    size_t drains() const { return static_cast<DeferredDecoder&>(*mDecoder).completions.size(); }

    void queueEos(uint32_t id) {
        auto work = makeWork(id, C2FrameData::FLAG_END_OF_STREAM);
        queueTask(std::move(work));
    }

    void finishOldestDrain() {
        auto& queue = static_cast<DeferredDecoder&>(*mDecoder).completions;
        ASSERT_FALSE(queue.empty());
        auto done = std::move(queue.front());
        queue.pop();
        std::move(done).Run(VideoDecoder::DecodeStatus::kOk);
    }

    void abortInput(uint32_t id) {
        auto work = makeWork(id, C2FrameData::FLAG_CODEC_CONFIG);
        work->input.buffers.emplace_back(nullptr);
        mWorksAtDecoder.emplace(id, std::move(work));
        mOutputBitstreamIds.push(id);
        onDecodeDone(id, VideoDecoder::DecodeStatus::kAborted);
    }

    void queueConfigEos(uint32_t id) {
        // A previous input without a picture is still waiting at drain time.
        auto previous = makeWork(id - 1, static_cast<C2FrameData::flags_t>(0));
        previous->input.buffers.emplace_back(nullptr);
        mWorksAtDecoder.emplace(id - 1, std::move(previous));
        auto work = makeWork(id, static_cast<C2FrameData::flags_t>(
                                         C2FrameData::FLAG_CODEC_CONFIG |
                                         C2FrameData::FLAG_END_OF_STREAM));
        work->input.buffers.emplace_back(nullptr);
        mWorksAtDecoder.emplace(id, std::move(work));
        onDecodeDone(id, VideoDecoder::DecodeStatus::kOk);
        EXPECT_TRUE(mOutputBitstreamIds.empty());
        mIsDraining = true;
    }

    using DecodeComponent::onDrainDone;
    using DecodeComponent::pumpPendingWorks;

    bool empty() const {
        return mWorksAtDecoder.empty() && mPendingWorks.empty() && mOutputBitstreamIds.empty() &&
               !mIsDraining;
    }

private:
    static std::unique_ptr<C2Work> makeWork(uint32_t id, C2FrameData::flags_t flags) {
        auto work = std::make_unique<C2Work>();
        work->input.flags = flags;
        work->input.ordinal.frameIndex = id;
        work->worklets.push_back(std::make_unique<C2Worklet>());
        return work;
    }
};

TEST(DecoderFlush, LateDrainCannotCompleteReusedId) {
    ::base::MessageLoop loop;
    auto listener = std::make_shared<RecordingListener>();
    auto component = std::make_shared<TestComponent>(loop, listener);
    component->queueEos(7);
    component->queueEos(8);  // Waiting behind the first drain.
    component->flushNow();
    EXPECT_TRUE(component->empty());
    ASSERT_EQ(2u, listener->done.size());
    for (const auto& work : listener->done) EXPECT_EQ(C2_NOT_FOUND, work->result);
    component->queueEos(7);
    component->finishOldestDrain();
    EXPECT_EQ(2u, listener->done.size());
    component->finishOldestDrain();
    ASSERT_EQ(3u, listener->done.size());
    EXPECT_EQ(C2_OK, listener->done.back()->result);
    EXPECT_EQ(C2FrameData::FLAG_END_OF_STREAM,
              listener->done.back()->worklets.front()->output.flags);
    EXPECT_TRUE(component->empty());
}

TEST(DecoderFlush, AbortedInputReturnedOnceByFlush) {
    ::base::MessageLoop loop;
    auto listener = std::make_shared<RecordingListener>();
    auto component = std::make_shared<TestComponent>(loop, listener);
    component->abortInput(5);
    EXPECT_TRUE(listener->done.empty());
    component->flushNow();
    component->flushNow();
    EXPECT_TRUE(component->empty());
    ASSERT_EQ(1u, listener->done.size());
    EXPECT_EQ(C2_NOT_FOUND, listener->done.front()->result);
    EXPECT_EQ(0u, listener->done.front()->workletsProcessed);
}

TEST(DecoderFlush, SkipHardwareForWorkAlreadyCoveredByAFlush) {
    ::base::MessageLoop loop;
    auto listener = std::make_shared<RecordingListener>();
    auto component = std::make_shared<TestComponent>(loop, listener);
    std::list<std::unique_ptr<C2Work>> flushed;
    ASSERT_EQ(C2_OK, component->flush_sm(C2Component::FLUSH_COMPONENT, &flushed));
    component->queueEos(1);  // A queueTask already running ahead of the flush.
    ASSERT_EQ(C2_OK, component->flush_sm(C2Component::FLUSH_COMPONENT, &flushed));
    EXPECT_EQ(0u, component->drains());
    ::base::RunLoop().RunUntilIdle();
    ASSERT_EQ(1u, listener->done.size());
    EXPECT_EQ(C2_NOT_FOUND, listener->done.front()->result);
    component->queueEos(2);
    ASSERT_EQ(1u, component->drains());
    component->finishOldestDrain();
    ASSERT_EQ(2u, listener->done.size());
    EXPECT_EQ(C2_OK, listener->done.back()->result);
}

TEST(DecoderFlush, RejectedDuplicateLeavesOriginalForFlush) {
    ::base::MessageLoop loop;
    auto listener = std::make_shared<RecordingListener>();
    auto component = std::make_shared<TestComponent>(loop, listener);
    component->abortInput(5);
    listener->expectedError = static_cast<uint32_t>(C2_BAD_VALUE);
    component->queueEos(5);
    ASSERT_EQ(0u, listener->expectedError);
    ASSERT_EQ(1u, listener->done.size());
    EXPECT_EQ(C2_BAD_VALUE, listener->done.front()->result);
    EXPECT_EQ(C2FrameData::FLAG_END_OF_STREAM, listener->done.front()->input.flags);
    component->flushNow();
    ASSERT_EQ(2u, listener->done.size());
    EXPECT_EQ(C2_NOT_FOUND, listener->done.back()->result);
    EXPECT_EQ(C2FrameData::FLAG_CODEC_CONFIG, listener->done.back()->input.flags);
    EXPECT_TRUE(component->empty());
}

TEST(DecoderFlush, ConfigEosDoesNotBlockPicturesOrDiscardNextStream) {
    ::base::MessageLoop loop;
    auto listener = std::make_shared<RecordingListener>();
    auto component = std::make_shared<TestComponent>(loop, listener);
    component->queueConfigEos(5);
    component->queueEos(6);
    component->onDrainDone(VideoDecoder::DecodeStatus::kOk);
    ASSERT_EQ(2u, listener->done.size());
    EXPECT_EQ(C2_NOT_FOUND, listener->done.front()->result);
    EXPECT_EQ(C2_OK, listener->done.back()->result);
    EXPECT_EQ(5u, listener->done.back()->input.ordinal.frameIndex.peeku());
    component->pumpPendingWorks();
    component->finishOldestDrain();
    ASSERT_EQ(3u, listener->done.size());
    EXPECT_EQ(C2_OK, listener->done.back()->result);
    EXPECT_EQ(6u, listener->done.back()->input.ordinal.frameIndex.peeku());
    EXPECT_TRUE(component->empty());
}

}  // namespace
}  // namespace android
