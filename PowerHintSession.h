/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef __POWERHINTSESSION__
#define __POWERHINTSESSION__

#include <aidl/android/hardware/power/BnPowerHintSession.h>
#include <aidl/android/hardware/power/SessionHint.h>
#include <aidl/android/hardware/power/SessionMode.h>
#include <aidl/android/hardware/power/SessionTag.h>
#include <aidl/android/hardware/power/WorkDuration.h>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

std::shared_ptr<aidl::android::hardware::power::IPowerHintSession> setPowerHintSession(
        int32_t tgid, int32_t uid, const std::vector<int32_t>& threadIds, int64_t durationNanos,
        aidl::android::hardware::power::SessionTag tag =
                aidl::android::hardware::power::SessionTag::OTHER);
int64_t getSessionPreferredRate();

class PowerHintSessionImpl : public aidl::android::hardware::power::BnPowerHintSession {
  public:
    explicit PowerHintSessionImpl(int32_t tgid, int32_t uid, const std::vector<int32_t>& threadIds,
                                  int64_t durationNanos,
                                  aidl::android::hardware::power::SessionTag tag);
    ~PowerHintSessionImpl();
    ndk::ScopedAStatus updateTargetWorkDuration(int64_t targetDurationNanos) override;
    ndk::ScopedAStatus reportActualWorkDuration(
            const std::vector<aidl::android::hardware::power::WorkDuration>& durations) override;
    ndk::ScopedAStatus pause() override;
    ndk::ScopedAStatus resume() override;
    ndk::ScopedAStatus close() override;
    ndk::ScopedAStatus sendHint(aidl::android::hardware::power::SessionHint hint) override;
    ndk::ScopedAStatus setThreads(const std::vector<int32_t>& threadIds) override;
    ndk::ScopedAStatus setMode(aidl::android::hardware::power::SessionMode mode,
                               bool enabled) override;
    ndk::ScopedAStatus getSessionConfig(
            aidl::android::hardware::power::SessionConfig* _aidl_return) override;

  private:
    void applyUclampLocked(uint32_t uclampMin, int64_t staleTimeoutMs);
    void resetIfStaleLocked(int64_t staleTimeoutMs, uint32_t floorUclamp);
    uint32_t maxUclampForTag() const;
    int64_t staleTimeoutMsLocked() const;

    std::mutex mLock;
    int64_t mSessionId;
    int32_t mTgid;
    int32_t mUid;
    aidl::android::hardware::power::SessionTag mTag;
    std::vector<int32_t> mThreadIds;

    bool mEnableDebug;
    bool mClosed;
    bool mActive;
    bool mPowerEfficiencyMode;
    bool mGraphicsPipelineMode;

    int64_t mTargetWorkDurationNanos;
    double mPidUclamp;
    double mIntegralError;
    double mPreviousError;
    bool mHasPreviousError;
    int64_t mLastTimestampNanos;
    int64_t mLastUpdateMonotonicMs;
    uint32_t mLastUclamp;
};
#endif /* __POWERHINTSESSION__ */
