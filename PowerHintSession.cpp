/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#define LOG_TAG "QTI PowerHAL"

#include "PowerHintSession.h"
#include "utils.h"

#include <android-base/logging.h>
#include <errno.h>
#include <linux/sched.h>
#include <linux/types.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <thread>
#include <unordered_map>

using ::aidl::android::hardware::power::IPowerHintSession;
using ::aidl::android::hardware::power::SessionConfig;
using ::aidl::android::hardware::power::SessionHint;
using ::aidl::android::hardware::power::SessionMode;
using ::aidl::android::hardware::power::SessionTag;
using ::aidl::android::hardware::power::WorkDuration;

namespace {

#ifndef SCHED_FLAG_KEEP_POLICY
#define SCHED_FLAG_KEEP_POLICY 0x08
#endif
#ifndef SCHED_FLAG_KEEP_PARAMS
#define SCHED_FLAG_KEEP_PARAMS 0x10
#endif
#ifndef SCHED_FLAG_UTIL_CLAMP_MIN
#define SCHED_FLAG_UTIL_CLAMP_MIN 0x20
#endif
#ifndef SCHED_FLAG_KEEP_ALL
#define SCHED_FLAG_KEEP_ALL (SCHED_FLAG_KEEP_POLICY | SCHED_FLAG_KEEP_PARAMS)
#endif

struct sched_attr_local {
    __u32 size;
    __u32 sched_policy;
    __u64 sched_flags;
    __s32 sched_nice;
    __u32 sched_priority;
    __u64 sched_runtime;
    __u64 sched_deadline;
    __u64 sched_period;
    __u32 sched_util_min;
    __u32 sched_util_max;
};

constexpr uint32_t kUclampScale = 1024;
constexpr uint32_t kMaxSfUclampMin = 600;
constexpr uint32_t kMaxAppUclampMin = 512;
constexpr uint32_t kPipelineFloorUclamp = 128;
constexpr uint32_t kLoadUpFloorUclamp = 320;
constexpr uint32_t kLoadSpikeFloorUclamp = 512;
constexpr uint32_t kLoadDownStepUclamp = 128;

// PID constants modeled on Pixel power-libperfmgr (100us error units)
constexpr double kPidPo = 5.0;
constexpr double kPidPu = 3.0;
constexpr double kPidI = 0.001;
constexpr double kPidIHigh = 512.0;
constexpr double kPidILow = -120.0;
constexpr double kPidDo = 500.0;
constexpr double kPidDu = 0.0;
constexpr double kIntegralMax = kPidIHigh / kPidI;
constexpr double kIntegralMin = kPidILow / kPidI;

constexpr int64_t kPreferredRateNs = 2000000L;  // 2 ms (supports up to 120+ Hz)

std::atomic<int64_t> sNextSessionId{1};

bool isAdpfDebugEnabled() {
    char property[PROPERTY_VALUE_MAX];
    strlcpy(property, perf_get_property("vendor.debug.enable.adpf", "0").value, PROPERTY_VALUE_MAX);
    return atoi(property) == 1;
}

int setTaskUclampMin(int32_t tid, uint32_t uclampMin) {
    if (tid <= 0) return EINVAL;
    sched_attr_local attr = {};
    attr.size = sizeof(attr);
    attr.sched_flags = SCHED_FLAG_KEEP_ALL | SCHED_FLAG_UTIL_CLAMP_MIN;
    attr.sched_util_min = std::min(uclampMin, kUclampScale);
    if (syscall(__NR_sched_setattr, tid, &attr, 0) != 0) {
        return errno;
    }
    return 0;
}

class UclampSessionManager {
  public:
    static UclampSessionManager& instance() {
        static UclampSessionManager mgr;
        return mgr;
    }

    void updateSession(PowerHintSessionImpl* session, const std::vector<int32_t>& tids,
                       uint32_t uclampMin, std::chrono::milliseconds staleTimeout) {
        std::lock_guard<std::mutex> lock(mLock);
        auto& prevTids = mSessionTids[session];

        // Remove votes for threads no longer in this session
        for (int32_t oldTid : prevTids) {
            if (std::find(tids.begin(), tids.end(), oldTid) == tids.end()) {
                removeTidVoteLocked(session, oldTid);
            }
        }
        prevTids = tids;

        if (uclampMin == 0) {
            for (int32_t tid : tids) {
                removeTidVoteLocked(session, tid);
            }
            mSessionExpiry.erase(session);
            return;
        }

        for (int32_t tid : tids) {
            if (tid <= 0) continue;
            mTidVotes[tid][session] = uclampMin;
            applyEffectiveVoteLocked(tid);
        }

        mSessionExpiry[session] = std::chrono::steady_clock::now() + staleTimeout;
        mCv.notify_one();
    }

    void clearSession(PowerHintSessionImpl* session) {
        std::lock_guard<std::mutex> lock(mLock);
        clearSessionLocked(session);
    }

  private:
    UclampSessionManager() {
        std::thread(&UclampSessionManager::watchdogLoop, this).detach();
    }

    void removeTidVoteLocked(PowerHintSessionImpl* session, int32_t tid) {
        auto it = mTidVotes.find(tid);
        if (it == mTidVotes.end()) return;
        it->second.erase(session);
        if (it->second.empty()) {
            mTidVotes.erase(it);
        }
        applyEffectiveVoteLocked(tid);
    }

    void applyEffectiveVoteLocked(int32_t tid) {
        uint32_t target = 0;
        auto it = mTidVotes.find(tid);
        if (it != mTidVotes.end()) {
            for (const auto& kv : it->second) {
                target = std::max(target, kv.second);
            }
        }

        auto appliedIt = mLastApplied.find(tid);
        if (appliedIt != mLastApplied.end() && appliedIt->second == target) {
            return;
        }
        if (appliedIt == mLastApplied.end() && target == 0) {
            return;
        }

        int err = setTaskUclampMin(tid, target);
        if (err == 0) {
            if (target == 0) {
                mLastApplied.erase(tid);
            } else {
                mLastApplied[tid] = target;
            }
        } else if (err == ESRCH) {
            mLastApplied.erase(tid);
            mTidVotes.erase(tid);
        } else if (!mWarnedPerm) {
            mWarnedPerm = true;
            LOG(WARNING) << "sched_setattr(uclamp_min) failed for tid " << tid
                         << ", err=" << err;
        }
    }

    void clearSessionLocked(PowerHintSessionImpl* session) {
        auto sit = mSessionTids.find(session);
        if (sit != mSessionTids.end()) {
            for (int32_t tid : sit->second) {
                removeTidVoteLocked(session, tid);
            }
            mSessionTids.erase(sit);
        }
        mSessionExpiry.erase(session);
    }

    void watchdogLoop() {
        std::unique_lock<std::mutex> lock(mLock);
        while (true) {
            if (mSessionExpiry.empty()) {
                mCv.wait(lock, [this] { return !mSessionExpiry.empty(); });
            }

            auto now = std::chrono::steady_clock::now();
            auto earliest = std::chrono::steady_clock::time_point::max();
            std::vector<PowerHintSessionImpl*> expired;

            for (const auto& kv : mSessionExpiry) {
                if (kv.second <= now) {
                    expired.push_back(kv.first);
                } else if (kv.second < earliest) {
                    earliest = kv.second;
                }
            }

            for (PowerHintSessionImpl* s : expired) {
                clearSessionLocked(s);
            }

            if (!mSessionExpiry.empty() && earliest != std::chrono::steady_clock::time_point::max()) {
                mCv.wait_until(lock, earliest);
            }
        }
    }

    std::mutex mLock;
    std::condition_variable mCv;
    std::unordered_map<PowerHintSessionImpl*, std::vector<int32_t>> mSessionTids;
    std::unordered_map<int32_t, std::unordered_map<PowerHintSessionImpl*, uint32_t>> mTidVotes;
    std::unordered_map<int32_t, uint32_t> mLastApplied;
    std::unordered_map<PowerHintSessionImpl*, std::chrono::steady_clock::time_point> mSessionExpiry;
    bool mWarnedPerm = false;
};

}  // namespace

std::shared_ptr<IPowerHintSession> setPowerHintSession(int32_t tgid, int32_t uid,
                                                       const std::vector<int32_t>& threadIds,
                                                       int64_t durationNanos, SessionTag tag) {
    return ndk::SharedRefBase::make<PowerHintSessionImpl>(tgid, uid, threadIds, durationNanos, tag);
}

int64_t getSessionPreferredRate() {
    return kPreferredRateNs;
}

PowerHintSessionImpl::PowerHintSessionImpl(int32_t tgid, int32_t uid,
                                           const std::vector<int32_t>& threadIds,
                                           int64_t durationNanos, SessionTag tag)
    : mSessionId(sNextSessionId.fetch_add(1)),
      mTgid(tgid),
      mUid(uid),
      mTag(tag),
      mThreadIds(threadIds),
      mEnableDebug(isAdpfDebugEnabled()),
      mClosed(false),
      mActive(true),
      mPowerEfficiencyMode(false),
      mGraphicsPipelineMode(false),
      mTargetWorkDurationNanos(durationNanos > 0 ? durationNanos : -1),
      mIntegralError(0.0),
      mPreviousError(0.0),
      mHasPreviousError(false),
      mLastTimestampNanos(0),
      mLastUclamp(0) {}

PowerHintSessionImpl::~PowerHintSessionImpl() {
    close();
}

uint32_t PowerHintSessionImpl::maxUclampForTag() const {
    if (mTag == SessionTag::SURFACEFLINGER) {
        return kMaxSfUclampMin;
    }
    return kMaxAppUclampMin;
}

int64_t PowerHintSessionImpl::staleTimeoutMsLocked() const {
    if (mTargetWorkDurationNanos <= 0) {
        return 150;
    }
    int64_t targetMs = mTargetWorkDurationNanos / 1000000L;
    return std::clamp<int64_t>(targetMs * 2 + 50, 100, 500);
}

void PowerHintSessionImpl::applyUclampLocked(uint32_t uclampMin, int64_t staleTimeoutMs) {
    mLastUclamp = uclampMin;
    UclampSessionManager::instance().updateSession(
            this, mThreadIds, uclampMin, std::chrono::milliseconds(staleTimeoutMs));
}

ndk::ScopedAStatus PowerHintSessionImpl::updateTargetWorkDuration(int64_t in_targetDurationNanos) {
    if (in_targetDurationNanos <= 0) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }
    std::lock_guard<std::mutex> lock(mLock);
    if (mClosed) return ndk::ScopedAStatus::ok();

    if (mTargetWorkDurationNanos > 0) {
        int64_t diff = std::abs(in_targetDurationNanos - mTargetWorkDurationNanos);
        if (diff * 100 > mTargetWorkDurationNanos * 30) {
            mIntegralError = 0.0;
            mHasPreviousError = false;
        }
    }
    mTargetWorkDurationNanos = in_targetDurationNanos;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus PowerHintSessionImpl::reportActualWorkDuration(
        const std::vector<WorkDuration>& in_durations) {
    if (in_durations.empty()) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }
    std::lock_guard<std::mutex> lock(mLock);
    if (mClosed || !mActive || mTargetWorkDurationNanos <= 0) {
        return ndk::ScopedAStatus::ok();
    }
    if (mPowerEfficiencyMode) {
        applyUclampLocked(0, staleTimeoutMsLocked());
        return ndk::ScopedAStatus::ok();
    }

    double defaultDt =
            std::clamp(static_cast<double>(mTargetWorkDurationNanos) / 100000.0, 10.0, 1000.0);
    double lastErr = 0.0;
    double lastDeriv = 0.0;
    bool hadSample = false;

    for (const auto& sample : in_durations) {
        int64_t actualNs =
                (sample.cpuDurationNanos > 0) ? sample.cpuDurationNanos : sample.durationNanos;
        if (actualNs <= 0) continue;

        double dt = defaultDt;
        if (sample.timeStampNanos > 0 && mLastTimestampNanos > 0 &&
            sample.timeStampNanos > mLastTimestampNanos) {
            double rawDt = static_cast<double>(sample.timeStampNanos - mLastTimestampNanos) /
                           100000.0;
            if (rawDt >= 10.0 && rawDt <= 1000.0) {
                dt = rawDt;
            }
        }
        if (sample.timeStampNanos > 0) {
            mLastTimestampNanos = sample.timeStampNanos;
        }

        double err = static_cast<double>(actualNs - mTargetWorkDurationNanos) / 100000.0;
        mIntegralError = std::clamp(mIntegralError + err * dt, kIntegralMin, kIntegralMax);
        lastDeriv = mHasPreviousError ? ((err - mPreviousError) / dt) : 0.0;
        mPreviousError = err;
        mHasPreviousError = true;
        lastErr = err;
        hadSample = true;
    }

    if (!hadSample) {
        return ndk::ScopedAStatus::ok();
    }

    double pOut = (lastErr > 0.0 ? kPidPo : kPidPu) * lastErr;
    double iOut = kPidI * mIntegralError;
    double dOut = (lastDeriv > 0.0 ? kPidDo : kPidDu) * lastDeriv;
    double rawOut = pOut + iOut + dOut;

    uint32_t floorUclamp = mGraphicsPipelineMode ? kPipelineFloorUclamp : 0u;
    uint32_t maxUclamp = maxUclampForTag();
    uint32_t targetUclamp = static_cast<uint32_t>(
            std::clamp(rawOut, static_cast<double>(floorUclamp), static_cast<double>(maxUclamp)));

    if (mEnableDebug) {
        LOG(INFO) << "ADPF sid=" << mSessionId << " tag=" << static_cast<int32_t>(mTag)
                  << " err=" << lastErr << " out=" << rawOut << " uclamp=" << targetUclamp;
    }

    applyUclampLocked(targetUclamp, staleTimeoutMsLocked());
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus PowerHintSessionImpl::pause() {
    std::lock_guard<std::mutex> lock(mLock);
    if (mClosed) return ndk::ScopedAStatus::ok();
    mActive = false;
    mIntegralError = 0.0;
    mHasPreviousError = false;
    mLastUclamp = 0;
    UclampSessionManager::instance().clearSession(this);
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus PowerHintSessionImpl::resume() {
    std::lock_guard<std::mutex> lock(mLock);
    if (mClosed) return ndk::ScopedAStatus::ok();
    mActive = true;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus PowerHintSessionImpl::close() {
    std::lock_guard<std::mutex> lock(mLock);
    if (mClosed) return ndk::ScopedAStatus::ok();
    mClosed = true;
    mActive = false;
    mLastUclamp = 0;
    UclampSessionManager::instance().clearSession(this);
    mThreadIds.clear();
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus PowerHintSessionImpl::sendHint(SessionHint hint) {
    std::lock_guard<std::mutex> lock(mLock);
    if (mClosed || !mActive) return ndk::ScopedAStatus::ok();
    if (mPowerEfficiencyMode && hint != SessionHint::CPU_LOAD_RESET &&
        hint != SessionHint::POWER_EFFICIENCY) {
        return ndk::ScopedAStatus::ok();
    }

    uint32_t maxUclamp = maxUclampForTag();
    switch (hint) {
        case SessionHint::CPU_LOAD_UP: {
            uint32_t next = std::min(std::max(mLastUclamp, kLoadUpFloorUclamp), maxUclamp);
            applyUclampLocked(next, 150);
            break;
        }
        case SessionHint::CPU_LOAD_SPIKE: {
            uint32_t next = std::min(std::max(mLastUclamp, kLoadSpikeFloorUclamp), maxUclamp);
            applyUclampLocked(next, 150);
            break;
        }
        case SessionHint::CPU_LOAD_DOWN: {
            uint32_t next = (mLastUclamp > kLoadDownStepUclamp)
                                    ? (mLastUclamp - kLoadDownStepUclamp)
                                    : 0u;
            applyUclampLocked(next, staleTimeoutMsLocked());
            break;
        }
        case SessionHint::CPU_LOAD_RESET:
        case SessionHint::CPU_LOAD_RESUME:
        case SessionHint::POWER_EFFICIENCY:
            mIntegralError = 0.0;
            mHasPreviousError = false;
            applyUclampLocked(0, staleTimeoutMsLocked());
            break;
        case SessionHint::GPU_LOAD_UP:
        case SessionHint::GPU_LOAD_DOWN:
        case SessionHint::GPU_LOAD_RESET:
        case SessionHint::GPU_LOAD_SPIKE:
        default:
            break;
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus PowerHintSessionImpl::setThreads(const std::vector<int32_t>& threadIds) {
    if (threadIds.empty()) {
        LOG(ERROR) << "Threads list is empty";
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }
    std::lock_guard<std::mutex> lock(mLock);
    if (mClosed) return ndk::ScopedAStatus::ok();
    UclampSessionManager::instance().clearSession(this);
    mThreadIds = threadIds;
    mIntegralError = 0.0;
    mHasPreviousError = false;
    mLastUclamp = 0;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus PowerHintSessionImpl::setMode(SessionMode mode, bool enabled) {
    std::lock_guard<std::mutex> lock(mLock);
    if (mClosed) return ndk::ScopedAStatus::ok();
    switch (mode) {
        case SessionMode::POWER_EFFICIENCY:
            mPowerEfficiencyMode = enabled;
            if (enabled) {
                applyUclampLocked(0, staleTimeoutMsLocked());
            }
            break;
        case SessionMode::GRAPHICS_PIPELINE:
            mGraphicsPipelineMode = enabled;
            if (!enabled && mLastUclamp <= kPipelineFloorUclamp) {
                applyUclampLocked(0, staleTimeoutMsLocked());
            }
            break;
        default:
            break;
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus PowerHintSessionImpl::getSessionConfig(SessionConfig* _aidl_return) {
    _aidl_return->id = mSessionId;
    return ndk::ScopedAStatus::ok();
}
