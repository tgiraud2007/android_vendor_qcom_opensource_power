/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#define LOG_TAG "QTI PowerHAL"

#include "PowerHintSession.h"
#include "power-common.h"
#include "utils.h"

#include <android-base/logging.h>
#include <cutils/properties.h>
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
constexpr uint32_t kUclampReset = UINT32_MAX;
constexpr uint32_t kMaxSfUclampMin = 768;
constexpr uint32_t kMaxAppUclampMin = 768;
constexpr uint32_t kPipelineFloorUclamp = 288;
constexpr uint32_t kLoadResetFloorUclamp = 320;
constexpr uint32_t kLoadUpFloorUclamp = 384;
constexpr uint32_t kLoadSpikeFloorUclamp = 576;
constexpr uint32_t kLoadDownStepUclamp = 128;

constexpr int kGpuLoadUpFreqMhz = 364;
constexpr int kGpuLoadUpDurationMs = 120;
constexpr int kGpuLoadSpikeFreqMhz = 439;
constexpr int kGpuLoadSpikeDurationMs = 150;

// Positional PID constants in millisecond error units (uclamp_min = I + P + D):
// - I accumulates per reported frame (asymmetric ramp-up / decay, clamped to
//   [0, maxUclamp]) so batches of N frames integrate all N samples without 1/N
//   attenuation and steady workloads hold their floor without double-integrating P.
// - P and D respond directly to the latest frame error and frame-to-frame jump.
constexpr double kPidPo = 50.0;
constexpr double kPidPu = 25.0;
constexpr double kPidIo = 18.0;
constexpr double kPidIu = 4.0;
constexpr double kPidDo = 25.0;
constexpr double kPidDu = 0.0;

constexpr int64_t kPreferredRateNs = 2000000L;  // 2 ms (supports up to 120+ Hz)

int64_t nowMonotonicMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
}

std::atomic<int64_t> sNextSessionId{1};

bool isAdpfDebugEnabled() {
    char property[PROPERTY_VALUE_MAX];
    property_get("vendor.debug.enable.adpf", property, "0");
    return atoi(property) == 1;
}

int setTaskUclampMin(int32_t tid, uint32_t uclampMin) {
    if (tid <= 0) return EINVAL;
    sched_attr_local attr = {};
    attr.size = sizeof(attr);
    attr.sched_flags = SCHED_FLAG_KEEP_ALL | SCHED_FLAG_UTIL_CLAMP_MIN;
    // Pass UINT32_MAX (-1) when clearing so kernel uclamp_reset() clears
    // user_defined and restores sched_util_clamp_min_rt_default (128) on RT
    // tasks and 0 on CFS tasks instead of clobbering RT floor to 0.
    attr.sched_util_min = (uclampMin == 0) ? kUclampReset : std::min(uclampMin, kUclampScale);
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

        if (uclampMin > 0) {
            uclampMin = std::clamp<uint32_t>(((uclampMin + 8u) / 16u) * 16u, 16u, kUclampScale);
        }

        for (int32_t tid : tids) {
            if (tid <= 0) continue;
            mTidVotes[tid][session] = uclampMin;
            applyEffectiveVoteLocked(tid);
        }

        const bool wasEmpty = mSessionExpiry.empty();
        const auto expiry = std::chrono::steady_clock::now() + staleTimeout;
        mSessionExpiry[session] = expiry;
        if (wasEmpty || expiry < mNextWakeup) {
            mCv.notify_one();
        }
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
                mNextWakeup = std::chrono::steady_clock::time_point::max();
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
                mNextWakeup = earliest;
                mCv.wait_until(lock, earliest);
            } else {
                mNextWakeup = std::chrono::steady_clock::time_point::max();
            }
        }
    }

    std::mutex mLock;
    std::condition_variable mCv;
    std::unordered_map<PowerHintSessionImpl*, std::vector<int32_t>> mSessionTids;
    std::unordered_map<int32_t, std::unordered_map<PowerHintSessionImpl*, uint32_t>> mTidVotes;
    std::unordered_map<int32_t, uint32_t> mLastApplied;
    std::unordered_map<PowerHintSessionImpl*, std::chrono::steady_clock::time_point> mSessionExpiry;
    std::chrono::steady_clock::time_point mNextWakeup =
            std::chrono::steady_clock::time_point::max();
    bool mWarnedPerm = false;
};

class GpuHintSessionManager {
  public:
    static GpuHintSessionManager& instance() {
        static GpuHintSessionManager mgr;
        return mgr;
    }

    void vote(const PowerHintSessionImpl* session, int freqMhz, int durationMs) {
        std::lock_guard<std::mutex> lock(mLock);
        const auto now = std::chrono::steady_clock::now();
        if (freqMhz <= 0 || durationMs <= 0) {
            if (mVotes.erase(session) == 0) {
                return;
            }
        } else {
            mVotes[session] = {freqMhz, now + std::chrono::milliseconds(durationMs)};
        }
        applyMaxVoteLocked(now);
    }

    void clearSession(const PowerHintSessionImpl* session) {
        vote(session, 0, 0);
    }

  private:
    struct GpuVote {
        int freqMhz;
        std::chrono::steady_clock::time_point expiry;
    };

    void applyMaxVoteLocked(std::chrono::steady_clock::time_point now) {
        int maxFreq = 0;
        int maxRemainingMs = 0;
        for (auto it = mVotes.begin(); it != mVotes.end();) {
            if (it->second.expiry <= now) {
                it = mVotes.erase(it);
                continue;
            }
            const int remMs = static_cast<int>(
                    std::chrono::duration_cast<std::chrono::milliseconds>(it->second.expiry - now)
                            .count());
            if (it->second.freqMhz > maxFreq ||
                (it->second.freqMhz == maxFreq && remMs > maxRemainingMs)) {
                maxFreq = it->second.freqMhz;
                maxRemainingMs = remMs;
            }
            ++it;
        }

        if (maxFreq > 0 && maxRemainingMs > 0) {
            process_gpu_load_hint(maxFreq, maxRemainingMs);
        } else {
            process_gpu_load_hint(0, 0);
        }
    }

    std::mutex mLock;
    std::unordered_map<const PowerHintSessionImpl*, GpuVote> mVotes;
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
      mLastUpdateMonotonicMs(0),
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
    mLastUpdateMonotonicMs = nowMonotonicMs();
    UclampSessionManager::instance().updateSession(
            this, mThreadIds, uclampMin, std::chrono::milliseconds(staleTimeoutMs));
}

void PowerHintSessionImpl::resetIfStaleLocked(int64_t staleTimeoutMs, uint32_t floorUclamp) {
    int64_t nowMs = nowMonotonicMs();
    if (mLastUpdateMonotonicMs > 0 && (nowMs - mLastUpdateMonotonicMs) > staleTimeoutMs) {
        mLastUclamp = floorUclamp;
        mIntegralError = 0.0;
        mHasPreviousError = false;
    }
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
    int64_t staleTimeoutMs = staleTimeoutMsLocked();
    if (mPowerEfficiencyMode) {
        mIntegralError = 0.0;
        mHasPreviousError = false;
        applyUclampLocked(0, staleTimeoutMs);
        return ndk::ScopedAStatus::ok();
    }

    uint32_t floorUclamp = mGraphicsPipelineMode ? kPipelineFloorUclamp : 0u;
    uint32_t maxUclamp = maxUclampForTag();

    // If the session went stale while idle, watchdog cleared our uclamp vote.
    resetIfStaleLocked(staleTimeoutMs, floorUclamp);

    double lastErrMs = 0.0;
    double lastDerivMs = 0.0;
    int sampleCount = 0;

    for (const auto& sample : in_durations) {
        int64_t actualNs =
                (sample.cpuDurationNanos > 0) ? sample.cpuDurationNanos : sample.durationNanos;
        if (actualNs <= 0) continue;

        if (sample.timeStampNanos > 0) {
            mLastTimestampNanos = sample.timeStampNanos;
        }

        double errMs = static_cast<double>(actualNs - mTargetWorkDurationNanos) / 1000000.0;
        mIntegralError = std::clamp(mIntegralError + (errMs > 0.0 ? kPidIo : kPidIu) * errMs, 0.0,
                                    static_cast<double>(maxUclamp));
        if (mHasPreviousError) {
            lastDerivMs = errMs - mPreviousError;
        } else {
            lastDerivMs = 0.0;
        }
        mPreviousError = errMs;
        mHasPreviousError = true;
        lastErrMs = errMs;
        sampleCount++;
    }

    if (sampleCount == 0) {
        return ndk::ScopedAStatus::ok();
    }

    double pOut = (lastErrMs > 0.0 ? kPidPo : kPidPu) * lastErrMs;
    double dOut = (lastDerivMs > 0.0 ? kPidDo : kPidDu) * lastDerivMs;
    double pidOut = std::clamp(mIntegralError + pOut + dOut, static_cast<double>(floorUclamp),
                               static_cast<double>(maxUclamp));
    uint32_t targetUclamp = static_cast<uint32_t>(pidOut);

    if (mEnableDebug) {
        LOG(INFO) << "ADPF sid=" << mSessionId << " tag=" << static_cast<int32_t>(mTag)
                  << " errMs=" << lastErrMs << " i=" << mIntegralError << " p=" << pOut
                  << " d=" << dOut << " uclamp=" << targetUclamp;
    }

    applyUclampLocked(targetUclamp, staleTimeoutMs);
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
    GpuHintSessionManager::instance().clearSession(this);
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
    mIntegralError = 0.0;
    mLastUclamp = 0;
    UclampSessionManager::instance().clearSession(this);
    GpuHintSessionManager::instance().clearSession(this);
    mThreadIds.clear();
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus PowerHintSessionImpl::sendHint(SessionHint hint) {
    std::lock_guard<std::mutex> lock(mLock);
    if (mClosed || !mActive) return ndk::ScopedAStatus::ok();
    if (mPowerEfficiencyMode && hint != SessionHint::POWER_EFFICIENCY) {
        return ndk::ScopedAStatus::ok();
    }

    uint32_t maxUclamp = maxUclampForTag();
    int64_t staleTimeoutMs = staleTimeoutMsLocked();
    uint32_t floorUclamp = mGraphicsPipelineMode ? kPipelineFloorUclamp : 0u;
    resetIfStaleLocked(staleTimeoutMs, floorUclamp);
    switch (hint) {
        case SessionHint::CPU_LOAD_UP: {
            uint32_t next = std::min(std::max(mLastUclamp, kLoadUpFloorUclamp), maxUclamp);
            mIntegralError = std::max(mIntegralError, static_cast<double>(next));
            applyUclampLocked(next, staleTimeoutMs);
            break;
        }
        case SessionHint::CPU_LOAD_SPIKE: {
            uint32_t next = std::min(std::max(mLastUclamp, kLoadSpikeFloorUclamp), maxUclamp);
            mIntegralError = std::max(mIntegralError, static_cast<double>(next));
            applyUclampLocked(next, staleTimeoutMs);
            break;
        }
        case SessionHint::CPU_LOAD_DOWN: {
            uint32_t next = (mLastUclamp > kLoadDownStepUclamp)
                                    ? (mLastUclamp - kLoadDownStepUclamp)
                                    : 0u;
            next = std::max(next, floorUclamp);
            mIntegralError = static_cast<double>(next);
            applyUclampLocked(next, staleTimeoutMs);
            break;
        }
        case SessionHint::CPU_LOAD_RESET:
        case SessionHint::CPU_LOAD_RESUME: {
            // HWUI sends CPU_LOAD_RESET on the first frame after idle (scroll start):
            // pre-boost instead of dropping uclamp to 0, matching Pixel power-libperfmgr.
            mHasPreviousError = false;
            uint32_t next = std::min(std::max(mLastUclamp, kLoadResetFloorUclamp), maxUclamp);
            mIntegralError = static_cast<double>(next);
            applyUclampLocked(next, staleTimeoutMs);
            break;
        }
        case SessionHint::POWER_EFFICIENCY:
            mIntegralError = 0.0;
            mHasPreviousError = false;
            applyUclampLocked(0, staleTimeoutMs);
            GpuHintSessionManager::instance().clearSession(this);
            break;
        case SessionHint::GPU_LOAD_UP:
            GpuHintSessionManager::instance().vote(this, kGpuLoadUpFreqMhz, kGpuLoadUpDurationMs);
            break;
        case SessionHint::GPU_LOAD_SPIKE:
            GpuHintSessionManager::instance().vote(this, kGpuLoadSpikeFreqMhz,
                                                   kGpuLoadSpikeDurationMs);
            break;
        case SessionHint::GPU_LOAD_DOWN:
        case SessionHint::GPU_LOAD_RESET:
            GpuHintSessionManager::instance().clearSession(this);
            break;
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
                mIntegralError = 0.0;
                mHasPreviousError = false;
                applyUclampLocked(0, staleTimeoutMsLocked());
                GpuHintSessionManager::instance().clearSession(this);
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
