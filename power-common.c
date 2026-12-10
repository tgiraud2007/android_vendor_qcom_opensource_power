/*
 * Copyright (c) 2012-2019, The Linux Foundation. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 * *    * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above
 *       copyright notice, this list of conditions and the following
 *       disclaimer in the documentation and/or other materials provided
 *       with the distribution.
 *     * Neither the name of The Linux Foundation nor the names of its
 *       contributors may be used to endorse or promote products derived
 *       from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED "AS IS" AND ANY EXPRESS OR IMPLIED
 * WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
 * BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
 * OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
 * IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

//#define LOG_NDEBUG 0

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <pthread.h>

#define LOG_TAG "QTI PowerHAL"
#include <cutils/properties.h>
#include <hardware/hardware.h>
#include <hardware/power.h>
#include <log/log.h>

#include "hint-data.h"
#include "performance.h"
#include "power-common.h"
#include "utils.h"

#define MAX_LENGTH 64

static struct hint_handles handles[NUM_HINTS];
static bool sustained_perf_modes[2] = {false, false};
static pthread_mutex_t hint_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t launch_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t interactive_lock = PTHREAD_MUTEX_INITIALIZER;
static int handleER = 0;
static pthread_mutex_t er_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t fling_lock = PTHREAD_MUTEX_INITIALIZER;
static int fling_handle = -1;
static struct timespec fling_ts = {0, 0};
static int fling_duration_ms = 0;
static int fling_type = SCROLL_VERTICAL;
static pthread_mutex_t gpu_hint_lock = PTHREAD_MUTEX_INITIALIZER;
static int gpu_hint_handle = 0;
static int gpu_hint_freq = 0;
static struct timespec gpu_hint_ts = {0, 0};

static const char* kDynamicFpsPath =
        "/sys/devices/platform/soc/soc:qcom,dsi-display-primary/dynamic_fps";
static pthread_t fps_tid;
static pthread_once_t fps_once = PTHREAD_ONCE_INIT;

static const char* fb_idle_paths[] = {"/sys/class/drm/card0/device/idle_state",
                                      "/sys/class/graphics/fb0/idle_state"};

static pthread_t tid;
static pthread_once_t once = PTHREAD_ONCE_INIT;
static pthread_cond_t interaction_cond = PTHREAD_COND_INITIALIZER;
static pthread_mutex_t interaction_lock = PTHREAD_MUTEX_INITIALIZER;

static enum INTERACTION_STATE mState = INTERACTION_STATE_UNINITIALIZED;

static int mIdleFd = 0;
static int mEventFd = 0;

const int kWaitDuration = 100;            /* ms */
const int kMaxLaunchDuration = 5000;      /* ms */
const int kMaxInteractiveDuration = 5000; /* ms */
const int kMinInteractiveDuration = 450;  /* ms */

static struct timespec s_previous_boost_timespec;
static int s_previous_duration = 0;
static int prev_interaction_handle = -1;

int process_boost(int hint_id, int duration, int type) {
    ALOGV("%s: acquiring perf lock", __func__);
    int boost_handle = perf_hint_enable_with_type(hint_id, duration, type);
    if (!CHECK_HANDLE(boost_handle)) {
        ALOGE("Failed process_boost for boost_handle");
    }
    return boost_handle;
}

bool release_boost(int boost_handle) {
    ALOGV("%s: releasing perf lock %i", __func__, boost_handle);
    if (CHECK_HANDLE(boost_handle)) {
        release_request(boost_handle);
        return true;
    }
    return false;
}

int fb_idle_open(void) {
    int fd;
    int n = sizeof(fb_idle_paths) / sizeof(fb_idle_paths[0]);
    for (int i = 0; i < n; i++) {
        const char* path = fb_idle_paths[i];
        fd = open(path, O_RDONLY);
        if (fd >= 0)
            return fd;
    }
    ALOGI("No fb idle state sysfs node (%d); using direct interaction boost", errno);
    return -1;
}

void release() {
    pthread_mutex_lock(&interaction_lock);
    if (mState == INTERACTION_STATE_WAITING) {
        if (release_boost(prev_interaction_handle)) {
            prev_interaction_handle = -1;
        }
        mState = INTERACTION_STATE_IDLE;
    } else {
        // clear any wait aborts pending in event fd
        uint64_t val;
        ssize_t ret = read(mEventFd, &val, sizeof(val));

        ALOGW_IF(ret < 0, "%s: failed to clear eventfd (%zd, %d)",
                 __func__, ret, errno);
    }
    pthread_mutex_unlock(&interaction_lock);
}

void abortWaitLocked() {
    uint64_t val = 1;
    ssize_t ret = write(mEventFd, &val, sizeof(val));
    if (ret != sizeof(val))
        ALOGW("Unable to write to event fd (%zd)", ret);
}

void waitForIdle(int32_t wait_ms, int32_t timeout_ms) {
    char data[MAX_LENGTH];
    ssize_t ret;
    struct pollfd pfd[2];

    ALOGV("%s: wait:%d timeout:%d", __func__, wait_ms, timeout_ms);

    pfd[0].fd = mEventFd;
    pfd[0].events = POLLIN;
    pfd[1].fd = mIdleFd;
    pfd[1].events = POLLPRI | POLLERR;

    ret = poll(pfd, 1, wait_ms);
    if (ret > 0) {
        ALOGV("%s: wait aborted", __func__);
        return;
    } else if (ret < 0) {
        ALOGE("%s: error in poll while waiting", __func__);
        return;
    }

    ret = pread(mIdleFd, data, sizeof(data), 0);
    if (!ret) {
        ALOGE("%s: Unexpected EOF!", __func__);
        return;
    }

    if (!strncmp(data, "idle", 4)) {
        ALOGV("%s: already idle", __func__);
        return;
    }

    ret = poll(pfd, 2, timeout_ms);
    if (ret < 0)
        ALOGE("%s: Error on waiting for idle (%zd)", __func__, ret);
    else if (ret == 0)
        ALOGV("%s: timed out waiting for idle", __func__);
    else if (pfd[0].revents)
        ALOGV("%s: wait for idle aborted", __func__);
    else if (pfd[1].revents)
        ALOGV("%s: idle detected", __func__);
}

void* interaction_routine(void *vargp) {
    while (true) {
        pthread_mutex_lock(&interaction_lock);

        while (mState == INTERACTION_STATE_IDLE)
            pthread_cond_wait(&interaction_cond, &interaction_lock);

        if (mState == INTERACTION_STATE_UNINITIALIZED) {
            pthread_mutex_unlock(&interaction_lock);
            return NULL;
        }

        mState = INTERACTION_STATE_WAITING;
        pthread_mutex_unlock(&interaction_lock);

        waitForIdle(kWaitDuration, s_previous_duration);
        release();
    }
    return NULL;
}

static void refresh_interaction_boost_on_fps_up(void) {
    pthread_mutex_lock(&interaction_lock);
    if (mState != INTERACTION_STATE_UNINITIALIZED ||
        !CHECK_HANDLE(prev_interaction_handle) || s_previous_duration <= 0) {
        pthread_mutex_unlock(&interaction_lock);
        return;
    }

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    long long elapsed_ms = calc_timespan_us(s_previous_boost_timespec, now) / 1000;
    if (elapsed_ms < 0 || elapsed_ms >= s_previous_duration) {
        pthread_mutex_unlock(&interaction_lock);
        return;
    }

    int remaining_ms = (int)(s_previous_duration - elapsed_ms);
    if (remaining_ms < 50) {
        pthread_mutex_unlock(&interaction_lock);
        return;
    }
    if (remaining_ms > kMaxInteractiveDuration) {
        remaining_ms = kMaxInteractiveDuration;
    }

    int new_handle = process_boost(VENDOR_HINT_SCROLL_BOOST, remaining_ms, SCROLL_VERTICAL);
    if (CHECK_HANDLE(new_handle)) {
        if (new_handle != prev_interaction_handle) {
            release_boost(prev_interaction_handle);
        }
        prev_interaction_handle = new_handle;
    }
    pthread_mutex_unlock(&interaction_lock);
}

static void refresh_fling_boost_on_fps_up(void) {
    pthread_mutex_lock(&fling_lock);
    if (!CHECK_HANDLE(fling_handle) || fling_duration_ms <= 0) {
        pthread_mutex_unlock(&fling_lock);
        return;
    }

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    long long elapsed_ms = calc_timespan_us(fling_ts, now) / 1000;
    if (elapsed_ms < 0 || elapsed_ms >= fling_duration_ms) {
        pthread_mutex_unlock(&fling_lock);
        return;
    }

    int remaining_ms = (int)(fling_duration_ms - elapsed_ms);
    if (remaining_ms < 50) {
        pthread_mutex_unlock(&fling_lock);
        return;
    }
    if (remaining_ms > 3000) {
        remaining_ms = 3000;
    }

    int new_handle = process_boost(VENDOR_HINT_SCROLL_BOOST, remaining_ms, fling_type);
    if (CHECK_HANDLE(new_handle)) {
        if (new_handle != fling_handle) {
            release_boost(fling_handle);
        }
        fling_handle = new_handle;
    }
    pthread_mutex_unlock(&fling_lock);
}

static int read_dynamic_fps(int fd) {
    char buf[32];
    ssize_t ret = pread(fd, buf, sizeof(buf) - 1, 0);
    if (ret <= 0) return -1;
    buf[ret] = '\0';
    int fps = atoi(buf);
    /* Ignore 30 Hz AOD/DOZE timings: perfd only models active 60..240 Hz modes. */
    if (fps < 60 || fps > 240) return -1;
    return fps;
}

static void* fps_sync_routine(void* vargp) {
    int fd = -1;
    for (int i = 0; i < 30; i++) {
        fd = open(kDynamicFpsPath, O_RDONLY);
        if (fd >= 0) break;
        sleep(1);
    }

    if (fd < 0) {
        ALOGW("Cannot open %s (%d); falling back to 120 Hz FPS hint", kDynamicFpsPath, errno);
        for (int i = 0; i < 15; i++) {
            sleep(2);
            if (perf_hint_enable_with_type(VENDOR_HINT_FPS_UPDATE, 0, 120) > 0) break;
        }
        return NULL;
    }

    int init_fps = read_dynamic_fps(fd);
    if (init_fps < 0) init_fps = 120;
    int last_fps = -1;
    bool synced = perf_hint_enable_with_type(VENDOR_HINT_FPS_UPDATE, 0, init_fps) > 0;
    if (synced) {
        last_fps = init_fps;
        ALOGI("Synced initial display FPS %d to perfd", last_fps);
    }

    struct timespec ts = {0, 0};
    clock_gettime(CLOCK_BOOTTIME, &ts);
    bool boot_confirmed = (ts.tv_sec >= 35 && synced);
    int hot_retries = 0;

    struct pollfd pfd = {
            .fd = fd,
            .events = POLLPRI | POLLERR,
            .revents = 0,
    };

    /*
     * PowerHAL can start before perf-hal-service finishes TargetInit() (which
     * writes 60 FPS on boot). Retry every 2 s until perfd accepts the hint and
     * re-confirm once at boot uptime >= 35 s before blocking indefinitely on
     * sysfs_notify() events.
     *
     * Note on perfd FpsUpdatePreAction() return semantics:
     * - Up-switches (e.g. 60 -> 120) cancel any pending down-switch timer and
     *   update perfd immediately (handle > 0).
     * - Down-switches (e.g. 120 -> 60) arm perfd's internal 10 s hysteresis
     *   timer and return -3 (handle <= 0), and equal-FPS hints also return -3.
     * Once synced, always record last_fps = fps on every send without retrying
     * so a subsequent 60 -> 120 transition always fires and cancels the timer
     * (or restores 120 Hz after the timer has switched perfd to 60 Hz).
     */
    while (true) {
        int timeout_ms = -1;
        if (!boot_confirmed) {
            clock_gettime(CLOCK_BOOTTIME, &ts);
            if (!synced) {
                timeout_ms = 2000;
            } else if (ts.tv_sec < 35) {
                timeout_ms = (int)((35 - ts.tv_sec) * 1000);
                if (timeout_ms < 1000) timeout_ms = 1000;
            } else {
                timeout_ms = 1000;
            }
        }

        int rc = poll(&pfd, 1, timeout_ms);
        if (rc < 0) {
            if (errno == EINTR) continue;
            ALOGE("fps_sync poll error (%d)", errno);
            break;
        }

        int fps = read_dynamic_fps(fd);
        if (fps <= 0) {
            continue;
        }

        clock_gettime(CLOCK_BOOTTIME, &ts);
        bool post_boot = (ts.tv_sec >= 35);
        bool fps_changed = (fps != last_fps);
        bool need_send = fps_changed || !synced || (post_boot && !boot_confirmed);

        if (need_send) {
            int prev_fps = last_fps;
            int handle = perf_hint_enable_with_type(VENDOR_HINT_FPS_UPDATE, 0, fps);
            if (handle > 0) {
                last_fps = fps;
                if (!synced) {
                    ALOGI("Synced display FPS %d to perfd", fps);
                } else {
                    ALOGV("Synced display FPS %d to perfd", fps);
                }
                synced = true;
                if (prev_fps > 0 && fps > prev_fps) {
                    refresh_interaction_boost_on_fps_up();
                    refresh_fling_boost_on_fps_up();
                }
            } else if (synced) {
                /*
                 * Down-switch (timer armed) or equal-FPS no-op: record the
                 * display FPS sent so the next transition (e.g. 60 -> 120) is
                 * not suppressed by a stale last_fps.
                 */
                last_fps = fps;
            }
            if (post_boot && !boot_confirmed) {
                if (handle > 0 || ++hot_retries >= 3) {
                    boot_confirmed = true;
                    if (!synced) {
                        /* Booting at 60 Hz matches perfd's default and returns -3. */
                        synced = true;
                        last_fps = fps;
                    }
                }
            }
        }
    }

    close(fd);
    return NULL;
}

static void create_fps_sync_once(void) {
    pthread_create(&fps_tid, NULL, fps_sync_routine, NULL);
    pthread_detach(fps_tid);
}

static void create_once(void) {
    pthread_create(&tid, NULL, interaction_routine, NULL);
}

void power_init() {
    ALOGI("Initing");

    for (int i = 0; i < NUM_HINTS; i++) {
        handles[i].handle = 0;
        handles[i].ref_count = 0;
    }

    pthread_once(&fps_once, create_fps_sync_once);

    pthread_mutex_lock(&interaction_lock);
    if (mState != INTERACTION_STATE_UNINITIALIZED) {
        pthread_mutex_unlock(&interaction_lock);
        return;
    }

    int fd = fb_idle_open();
    if (fd < 0) {
        pthread_mutex_unlock(&interaction_lock);
        return;
    }
    mIdleFd = fd;

    mEventFd = eventfd(0, EFD_NONBLOCK);
    if (mEventFd < 0) {
        ALOGE("Unable to create event fd (%d)", errno);
        close(mIdleFd);
        pthread_mutex_unlock(&interaction_lock);
        return;
    }

    mState = INTERACTION_STATE_IDLE;
    pthread_once(&once, create_once);
    pthread_mutex_unlock(&interaction_lock);
}

void process_interaction_hint(void* data) {
    struct timespec cur_boost_timespec;
    long long elapsed_time;
    int duration = kMinInteractiveDuration;

    pthread_mutex_lock(&interaction_lock);

    if (data) {
        int input_duration = *((int*)data);
        if (input_duration > duration) {
            duration = (input_duration > kMaxInteractiveDuration) ? kMaxInteractiveDuration
                                                                  : input_duration;
        }
    }

    clock_gettime(CLOCK_MONOTONIC, &cur_boost_timespec);

    elapsed_time = calc_timespan_us(s_previous_boost_timespec, cur_boost_timespec);
    if (mState == INTERACTION_STATE_UNINITIALIZED) {
        // don't hint if it's been less than 100ms since last boost
        // also detect if we're doing anything resembling a fling
        // support additional boosting in case of flings
        if (elapsed_time < 100000 && duration <= kMinInteractiveDuration) {
            pthread_mutex_unlock(&interaction_lock);
            return;
        }
    }

    if (mState != INTERACTION_STATE_IDLE && duration <= s_previous_duration) {
        // don't hint if previous hint's duration covers this hint's duration
        if (elapsed_time <= (s_previous_duration - duration) * 1000) {
            ALOGV("%s: Previous duration (%d) cover this (%d) elapsed: %lld",
                  __func__, s_previous_duration, duration, elapsed_time);
            pthread_mutex_unlock(&interaction_lock);
            return;
        }
    }

    s_previous_boost_timespec = cur_boost_timespec;
    s_previous_duration = duration;

    if (mState == INTERACTION_STATE_UNINITIALIZED) {
        int interaction_handle =
                process_boost(VENDOR_HINT_SCROLL_BOOST, duration, SCROLL_VERTICAL);

        release_boost(prev_interaction_handle);
        prev_interaction_handle = interaction_handle;
        pthread_mutex_unlock(&interaction_lock);
        return;
    }

    if (mState == INTERACTION_STATE_WAITING)
        abortWaitLocked();
    else if (mState == INTERACTION_STATE_IDLE)
        prev_interaction_handle =
                process_boost(VENDOR_HINT_SCROLL_BOOST, INT_MAX, SCROLL_VERTICAL);

    mState = INTERACTION_STATE_INTERACTION;
    pthread_cond_signal(&interaction_cond);
    pthread_mutex_unlock(&interaction_lock);
}

void process_activity_launch_hint(void* data) {
    static int launch_handle = -1;
    static int launch_mode = 0;

    pthread_mutex_lock(&launch_lock);
    // release lock early if launch has finished
    if (!data) {
        if (release_boost(launch_handle)) {
            launch_handle = -1;
        }
        launch_mode = 0;
        pthread_mutex_unlock(&launch_lock);
        return;
    }

    if (!launch_mode) {
        launch_handle = process_boost(VENDOR_HINT_FIRST_LAUNCH_BOOST,
                                                   kMaxLaunchDuration, LAUNCH_BOOST_V1);
        if (!CHECK_HANDLE(launch_handle)) {
            ALOGE("Failed to perform launch boost");
            pthread_mutex_unlock(&launch_lock);
            return;
        }
        launch_mode = 1;
    }
    pthread_mutex_unlock(&launch_lock);
}

int __attribute__((weak)) power_hint_override(power_hint_t hint, void* data) {
    return HINT_NONE;
}

void power_hint(power_hint_t hint, void* data) {
    /* Check if this hint has been overridden. */
    if (power_hint_override(hint, data) == HINT_HANDLED) {
        /* The power_hint has been handled. We can skip the rest. */
        return;
    }
    switch (hint) {
        case POWER_HINT_VR_MODE:
            ALOGI("VR mode power hint not handled in power_hint_override");
            break;
        // fall through below, hints will fail if not defined in powerhint.xml
        case POWER_HINT_SUSTAINED_PERFORMANCE:
        case POWER_HINT_VIDEO_ENCODE:
            pthread_mutex_lock(&hint_lock);
            if (data) {
                if (handles[hint].ref_count == 0)
                    handles[hint].handle = perf_hint_enable((AOSP_DELTA + hint), 0);

                if (handles[hint].handle > 0) handles[hint].ref_count++;
            } else {
                if (handles[hint].handle > 0) {
                    if (--handles[hint].ref_count == 0) {
                        release_request(handles[hint].handle);
                        handles[hint].handle = 0;
                    }
                } else {
                    ALOGE("Lock for hint: %X was not acquired, cannot be released", hint);
                }
            }
            pthread_mutex_unlock(&hint_lock);
            break;
        case POWER_HINT_INTERACTION:
            process_interaction_hint(data);
            break;
        case POWER_HINT_LAUNCH:
            process_activity_launch_hint(data);
            break;
        default:
            break;
    }
}

void set_sustained_performance_mode(int mode_id, bool enabled) {
    if (mode_id < 0 || mode_id >= 2) {
        return;
    }

    pthread_mutex_lock(&hint_lock);
    sustained_perf_modes[mode_id] = enabled;
    bool now_active = sustained_perf_modes[0] || sustained_perf_modes[1];

    if (now_active) {
        if (handles[POWER_HINT_SUSTAINED_PERFORMANCE].handle <= 0) {
            handles[POWER_HINT_SUSTAINED_PERFORMANCE].handle =
                    perf_hint_enable((AOSP_DELTA + POWER_HINT_SUSTAINED_PERFORMANCE), 0);
            handles[POWER_HINT_SUSTAINED_PERFORMANCE].ref_count =
                    (handles[POWER_HINT_SUSTAINED_PERFORMANCE].handle > 0) ? 1 : 0;
        }
    } else if (handles[POWER_HINT_SUSTAINED_PERFORMANCE].handle > 0) {
        release_request(handles[POWER_HINT_SUSTAINED_PERFORMANCE].handle);
        handles[POWER_HINT_SUSTAINED_PERFORMANCE].handle = 0;
        handles[POWER_HINT_SUSTAINED_PERFORMANCE].ref_count = 0;
    }
    pthread_mutex_unlock(&hint_lock);
}

void process_fling_hint(int duration_ms, int type) {
    pthread_mutex_lock(&fling_lock);
    if (duration_ms <= 0) {
        if (release_boost(fling_handle)) {
            fling_handle = -1;
        }
        fling_duration_ms = 0;
        fling_ts.tv_sec = 0;
        fling_ts.tv_nsec = 0;
        pthread_mutex_unlock(&fling_lock);
        return;
    }

    if (duration_ms < 50) duration_ms = 50;
    if (duration_ms > 3000) duration_ms = 3000;

    int scroll_type = (type == SCROLL_HORIZONTAL) ? SCROLL_HORIZONTAL : SCROLL_VERTICAL;
    int new_handle = process_boost(VENDOR_HINT_SCROLL_BOOST, duration_ms, scroll_type);
    if (CHECK_HANDLE(new_handle)) {
        if (fling_handle != new_handle) {
            release_boost(fling_handle);
        }
        fling_handle = new_handle;
        clock_gettime(CLOCK_MONOTONIC, &fling_ts);
        fling_duration_ms = duration_ms;
        fling_type = scroll_type;
    }
    pthread_mutex_unlock(&fling_lock);
}

void process_gpu_load_hint(int freq_mhz, int duration_ms) {
    pthread_mutex_lock(&gpu_hint_lock);
    if (freq_mhz <= 0 || duration_ms <= 0) {
        if (release_boost(gpu_hint_handle)) {
            gpu_hint_handle = 0;
        }
        gpu_hint_freq = 0;
        pthread_mutex_unlock(&gpu_hint_lock);
        return;
    }

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    long long elapsed_us = calc_timespan_us(gpu_hint_ts, now);
    if (CHECK_HANDLE(gpu_hint_handle) && elapsed_us < 50000 && freq_mhz == gpu_hint_freq) {
        pthread_mutex_unlock(&gpu_hint_lock);
        return;
    }

    int opts[] = {GPU_MIN_FREQ, freq_mhz};
    int new_handle = interaction_with_handle(0, duration_ms, 2, opts);
    if (CHECK_HANDLE(new_handle)) {
        if (gpu_hint_handle != new_handle) {
            release_boost(gpu_hint_handle);
        }
        gpu_hint_handle = new_handle;
        gpu_hint_freq = freq_mhz;
        gpu_hint_ts = now;
    }
    pthread_mutex_unlock(&gpu_hint_lock);
}

static pthread_mutex_t game_loading_lock = PTHREAD_MUTEX_INITIALIZER;
static int game_loading_handle = -1;

void process_game_loading_hint(bool enabled) {
    pthread_mutex_lock(&game_loading_lock);
    if (!enabled) {
        if (release_boost(game_loading_handle)) {
            game_loading_handle = -1;
        }
        pthread_mutex_unlock(&game_loading_lock);
        return;
    }

    int new_handle = process_boost(VENDOR_HINT_FIRST_LAUNCH_BOOST, 2000, 6);
    if (CHECK_HANDLE(new_handle)) {
        if (game_loading_handle != new_handle) {
            release_boost(game_loading_handle);
        }
        game_loading_handle = new_handle;
    }
    pthread_mutex_unlock(&game_loading_lock);
}

bool is_expensive_rendering_supported() {
    char property[PROPERTY_VALUE_MAX];
    if (property_get("vendor.perf.expensive_rendering", property, "0") > 0 &&
        atoi(property) == 1) {
        return true;
    }
    strlcpy(property, perf_get_property("vendor.perf.expensive_rendering", "0").value,
            PROPERTY_VALUE_MAX);
    return atoi(property) == 1 ? true : false;
}

void set_expensive_rendering(bool enabled) {
    pthread_mutex_lock(&er_lock);
    if (enabled) {
        if (handleER <= 0) {
            handleER = perf_hint_enable(PERF_HINT_EXPENSIVE_RENDERING, 0);
            if (handleER <= 0) {
                int opts[] = {GPU_MIN_FREQ, 364};
                handleER = interaction_with_handle(0, 0, 2, opts);
            }
        }
    } else if (handleER > 0) {
        release_request(handleER);
        handleER = 0;
    }
    pthread_mutex_unlock(&er_lock);
}

int __attribute__((weak)) set_interactive_override(int on) {
    return HINT_HANDLED;
}

#ifdef SET_INTERACTIVE_EXT
extern void power_set_interactive_ext(int on);
#endif

void set_interactive(int on) {
    static int display_hint_sent;

    pthread_mutex_lock(&interactive_lock);
    /**
     * Ignore consecutive display-off hints
     * Consecutive display-on hints are already handled
     */
    if (display_hint_sent && !on) {
        pthread_mutex_unlock(&interactive_lock);
        return;
    }

    if (!on) {
        /* Send Display OFF hint to perf HAL */
        perf_hint_enable(VENDOR_HINT_DISPLAY_OFF, 0);
    } else {
        /* Send Display ON hint to perf HAL */
        perf_hint_enable(VENDOR_HINT_DISPLAY_ON, 0);
    }

    display_hint_sent = !on;
    pthread_mutex_unlock(&interactive_lock);

#ifdef SET_INTERACTIVE_EXT
    power_set_interactive_ext(on);
#endif

    if (set_interactive_override(on) == HINT_HANDLED) {
        return;
    } else {
        ALOGI("Hint not handled in set_interactive_override");
    }
}
