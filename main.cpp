/*
 * Copyright (c) 2020, The Linux Foundation. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *     * Redistributions of source code must retain the above copyright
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

#define LOG_TAG "QTI PowerHAL"

#include "Power.h"
#include "power-common.h"

#include <android-base/logging.h>
#include <android/binder_ibinder.h>
#include <android/binder_manager.h>
#include <android/binder_parcel.h>
#include <android/binder_process.h>

using aidl::android::hardware::power::impl::Power;

namespace {

constexpr const char* kFlingBoostDescriptor = "android.widget.IFlingBoost";
constexpr transaction_code_t kTransactionFlingStart = FIRST_CALL_TRANSACTION;
constexpr transaction_code_t kTransactionFlingEnd = FIRST_CALL_TRANSACTION + 1;

void* flingExtOnCreate(void* args) {
    return args;
}

void flingExtOnDestroy(void* /*userData*/) {}

binder_status_t flingExtOnTransact(AIBinder* /*binder*/, transaction_code_t code,
                                   const AParcel* in, AParcel* /*out*/) {
    if (code == kTransactionFlingStart) {
        int32_t durationMs = 0;
        int32_t type = 0;
        if (AParcel_readInt32(in, &durationMs) != STATUS_OK ||
            AParcel_readInt32(in, &type) != STATUS_OK) {
            return STATUS_BAD_VALUE;
        }
        process_fling_hint(durationMs, type);
        return STATUS_OK;
    }
    if (code == kTransactionFlingEnd) {
        process_fling_hint(0, 0);
        return STATUS_OK;
    }
    return STATUS_UNKNOWN_TRANSACTION;
}

AIBinder* createFlingBoostExtension() {
    static AIBinder_Class* extClass = AIBinder_Class_define(
            kFlingBoostDescriptor, flingExtOnCreate, flingExtOnDestroy, flingExtOnTransact);
    if (extClass == nullptr) {
        LOG(ERROR) << "Failed to define IFlingBoost extension class";
        return nullptr;
    }
    return AIBinder_new(extClass, nullptr);
}

}  // namespace

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(4);
    std::shared_ptr<Power> vib = ndk::SharedRefBase::make<Power>();
    const std::string instance = std::string() + Power::descriptor + "/default";
    LOG(INFO) << "Instance " << instance;
    if (vib) {
        AIBinder* ext = createFlingBoostExtension();
        if (ext != nullptr) {
            binder_status_t extStatus = AIBinder_setExtension(vib->asBinder().get(), ext);
            if (extStatus != STATUS_OK) {
                LOG(ERROR) << "Could not attach IFlingBoost extension: " << extStatus;
            }
            AIBinder_decStrong(ext);
        }
        binder_status_t status =
                AServiceManager_addService(vib->asBinder().get(), instance.c_str());
        LOG(INFO) << "Status " << status;
        if (status != STATUS_OK) {
            LOG(ERROR) << "Could not register" << instance;
        }
    }

    ABinderProcess_joinThreadPool();
    return 1;  // should not reach
}
