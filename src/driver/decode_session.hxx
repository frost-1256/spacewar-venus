// SPDX-License-Identifier: MIT
// Stage 1 / Stage 2 HFI v6 Video Decoder Session Manager for EpiVenus.sys (SM7325 IRIS2_1).
// Runs strictly at PASSIVE_LEVEL under DeviceContext::HwLock, zero FP instructions.
#pragma once

#ifndef EPIVENUS_HOST_TEST
#include <ntddk.h>
#endif
#include <stdint.h>
#include <string.h>


#include "../core/venus_hfi.hxx"
#ifndef EPIVENUS_HOST_TEST
#include "smmu_cb10.hxx"
#else
namespace epi::venus::smmu { struct Mapping { uint32_t Iova, Size; uint8_t* Va; }; }
#endif

namespace epi::venus::drv {

using namespace epi::venus::hfi;

constexpr uint32_t kMaxInternalBufs = 16U;
constexpr uint32_t kDpbTagBase = 32U; // Linux ida_alloc_min(VB2_MAX_FRAME)
constexpr uint32_t kMaxDpbBufs      = 24U;
constexpr uint32_t kMaxOpbBufs      = 20U;
constexpr uint32_t kReadyFifoCap    = 24U;
constexpr uint32_t kMaxTagEntries   = 64U;
constexpr uint32_t kInputBufBytes   = 0x00200000U; // 2 MiB max single Annex-B AU

struct InputTagEntry {
    bool     valid       = false;
    uint64_t fwToken     = 0ULL;
    uint64_t timestampUs = 0ULL;
    uint64_t userTag     = 0ULL;
};

struct InternalBufSlot {
    uint32_t      registeredSize = 0U;
    uint32_t      bufType = 0U;
    smmu::Mapping map{};
};

struct ReadyFrameMeta {
    uint32_t opbSlot     = 0U;
    uint32_t width       = 0U;
    uint32_t height      = 0U;
    uint32_t cropX       = 0U;
    uint32_t cropY       = 0U;
    uint32_t cropW       = 0U;
    uint32_t cropH       = 0U;
    uint64_t timestampUs = 0ULL;
    uint64_t userTag     = 0ULL;
    uint32_t flags       = 0U;
    uint32_t pictureType = 0U;
    uint32_t offset      = 0U;
    uint32_t filledLen   = 0U;
};

struct DecodeSession {
    bool     active         = false;
    bool     interlaced = false;
    bool     loaded = false;
    bool     draining = false;
    bool     started        = false;
    bool     reconfigured   = false;
    bool     eosReached     = false;
    bool     sessionError   = false;
    uint32_t sessionId      = 0U;
    uint32_t codec          = 0U;
    uint32_t width          = 0U;
    uint32_t height         = 0U;
    uint32_t cropX          = 0U;
    uint32_t cropY          = 0U;
    uint32_t cropW          = 0U;
    uint32_t cropH          = 0U;
    uint32_t dpbSize        = 0U;
    uint32_t opbSize        = 0U;
    uint32_t dpbCount       = 0U;
    uint32_t opbCount       = 0U;
    uint32_t reconfigCount  = 0U;
    uint32_t infoCount = 0U;
    uint32_t lastInfo = 0U;
    uint32_t lastError      = 0U;
    uint32_t inputTagSeq    = 1U;
    bool     ebdReceived    = false;
    bool     uncachedOpb    = false;
    bool     opbCached      = false;
    bool     requestDecodeOrder   = false;
    bool     decodeOrderActive    = false;
    bool     decodeOrderFallback  = false;
    bool     probingOptionalProp  = false;
    bool     optionalPropRejected = false;
    uint32_t optionalPropError    = 0U;
    uint32_t initialReconfigWaits = 0U;
    bool     pendingSeqChange     = false;
    ParsedSeqChange pendingSc{};
    uint64_t nextFwToken          = 1ULL;
    uint32_t tagWritePos          = 0U;
    InputTagEntry tagTable[kMaxTagEntries]{};

    smmu::Mapping   inputMap{};
    InternalBufSlot intBufs[kMaxInternalBufs]{};
    uint32_t        intBufCount = 0U;

    smmu::Mapping   dpbMaps[kMaxDpbBufs]{};
    bool            dpbQueued[kMaxDpbBufs]{};
    bool            dpbHeldRef[kMaxDpbBufs]{};

    smmu::Mapping   opbMaps[kMaxOpbBufs]{};
    bool            opbQueued[kMaxOpbBufs]{};
    bool            opbHeldRef[kMaxOpbBufs]{};
    bool            opbReady[kMaxOpbBufs]{};

    ReadyFrameMeta  readyFifo[kReadyFifoCap]{};
    uint32_t        readyHead  = 0U;
    uint32_t        readyTail  = 0U;
    uint32_t        readyCount = 0U;
};

// Only EBD/FBD carry this informational range. EVENT_NOTIFY errors remain fatal.
inline bool CompleteBuffer(DecodeSession& s, uint32_t status, bool input) noexcept {
    if (input) s.ebdReceived = true;
    if (!status) return true;
    if ((status & 0xFFFFF000U) == 0x01001000U) {
        ++s.infoCount;
        s.lastInfo = status;
        return true;
    }
    s.sessionError = true;
    s.lastError = status;
    return false;
}

inline bool RecycleEmptyOutput(uint32_t filled, uint32_t flags, bool eos) noexcept {
    return !filled && !eos && !(flags & (kBufFlagEos | kBufFlagReadOnly));
}

inline bool ReleaseReference(DecodeSession& s, const EventReleaseBufferRefData& ref) noexcept {
    if (ref.output_tag < kDpbTagBase) {
        const auto i = ref.output_tag;
        if (i >= s.opbCount || !s.opbHeldRef[i] || s.opbMaps[i].Iova != ref.packet_buffer) return false;
        s.opbHeldRef[i] = false;
        return !s.eosReached && !s.opbReady[i];
    }
    const auto i = ref.output_tag - kDpbTagBase;
    if (i >= s.dpbCount || !s.dpbHeldRef[i] || s.dpbMaps[i].Iova != ref.packet_buffer) return false;
    s.dpbHeldRef[i] = false;
    return !s.eosReached;
}

inline void ResetInputTags(DecodeSession& s) noexcept {
    memset(s.tagTable, 0, sizeof(s.tagTable));
    s.tagWritePos = 0U;
    s.nextFwToken = 1ULL;
}

inline uint64_t RecordSubmitTag(DecodeSession& s, uint64_t timestampUs, uint64_t userTag) noexcept {
    if (s.nextFwToken == 0ULL) s.nextFwToken = 1ULL;
    const uint64_t tok = s.nextFwToken++;
    auto& e = s.tagTable[s.tagWritePos];
    e.valid       = true;
    e.fwToken     = tok;
    e.timestampUs = timestampUs;
    e.userTag     = userTag;
    s.tagWritePos = (s.tagWritePos + 1U) % kMaxTagEntries;
    return tok;
}

inline void ResolveFrameTag(DecodeSession& s, uint64_t fwToken,
                            uint64_t& outTimestampUs, uint64_t& outUserTag) noexcept {
    for (uint32_t i = 0U; i < kMaxTagEntries; ++i) {
        auto& e = s.tagTable[i];
        if (e.valid && e.fwToken == fwToken) {
            outTimestampUs = e.timestampUs;
            outUserTag     = e.userTag;
            e.valid        = false;
            return;
        }
    }
    outTimestampUs = fwToken;
    outUserTag     = 0ULL;
}

inline bool DrainComplete(const DecodeSession& s) noexcept {
    return s.eosReached && !s.readyCount;
}

inline bool PushReadyFrame(DecodeSession& s, const ReadyFrameMeta& m) noexcept {
    if (s.readyCount >= kReadyFifoCap) return false;
    s.readyFifo[s.readyTail] = m;
    s.readyTail = (s.readyTail + 1U) % kReadyFifoCap;
    ++s.readyCount;
    return true;
}

inline bool PopReadyFrame(DecodeSession& s, ReadyFrameMeta& out) noexcept {
    if (s.readyCount == 0U) return false;
    out = s.readyFifo[s.readyHead];
    s.readyHead = (s.readyHead + 1U) % kReadyFifoCap;
    --s.readyCount;
    return true;
}

inline uint32_t PackLinearNv12(const uint8_t* srcBase, uint32_t srcSize, uint32_t offset,
                               const Nv12Geometry& g, bool packTight,
                               uint8_t* dst, uint32_t dstCap) noexcept {
    if (!srcBase || !dst || offset >= srcSize) return 0U;
    const uint8_t* src = srcBase + offset;
    const uint32_t avail = srcSize - offset;

    if (!g.width || !g.height || g.width > 4096U || g.height > 2176U ||
        ((g.width | g.height) & 1U) || g.yStride < g.width || g.uvStride < g.width ||
        uint64_t(g.yStride) * g.height > g.yPlaneBytes ||
        g.yPlaneBytes + uint64_t(g.uvStride) * (g.height / 2U) > avail) return 0U;
    if (!packTight) {
        const uint32_t want = (g.totalBytes <= avail) ? g.totalBytes : avail;
        if (want > dstCap) return 0U;
        memcpy(dst, src, want);
        return want;
    }

    const uint32_t w = g.width;
    const uint32_t h = g.height;
    const uint32_t uvH = h >> 1;
    const uint32_t tightBytes = w * h + w * uvH;
    if (tightBytes > dstCap) return 0U;
    if (g.yPlaneBytes + g.uvStride * uvH > avail) return 0U;

    uint8_t* outY = dst;
    if (g.yStride == w) {
        memcpy(outY, src, static_cast<size_t>(w) * h);
    } else {
        for (uint32_t row = 0U; row < h; ++row) {
            memcpy(outY + static_cast<size_t>(row) * w, src + static_cast<size_t>(row) * g.yStride, w);
        }
    }
    const uint8_t* srcUv = src + g.yPlaneBytes;
    uint8_t* outUv = dst + static_cast<size_t>(w) * h;
    if (g.uvStride == w) {
        memcpy(outUv, srcUv, static_cast<size_t>(w) * uvH);
    } else {
        for (uint32_t row = 0U; row < uvH; ++row) {
            memcpy(outUv + static_cast<size_t>(row) * w, srcUv + static_cast<size_t>(row) * g.uvStride, w);
        }
    }
    return tightBytes;
}

} // namespace epi::venus::drv
