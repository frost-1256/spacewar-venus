// SPDX-License-Identifier: MIT
// Stage 3B HFI v6 Video Encoder Session Manager for EpiVenus.sys (SM7325 IRIS2_1).
// Runs strictly at PASSIVE_LEVEL under DeviceContext::HwLock, zero FP instructions.
#pragma once

#ifndef EPIVENUS_HOST_TEST
#include <ntddk.h>
#endif
#include <stdint.h>
#include <string.h>

#include "../core/venus_hfi.hxx"
#include "decode_session.hxx"

namespace epi::venus::drv {

using namespace epi::venus::hfi;

constexpr uint32_t kEncInputBufCount  = 4U;
constexpr uint32_t kEncOutputBufCount = 4U;
constexpr uint32_t kEncReadyFifoCap   = 16U;
constexpr uint32_t kEncInternalBufs   = 8U;
constexpr uint32_t kEncMaxTagEntries  = 64U;

struct ReadyEncPacketMeta {
    uint32_t outSlot     = 0U;
    uint64_t timestampUs = 0ULL;
    uint64_t userTag     = 0ULL;
    uint32_t flags       = 0U;
    uint32_t pictureType = 0U;
    uint32_t offset      = 0U;
    uint32_t filledLen   = 0U;
};

struct EncodeSession {
    bool     active         = false;
    bool     loaded         = false;
    bool     started        = false;
    bool     closing        = false;
    bool     draining       = false;
    bool     eosReached     = false;
    bool     sessionError   = false;
    bool     probingOptionalProp  = false;
    bool     optionalPropRejected = false;
    uint32_t optionalPropError    = 0U;
    bool     ebdReceived    = false;
    uint32_t sessionId      = 0U;
    uint32_t codec          = 0U;
    uint32_t width          = 0U;
    uint32_t height         = 0U;
    uint32_t alignedW       = 0U;
    uint32_t alignedH       = 0U;
    uint32_t fps            = 30U;
    uint32_t bitrate        = 4000000U;
    uint32_t gopLength      = 30U;
    uint32_t encFlags       = 0U;
    uint32_t inputBufSize   = 0U;
    uint32_t outputBufSize  = 0U;
    uint32_t lastError      = 0U;
    uint32_t infoCount      = 0U;
    uint32_t lastInfo       = 0U;
    uint32_t inputTagSeq    = 1U;
    uint32_t lastInputTag   = 0U;
    uint64_t nextFwToken    = 1ULL;
    uint32_t tagWritePos    = 0U;
    InputTagEntry tagTable[kEncMaxTagEntries]{};

    InternalBufSlot intBufs[kEncInternalBufs]{};
    uint32_t        intBufCount = 0U;

    smmu::Mapping   inputMaps[kEncInputBufCount]{};
    bool            inputQueued[kEncInputBufCount]{};
    uint32_t        inputCount = 0U;

    smmu::Mapping   outputMaps[kEncOutputBufCount]{};
    bool            outputQueued[kEncOutputBufCount]{};
    bool            outputReady[kEncOutputBufCount]{};
    uint32_t        outputCount = 0U;

    ReadyEncPacketMeta readyFifo[kEncReadyFifoCap]{};
    uint32_t           readyHead  = 0U;
    uint32_t           readyTail  = 0U;
    uint32_t           readyCount = 0U;
};

inline bool EncHasQueuedBuffers(const EncodeSession& e) noexcept {
    for (bool queued : e.inputQueued) if (queued) return true;
    for (bool queued : e.outputQueued) if (queued) return true;
    return false;
}

inline bool RecycleEncOutput(const EncodeSession& e, uint32_t flags) noexcept {
    return !e.closing && !e.eosReached && !e.sessionError && !(flags & kBufFlagEos);
}

inline bool CompleteEncBuffer(EncodeSession& e, uint32_t status, bool input) noexcept {
    if (input) e.ebdReceived = true;
    if (!status) return true;
    if ((status & 0xFFFFF000U) == 0x01001000U) {
        ++e.infoCount;
        e.lastInfo = status;
        return true;
    }
    e.sessionError = true;
    e.lastError = status;
    return false;
}

// SUBMIT waits synchronously for its EBD. A stale tag must not release a
// reused slot, and a tag without the queued IOVA cannot satisfy the wait.
inline void HandleEncEbd(EncodeSession& e, const MsgSessionEbdPkt& pkt) noexcept {
    if (pkt.input_tag == e.lastInputTag && pkt.packet_buffer) {
        for (uint32_t i = 0; i < e.inputCount && i < kEncInputBufCount; ++i) {
            if (e.inputQueued[i] && e.inputMaps[i].Iova == pkt.packet_buffer) {
                e.inputQueued[i] = false;
                (void)CompleteEncBuffer(e, pkt.error_type, true);
                return;
            }
        }
    }
    if (pkt.error_type != kErrNone) (void)CompleteEncBuffer(e, pkt.error_type, false);
}

inline void ResetEncInputTags(EncodeSession& e) noexcept {
    memset(e.tagTable, 0, sizeof(e.tagTable));
    e.tagWritePos = 0U;
    e.nextFwToken = 1ULL;
}

inline uint64_t RecordEncSubmitTag(EncodeSession& e, uint64_t timestampUs, uint64_t userTag) noexcept {
    if (e.nextFwToken == 0ULL) e.nextFwToken = 1ULL;
    const uint64_t tok = e.nextFwToken++;
    auto& entry = e.tagTable[e.tagWritePos];
    entry.valid       = true;
    entry.fwToken     = tok;
    entry.timestampUs = timestampUs;
    entry.userTag     = userTag;
    e.tagWritePos = (e.tagWritePos + 1U) % kEncMaxTagEntries;
    return tok;
}

inline void ResolveEncPacketTag(EncodeSession& e, uint64_t fwToken,
                                uint64_t& outTimestampUs, uint64_t& outUserTag) noexcept {
    for (uint32_t i = 0U; i < kEncMaxTagEntries; ++i) {
        auto& entry = e.tagTable[i];
        if (entry.valid && entry.fwToken == fwToken) {
            outTimestampUs = entry.timestampUs;
            outUserTag     = entry.userTag;
            entry.valid    = false;
            return;
        }
    }
    outTimestampUs = fwToken;
    outUserTag     = 0ULL;
}

inline bool EncDrainComplete(const EncodeSession& e) noexcept {
    return e.eosReached && !e.readyCount;
}

inline bool PushReadyEncPacket(EncodeSession& e, const ReadyEncPacketMeta& m) noexcept {
    if (e.readyCount >= kEncReadyFifoCap) return false;
    e.readyFifo[e.readyTail] = m;
    e.readyTail = (e.readyTail + 1U) % kEncReadyFifoCap;
    ++e.readyCount;
    return true;
}

inline bool PopReadyEncPacket(EncodeSession& e, ReadyEncPacketMeta& out) noexcept {
    if (e.readyCount == 0U) return false;
    out = e.readyFifo[e.readyHead];
    e.readyHead = (e.readyHead + 1U) % kEncReadyFifoCap;
    --e.readyCount;
    return true;
}

inline uint32_t PickEncLevel(uint32_t codec, uint32_t width, uint32_t height) noexcept {
    const uint64_t px = static_cast<uint64_t>(width) * static_cast<uint64_t>(height);
    if (codec == kCodecHevc) {
        return (px > 1920ULL * 1088ULL) ? kHevcLevel51 : kHevcLevel41;
    }
    return (px > 1920ULL * 1088ULL) ? kH264Level51 : kH264Level41;
}

// Linux venc.c never sends HFI_PROPERTY_CONFIG_VENC_REQUEST_SYNC_FRAME on frame 0
// (initial frame is always an IDR with SPS/PPS when SYNC_FRAME_SEQUENCE_HEADER=1).
inline bool ShouldSendEncReqSync(uint32_t inputTagSeq, bool noReqSyncFlag,
                                 bool requestKeyframe, bool pureEos) noexcept {
    return !pureEos && requestKeyframe && !noReqSyncFlag && inputTagSeq > 1U;
}

// Copies a tight linear NV12 frame (width x height Y + width x height/2 UV) into a Venus
// 128-stride / 32-scanline aligned encoder input buffer, edge-replicating padding rows/cols.
// Returns the total filled length (yPlaneBytes + uvPlaneBytes) or 0 on invalid bounds.
inline uint32_t PackTightNv12ToAligned(const uint8_t* src, uint32_t srcBytes,
                                       uint32_t width, uint32_t height,
                                       uint8_t* dst, uint32_t dstCap) noexcept {
    if (!src || !dst || width < 128U || width > 4096U || height < 96U || height > 2176U ||
        ((width | height) & 1U)) {
        return 0U;
    }
    const uint32_t uvH = height >> 1;
    const uint32_t needSrc = width * height + width * uvH;
    if (srcBytes < needSrc) return 0U;

    const Nv12Geometry g = CalcNv12Linear(width, height);
    const uint32_t packedLen = g.yPlaneBytes + g.uvPlaneBytes;
    if (dstCap < packedLen) return 0U;

    // Y plane
    for (uint32_t r = 0U; r < height; ++r) {
        const uint8_t* sr = src + static_cast<size_t>(r) * width;
        uint8_t* dr = dst + static_cast<size_t>(r) * g.yStride;
        memcpy(dr, sr, width);
        if (g.yStride > width) {
            memset(dr + width, sr[width - 1U], g.yStride - width);
        }
    }
    if (g.yScanlines > height) {
        const uint8_t* lastY = src + static_cast<size_t>(height - 1U) * width;
        for (uint32_t r = height; r < g.yScanlines; ++r) {
            uint8_t* dr = dst + static_cast<size_t>(r) * g.yStride;
            memcpy(dr, lastY, width);
            if (g.yStride > width) memset(dr + width, lastY[width - 1U], g.yStride - width);
        }
    }

    // UV plane
    const uint8_t* srcUv = src + static_cast<size_t>(width) * height;
    uint8_t* dstUv = dst + g.yPlaneBytes;
    for (uint32_t r = 0U; r < uvH; ++r) {
        const uint8_t* sr = srcUv + static_cast<size_t>(r) * width;
        uint8_t* dr = dstUv + static_cast<size_t>(r) * g.uvStride;
        memcpy(dr, sr, width);
        for (uint32_t c = width; c + 1U < g.uvStride; c += 2U) {
            dr[c]      = sr[width - 2U];
            dr[c + 1U] = sr[width - 1U];
        }
    }
    if (g.uvScanlines > uvH) {
        const uint8_t* lastUv = srcUv + static_cast<size_t>(uvH - 1U) * width;
        for (uint32_t r = uvH; r < g.uvScanlines; ++r) {
            uint8_t* dr = dstUv + static_cast<size_t>(r) * g.uvStride;
            memcpy(dr, lastUv, width);
            for (uint32_t c = width; c + 1U < g.uvStride; c += 2U) {
                dr[c]      = lastUv[width - 2U];
                dr[c + 1U] = lastUv[width - 1U];
            }
        }
    }

    return packedLen;
}

} // namespace epi::venus::drv
