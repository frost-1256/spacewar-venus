// SPDX-License-Identifier: MIT
// epivenusctl.exe - ARM64 user-mode control, diagnostic, hardware decode/encode & multi-session CLI for EpiVenus.sys.
#include <windows.h>
#include <winioctl.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <vector>
#include <string>
#include <fstream>
#include <thread>
#include <mutex>
#include <condition_variable>

#include "../common/epivenus_ioctl.h"
#include "../common/frame_split.hxx"

static const char* StepName(uint32_t s) {
    switch (s) {
    case EPIVENUS_STEP_NONE:          return "NONE";
    case EPIVENUS_STEP_MAP_MMIO:      return "MAP_MMIO";
    case EPIVENUS_STEP_GCC_CLKS:      return "GCC_CLKS";
    case EPIVENUS_STEP_TBU_CLKS:      return "TBU_CLKS";
    case EPIVENUS_STEP_VIDEO_PLL0:    return "VIDEO_PLL0";
    case EPIVENUS_STEP_IRIS_RCG:      return "IRIS_RCG";
    case EPIVENUS_STEP_MVSC_GDSC:     return "MVSC_GDSC";
    case EPIVENUS_STEP_MVSC_CLKS:     return "MVSC_CLKS";
    case EPIVENUS_STEP_MVS0_GDSC:     return "MVS0_GDSC";
    case EPIVENUS_STEP_MVS0_CLKS:     return "MVS0_CLKS";
    case EPIVENUS_STEP_SMMU_OPEN:     return "SMMU_OPEN";
    case EPIVENUS_STEP_SMMU_MAP:      return "SMMU_MAP";
    case EPIVENUS_STEP_FW_READ:       return "FW_READ";
    case EPIVENUS_STEP_FW_ELF:        return "FW_ELF";
    case EPIVENUS_STEP_TREE_OPEN:     return "TREE_OPEN";
    case EPIVENUS_STEP_PAS_INIT:      return "PAS_INIT";
    case EPIVENUS_STEP_PAS_MEM_SETUP: return "PAS_MEM_SETUP";
    case EPIVENUS_STEP_FW_COPY:       return "FW_COPY";
    case EPIVENUS_STEP_PAS_AUTH:      return "PAS_AUTH";
    case EPIVENUS_STEP_MP_VIDEO_VAR:  return "MP_VIDEO_VAR";
    case EPIVENUS_STEP_BOOT_CORE:     return "BOOT_CORE";
    case EPIVENUS_STEP_HFI_SYS_INIT:  return "HFI_SYS_INIT";
    case EPIVENUS_STEP_HFI_IMG_VER:   return "HFI_IMG_VER";
    case EPIVENUS_STEP_HFI_PROPS:     return "HFI_PROPS";
    case EPIVENUS_STEP_HFI_PING:      return "HFI_PING";
    case EPIVENUS_STEP_PC_PREP:       return "PC_PREP";
    case EPIVENUS_STEP_HALT_AXI:      return "HALT_AXI";
    case EPIVENUS_STEP_PAS_SHUTDOWN:  return "PAS_SHUTDOWN";
    case EPIVENUS_STEP_DONE:          return "DONE";
    case EPIVENUS_STEP_DEC_INIT:      return "DEC_INIT";
    case EPIVENUS_STEP_DEC_PROPS:     return "DEC_PROPS";
    case EPIVENUS_STEP_DEC_INTBUFS:   return "DEC_INTBUFS";
    case EPIVENUS_STEP_DEC_LOAD_RES:  return "DEC_LOAD_RES";
    case EPIVENUS_STEP_DEC_START:     return "DEC_START";
    case EPIVENUS_STEP_DEC_RECONFIG:  return "DEC_RECONFIG";
    case EPIVENUS_STEP_DEC_ETB:       return "DEC_ETB";
    case EPIVENUS_STEP_DEC_FTB:       return "DEC_FTB";
    case EPIVENUS_STEP_DEC_FLUSH:     return "DEC_FLUSH";
    case EPIVENUS_STEP_DEC_STOP:      return "DEC_STOP";
    case EPIVENUS_STEP_ENC_INIT:      return "ENC_INIT";
    case EPIVENUS_STEP_ENC_PROPS:     return "ENC_PROPS";
    case EPIVENUS_STEP_ENC_INTBUFS:   return "ENC_INTBUFS";
    case EPIVENUS_STEP_ENC_LOAD_RES:  return "ENC_LOAD_RES";
    case EPIVENUS_STEP_ENC_START:     return "ENC_START";
    case EPIVENUS_STEP_ENC_ETB:       return "ENC_ETB";
    case EPIVENUS_STEP_ENC_FTB:       return "ENC_FTB";
    case EPIVENUS_STEP_ENC_STOP:      return "ENC_STOP";
    default:                          return "UNKNOWN";
    }
}

static void PrintDiag(const EPIVENUS_DIAG_OUT& d) {
    printf("EpiVenus Diagnostic (ABI v%u, size=%u B)\n", d.abiVersion, d.structSize);
    printf("  Decode/Encode=%s cmd=0x%08X msg=0x%08X close=0x%08X\n",
           StepName(d.lastDecodeStep), d.lastCmdType, d.lastMsgType, d.closeStatus);
    printf("  Last SET_PROPERTY=0x%08X args=0x%08X,0x%08X event=0x%08X data1=0x%08X data2=0x%08X\n",
           d.lastProperty, d.lastPropertyArg0, d.lastPropertyArg1,
           d.lastEventId, d.lastEventData1, d.lastEventData2);
    printf("  Step=%s (%u)  LastNT=0x%08X  RawErr=0x%08X  FailAddr=0x%08X  FailVal=0x%08X\n",
           StepName(d.lastStep), d.lastStep, d.lastNtStatus, d.lastRawError, d.lastFailAddr, d.lastFailVal);
    printf("  Flags=0x%08X [MMIO=%u CLK=%u SMMU=%u/%u Q=%u TREE=%u PAS=%u MPVAR=%u CORE=%u HFI=%u MVS0HW=%u SESS=%u]\n",
           d.flags,
           (d.flags & EPIVENUS_FLAG_MMIO_MAPPED) ? 1 : 0,
           (d.flags & EPIVENUS_FLAG_CLOCKS_ON) ? 1 : 0,
           (d.flags & EPIVENUS_FLAG_SMMU_OPEN) ? 1 : 0,
           (d.flags & EPIVENUS_FLAG_SMMU_ACTIVE) ? 1 : 0,
           (d.flags & EPIVENUS_FLAG_QUEUE_MAPPED) ? 1 : 0,
           (d.flags & EPIVENUS_FLAG_TREE_OPEN) ? 1 : 0,
           (d.flags & EPIVENUS_FLAG_PAS_BOOTED) ? 1 : 0,
           (d.flags & EPIVENUS_FLAG_MP_VAR_OK) ? 1 : 0,
           (d.flags & EPIVENUS_FLAG_CORE_BOOTED) ? 1 : 0,
           (d.flags & EPIVENUS_FLAG_HFI_READY) ? 1 : 0,
           (d.flags & EPIVENUS_FLAG_MVS0_HW_CTRL) ? 1 : 0,
           (d.flags & EPIVENUS_FLAG_SESSION_OPEN) ? 1 : 0);
    printf("  Clocks: ownedGCC=0x%X ownedVidCC=0x%X ownedGDSC=0x%X PLL0=0x%08X MVSC=0x%08X MVS0=0x%08X IRIS=0x%08X/0x%08X\n",
           d.ownedGccMask, d.ownedVideoCcMask, d.ownedGdscMask,
           d.pll0Mode, d.mvscGdsc, d.mvs0Gdsc, d.irisClkCmd, d.irisClkCfg);
    printf("  SMMU CB10: banks=%u cb10=%u CBmask=0x%04X/0x%04X IFACEQ=0x%08X SFR=0x%08X SCTLR=0x%08X->0x%08X FSR=0x%08X\n",
           d.smmuBankCount, d.smmuCb10Found,
           d.reserved0 & 0xFFFFU, (d.reserved0 >> 16) & 0xFFFFU,
           d.ifaceqIova, d.sfrIova,
           d.smmuSctlrBefore, d.smmuSctlrAfter, d.smmuFsr);
    printf("  Firmware: PA=0x%08llX size=0x%X file=%u B MDT=%u B segs=%u\n",
           static_cast<unsigned long long>(d.fwLoadPhysAddr), d.fwCarveoutSize,
           d.fwFileSize, d.fwMdtBytes, d.fwLoadSegCount);
    const uint32_t major = (d.wrapperHwVersion & 0x78000000U) >> 28;
    const uint32_t minor = (d.wrapperHwVersion & 0x0FFF0000U) >> 16;
    const uint32_t step  = (d.wrapperHwVersion & 0x0000FFFFU);
    printf("  HW: WRAPPER_VER=0x%08X (v%u.%u.%u) SCIACMDARG0=0x%08X INTR=0x%08X TZ_CPU=0x%08X\n",
           d.wrapperHwVersion, major, minor, step, d.sciaCmdArg0, d.wrapperIntrStatus, d.tzCpuStatus);
    printf("  HFI: cmd=%u msg=%u dbg=%u sysInitErr=0x%X decCodecs=0x%08X encCodecs=0x%08X pcPrepErr=0x%X\n",
           d.hfiCmdCount, d.hfiMsgCount, d.hfiDbgCount, d.hfiSysInitError,
           d.decCodecMask, d.encCodecMask, d.pcPrepError);
    if (d.fwImageVersion[0]) printf("  FW Image Version: %s\n", d.fwImageVersion);
    if (d.lastDbgMsg[0])     printf("  Last DBGQ: %s\n", d.lastDbgMsg);
    if (d.sfrMsg[0])         printf("  SFR: %s\n", d.sfrMsg);
    fflush(stdout);
}

static uint64_t Fnv1a64(const uint8_t* p, size_t len, uint64_t h = 14695981039346656037ULL) {
    for (size_t i = 0; i < len; ++i) {
        h ^= p[i];
        h *= 1099511628211ULL;
    }
    return h;
}

static uint32_t DetectCodecFromPathAndData(const char* path, const std::vector<uint8_t>& raw) {
    if (raw.size() >= 12 && memcmp(raw.data(), "DKIF", 4) == 0) {
        if (memcmp(raw.data() + 8, "VP80", 4) == 0) return EPIVENUS_CODEC_VP8;
        return EPIVENUS_CODEC_VP9;
    }
    const char* dot = strrchr(path, '.');
    if (dot) {
        if (_stricmp(dot, ".hevc") == 0 || _stricmp(dot, ".h265") == 0 || _stricmp(dot, ".265") == 0) {
            return EPIVENUS_CODEC_HEVC;
        }
        if (_stricmp(dot, ".vp9") == 0) return EPIVENUS_CODEC_VP9;
        if (_stricmp(dot, ".vp8") == 0) return EPIVENUS_CODEC_VP8;
    }
    return EPIVENUS_CODEC_H264;
}

static bool ParseSizeArg(const char* s, uint32_t& outW, uint32_t& outH) {
    if (!s) return false;
    const char* x = strchr(s, 'x');
    if (!x) x = strchr(s, 'X');
    if (!x) return false;
    char* end1 = nullptr;
    char* end2 = nullptr;
    const unsigned long w = strtoul(s, &end1, 10);
    const unsigned long h = strtoul(x + 1, &end2, 10);
    if (end1 != x || end2 == x + 1 || *end2 != '\0') return false;
    if (w < 128UL || w > 4096UL || h < 96UL || h > 2176UL || ((w | h) & 1UL)) return false;
    outW = static_cast<uint32_t>(w);
    outH = static_cast<uint32_t>(h);
    return true;
}

// Synthetic moving-color-bar NV12 generator (pure integer BT.601 limited-range color bars + moving box).
static void GenerateColorBarNv12(uint8_t* dst, uint32_t w, uint32_t h, uint32_t frameIdx) {
    static constexpr uint8_t kBarY[8] = { 235, 210, 170, 145, 106,  81,  41,  16 };
    static constexpr uint8_t kBarU[8] = { 128,  16, 166,  54, 202,  90, 240, 128 };
    static constexpr uint8_t kBarV[8] = { 128, 146,  16,  34, 222, 240, 110, 128 };

    const uint32_t shiftX = (frameIdx * 16U) % w;
    const uint32_t boxSize = (h >= 160U) ? 64U : 32U;
    const uint32_t boxX = (frameIdx * 24U) % (w > boxSize ? (w - boxSize) : 1U);
    const uint32_t boxY = ((h - boxSize) / 2U);

    uint8_t* yPlane = dst;
    for (uint32_t y = 0U; y < h; ++y) {
        uint8_t* row = yPlane + static_cast<size_t>(y) * w;
        const bool inBoxY = (y >= boxY && y < boxY + boxSize);
        for (uint32_t x = 0U; x < w; ++x) {
            if (inBoxY && x >= boxX && x < boxX + boxSize) {
                row[x] = 235U;
            } else {
                const uint32_t sx = (x + shiftX) % w;
                const uint32_t bar = (sx * 8U) / w;
                row[x] = kBarY[bar & 7U];
            }
        }
    }

    uint8_t* uvPlane = dst + static_cast<size_t>(w) * h;
    const uint32_t uvH = h >> 1;
    for (uint32_t cy = 0U; cy < uvH; ++cy) {
        uint8_t* row = uvPlane + static_cast<size_t>(cy) * w;
        const uint32_t y = cy * 2U;
        const bool inBoxY = (y >= boxY && y < boxY + boxSize);
        for (uint32_t x = 0U; x < w; x += 2U) {
            if (inBoxY && x >= boxX && x < boxX + boxSize) {
                row[x]      = 128U;
                row[x + 1U] = 128U;
            } else {
                const uint32_t sx = (x + shiftX) % w;
                const uint32_t bar = (sx * 8U) / w;
                row[x]      = kBarU[bar & 7U];
                row[x + 1U] = kBarV[bar & 7U];
            }
        }
    }
}

struct NalStats {
    uint32_t startCodes = 0U;
    uint32_t vps = 0U;
    uint32_t sps = 0U;
    uint32_t pps = 0U;
    uint32_t idr = 0U;
};

static void CountAnnexBNals(const uint8_t* data, size_t len, bool isHevc, NalStats& st) {
    size_t i = 0;
    while (i + 3 < len) {
        size_t scLen = 0;
        if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1) {
            scLen = 3;
        } else if (i + 4 < len && data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 0 && data[i + 3] == 1) {
            scLen = 4;
        }
        if (scLen > 0) {
            ++st.startCodes;
            const size_t nalOff = i + scLen;
            if (nalOff < len) {
                const uint8_t h0 = data[nalOff];
                if (isHevc) {
                    const uint32_t nalType = (h0 >> 1) & 0x3FU;
                    if (nalType == 32U) ++st.vps;
                    else if (nalType == 33U) ++st.sps;
                    else if (nalType == 34U) ++st.pps;
                    else if (nalType == 19U || nalType == 20U) ++st.idr;
                } else {
                    const uint32_t nalType = h0 & 0x1FU;
                    if (nalType == 7U) ++st.sps;
                    else if (nalType == 8U) ++st.pps;
                    else if (nalType == 5U) ++st.idr;
                }
            }
            i = nalOff + 1;
        } else {
            ++i;
        }
    }
}

struct DecodeRunResult {
    bool     ok            = false;
    uint32_t sessionId     = 0U;
    uint32_t decodedFrames = 0U;
    size_t   totalUnits    = 0U;
    uint32_t finalW        = 0U;
    uint32_t finalH        = 0U;
    uint32_t reconfigs     = 0U;
    uint32_t tagMismatches = 0U;
    uint64_t frameHash     = 14695981039346656037ULL;
    double   elapsedSec    = 0.0;
    double   fps           = 0.0;
    bool     drained       = false;
};

struct SyncBarrier {
    std::mutex              mtx;
    std::condition_variable cv;
    int                     count  = 0;
    int                     target = 0;
    bool                    abort  = false;
    explicit SyncBarrier(int n) : target(n) {}
    bool Wait() {
        std::unique_lock<std::mutex> lk(mtx);
        if (++count >= target) {
            cv.notify_all();
            return !abort;
        }
        cv.wait(lk, [&]() { return count >= target || abort; });
        return !abort;
    }
    void Abort() {
        std::lock_guard<std::mutex> lk(mtx);
        abort = true;
        cv.notify_all();
    }
};

static bool ExecuteDecode(HANDLE h, const char* inPath, uint32_t codec, uint32_t opp, uint32_t flags,
                          uint32_t limit, const char* stop, const char* outPath, bool quiet,
                          SyncBarrier* openBarrier, DecodeRunResult& res) {
    res = {};
    const bool decodeOrder = (flags & EPIVENUS_OPEN_FLAG_DECODE_ORDER) != 0U;
    std::ifstream ifs(inPath, std::ios::binary);
    if (!ifs) {
        fprintf(stderr, "Cannot open input: %s\n", inPath);
        if (openBarrier) openBarrier->Abort();
        return false;
    }
    std::vector<uint8_t> raw((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    auto units = (codec == EPIVENUS_CODEC_VP9 || codec == EPIVENUS_CODEC_VP8)
               ? epi::video::SplitIvf(raw)
               : epi::video::SplitAnnexB(raw, codec == EPIVENUS_CODEC_HEVC);
    if (limit && units.size() > limit) units.resize(limit);
    res.totalUnits = units.size();
    if (units.empty()) {
        fprintf(stderr, "No frames parsed from %s (%zu B)\n", inPath, raw.size());
        if (openBarrier) openBarrier->Abort();
        return false;
    }
    if (!quiet) {
        printf("Parsed %zu frames from %s (%zu B, codec=0x%X)\n", units.size(), inPath, raw.size(), codec);
        fflush(stdout);
    }

    EPIVENUS_DEC_OPEN_IN openIn{};
    openIn.abiVersion = EPIVENUS_ABI_VERSION;
    openIn.codec      = codec;
    openIn.initWidth  = 1280U;
    openIn.initHeight = 720U;
    openIn.oppIndex   = opp;
    openIn.flags      = flags;
    if (!quiet) {
        printf("DEC_OPEN opp=%u stop=%s\n", opp, stop);
        fflush(stdout);
    }
    EPIVENUS_DEC_OPEN_OUT openOut{};
    DWORD retBytes = 0;
    if (!DeviceIoControl(h, IOCTL_EPIVENUS_DEC_OPEN, &openIn, sizeof(openIn), &openOut, sizeof(openOut), &retBytes, nullptr) ||
        openOut.ntStatus != 0U) {
        fprintf(stderr, "DEC_OPEN failed (%s): nt=0x%08X raw=0x%08X step=%s\n",
                inPath, openOut.ntStatus, openOut.rawError, StepName(openOut.failStep));
        if (!quiet) {
            EPIVENUS_DIAG_OUT failure{};
            if (DeviceIoControl(h, IOCTL_EPIVENUS_GET_DIAG, nullptr, 0, &failure, sizeof(failure), &retBytes, nullptr))
                PrintDiag(failure);
        }
        if (openBarrier) openBarrier->Abort();
        return false;
    }
    res.sessionId = openOut.sessionId;
    if (!quiet) {
        printf("DEC_OPEN OK: sid=%u abi=%u codecs=0x%X max=%ux%u flags=0x%X (order=%s opb=%s)\n",
               openOut.sessionId, openOut.abiVersion, openOut.decCodecMask,
               openOut.maxWidth, openOut.maxHeight, openOut.flags,
               (openOut.flags & EPIVENUS_OPEN_OUT_DECODE_ORDER_ACTIVE) ? "decode"
               : (openOut.flags & EPIVENUS_OPEN_OUT_DECODE_ORDER_FALLBACK) ? "display(fallback)" : "display",
               (openOut.flags & EPIVENUS_OPEN_OUT_OPB_CACHED) ? "cached" : "wc");
        fflush(stdout);
    }

    auto closeSession = [&]() -> bool {
        EPIVENUS_DEC_SESSION_ID_IN closeIn{ openOut.sessionId, 0U };
        const auto ok = DeviceIoControl(h, IOCTL_EPIVENUS_DEC_CLOSE, &closeIn, sizeof(closeIn), nullptr, 0, &retBytes, nullptr);
        if (!ok) fprintf(stderr, "DEC_CLOSE failed sid=%u (err=%lu)\n", openOut.sessionId, GetLastError());
        return ok != FALSE;
    };

    if (openBarrier && !openBarrier->Wait()) {
        (void)closeSession();
        return false;
    }

    if (flags & 3U) {
        if (!quiet) { printf("Reached %s, closing session.\n", stop); fflush(stdout); }
        res.ok = closeSession();
        return res.ok;
    }

    std::ofstream ofs;
    if (outPath) ofs.open(outPath, std::ios::binary);

    std::vector<uint8_t> subBuf;
    constexpr size_t kMaxNv12Cap = 16U * 1024U * 1024U;
    std::vector<uint8_t> deqBuf(sizeof(EPIVENUS_DEC_DEQUEUE_OUT) + kMaxNv12Cap);
    size_t currentNv12Cap = (openOut.nv12Size > 0U && openOut.nv12Size <= kMaxNv12Cap)
                          ? openOut.nv12Size : kMaxNv12Cap;

    LARGE_INTEGER freq{}, tStart{}, tEnd{};
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&tStart);

    uint32_t sampleY = 0U, sampleU = 0U, sampleV = 0U;
    auto drainReady = [&](uint32_t waitMs) -> bool {
        while (true) {
            EPIVENUS_DEC_DEQUEUE_IN dqIn{ openOut.sessionId, waitMs, 1U, 0U };
            DWORD got = 0;
            const DWORD deqBytes = static_cast<DWORD>(sizeof(EPIVENUS_DEC_DEQUEUE_OUT) + currentNv12Cap);
            if (!DeviceIoControl(h, IOCTL_EPIVENUS_DEC_DEQUEUE, &dqIn, sizeof(dqIn),
                                 deqBuf.data(), deqBytes, &got, nullptr)) {
                return false;
            }
            const auto* dq = reinterpret_cast<const EPIVENUS_DEC_DEQUEUE_OUT*>(deqBuf.data());
            if (dq->ntStatus != 0U) {
                fprintf(stderr, "DEC_DEQUEUE error sid=%u: nt=0x%08X raw=0x%08X\n",
                        openOut.sessionId, dq->ntStatus, dq->rawError);
                return false;
            }
            if (dq->hasFrame) {
                ++res.decodedFrames;
                if (dq->userTag == 0ULL || dq->userTag > units.size()) ++res.tagMismatches;
                if (!quiet && decodeOrder && res.decodedFrames <= 8U) {
                    printf("  frame[%u] tag=%llu ts=%llu picType=%u\n",
                           res.decodedFrames - 1U,
                           static_cast<unsigned long long>(dq->userTag),
                           static_cast<unsigned long long>(dq->timestampUs),
                           dq->pictureType);
                    fflush(stdout);
                }
                res.finalW = dq->width;
                res.finalH = dq->height;
                const uint8_t* nv12 = deqBuf.data() + sizeof(EPIVENUS_DEC_DEQUEUE_OUT);
                res.frameHash = Fnv1a64(nv12, dq->payloadBytes, res.frameHash);
                if (res.decodedFrames == 1U && dq->payloadBytes >= dq->width * dq->height + 2U) {
                    const size_t mid = (dq->height / 2) * dq->width + (dq->width / 2);
                    sampleY = nv12[mid];
                    const size_t uvOff = dq->width * dq->height + (dq->height / 4) * dq->width + ((dq->width / 2) & ~1U);
                    if (uvOff + 1 < dq->payloadBytes) {
                        sampleU = nv12[uvOff];
                        sampleV = nv12[uvOff + 1];
                    }
                }
                if (ofs.is_open()) ofs.write(reinterpret_cast<const char*>(nv12), dq->payloadBytes);
                if (dq->readyRemaining == 0U && waitMs == 0U) break;
                waitMs = 0U;
            } else {
                if (dq->eosReached) { res.drained = true; return false; }
                break;
            }
        }
        return true;
    };

    for (size_t idx = 0; idx < units.size(); ++idx) {
        const auto& u = units[idx];
        subBuf.resize(sizeof(EPIVENUS_DEC_SUBMIT_IN) + u.length);
        auto* sh = reinterpret_cast<EPIVENUS_DEC_SUBMIT_IN*>(subBuf.data());
        sh->sessionId   = openOut.sessionId;
        sh->flags       = 0U;
        sh->timestampUs = u.ptsUs;
        sh->dataBytes   = static_cast<uint32_t>(u.length);
        sh->timeoutMs   = 1500U;
        sh->userTag     = static_cast<uint64_t>(idx) + 1ULL;
        memcpy(subBuf.data() + sizeof(EPIVENUS_DEC_SUBMIT_IN), raw.data() + u.offset, u.length);

        EPIVENUS_DEC_SUBMIT_OUT subOut{};
        DWORD got = 0;
        if (!DeviceIoControl(h, IOCTL_EPIVENUS_DEC_SUBMIT, subBuf.data(), static_cast<DWORD>(subBuf.size()),
                             &subOut, sizeof(subOut), &got, nullptr) || subOut.ntStatus != 0U) {
            fprintf(stderr, "DEC_SUBMIT[%zu] failed sid=%u: nt=0x%08X raw=0x%08X step=%s\n",
                    idx, openOut.sessionId, subOut.ntStatus, subOut.rawError, StepName(subOut.failStep));
            (void)closeSession();
            return false;
        }
        if (subOut.nv12Size > 0U && subOut.nv12Size <= kMaxNv12Cap) {
            currentNv12Cap = subOut.nv12Size;
        }
        if (!quiet && idx == 0U) {
            printf("DEC_SUBMIT[0] OK: reconfigs=%u ready=%u nv12=%u B\n", subOut.reconfigCount, subOut.readyFrames, subOut.nv12Size);
            fflush(stdout);
        }
        if (!strcmp(stop, "etb1")) {
            res.ok = closeSession();
            return res.ok;
        }
        res.reconfigs = subOut.reconfigCount;
        if (subOut.readyFrames > 0U && !drainReady(0U)) {
            (void)closeSession();
            return false;
        }
    }

    EPIVENUS_DEC_SUBMIT_IN eosIn{ openOut.sessionId, EPIVENUS_FRAME_EOS, 0ULL, 0U, 1500U, 0ULL };
    EPIVENUS_DEC_SUBMIT_OUT eosOut{};
    DWORD got = 0;
    if (!DeviceIoControl(h, IOCTL_EPIVENUS_DEC_SUBMIT, &eosIn, sizeof(eosIn), &eosOut, sizeof(eosOut), &got, nullptr) ||
        eosOut.ntStatus) {
        (void)closeSession();
        return false;
    }
    for (int w = 0; w < 60; ++w) {
        if (!drainReady(50U)) break;
    }

    QueryPerformanceCounter(&tEnd);
    res.elapsedSec = static_cast<double>(tEnd.QuadPart - tStart.QuadPart) / static_cast<double>(freq.QuadPart);
    res.fps = (res.elapsedSec > 0.0) ? (static_cast<double>(res.decodedFrames) / res.elapsedSec) : 0.0;

    if (!quiet) {
        printf("DECODE RESULT: %u/%zu frames decoded (%ux%u, reconfigs=%u) in %.3f s (%.1f fps)\n",
               res.decodedFrames, units.size(), res.finalW, res.finalH, res.reconfigs, res.elapsedSec, res.fps);
        printf("  Center pixel YUV=(%u, %u, %u)  FNV1a64=0x%016llX  tagMismatches=%u\n",
               sampleY, sampleU, sampleV, static_cast<unsigned long long>(res.frameHash), res.tagMismatches);
        fflush(stdout);
    }

    if (!res.drained) fprintf(stderr, "EOS drain did not complete (sid=%u).\n", openOut.sessionId);
    const bool closed = closeSession();
    res.ok = closed && res.drained && res.decodedFrames > 0U;
    return res.ok;
}

static int RunDecode(HANDLE h, int argc, char** argv) {
    if (argc < 3) {
        fprintf(stderr, "Usage: epivenusctl decode <input> [--codec h264|hevc|vp9|vp8] [--out out.nv12] [--opp N] [--force-opp] [--linux-debug] [--decode-order] [--uncached-opb] [--step-stop open|load|start|etb1|full] [--frames N]\n");
        return 1;
    }
    const char* inPath = argv[2];
    const char* outPath = nullptr;
    uint32_t codec = EPIVENUS_CODEC_H264;
    uint32_t opp = 0U, flags = 0U, limit = 0U;
    const char* stop = "full";
    for (int i = 3; i < argc; ++i) {
        if (strcmp(argv[i], "--codec") == 0 && i + 1 < argc) {
            const char* c = argv[++i];
            if (_stricmp(c, "hevc") == 0 || _stricmp(c, "h265") == 0) codec = EPIVENUS_CODEC_HEVC;
            else if (_stricmp(c, "vp9") == 0) codec = EPIVENUS_CODEC_VP9;
            else if (_stricmp(c, "vp8") == 0) codec = EPIVENUS_CODEC_VP8;
            else codec = EPIVENUS_CODEC_H264;
        } else if (strcmp(argv[i], "--force-opp") == 0) {
            flags |= EPIVENUS_FORCE_OPP;
        } else if (strcmp(argv[i], "--linux-debug") == 0) {
            flags |= EPIVENUS_LINUX_DEBUG;
        } else if (strcmp(argv[i], "--decode-order") == 0) {
            flags |= EPIVENUS_OPEN_FLAG_DECODE_ORDER;
        } else if (strcmp(argv[i], "--uncached-opb") == 0) {
            flags |= EPIVENUS_OPEN_FLAG_UNCACHED_OPB;
        } else if (strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            limit = strtoul(argv[++i], nullptr, 10);
            if (!limit) return 1;
        } else if (strcmp(argv[i], "--step-stop") == 0 && i + 1 < argc) {
            stop = argv[++i];
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            outPath = argv[++i];
        } else if (strcmp(argv[i], "--opp") == 0 && i + 1 < argc) {
            opp = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 0));
        } else return 1;
    }
    if (!strcmp(stop, "open")) flags |= EPIVENUS_STOP_OPEN;
    else if (!strcmp(stop, "load")) flags |= EPIVENUS_STOP_LOAD;
    else if (!strcmp(stop, "start")) flags |= EPIVENUS_STOP_START;
    else if (!strcmp(stop, "etb1")) limit = 1U;
    else if (strcmp(stop, "full")) return 1;
    if (opp > 4U || (opp > 1U && !(flags & EPIVENUS_FORCE_OPP))) {
        fprintf(stderr, "Use OPP 0 or 1. Higher clocks require verified MMCX voltage and --force-opp.\n");
        return 1;
    }
    DecodeRunResult res{};
    return ExecuteDecode(h, inPath, codec, opp, flags, limit, stop, outPath, false, nullptr, res) ? 0 : 2;
}

static int RunEncode(HANDLE h, int argc, char** argv) {
    const char* inPath = nullptr;
    const char* outPath = nullptr;
    bool usePattern = false;
    uint32_t codec = EPIVENUS_CODEC_H264;
    uint32_t width = 1280U, height = 720U;
    uint32_t frames = 30U, fps = 30U, bitrate = 4000000U, gop = 30U;
    uint32_t opp = 0U, flags = 0U, workMode = 2U;
    const char* stop = "full";
    uint32_t stopPhase = EPIVENUS_ENC_STOP_FULL;

    for (int i = 2; i < argc; ++i) {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) {
            inPath = argv[++i];
        } else if (strcmp(argv[i], "--pattern") == 0) {
            usePattern = true;
        } else if (strcmp(argv[i], "--codec") == 0 && i + 1 < argc) {
            const char* c = argv[++i];
            if (_stricmp(c, "hevc") == 0 || _stricmp(c, "h265") == 0) codec = EPIVENUS_CODEC_HEVC;
            else if (_stricmp(c, "h264") == 0 || _stricmp(c, "avc") == 0) codec = EPIVENUS_CODEC_H264;
            else { fprintf(stderr, "Unsupported encode codec: %s (use h264 or hevc)\n", c); return 1; }
        } else if (strcmp(argv[i], "--size") == 0 && i + 1 < argc) {
            if (!ParseSizeArg(argv[++i], width, height)) {
                fprintf(stderr, "Invalid --size (expected even WxH in 128..4096 x 96..2176)\n");
                return 1;
            }
        } else if (strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            frames = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 10));
            if (frames == 0U) return 1;
        } else if (strcmp(argv[i], "--fps") == 0 && i + 1 < argc) {
            fps = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 10));
            if (fps == 0U || fps > 240U) return 1;
        } else if (strcmp(argv[i], "--bitrate") == 0 && i + 1 < argc) {
            bitrate = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 10));
            if (bitrate < 64000U || bitrate > 160000000U) return 1;
        } else if (strcmp(argv[i], "--gop") == 0 && i + 1 < argc) {
            gop = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 10));
            if (gop == 0U || gop > 600U) return 1;
        } else if (strcmp(argv[i], "--cbr") == 0) {
            flags |= EPIVENUS_ENC_FLAG_CBR;
        } else if (strcmp(argv[i], "--no-inline-hdr") == 0) {
            flags |= EPIVENUS_ENC_FLAG_NO_INLINE_HDR;
        } else if (strcmp(argv[i], "--no-req-sync") == 0) {
            flags |= EPIVENUS_ENC_FLAG_NO_REQ_SYNC;
        } else if (strcmp(argv[i], "--work-mode") == 0 && i + 1 < argc) {
            workMode = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 10));
            if (workMode != 1U && workMode != 2U) {
                fprintf(stderr, "Invalid --work-mode (expected 1 or 2)\n");
                return 1;
            }
        } else if (strcmp(argv[i], "--stop-at") == 0 && i + 1 < argc) {
            stop = argv[++i];
        } else if (strcmp(argv[i], "--opp") == 0 && i + 1 < argc) {
            opp = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 0));
        } else if (strcmp(argv[i], "--force-opp") == 0) {
            flags |= EPIVENUS_FORCE_OPP;
        } else if (strcmp(argv[i], "--linux-debug") == 0) {
            flags |= EPIVENUS_LINUX_DEBUG;
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            outPath = argv[++i];
        } else {
            fprintf(stderr, "Unknown/incomplete option: %s\n", argv[i]);
            return 1;
        }
    }
    if (strcmp(stop, "full") == 0)         stopPhase = EPIVENUS_ENC_STOP_FULL;
    else if (strcmp(stop, "init") == 0)    stopPhase = EPIVENUS_ENC_STOP_INIT;
    else if (strcmp(stop, "props") == 0)   stopPhase = EPIVENUS_ENC_STOP_PROPS;
    else if (strcmp(stop, "intbufs") == 0) stopPhase = EPIVENUS_ENC_STOP_INTBUFS;
    else if (strcmp(stop, "load") == 0)    stopPhase = EPIVENUS_ENC_STOP_LOAD;
    else if (strcmp(stop, "start") == 0)   stopPhase = EPIVENUS_ENC_STOP_START;
    else if (strcmp(stop, "ftb") == 0)     stopPhase = EPIVENUS_ENC_STOP_FTB;
    else {
        fprintf(stderr, "Invalid --stop-at: %s (expected init|props|intbufs|load|start|ftb|full)\n", stop);
        return 1;
    }
    if (workMode == 1U) flags |= EPIVENUS_ENC_FLAG_WORK_MODE_1;
    flags = (flags & ~EPIVENUS_ENC_STOP_MASK) | (stopPhase << EPIVENUS_ENC_STOP_SHIFT);
    if (!inPath && !usePattern) usePattern = true;
    if (opp > 4U || (opp > 1U && !(flags & EPIVENUS_FORCE_OPP))) {
        fprintf(stderr, "Use OPP 0 or 1. Higher clocks require verified MMCX voltage and --force-opp.\n");
        return 1;
    }

    const size_t nv12FrameBytes = static_cast<size_t>(width) * height * 3U / 2U;
    std::ifstream ifs;
    if (inPath && stopPhase == EPIVENUS_ENC_STOP_FULL) {
        ifs.open(inPath, std::ios::binary);
        if (!ifs) { fprintf(stderr, "Cannot open NV12 input: %s\n", inPath); return 1; }
    }

    EPIVENUS_ENC_OPEN_IN openIn{};
    openIn.abiVersion = EPIVENUS_ABI_VERSION;
    openIn.codec      = codec;
    openIn.width      = width;
    openIn.height     = height;
    openIn.fps        = fps;
    openIn.bitrate    = bitrate;
    openIn.gopLength  = gop;
    openIn.oppIndex   = opp;
    openIn.flags      = flags;

    printf("ENC_OPEN %s %ux%u fps=%u bitrate=%u gop=%u opp=%u workMode=%u reqSync=%u stop=%s src=%s\n",
           (codec == EPIVENUS_CODEC_HEVC) ? "hevc" : "h264",
           width, height, fps, bitrate, gop, opp, workMode,
           (flags & EPIVENUS_ENC_FLAG_NO_REQ_SYNC) ? 0U : 1U, stop, inPath ? inPath : "synthetic-pattern");
    fflush(stdout);

    EPIVENUS_ENC_OPEN_OUT openOut{};
    DWORD retBytes = 0;
    if (!DeviceIoControl(h, IOCTL_EPIVENUS_ENC_OPEN, &openIn, sizeof(openIn), &openOut, sizeof(openOut), &retBytes, nullptr) ||
        openOut.ntStatus != 0U) {
        fprintf(stderr, "ENC_OPEN failed: nt=0x%08X raw=0x%08X step=%s\n",
                openOut.ntStatus, openOut.rawError, StepName(openOut.failStep));
        EPIVENUS_DIAG_OUT failure{};
        if (DeviceIoControl(h, IOCTL_EPIVENUS_GET_DIAG, nullptr, 0, &failure, sizeof(failure), &retBytes, nullptr))
            PrintDiag(failure);
        return 2;
    }
    printf("ENC_OPEN OK: sid=%u %ux%u stride=%u scanlines=%u inBuf=%u outBuf=%u codecs=0x%X\n",
           openOut.sessionId, openOut.width, openOut.height, openOut.yStride, openOut.yScanlines,
           openOut.inputBufSize, openOut.outputBufSize, openOut.encCodecMask);
    fflush(stdout);

    auto closeSession = [&]() -> bool {
        EPIVENUS_DEC_SESSION_ID_IN closeIn{ openOut.sessionId, 0U };
        const auto ok = DeviceIoControl(h, IOCTL_EPIVENUS_ENC_CLOSE, &closeIn, sizeof(closeIn), nullptr, 0, &retBytes, nullptr);
        if (!ok) fprintf(stderr, "ENC_CLOSE failed (err=%lu)\n", GetLastError());
        return ok != FALSE;
    };

    if (stopPhase != EPIVENUS_ENC_STOP_FULL) {
        EPIVENUS_DIAG_OUT stepDiag{};
        if (DeviceIoControl(h, IOCTL_EPIVENUS_GET_DIAG, nullptr, 0, &stepDiag, sizeof(stepDiag), &retBytes, nullptr))
            PrintDiag(stepDiag);
        printf("Reached stop-at=%s, closing session.\n", stop);
        fflush(stdout);
        const bool closed = closeSession();
        return closed ? 0 : 2;
    }

    std::ofstream ofs;
    if (outPath) {
        ofs.open(outPath, std::ios::binary);
        if (!ofs) {
            fprintf(stderr, "Cannot open output: %s\n", outPath);
            (void)closeSession();
            return 1;
        }
    }

    std::vector<uint8_t> nv12(nv12FrameBytes);
    const size_t deqCap = sizeof(EPIVENUS_ENC_DEQUEUE_OUT) + openOut.outputBufSize;
    std::vector<uint8_t> deqBuf(deqCap);
    uint64_t streamHash = 14695981039346656037ULL;
    uint64_t totalBytes = 0ULL;
    uint32_t packets = 0U;
    uint32_t keyframes = 0U;
    uint32_t submitted = 0U;
    bool drained = false;
    NalStats nals{};
    const bool isHevc = (codec == EPIVENUS_CODEC_HEVC);

    LARGE_INTEGER freq{}, tStart{}, tEnd{};
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&tStart);

    auto drainEnc = [&](uint32_t waitMs) -> bool {
        while (true) {
            EPIVENUS_ENC_DEQUEUE_IN dqIn{ openOut.sessionId, waitMs };
            DWORD got = 0;
            if (!DeviceIoControl(h, IOCTL_EPIVENUS_ENC_DEQUEUE, &dqIn, sizeof(dqIn),
                                 deqBuf.data(), static_cast<DWORD>(deqBuf.size()), &got, nullptr)) {
                fprintf(stderr, "ENC_DEQUEUE IOCTL failed (err=%lu)\n", GetLastError());
                return false;
            }
            const auto* dq = reinterpret_cast<const EPIVENUS_ENC_DEQUEUE_OUT*>(deqBuf.data());
            if (dq->ntStatus != 0U) {
                fprintf(stderr, "ENC_DEQUEUE error: nt=0x%08X raw=0x%08X\n", dq->ntStatus, dq->rawError);
                return false;
            }
            if (dq->hasPacket) {
                const uint8_t* bs = deqBuf.data() + sizeof(EPIVENUS_ENC_DEQUEUE_OUT);
                ++packets;
                if (dq->flags & EPIVENUS_FRAME_KEYFRAME) ++keyframes;
                totalBytes += dq->payloadBytes;
                streamHash = Fnv1a64(bs, dq->payloadBytes, streamHash);
                CountAnnexBNals(bs, dq->payloadBytes, isHevc, nals);
                if (ofs.is_open()) ofs.write(reinterpret_cast<const char*>(bs), dq->payloadBytes);
                if (dq->readyRemaining == 0U && waitMs == 0U) break;
                waitMs = 0U;
            } else {
                if (dq->eosReached) { drained = true; return false; }
                break;
            }
        }
        return true;
    };

    for (uint32_t i = 0U; i < frames; ++i) {
        if (inPath) {
            ifs.read(reinterpret_cast<char*>(nv12.data()), static_cast<std::streamsize>(nv12FrameBytes));
            if (static_cast<size_t>(ifs.gcount()) < nv12FrameBytes) break;
        } else {
            GenerateColorBarNv12(nv12.data(), width, height, i);
        }

        EPIVENUS_ENC_SUBMIT_IN subIn{};
        subIn.sessionId   = openOut.sessionId;
        subIn.flags       = (i == 0U && !(flags & EPIVENUS_ENC_FLAG_NO_REQ_SYNC)) ? EPIVENUS_FRAME_KEYFRAME : 0U;
        subIn.timestampUs = (static_cast<uint64_t>(i) * 1000000ULL) / fps;
        subIn.dataBytes   = static_cast<uint32_t>(nv12FrameBytes);
        subIn.timeoutMs   = 1500U;
        subIn.userTag     = static_cast<uint64_t>(i) + 1ULL;

        DWORD got = 0;
        if (!DeviceIoControl(h, IOCTL_EPIVENUS_ENC_SUBMIT,
                             &subIn, sizeof(subIn),
                             nv12.data(), static_cast<DWORD>(nv12FrameBytes), &got, nullptr)) {
            fprintf(stderr, "ENC_SUBMIT[%u] failed (err=%lu)\n", i, GetLastError());
            (void)closeSession();
            return 2;
        }
        ++submitted;
        if (!drainEnc(0U)) {
            (void)closeSession();
            return 2;
        }
    }

    EPIVENUS_ENC_SUBMIT_IN eosIn{ openOut.sessionId, EPIVENUS_FRAME_EOS, 0ULL, 0U, 1500U, 0ULL };
    DWORD got = 0;
    if (!DeviceIoControl(h, IOCTL_EPIVENUS_ENC_SUBMIT, &eosIn, sizeof(eosIn), nullptr, 0, &got, nullptr)) {
        fprintf(stderr, "ENC_SUBMIT(EOS) failed (err=%lu)\n", GetLastError());
        (void)closeSession();
        return 2;
    }
    for (int w = 0; w < 60; ++w) {
        if (!drainEnc(50U)) break;
    }

    QueryPerformanceCounter(&tEnd);
    const double sec = static_cast<double>(tEnd.QuadPart - tStart.QuadPart) / static_cast<double>(freq.QuadPart);
    const double encFps = (sec > 0.0) ? (static_cast<double>(packets) / sec) : 0.0;
    const double avgKbps = (submitted > 0U && fps > 0U)
        ? (static_cast<double>(totalBytes) * 8.0 * static_cast<double>(fps)) / (1000.0 * static_cast<double>(submitted))
        : 0.0;

    printf("ENCODE RESULT: %u packets from %u frames (%ux%u %s) in %.3f s (%.1f fps)\n",
           packets, submitted, width, height, isHevc ? "HEVC" : "H.264", sec, encFps);
    printf("  Bytes=%llu  AvgBitrate=%.1f kbps  Keyframes=%u  NALs[sc=%u vps=%u sps=%u pps=%u idr=%u]  FNV1a64=0x%016llX\n",
           static_cast<unsigned long long>(totalBytes), avgKbps, keyframes,
           nals.startCodes, nals.vps, nals.sps, nals.pps, nals.idr,
           static_cast<unsigned long long>(streamHash));
    if (outPath) printf("  Wrote bitstream to %s\n", outPath);
    fflush(stdout);

    if (!drained) fprintf(stderr, "Encoder EOS drain did not complete.\n");
    const bool closed = closeSession();
    return (closed && drained && packets > 0U && totalBytes > 0U && nals.startCodes > 0U) ? 0 : 3;
}

static int RunMultiTest(int argc, char** argv) {
    if (argc < 4) {
        fprintf(stderr, "Usage: epivenusctl multi-test <clip1> <clip2> [--opp 0|1] [--force-opp] [--frames N] [--verify-seq]\n");
        return 1;
    }
    const char* clip1 = argv[2];
    const char* clip2 = argv[3];
    uint32_t opp = 0U, flags = 0U, limit = 0U;
    bool verifySeq = false;
    for (int i = 4; i < argc; ++i) {
        if (strcmp(argv[i], "--opp") == 0 && i + 1 < argc) opp = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 0));
        else if (strcmp(argv[i], "--force-opp") == 0) flags |= EPIVENUS_FORCE_OPP;
        else if (strcmp(argv[i], "--frames") == 0 && i + 1 < argc) limit = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 10));
        else if (strcmp(argv[i], "--verify-seq") == 0) verifySeq = true;
        else return 1;
    }
    if (opp > 4U || (opp > 1U && !(flags & EPIVENUS_FORCE_OPP))) {
        fprintf(stderr, "Use OPP 0 or 1. Higher clocks require verified MMCX voltage and --force-opp.\n");
        return 1;
    }

    auto readFile = [](const char* p) -> std::vector<uint8_t> {
        std::ifstream f(p, std::ios::binary);
        if (!f) return {};
        return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    };
    const auto raw1 = readFile(clip1);
    const auto raw2 = readFile(clip2);
    if (raw1.empty() || raw2.empty()) {
        fprintf(stderr, "Cannot open input clips (%s, %s)\n", clip1, clip2);
        return 1;
    }
    const uint32_t codec1 = DetectCodecFromPathAndData(clip1, raw1);
    const uint32_t codec2 = DetectCodecFromPathAndData(clip2, raw2);

    HANDLE h1 = CreateFileW(L"\\\\.\\EpiVenus", GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    HANDLE h2 = CreateFileW(L"\\\\.\\EpiVenus", GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (h1 == INVALID_HANDLE_VALUE || h2 == INVALID_HANDLE_VALUE) {
        fprintf(stderr, "Failed to open two handles to \\\\.\\EpiVenus (err=%lu)\n", GetLastError());
        if (h1 != INVALID_HANDLE_VALUE) CloseHandle(h1);
        if (h2 != INVALID_HANDLE_VALUE) CloseHandle(h2);
        return 1;
    }

    printf("MULTI-TEST: clip1=%s (codec=0x%X)  clip2=%s (codec=0x%X)  opp=%u\n",
           clip1, codec1, clip2, codec2, opp);
    fflush(stdout);

    SyncBarrier barrier(2);
    DecodeRunResult r1{}, r2{};
    std::thread t1([&]() {
        (void)ExecuteDecode(h1, clip1, codec1, opp, flags, limit, "full", nullptr, true, &barrier, r1);
    });
    std::thread t2([&]() {
        (void)ExecuteDecode(h2, clip2, codec2, opp, flags, limit, "full", nullptr, true, &barrier, r2);
    });
    t1.join();
    t2.join();

    printf("  [T1] ok=%u sid=%u frames=%u/%zu %ux%u %.1f fps FNV1a64=0x%016llX\n",
           r1.ok ? 1U : 0U, r1.sessionId, r1.decodedFrames, r1.totalUnits, r1.finalW, r1.finalH, r1.fps,
           static_cast<unsigned long long>(r1.frameHash));
    printf("  [T2] ok=%u sid=%u frames=%u/%zu %ux%u %.1f fps FNV1a64=0x%016llX\n",
           r2.ok ? 1U : 0U, r2.sessionId, r2.decodedFrames, r2.totalUnits, r2.finalW, r2.finalH, r2.fps,
           static_cast<unsigned long long>(r2.frameHash));
    fflush(stdout);

    bool ok = r1.ok && r2.ok && r1.sessionId != 0U && r2.sessionId != 0U && r1.sessionId != r2.sessionId;
    if (ok && verifySeq) {
        DecodeRunResult b1{}, b2{};
        const bool sb1 = ExecuteDecode(h1, clip1, codec1, opp, flags, limit, "full", nullptr, true, nullptr, b1);
        const bool sb2 = ExecuteDecode(h2, clip2, codec2, opp, flags, limit, "full", nullptr, true, nullptr, b2);
        const bool match1 = sb1 && (b1.frameHash == r1.frameHash) && (b1.decodedFrames == r1.decodedFrames);
        const bool match2 = sb2 && (b2.frameHash == r2.frameHash) && (b2.decodedFrames == r2.decodedFrames);
        printf("  [SEQ1] ok=%u frames=%u FNV1a64=0x%016llX match=%s\n",
               sb1 ? 1U : 0U, b1.decodedFrames, static_cast<unsigned long long>(b1.frameHash), match1 ? "YES" : "NO");
        printf("  [SEQ2] ok=%u frames=%u FNV1a64=0x%016llX match=%s\n",
               sb2 ? 1U : 0U, b2.decodedFrames, static_cast<unsigned long long>(b2.frameHash), match2 ? "YES" : "NO");
        fflush(stdout);
        ok = ok && match1 && match2;
    }

    CloseHandle(h1);
    CloseHandle(h2);
    printf("MULTI-TEST %s\n", ok ? "PASS" : "FAIL");
    fflush(stdout);
    return ok ? 0 : 2;
}

int main(int argc, char** argv) {
    const char* cmd = (argc >= 2) ? argv[1] : "diag";
    if (strcmp(cmd, "multi-test") == 0) {
        HANDLE probe = CreateFileW(L"\\\\.\\EpiVenus", GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
        if (probe == INVALID_HANDLE_VALUE) {
            fprintf(stderr, "Failed to open \\\\.\\EpiVenus (err=%lu)\n", GetLastError());
            return 1;
        }
        EPIVENUS_DIAG_OUT diag{};
        DWORD retBytes = 0;
        const bool abiOk = DeviceIoControl(probe, IOCTL_EPIVENUS_GET_DIAG, nullptr, 0, &diag, sizeof(diag), &retBytes, nullptr) &&
                           diag.abiVersion == EPIVENUS_ABI_VERSION;
        CloseHandle(probe);
        if (!abiOk) {
            fprintf(stderr, "Matching EpiVenus driver required.\n");
            return 1;
        }
        return RunMultiTest(argc, argv);
    }

    HANDLE h = CreateFileW(L"\\\\.\\EpiVenus", GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        fprintf(stderr, "Failed to open \\\\.\\EpiVenus (err=%lu)\n", GetLastError());
        return 1;
    }

    EPIVENUS_DIAG_OUT diag{};
    DWORD retBytes = 0;
    int rc = 0;

    if ((!strcmp(cmd, "decode") || !strcmp(cmd, "encode") || !strcmp(cmd, "probe")) &&
        (!DeviceIoControl(h, IOCTL_EPIVENUS_GET_DIAG, nullptr, 0, &diag, sizeof(diag), &retBytes, nullptr) ||
         diag.abiVersion != EPIVENUS_ABI_VERSION)) {
        fprintf(stderr, "Matching EpiVenus driver required.\n");
        CloseHandle(h);
        return 1;
    }

    if (strcmp(cmd, "diag") == 0) {
        if (!DeviceIoControl(h, IOCTL_EPIVENUS_GET_DIAG, nullptr, 0, &diag, sizeof(diag), &retBytes, nullptr)) {
            fprintf(stderr, "IOCTL_EPIVENUS_GET_DIAG failed (err=%lu)\n", GetLastError());
            rc = 1;
        } else {
            PrintDiag(diag);
        }
    } else if (strcmp(cmd, "info") == 0) {
        EPIVENUS_INFO_OUT info{};
        if (!DeviceIoControl(h, IOCTL_EPIVENUS_GET_INFO, nullptr, 0, &info, sizeof(info), &retBytes, nullptr)) {
            fprintf(stderr, "IOCTL_EPIVENUS_GET_INFO failed (err=%lu)\n", GetLastError());
            rc = 1;
        } else {
            printf("EpiVenus Info (ABI v%u, size=%u B, soc=%s)\n", info.abiVersion, info.structSize, info.socName);
            printf("  DecCodecs=0x%08X  EncCodecs=0x%08X  Max=%ux%u  OPP=%u..%u\n",
                   info.supportedDecCodecs, info.supportedEncCodecs, info.maxWidth, info.maxHeight,
                   info.defaultOppIndex, info.maxOppIndex);
            printf("  CapFlags=0x%08X [DEC_ORDER=%u CACHED_OPB=%u DIRECT_DEQ=%u USER_TAG=%u MULTI_SESS=%u ENCODE=%u]\n",
                   info.capFlags,
                   (info.capFlags & EPIVENUS_CAP_DECODE_ORDER) ? 1 : 0,
                   (info.capFlags & EPIVENUS_CAP_CACHED_OPB) ? 1 : 0,
                   (info.capFlags & EPIVENUS_CAP_DIRECT_DEQ) ? 1 : 0,
                   (info.capFlags & EPIVENUS_CAP_USER_TAG) ? 1 : 0,
                   (info.capFlags & EPIVENUS_CAP_MULTI_SESSION) ? 1 : 0,
                   (info.capFlags & EPIVENUS_CAP_ENCODE) ? 1 : 0);
        }
    } else if (strcmp(cmd, "probe") == 0) {
        EPIVENUS_PROBE_IN in{};
        in.abiVersion = EPIVENUS_ABI_VERSION;
        in.flags      = EPIVENUS_PROBE_FULL_BOOT;
        in.oppIndex   = 0U;
        bool force = false;
        for (int i = 2; i < argc; ++i) {
            if (strcmp(argv[i], "--clocks-only") == 0)      in.flags = EPIVENUS_PROBE_CLOCKS_ONLY;
            else if (strcmp(argv[i], "--smmu-only") == 0)   in.flags = EPIVENUS_PROBE_SMMU_ONLY;
            else if (strcmp(argv[i], "--force-opp") == 0) force = true;
            else if (strcmp(argv[i], "--keep-up") == 0)     in.flags |= EPIVENUS_PROBE_KEEP_UP;
            else if (strcmp(argv[i], "--skip-mp-var") == 0) in.flags |= EPIVENUS_PROBE_SKIP_MP_VAR;
            else if (strcmp(argv[i], "--opp") == 0 && i + 1 < argc) in.oppIndex = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 0));
            else if (strcmp(argv[i], "--addr") == 0 && i + 1 < argc) in.fwCarveoutAddr = strtoull(argv[++i], nullptr, 0);
        }
        if (force) in.flags |= EPIVENUS_FORCE_OPP;
        if (!DeviceIoControl(h, IOCTL_EPIVENUS_PROBE, &in, sizeof(in), &diag, sizeof(diag), &retBytes, nullptr)) {
            fprintf(stderr, "IOCTL_EPIVENUS_PROBE failed (err=%lu)\n", GetLastError());
            rc = 1;
        } else {
            PrintDiag(diag);
            rc = (diag.lastStep == EPIVENUS_STEP_DONE && diag.lastNtStatus == 0U) ? 0 : 2;
        }
    } else if (strcmp(cmd, "shutdown") == 0) {
        if (!DeviceIoControl(h, IOCTL_EPIVENUS_SHUTDOWN, nullptr, 0, &diag, sizeof(diag), &retBytes, nullptr)) {
            fprintf(stderr, "IOCTL_EPIVENUS_SHUTDOWN failed (err=%lu)\n", GetLastError());
            rc = 1;
        } else {
            PrintDiag(diag);
        }
    } else if (strcmp(cmd, "decode") == 0) {
        rc = RunDecode(h, argc, argv);
    } else if (strcmp(cmd, "encode") == 0) {
        rc = RunEncode(h, argc, argv);
    } else {
        fprintf(stderr, "Usage: epivenusctl [diag | info | probe [...] | shutdown | decode <file> [...] | encode [--in file.nv12 | --pattern] [...] | multi-test <clip1> <clip2> [...]]\n");
        rc = 1;
    }

    CloseHandle(h);
    return rc;
}
