// SPDX-License-Identifier: MIT
// epivenusctl.exe - ARM64 user-mode control, diagnostic & hardware decode CLI for EpiVenus.sys.
#include <windows.h>
#include <winioctl.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <vector>
#include <fstream>

#include "../common/epivenus_ioctl.h"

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
    default:                          return "UNKNOWN";
    }
}

static void PrintDiag(const EPIVENUS_DIAG_OUT& d) {
    printf("EpiVenus Diagnostic (ABI v%u, size=%u B)\n", d.abiVersion, d.structSize);
    printf("  Decode=%s cmd=0x%08X msg=0x%08X close=0x%08X\n",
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
    printf("  SMMU CB10: banks=%u cb10=%u IFACEQ=0x%08X SFR=0x%08X SCTLR=0x%08X->0x%08X FSR=0x%08X\n",
           d.smmuBankCount, d.smmuCb10Found, d.ifaceqIova, d.sfrIova,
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

#include "../common/frame_split.hxx"

static uint64_t Fnv1a64(const uint8_t* p, size_t len, uint64_t h = 14695981039346656037ULL) {
    for (size_t i = 0; i < len; ++i) {
        h ^= p[i];
        h *= 1099511628211ULL;
    }
    return h;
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
    bool decodeOrder = false;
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
            decodeOrder = true;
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
    std::ifstream ifs(inPath, std::ios::binary);
    if (!ifs) { fprintf(stderr, "Cannot open input: %s\n", inPath); return 1; }
    std::vector<uint8_t> raw((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    auto units = (codec == EPIVENUS_CODEC_VP9 || codec == EPIVENUS_CODEC_VP8) ? epi::video::SplitIvf(raw) : epi::video::SplitAnnexB(raw, codec == EPIVENUS_CODEC_HEVC);
    if (limit && units.size() > limit) units.resize(limit);
    if (units.empty()) { fprintf(stderr, "No frames parsed from %s (%zu B)\n", inPath, raw.size()); return 1; }
    printf("Parsed %zu frames from %s (%zu B, codec=0x%X)\n", units.size(), inPath, raw.size(), codec);
    fflush(stdout);

    EPIVENUS_DEC_OPEN_IN openIn{};
    openIn.abiVersion = EPIVENUS_ABI_VERSION;
    openIn.codec      = codec;
    openIn.initWidth  = 1280U;
    openIn.initHeight = 720U;
    openIn.oppIndex   = opp;
    openIn.flags = flags;
    printf("DEC_OPEN opp=%u stop=%s\n", opp, stop);
    fflush(stdout);
    EPIVENUS_DEC_OPEN_OUT openOut{};
    DWORD retBytes = 0;
    if (!DeviceIoControl(h, IOCTL_EPIVENUS_DEC_OPEN, &openIn, sizeof(openIn), &openOut, sizeof(openOut), &retBytes, nullptr) ||
        openOut.ntStatus != 0U) {
        fprintf(stderr, "DEC_OPEN failed: nt=0x%08X raw=0x%08X step=%s\n",
                openOut.ntStatus, openOut.rawError, StepName(openOut.failStep));
        EPIVENUS_DIAG_OUT failure{};
        if (DeviceIoControl(h, IOCTL_EPIVENUS_GET_DIAG, nullptr, 0, &failure, sizeof(failure), &retBytes, nullptr))
            PrintDiag(failure);
        return 2;
    }
    printf("DEC_OPEN OK: sid=%u abi=%u codecs=0x%X max=%ux%u flags=0x%X (order=%s opb=%s)\n",
           openOut.sessionId, openOut.abiVersion, openOut.decCodecMask,
           openOut.maxWidth, openOut.maxHeight, openOut.flags,
           (openOut.flags & EPIVENUS_OPEN_OUT_DECODE_ORDER_ACTIVE) ? "decode"
           : (openOut.flags & EPIVENUS_OPEN_OUT_DECODE_ORDER_FALLBACK) ? "display(fallback)" : "display",
           (openOut.flags & EPIVENUS_OPEN_OUT_OPB_CACHED) ? "cached" : "wc");
    fflush(stdout);

    auto closeSession = [&]() {
        EPIVENUS_DEC_SESSION_ID_IN closeIn{ openOut.sessionId, 0U };
        const auto ok = DeviceIoControl(h, IOCTL_EPIVENUS_DEC_CLOSE, &closeIn, sizeof(closeIn), nullptr, 0, &retBytes, nullptr);
        if (!ok) fprintf(stderr, "DEC_CLOSE failed (err=%lu)\n", GetLastError());
        return ok;
    };
    if (flags & 3U) {
        printf("Reached %s, closing session.\n", stop);
        fflush(stdout);
        return closeSession() ? 0 : 2;
    }
    bool drained = false;
    std::ofstream ofs;
    if (outPath) ofs.open(outPath, std::ios::binary);

    std::vector<uint8_t> subBuf;
    constexpr size_t kMaxNv12Cap = 16U * 1024U * 1024U;
    std::vector<uint8_t> deqBuf(sizeof(EPIVENUS_DEC_DEQUEUE_OUT) + kMaxNv12Cap);
    // Size the METHOD_OUT_DIRECT MDL lock to the active frame size instead of 16 MiB.
    size_t currentNv12Cap = (openOut.nv12Size > 0U && openOut.nv12Size <= kMaxNv12Cap)
                          ? openOut.nv12Size : kMaxNv12Cap;

    LARGE_INTEGER freq{}, tStart{}, tEnd{};
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&tStart);

    uint32_t decodedFrames = 0U;
    uint32_t tagMismatches = 0U;
    uint32_t finalW = 0U, finalH = 0U, reconfigs = 0U;
    uint64_t frameHash = 14695981039346656037ULL;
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
                fprintf(stderr, "DEC_DEQUEUE error: nt=0x%08X raw=0x%08X\n", dq->ntStatus, dq->rawError);
                return false;
            }
            if (dq->hasFrame) {
                ++decodedFrames;
                if (dq->userTag == 0ULL || dq->userTag > units.size()) ++tagMismatches;
                if (decodeOrder && decodedFrames <= 8U) {
                    printf("  frame[%u] tag=%llu ts=%llu picType=%u\n",
                           decodedFrames - 1U,
                           static_cast<unsigned long long>(dq->userTag),
                           static_cast<unsigned long long>(dq->timestampUs),
                           dq->pictureType);
                    fflush(stdout);
                }
                finalW = dq->width;
                finalH = dq->height;
                const uint8_t* nv12 = deqBuf.data() + sizeof(EPIVENUS_DEC_DEQUEUE_OUT);
                frameHash = Fnv1a64(nv12, dq->payloadBytes, frameHash);
                if (decodedFrames == 1U && dq->payloadBytes >= dq->width * dq->height + 2U) {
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
                if (dq->eosReached) { drained = true; return false; }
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
            fprintf(stderr, "DEC_SUBMIT[%zu] failed: nt=0x%08X raw=0x%08X step=%s\n",
                    idx, subOut.ntStatus, subOut.rawError, StepName(subOut.failStep));
            (void)closeSession();
            return 2;
        }
        if (subOut.nv12Size > 0U && subOut.nv12Size <= kMaxNv12Cap) {
            currentNv12Cap = subOut.nv12Size;
        }
        if (idx == 0U) {
            printf("DEC_SUBMIT[0] OK: reconfigs=%u ready=%u nv12=%u B\n", subOut.reconfigCount, subOut.readyFrames, subOut.nv12Size);
            fflush(stdout);
        }
        if (!strcmp(stop, "etb1")) return closeSession() ? 0 : 2;
        reconfigs = subOut.reconfigCount;
        if (subOut.readyFrames > 0U && !drainReady(0U)) { (void)closeSession(); return 2; }
    }

    // Submit EOS to flush remaining DPB frames
    EPIVENUS_DEC_SUBMIT_IN eosIn{ openOut.sessionId, EPIVENUS_FRAME_EOS, 0ULL, 0U, 1500U, 0ULL };
    EPIVENUS_DEC_SUBMIT_OUT eosOut{};
    DWORD got = 0;
    if (!DeviceIoControl(h, IOCTL_EPIVENUS_DEC_SUBMIT, &eosIn, sizeof(eosIn), &eosOut, sizeof(eosOut), &got, nullptr) ||
        eosOut.ntStatus) { (void)closeSession(); return 2; }
    for (int w = 0; w < 60; ++w) {
        if (!drainReady(50U)) break;
    }

    QueryPerformanceCounter(&tEnd);
    const double sec = static_cast<double>(tEnd.QuadPart - tStart.QuadPart) / static_cast<double>(freq.QuadPart);
    const double fps = (sec > 0.0) ? (static_cast<double>(decodedFrames) / sec) : 0.0;

    printf("DECODE RESULT: %u/%zu frames decoded (%ux%u, reconfigs=%u) in %.3f s (%.1f fps)\n",
           decodedFrames, units.size(), finalW, finalH, reconfigs, sec, fps);
    fflush(stdout);
    printf("  Center pixel YUV=(%u, %u, %u)  FNV1a64=0x%016llX  tagMismatches=%u\n",
           sampleY, sampleU, sampleV, static_cast<unsigned long long>(frameHash), tagMismatches);
    fflush(stdout);

    if (!drained) fprintf(stderr, "EOS drain did not complete.\n");
    return closeSession() && drained && decodedFrames > 0U ? 0 : 3;
}

int main(int argc, char** argv) {
    const char* cmd = (argc >= 2) ? argv[1] : "diag";
    HANDLE h = CreateFileW(L"\\\\.\\EpiVenus", GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        fprintf(stderr, "Failed to open \\\\.\\EpiVenus (err=%lu)\n", GetLastError());
        return 1;
    }

    EPIVENUS_DIAG_OUT diag{};
    DWORD retBytes = 0;
    int rc = 0;

    if ((!strcmp(cmd, "decode") || !strcmp(cmd, "probe")) &&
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
    } else {
        fprintf(stderr, "Usage: epivenusctl [diag | probe [...] | shutdown | decode <file> [--codec h264|hevc|vp9|vp8] [--out out.nv12]]\n");
        rc = 1;
    }

    CloseHandle(h);
    return rc;
}
