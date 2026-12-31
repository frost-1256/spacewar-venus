// SPDX-License-Identifier: MIT
// EpiVenus.sys - Open-source KMDF 1.31 driver for Nothing Phone (1) (SM7325 / SC7280)
// Qualcomm Venus VPU (IRIS2_1, HFI v6, vpu20_1v.mbn, PAS ID 9, SMMU CB10).
//
// Stage 0: Clocks/PLL0/GDSCs, SMMU CB10, TrustZone PAS 9 auth, HFI v6 boot & clean power-collapse.
// Stage 1: Full hardware H.264 / HEVC / VP9 / VP8 / MPEG-2 decode (NV12_UBWC DPB + linear NV12 OPB).
// Zero floating-point instructions in kernel mode. All HW access serialized under HwLock at PASSIVE_LEVEL.
#include <ntddk.h>
#include <wdf.h>
#include <stdint.h>
#include <string.h>

#include "../common/epivenus_ioctl.h"
#include "../core/venus_regs.hxx"
#include "../core/venus_elf.hxx"
#include "../core/venus_hfi.hxx"
#include "qctree_sip.hxx"
#include "smmu_cb10.hxx"
#include "decode_session.hxx"

using namespace epi::venus;
using namespace epi::venus::hfi;
using namespace epi::venus::drv;

namespace {

constexpr ULONG  kPoolTag        = 'neVE'; // 'EVen'
constexpr ULONG  kMaxFwFileBytes = 0x00400000U;
// Custom device setup class GUID used strictly with WdfDeviceInitSetDeviceClass so the
// driver's explicit SDDL is not overridden by the System setup class registry ACL.
constexpr GUID kEpiVenusSecClassGuid =
    {0x9F3C7B12, 0x4E85, 0x4A2D, {0x9C, 0x61, 0x3B, 0x5E, 0x8D, 0x20, 0xF7, 0xA4}};

struct KernelMmioIo {
    volatile uint8_t* Gcc   = nullptr;
    volatile uint8_t* Venus = nullptr;

    uint32_t ReadGcc(uint32_t off) const noexcept {
        return READ_REGISTER_ULONG(reinterpret_cast<volatile ULONG*>(Gcc + off));
    }
    void WriteGcc(uint32_t off, uint32_t val) const noexcept {
        WRITE_REGISTER_ULONG(reinterpret_cast<volatile ULONG*>(Gcc + off), val);
    }
    uint32_t ReadVenus(uint32_t off) const noexcept {
        return READ_REGISTER_ULONG(reinterpret_cast<volatile ULONG*>(Venus + off));
    }
    void WriteVenus(uint32_t off, uint32_t val) const noexcept {
        WRITE_REGISTER_ULONG(reinterpret_cast<volatile ULONG*>(Venus + off), val);
    }
    void DelayUs(uint32_t us) const noexcept {
        if (us >= 1000U) {
            LARGE_INTEGER interval{};
            interval.QuadPart = -static_cast<LONGLONG>(us) * 10LL;
            (void)KeDelayExecutionThread(KernelMode, FALSE, &interval);
        } else if (us > 0U) {
            KeStallExecutionProcessor(us);
        }
    }
};

struct DeviceContext {
    WDFDEVICE         Device;
    WDFWAITLOCK       HwLock;

    volatile uint8_t* GccVa;
    volatile uint8_t* VenusVa;
    volatile uint8_t* SmmuVa;

    VenusClockState   ClkState;
    smmu::Cb10Client  Smmu;
    smmu::Mapping     QueueMap;
    IfaceQueueMem     Queues;
    QcTreeClient      Tree;

    bool              PasBooted;
    bool              CoreBooted;
    bool              HfiReady;
    uint32_t          NextSessionId;
    DecodeSession     Dec;
    uint8_t*          MsgScratch;   // 12 KiB non-paged scratch for HFI MSGQ reads
    uint8_t           DebugScratch[kIfaceqVarHugePktSize]; // never alias a pending MSGQ response
    bool              DebugErrorSeen;
    EPIVENUS_DIAG_OUT Diag;
};

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DeviceContext, GetDevCtx)

void SleepMs(uint32_t ms) noexcept {
    LARGE_INTEGER interval{};
    interval.QuadPart = -static_cast<LONGLONG>(ms) * 10000LL;
    (void)KeDelayExecutionThread(KernelMode, FALSE, &interval);
}

// Time is in 100 ns units. Each wait owns one spin budget, including first reconfiguration.
// fastPoll keeps hot decode waits (submit/dequeue) spinning up to 8 ms to avoid the
// default 15.6 ms Windows timer overshoot at 1080p60.
struct PollBudget {
    static uint64_t Now() noexcept {
        ULONG64 qpc;
        return KeQueryInterruptTimePrecise(&qpc);
    }
    const uint64_t start = Now();
    const uint64_t end;
    const bool     fastPoll;
    unsigned spins = 0U;
    explicit PollBudget(uint32_t ms, bool fast = false) noexcept
        : end(start + ms * 10000ULL), fastPoll(fast) {}
    bool Pause() noexcept {
        const auto now = Now();
        if (now >= end) return false;
        const auto elapsed = now - start;
        if (elapsed < 20000ULL && spins < 140U) {
            ++spins;
            KeStallExecutionProcessor(15);
        } else if (fastPoll && elapsed < 80000ULL) {
            KeStallExecutionProcessor(25);
        } else {
            SleepMs(1U);
        }
        return true;
    }
};

bool HasPendingMsg(const DeviceContext* ctx) noexcept {
    if (!ctx || !ctx->Queues.qhdr[kIfaceqMsgIdx]) return false;
    const auto* q = ctx->Queues.qhdr[kIfaceqMsgIdx];
    KeMemoryBarrier();
    return q->read_idx != q->write_idx;
}

uint32_t ReadSmmuCb10Reg(DeviceContext* ctx, uint32_t cbRegOff) noexcept {
    if (!ctx->SmmuVa) return 0U;
    const uint32_t off = 0x80000U + static_cast<uint32_t>(kActiveSocProfile.smmuCbIndex) * 0x1000U + cbRegOff;
    return READ_REGISTER_ULONG(reinterpret_cast<volatile ULONG*>(ctx->SmmuVa + off));
}

void CopyCString(char* dst, size_t dstCap, const char* src, size_t srcLen) noexcept {
    if (!dst || dstCap == 0U) return;
    size_t n = (srcLen < dstCap - 1U) ? srcLen : (dstCap - 1U);
    size_t w = 0U;
    for (size_t i = 0U; i < n; ++i) {
        if (src[i] == '\0') break;
        dst[w++] = (src[i] >= 0x20 && src[i] < 0x7F) ? src[i] : ' ';
    }
    dst[w] = '\0';
}

NTSTATUS EnsureMmioMapped(DeviceContext* ctx) noexcept {
    if (ctx->GccVa && ctx->VenusVa) {
        ctx->Diag.flags |= EPIVENUS_FLAG_MMIO_MAPPED;
        return STATUS_SUCCESS;
    }
    PHYSICAL_ADDRESS pa{};
    if (!ctx->GccVa) {
        pa.QuadPart = static_cast<LONGLONG>(kActiveSocProfile.gccBasePa);
        ctx->GccVa = static_cast<volatile uint8_t*>(MmMapIoSpaceEx(pa, kActiveSocProfile.gccSpan, PAGE_READWRITE | PAGE_NOCACHE));
        if (!ctx->GccVa) return STATUS_INSUFFICIENT_RESOURCES;
    }
    if (!ctx->VenusVa) {
        pa.QuadPart = static_cast<LONGLONG>(kActiveSocProfile.venusBasePa);
        ctx->VenusVa = static_cast<volatile uint8_t*>(MmMapIoSpaceEx(pa, kActiveSocProfile.venusSpan, PAGE_READWRITE | PAGE_NOCACHE));
        if (!ctx->VenusVa) return STATUS_INSUFFICIENT_RESOURCES;
    }
    if (!ctx->SmmuVa) {
        pa.QuadPart = static_cast<LONGLONG>(kActiveSocProfile.appsSmmuBasePa);
        ctx->SmmuVa = static_cast<volatile uint8_t*>(MmMapIoSpaceEx(pa, kActiveSocProfile.appsSmmuSpan, PAGE_READONLY | PAGE_NOCACHE));
    }
    ctx->Diag.flags |= EPIVENUS_FLAG_MMIO_MAPPED;
    return STATUS_SUCCESS;
}

void UnmapAllMmio(DeviceContext* ctx) noexcept {
    if (ctx->SmmuVa)  { MmUnmapIoSpace(const_cast<uint8_t*>(ctx->SmmuVa), kActiveSocProfile.appsSmmuSpan); ctx->SmmuVa = nullptr; }
    if (ctx->VenusVa) { MmUnmapIoSpace(const_cast<uint8_t*>(ctx->VenusVa), kActiveSocProfile.venusSpan);   ctx->VenusVa = nullptr; }
    if (ctx->GccVa)   { MmUnmapIoSpace(const_cast<uint8_t*>(ctx->GccVa), kActiveSocProfile.gccSpan);       ctx->GccVa = nullptr; }
    ctx->Diag.flags &= ~EPIVENUS_FLAG_MMIO_MAPPED;
}

NTSTATUS ReadFileToPool(PCWSTR ntPath, uint8_t** outBuf, uint32_t* outSize) noexcept {
    *outBuf = nullptr;
    *outSize = 0U;
    UNICODE_STRING pathStr{};
    RtlInitUnicodeString(&pathStr, ntPath);
    OBJECT_ATTRIBUTES oa{};
    InitializeObjectAttributes(&oa, &pathStr, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, nullptr, nullptr);
    HANDLE hFile = nullptr;
    IO_STATUS_BLOCK iosb{};
    NTSTATUS st = ZwCreateFile(&hFile, FILE_GENERIC_READ, &oa, &iosb, nullptr, FILE_ATTRIBUTE_NORMAL,
                               FILE_SHARE_READ, FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE,
                               nullptr, 0U);
    if (!NT_SUCCESS(st)) return st;

    FILE_STANDARD_INFORMATION fsi{};
    st = ZwQueryInformationFile(hFile, &iosb, &fsi, sizeof(fsi), FileStandardInformation);
    if (!NT_SUCCESS(st) || fsi.EndOfFile.QuadPart <= 0 || fsi.EndOfFile.QuadPart > kMaxFwFileBytes) {
        ZwClose(hFile);
        return NT_SUCCESS(st) ? STATUS_FILE_TOO_LARGE : st;
    }
    const uint32_t len = static_cast<uint32_t>(fsi.EndOfFile.QuadPart);
    auto* buf = static_cast<uint8_t*>(ExAllocatePool2(POOL_FLAG_NON_PAGED, len, kPoolTag));
    if (!buf) {
        ZwClose(hFile);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    LARGE_INTEGER off{};
    st = ZwReadFile(hFile, nullptr, nullptr, nullptr, &iosb, buf, len, &off, nullptr);
    ZwClose(hFile);
    if (!NT_SUCCESS(st) || iosb.Information != len) {
        ExFreePoolWithTag(buf, kPoolTag);
        return NT_SUCCESS(st) ? STATUS_END_OF_FILE : st;
    }
    *outBuf = buf;
    *outSize = len;
    return STATUS_SUCCESS;
}

void DrainDebugQueue(DeviceContext* ctx) noexcept {
    if (!ctx->Queues.baseVa) return;
    KernelMmioIo io{ctx->GccVa, ctx->VenusVa};
    auto* tmp = ctx->DebugScratch;
    uint32_t bytes = 0U;
    bool txReq = false;
    uint32_t remaining = 256U;
    while (remaining-- && ReadQueue(ctx->Queues, kIfaceqDbgIdx, tmp, sizeof(ctx->DebugScratch), bytes, txReq, []() { KeMemoryBarrier(); })) {
        ++ctx->Diag.hfiDbgCount;
        if (txReq && ctx->CoreBooted) io.WriteVenus(kRegCpuIcSoftIntV6, 1U);
        if (bytes > sizeof(MsgSysDebugHdr)) {
            const auto* hdr = reinterpret_cast<const MsgSysDebugHdr*>(tmp);
            if (hdr->hdr.pkt_type == kMsgSysDebug) {
                const uint32_t msgAvail = bytes - static_cast<uint32_t>(sizeof(MsgSysDebugHdr));
                const auto* line = reinterpret_cast<const char*>(tmp + sizeof(MsgSysDebugHdr));
                if (KeepFirmwareLine(ctx->DebugErrorSeen, line, msgAvail))
                    CopyCString(ctx->Diag.lastDbgMsg, sizeof(ctx->Diag.lastDbgMsg), line, msgAvail);
            }
        }
    }
}

void SnapshotSfr(DeviceContext* ctx) noexcept {
    if (!ctx->Queues.baseVa) return;
    const char* sfrText = reinterpret_cast<const char*>(ctx->Queues.baseVa + kAlignedQueueSize + sizeof(SfrHeader));
    const uint32_t maxLen = kSfrSize - static_cast<uint32_t>(sizeof(SfrHeader));
    // If firmware logged "Err_Fatal", skip past the long QC_IMAGE_VERSION_STRING prefix so the actual reason fits.
    uint32_t start = 0U;
    for (uint32_t i = 0U; i + 9U < maxLen && sfrText[i] != '\0'; ++i) {
        if (sfrText[i] == 'E' && sfrText[i + 1] == 'r' && sfrText[i + 2] == 'r' && sfrText[i + 3] == '_') {
            start = i;
            break;
        }
    }
    CopyCString(ctx->Diag.sfrMsg, sizeof(ctx->Diag.sfrMsg), sfrText + start, maxLen - start);
}

bool SendHfiCmd(DeviceContext* ctx, const void* pkt, bool sync, bool forceRing = false) noexcept {
    KernelMmioIo io{ctx->GccVa, ctx->VenusVa};
    bool shouldRing = false;
    if (!WriteCmdQueue(ctx->Queues, pkt, sync, shouldRing, []() { KeMemoryBarrier(); })) {
        return false;
    }
    if (ctx->Dec.active && ctx->Diag.lastStep != EPIVENUS_STEP_DEC_STOP) {
        ctx->Diag.lastDecodeStep = ctx->Diag.lastStep;
        ctx->Diag.lastCmdType = static_cast<const PktHdr*>(pkt)->pkt_type;
    }
    ++ctx->Diag.hfiCmdCount;
    if (shouldRing || forceRing) {
        io.WriteVenus(kRegCpuIcSoftIntV6, 1U);
    }
    return true;
}

void AckVenusIntr(DeviceContext* ctx) noexcept {
    KernelMmioIo io{ctx->GccVa, ctx->VenusVa};
    const uint32_t intr = io.ReadVenus(kRegWrapperIntrStatus);
    if (intr & (kWrapperIntrA2hMask | kWrapperIntrA2hWdV6Mask | kSciaArg0InitIdleMask)) {
        ctx->Diag.wrapperIntrStatus = intr;
        // CRITICAL IRIS2_1 QUIRK: Clear ONLY CPU_CS_A2HSOFTINTCLR, never WRAPPER_INTR_CLEAR!
        io.WriteVenus(kRegCpuCsA2hSoftIntClr, 1U);
    }
}

bool RecordFirmwareError(DeviceContext* ctx, const MsgEventNotifyHdr& ev) noexcept {
    if (!IsDecodeError(ev, ctx->Dec.sessionId)) return false;
    auto& diag = ctx->Diag;
    diag.lastMsgType = kMsgEventNotify;
    diag.lastEventId = ev.event_id;
    diag.lastEventData1 = ev.event_data1;
    diag.lastEventData2 = ev.event_data2;
    DrainDebugQueue(ctx);
    if (ctx->Dec.probingOptionalProp &&
        ev.event_id == kEventSessionError &&
        ev.shdr.session_id == ctx->Dec.sessionId &&
        (ev.event_data1 == kErrSessionUnsupportedProperty ||
         ev.event_data1 == kErrSessionUnsupportedSetting)) {
        ctx->Dec.optionalPropRejected = true;
        ctx->Dec.optionalPropError = ev.event_data1;
        return true;
    }
    diag.lastRawError = ev.event_data1;
    diag.lastNtStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
    ctx->Dec.sessionError = true;
    ctx->Dec.lastError = ev.event_data1;
    return true;
}

// A SET_PROPERTY has no success response. For this mode wait until the command
// ring drains, then give asynchronous errors one additional polling interval.
constexpr uint32_t kWaitPropertyQuiet = 0U;

bool WaitHfiMsg(DeviceContext* ctx, uint32_t expectPktType, uint8_t* outPkt, uint32_t outCap,
                uint32_t& outBytes, uint32_t timeoutMs) noexcept {
    KernelMmioIo io{ctx->GccVa, ctx->VenusVa};
    outBytes = 0U;
    PollBudget budget(timeoutMs);
    uint64_t quietUntil = 0U;
    do {
        AckVenusIntr(ctx);
        uint32_t bytes = 0U;
        bool txReq = false;
        uint32_t remaining = 256U;
        while (remaining-- && ReadQueue(ctx->Queues, kIfaceqMsgIdx, outPkt, outCap, bytes, txReq, []() { KeMemoryBarrier(); })) {
            ++ctx->Diag.hfiMsgCount;
            if (txReq) io.WriteVenus(kRegCpuIcSoftIntV6, 1U);
            if (ctx->Dec.active && bytes >= sizeof(SessionHdrPkt)) {
                const auto* sh = reinterpret_cast<const SessionHdrPkt*>(outPkt);
                if (ctx->Diag.lastStep != EPIVENUS_STEP_DEC_STOP) ctx->Diag.lastMsgType = sh->hdr.pkt_type;
                if (sh->hdr.pkt_type == kMsgEventNotify && bytes >= sizeof(MsgEventNotifyHdr)) {
                    const auto* ev = reinterpret_cast<const MsgEventNotifyHdr*>(outPkt);
                    if (RecordFirmwareError(ctx, *ev)) return false;
                }
                if (sh->session_id != ctx->Dec.sessionId) continue;
                if (expectPktType == kMsgSessionFlush && sh->hdr.pkt_type == kMsgSessionFillBuffer &&
                    bytes >= sizeof(MsgSessionFbdUncompressedPkt)) {
                    auto& d = ctx->Dec;
                    const auto* f = reinterpret_cast<const MsgSessionFbdUncompressedPkt*>(outPkt);
                    const auto slot = f->output_tag - kDpbTagBase;
                    if (!f->stream_id && slot < d.dpbCount && f->packet_buffer == d.dpbMaps[slot].Iova) {
                        d.dpbQueued[slot] = false;
                        d.dpbHeldRef[slot] = (f->flags & kBufFlagReadOnly) != 0U;
                    }
                }
                if (sh->hdr.pkt_type == kMsgSessionEmptyBuffer && bytes >= sizeof(MsgSessionEbdPkt)) {
                    const auto* e = reinterpret_cast<const MsgSessionEbdPkt*>(outPkt);
                    if (e->input_tag == ctx->Dec.inputTagSeq - 1U && e->packet_buffer == ctx->Dec.inputMap.Iova)
                    {
                        if (!CompleteBuffer(ctx->Dec, e->error_type, true)) return false;
                    }
                }
            }
            if (bytes >= sizeof(PktHdr) && reinterpret_cast<const PktHdr*>(outPkt)->pkt_type == expectPktType) {
                if (ctx->Dec.active && bytes < sizeof(MsgSessionSimpleDonePkt)) return false;
                outBytes = bytes;
                DrainDebugQueue(ctx);
                return true;
            }
        }
        DrainDebugQueue(ctx);
        if (expectPktType == kWaitPropertyQuiet) {
            const auto* q = ctx->Queues.qhdr[kIfaceqCmdIdx];
            KeMemoryBarrier();
            if (q->read_idx == q->write_idx) {
                const auto now = PollBudget::Now();
                const uint64_t quietSpan = ctx->Dec.probingOptionalProp ? 50000ULL : 20000ULL;
                if (quietUntil && now >= quietUntil) return true;
                if (!quietUntil) quietUntil = now + quietSpan;
            }
        }
    } while (HasPendingMsg(ctx) || budget.Pause());
    SnapshotSfr(ctx);
    return false;
}

void SnapshotLiveRegs(DeviceContext* ctx) noexcept {
    if (!ctx->VenusVa) return;
    KernelMmioIo io{ctx->GccVa, ctx->VenusVa};
    ctx->Diag.ownedGccMask     = ctx->ClkState.ownedGcc;
    ctx->Diag.ownedVideoCcMask = ctx->ClkState.ownedVideoCc;
    ctx->Diag.ownedGdscMask    = ctx->ClkState.ownedGdsc;
    if (ctx->Diag.flags & EPIVENUS_FLAG_CLOCKS_ON) {
        ctx->Diag.pll0Mode   = io.ReadVenus(kVideoCcOff + kPllModeOff);
        ctx->Diag.mvscGdsc   = io.ReadVenus(kVideoCcOff + kMvscGdscOff);
        ctx->Diag.mvs0Gdsc   = io.ReadVenus(kVideoCcOff + kMvs0GdscOff);
        ctx->Diag.irisClkCmd = io.ReadVenus(kVideoCcOff + kIrisRcgCmdOff);
        ctx->Diag.irisClkCfg = io.ReadVenus(kVideoCcOff + kIrisRcgCfgOff);
        ctx->Diag.wrapperIntrStatus = io.ReadVenus(kRegWrapperIntrStatus);
        ctx->Diag.sciaCmdArg0       = io.ReadVenus(kRegSciaCmdArg0);
        ctx->Diag.tzCpuStatus       = io.ReadVenus(kRegWrapperTzCpuStatus);
    }
    if (ctx->SmmuVa && ctx->Smmu.IsActive()) {
        ctx->Diag.smmuFsr = ReadSmmuCb10Reg(ctx, 0x058U); // ARM SMMU-500 CBn_FSR = +0x058
    }
}

// Forward declarations for decode session lifecycle
void CloseDecodeSessionLocked(DeviceContext* ctx, bool sendHfiStop) noexcept;
NTSTATUS RunProbeLocked(DeviceContext* ctx, const EPIVENUS_PROBE_IN& req) noexcept;

bool FreeDecodePoolsLocked(DeviceContext*, bool, bool) noexcept;

void ShutdownVenusLocked(DeviceContext* ctx) noexcept {
    if (ctx->Dec.active) {
        SnapshotLiveRegs(ctx);
        SnapshotSfr(ctx);
        ctx->Diag.lastRawError = ctx->Dec.lastError;
        CloseDecodeSessionLocked(ctx, ctx->HfiReady && ctx->CoreBooted);
    }
    KernelMmioIo io{ctx->GccVa, ctx->VenusVa};

    if (!ctx->Diag.closeStatus && ctx->HfiReady && ctx->CoreBooted && ctx->VenusVa) {
        ctx->Diag.lastStep = EPIVENUS_STEP_PC_PREP;
        SysPcPrepPkt pcPkt{};
        BuildSysPcPrep(pcPkt);
        if (SendHfiCmd(ctx, &pcPkt, true)) {
            uint8_t rspBuf[256]{};
            uint32_t rspBytes = 0U;
            if (WaitHfiMsg(ctx, kMsgSysPcPrep, rspBuf, sizeof(rspBuf), rspBytes, 1000U) &&
                rspBytes >= sizeof(MsgSysPcPrepDonePkt)) {
                ctx->Diag.pcPrepError = reinterpret_cast<const MsgSysPcPrepDonePkt*>(rspBuf)->error_type;
            }
        }
        for (uint32_t i = 0U; i < 200U; ++i) {
            const uint32_t a0 = io.ReadVenus(kRegSciaCmdArg0);
            const uint32_t wfi = io.ReadVenus(kRegWrapperTzCpuStatus);
            if ((a0 & kSciaArg0PcReady) && (wfi & kWrapperCpuStatusWfi)) break;
            SleepMs(1U);
        }
    }

    // Reassert and verify before halt/PAS, including a failed CTRL_INIT.
    // The wrapper is still clocked here. No wrapper access after PAS shutdown.
    if (ctx->PasBooted && ctx->VenusVa) {
        if (ctx->CoreBooted) DrainDebugQueue(ctx);
        uint32_t mask = 0U;
        if (!MaskVenusPollingIrqs(io, mask)) {
            ctx->Diag.lastFailAddr = static_cast<uint32_t>(kVenusBasePa + kRegWrapperIntrMask);
            ctx->Diag.lastFailVal = mask;
            ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_DEVICE_HARDWARE_ERROR);
            ctx->Diag.closeStatus = ctx->Diag.lastNtStatus;
        }
        if (ctx->CoreBooted) io.WriteVenus(kRegCpuCsA2hSoftIntClr, 1U);
    }

    if (ctx->CoreBooted && ctx->VenusVa) {
        ctx->Diag.lastStep = EPIVENUS_STEP_HALT_AXI;
        uint32_t lpiStat = 0U;
        (void)VenusHaltAxiIris2_1(io, &lpiStat);
        ctx->CoreBooted = false;
        ctx->HfiReady   = false;
        ctx->Diag.flags &= ~(EPIVENUS_FLAG_CORE_BOOTED | EPIVENUS_FLAG_HFI_READY);
    }

    if (ctx->PasBooted) {
        ctx->Diag.lastStep = EPIVENUS_STEP_PAS_SHUTDOWN;
        VenusSmcCall smc{};
        BuildPasShutdownSmc(kActiveSocProfile.pasId, smc);
        uint32_t rawErr = 0U;
        if (!NT_SUCCESS(ctx->Tree.InvokeSip(smc, rawErr))) {
            ctx->Diag.lastRawError = rawErr;
            ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_DEVICE_HARDWARE_ERROR);
            ctx->Diag.closeStatus = ctx->Diag.lastNtStatus;
            return; // Retain mappings and clocks while PAS may still be running.
        }
        ctx->PasBooted = false;
        ctx->Diag.flags &= ~(EPIVENUS_FLAG_PAS_BOOTED | EPIVENUS_FLAG_MP_VAR_OK);
    }

    if (!FreeDecodePoolsLocked(ctx, true, false) || !ctx->Smmu.UnmapAndFree(ctx->Dec.inputMap)) {
        ctx->Diag.closeStatus = static_cast<uint32_t>(STATUS_DEVICE_HARDWARE_ERROR);
        return;
    }
    RtlZeroMemory(&ctx->Dec, sizeof(ctx->Dec));
    if (ctx->QueueMap.Reservation || ctx->QueueMap.Mdl) {
        if (ctx->Smmu.UnmapAndFree(ctx->QueueMap)) {
            RtlZeroMemory(&ctx->Queues, sizeof(ctx->Queues));
            ctx->Diag.flags &= ~EPIVENUS_FLAG_QUEUE_MAPPED;
        } else {
            ctx->Diag.closeStatus = static_cast<uint32_t>(STATUS_DEVICE_HARDWARE_ERROR);
            return;
        }
    }

    if (ctx->Smmu.IsOpen() || ctx->Smmu.IsActive()) {
        ctx->Smmu.DeactivateAndClose();
        ctx->Diag.flags &= ~(EPIVENUS_FLAG_SMMU_OPEN | EPIVENUS_FLAG_SMMU_ACTIVE);
    }

    if (ctx->VenusVa && ctx->GccVa) {
        VenusClockCtrl<KernelMmioIo> clk(io, ctx->ClkState);
        clk.DisableAllOwned();
        ctx->Diag.flags &= ~(EPIVENUS_FLAG_CLOCKS_ON | EPIVENUS_FLAG_MVS0_HW_CTRL);
    }

    ctx->Diag.ownedGccMask     = ctx->ClkState.ownedGcc;
    ctx->Diag.ownedVideoCcMask = ctx->ClkState.ownedVideoCc;
    ctx->Diag.ownedGdscMask    = ctx->ClkState.ownedGdsc;
}

// ============================================================================
// Stage 1: HFI v6 Video Decoder Session Implementation
// ============================================================================
bool FreeDecodePoolsLocked(DeviceContext* ctx, bool includePersist, bool sendReleaseCmd) noexcept {
    auto& d = ctx->Dec;
    for (uint32_t i = 0U; i < d.dpbCount && i < kMaxDpbBufs; ++i) {
        if (!ctx->Smmu.UnmapAndFree(d.dpbMaps[i])) return false;
        d.dpbQueued[i] = false;
        d.dpbHeldRef[i] = false;
    }
    d.dpbCount = 0U;
    for (uint32_t i = 0U; i < d.opbCount && i < kMaxOpbBufs; ++i) {
        if (!ctx->Smmu.UnmapAndFree(d.opbMaps[i])) return false;
        d.opbQueued[i] = d.opbReady[i] = d.opbHeldRef[i] = false;
    }
    d.opbCount = 0U;
    d.readyHead = d.readyTail = d.readyCount = 0U;

    uint32_t keep = 0U;
    for (uint32_t i = 0U; i < d.intBufCount && i < kMaxInternalBufs; ++i) {
        const bool isPersist = (d.intBufs[i].bufType == kBufInternalPersist ||
                                d.intBufs[i].bufType == kBufInternalPersist1);
        if (!includePersist && isPersist) {
            if (keep != i) d.intBufs[keep] = d.intBufs[i];
            ++keep;
            continue;
        }
        if (sendReleaseCmd && d.intBufs[i].map.Iova != 0U) {
            SessionReleaseInternalBufferPkt rel{};
            BuildSessionReleaseInternalBuf(rel, d.sessionId, d.intBufs[i].bufType,
                                           d.intBufs[i].registeredSize, d.intBufs[i].map.Iova);
            uint32_t rb = 0U;
            if (!SendHfiCmd(ctx, &rel, true) || !ctx->MsgScratch ||
                !WaitHfiMsg(ctx, kMsgSessionReleaseBuffers, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 500U) ||
                rb < sizeof(MsgSessionReleaseBuffersDoneHdr) || reinterpret_cast<const MsgSessionReleaseBuffersDoneHdr*>(ctx->MsgScratch)->error_type) return false;
        }
        if (!ctx->Smmu.UnmapAndFree(d.intBufs[i].map)) return false;
        d.intBufs[i] = {};
    }
    d.intBufCount = keep;
    return true;
}

bool AllocAndRegisterInternalBufsLocked(DeviceContext* ctx, const ParsedBufReqs& reqs, bool includePersist) noexcept {
    auto& d = ctx->Dec;
    for (uint32_t i = 0U; i < reqs.count; ++i) {
        const auto& br = reqs.items[i];
        const bool isPersist = (br.type == kBufInternalPersist || br.type == kBufInternalPersist1);
        const bool isScratch = (br.type == kBufInternalScratch || br.type == kBufInternalScratch1 || br.type == kBufInternalScratch2);
        if (!isScratch && !(includePersist && isPersist)) continue;
        if (br.size == 0U) continue;
        const uint32_t cnt = (br.count_actual > 0U) ? br.count_actual : ((br.count_min > 0U) ? br.count_min : 1U);
        for (uint32_t n = 0U; n < cnt; ++n) {
            if (d.intBufCount >= kMaxInternalBufs) return false;
            auto& slot = d.intBufs[d.intBufCount];
            slot.bufType = br.type;
            slot.registeredSize = br.size;
            if (!NT_SUCCESS(ctx->Smmu.AllocAndMap(br.size, slot.map))) return false;
            SessionSetInternalBufferPkt sp{};
            BuildSessionSetInternalBuf(sp, d.sessionId, br.type, br.size, slot.map.Iova);
            if (!SendHfiCmd(ctx, &sp, false)) {
                (void)ctx->Smmu.UnmapAndFree(slot.map);
                slot = {};
                return false;
            }
            ++d.intBufCount;
        }
    }
    return true;
}

template <typename Packet>
bool SendDecodeProperty(DeviceContext* ctx, const Packet& pkt) noexcept {
    static_assert(offsetof(Packet, property) == 16 && sizeof(Packet) >= 24);
    const bool opening = !ctx->Dec.started;
    if (!SendHfiCmd(ctx, &pkt, opening, opening)) return false;
    auto& diag = ctx->Diag;
    diag.lastProperty = pkt.property;
    const auto* payload = reinterpret_cast<const uint8_t*>(&pkt) + 20U;
    memcpy(&diag.lastPropertyArg0, payload, 4U);
    diag.lastPropertyArg1 = 0U;
    if constexpr (sizeof(Packet) >= 28U) memcpy(&diag.lastPropertyArg1, payload + 4U, 4U);
    // During dynamic reconfiguration, leave EBD/FBD and sequence events to the pump.
    if (!opening) return true;
    uint32_t ignored = 0U;
    return WaitHfiMsg(ctx, kWaitPropertyQuiet, ctx->MsgScratch, kIfaceqVarHugePktSize, ignored, 100U);
}

bool ConfigureDecodeOutputPropsLocked(DeviceContext* ctx, uint32_t w, uint32_t h,
                                      uint32_t dpbCnt, uint32_t opbCnt,
                                      ParsedBufReqs& outReqs) noexcept {
    auto& d = ctx->Dec;
    if (dpbCnt > kMaxDpbBufs || opbCnt > kMaxOpbBufs) return false;
    d.width   = w;
    d.height  = h;
    // vdec_try_fmt_common aligns the capture height, not the visible crop.
    const uint32_t captureH = AlignUp(h, 32U);
    const Nv12Geometry nv12 = CalcNv12Linear(w, captureH);
    d.dpbSize = CalcNv12UbwcSize(w, captureH);
    d.opbSize = nv12.totalBytes;

    SessionSetProp1U32Pkt work{};
    BuildSessionSetProp1(work, d.sessionId, kPropParamWorkMode, DecoderWorkMode(d.codec, w, captureH, d.interlaced));
    if (!SendDecodeProperty(ctx, work)) return false;

    SessionSetFrameSizePkt fs{};
    // 2. Uncompressed formats & IRIS2_1 multi-stream (matching Linux vdec_output_conf)
    SessionSetProp2U32Pkt p2{};
    BuildSessionSetProp2(p2, d.sessionId, kPropParamUncompFmtSelect, kBufOutput2, kColorFmtNv12);
    if (!SendDecodeProperty(ctx, p2)) return false;

    SessionSetPlaneConstraintsPkt pc{};
    BuildSessionSetNv12ConstraintsV6(pc, d.sessionId, kBufOutput2);
    if (!SendDecodeProperty(ctx, pc)) return false;

    SessionSetMultiStreamPkt ms{};
    BuildSessionSetMultiStream(ms, d.sessionId, kBufOutput, 0U);
    if (!SendDecodeProperty(ctx, ms)) return false;
    BuildSessionSetMultiStream(ms, d.sessionId, kBufOutput2, 1U);
    if (!SendDecodeProperty(ctx, ms)) return false;

    BuildSessionSetProp2(p2, d.sessionId, kPropParamUncompFmtSelect, kBufOutput, kColorFmtNv12Ubwc);
    if (!SendDecodeProperty(ctx, p2)) return false;

    // OUTPUT2 frame size MUST be set after MULTI_STREAM enables OUTPUT2
    BuildSessionSetFrameSize(fs, d.sessionId, kBufOutput2, w, captureH);
    if (!SendDecodeProperty(ctx, fs)) return false;

    // 3. Compute Venus v6 (IRIS2_1) buffer requirements on host (hfi_plat_bufs_v6.c)
    //    NOTE: vpu20_1v.mbn hits Err_Fatal on HFI_CMD_SESSION_GET_PROPERTY(BUFFER_REQUIREMENTS).
    CalcVenusV6DecBufReqs(d.codec, w, captureH, dpbCnt, true, kActiveSocProfile.numVppPipes, outReqs);
    for (uint32_t i = 0U; i < outReqs.count; ++i) {
        if (outReqs.items[i].type == kBufOutput && outReqs.items[i].size > d.dpbSize) {
            d.dpbSize = AlignUp(outReqs.items[i].size, 4096U);
        }
        if (outReqs.items[i].type == kBufOutput2 && outReqs.items[i].size > d.opbSize) {
            d.opbSize = AlignUp(outReqs.items[i].size, 4096U);
        }
    }

    // 4. Buffer sizes & 4xx/6xx counts (BUFFER_ALLOC_MODE is NOT implemented on Venus 4xx/6xx)
    BuildSessionSetProp2(p2, d.sessionId, kPropParamBufferSizeActual, kBufOutput2, d.opbSize);
    if (!SendDecodeProperty(ctx, p2)) return false;
    BuildSessionSetProp2(p2, d.sessionId, kPropParamBufferSizeActual, kBufOutput, d.dpbSize);
    if (!SendDecodeProperty(ctx, p2)) return false;

    SessionSetProp3U32Pkt p3{};
    BuildSessionSetBufCount4xx(p3, d.sessionId, kBufInput, 4U, 4U);
    if (!SendDecodeProperty(ctx, p3)) return false;
    BuildSessionSetBufCount4xx(p3, d.sessionId, kBufOutput, 32U, 32U);
    if (!SendDecodeProperty(ctx, p3)) return false;
    BuildSessionSetBufCount4xx(p3, d.sessionId, kBufOutput2, 32U, 32U);
    if (!SendDecodeProperty(ctx, p3)) return false;

    return true;
}

bool QueueDpbSlotLocked(DeviceContext* ctx, uint32_t slot) noexcept {
    auto& d = ctx->Dec;
    if (slot >= d.dpbCount || d.dpbMaps[slot].Iova == 0U || d.dpbQueued[slot] || d.dpbHeldRef[slot]) return true;
    SessionFillBufferPkt ftb{};
    BuildSessionFtb(ftb, d.sessionId, kBufOutput, d.dpbMaps[slot].Iova, d.dpbSize, kDpbTagBase + slot);
    if (!SendHfiCmd(ctx, &ftb, false)) { d.sessionError = true; return false; }
    d.dpbQueued[slot] = true;
    return true;
}

bool QueueOpbSlotLocked(DeviceContext* ctx, uint32_t slot) noexcept {
    auto& d = ctx->Dec;
    if (slot >= d.opbCount || d.opbMaps[slot].Iova == 0U || d.opbQueued[slot] || d.opbReady[slot] || d.opbHeldRef[slot]) return true;
    SessionFillBufferPkt ftb{};
    BuildSessionFtb(ftb, d.sessionId, kBufOutput2, d.opbMaps[slot].Iova, d.opbSize, slot);
    if (!SendHfiCmd(ctx, &ftb, false)) { d.sessionError = true; return false; }
    d.opbQueued[slot] = true;
    return true;
}

bool HandleSequenceChangeLocked(DeviceContext* ctx, const ParsedSeqChange& sc) noexcept {
    auto& d = ctx->Dec;
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_RECONFIG;
    const uint32_t newW = (sc.width > 0U) ? sc.width : d.width;
    const uint32_t newH = (sc.height > 0U) ? sc.height : d.height;
    d.interlaced = sc.interlaced;
    const uint32_t fwMin = d.codec == kCodecVp9 ? 11U : sc.minBufCount;
    if (sc.bitDepth != 0U || newW < 128U || newW > 4096U || newH < 96U || newH > 2176U ||
        ((newW | newH) & 1U) || fwMin > kMaxOpbBufs) return false;
    if (sc.cropW > 0U && sc.cropH > 0U) {
        d.cropX = sc.cropX; d.cropY = sc.cropY; d.cropW = sc.cropW; d.cropH = sc.cropH;
    } else {
        d.cropX = 0U; d.cropY = 0U; d.cropW = newW; d.cropH = newH;
    }

    const auto minimum = MinimumOutputCount(d.codec);
    const uint32_t wantDpb = fwMin > minimum ? fwMin : minimum;
    const uint32_t wantOpb = wantDpb;

    // Release scratch internal buffers + previous DPB/OPB pools
    if (d.reconfigured) {
        SessionFlushPkt flush{};
        BuildSessionFlush(flush, d.sessionId, kFlushOutput);
        uint32_t rb = 0U;
        if (!SendHfiCmd(ctx, &flush, true) ||
            !WaitHfiMsg(ctx, kMsgSessionFlush, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 1500U) ||
            rb < sizeof(MsgSessionFlushDonePkt) ||
            reinterpret_cast<const MsgSessionFlushDonePkt*>(ctx->MsgScratch)->error_type ||
            reinterpret_cast<const MsgSessionFlushDonePkt*>(ctx->MsgScratch)->flush_type != kFlushOutput) return false;
        // A flush may leave references from the old sequence with firmware.
        // Fail closed and defer unmapping to PAS shutdown in that case.
        for (uint32_t i = 0; i < d.dpbCount; ++i)
            if (d.dpbQueued[i] || d.dpbHeldRef[i]) return false;
        for (uint32_t i = 0; i < d.opbCount; ++i)
            if (d.opbHeldRef[i]) return false;
    }

    ParsedBufReqs reqs{};
    if (!ConfigureDecodeOutputPropsLocked(ctx, newW, newH, wantDpb, wantOpb, reqs)) {
        d.sessionError = true;
        return false;
    }
    if (!FreeDecodePoolsLocked(ctx, false, true)) return false;
    if (!AllocAndRegisterInternalBufsLocked(ctx, reqs, false)) {
        d.sessionError = true;
        return false;
    }

    // Allocate DPB (OUTPUT UBWC) & OPB (OUTPUT2 linear NV12) CB10 pools
    for (uint32_t i = 0U; i < wantDpb; ++i) {
        if (!NT_SUCCESS(ctx->Smmu.AllocAndMap(d.dpbSize, d.dpbMaps[i]))) {
            d.dpbCount = i;
            d.sessionError = true;
            return false;
        }
        d.dpbQueued[i] = false;
        d.dpbHeldRef[i] = false;
    }
    d.dpbCount = wantDpb;

    const MEMORY_CACHING_TYPE opbCache = d.uncachedOpb ? MmWriteCombined : MmCached;
    d.opbCached = (opbCache == MmCached);
    for (uint32_t i = 0U; i < wantOpb; ++i) {
        if (!NT_SUCCESS(ctx->Smmu.AllocAndMap(d.opbSize, d.opbMaps[i], opbCache))) {
            d.opbCount = i;
            d.sessionError = true;
            return false;
        }
        d.opbQueued[i] = d.opbReady[i] = d.opbHeldRef[i] = false;
    }
    d.opbCount = wantOpb;

    // Send HFI_CMD_SESSION_CONTINUE and queue all DPB + OPB buffers!
    SessionSimpleCmdPkt cont{};
    BuildSessionSimple(cont, d.sessionId, kCmdSessionContinue);
    if (!SendHfiCmd(ctx, &cont, false)) {
        d.sessionError = true;
        return false;
    }
    for (uint32_t i = 0U; i < d.dpbCount; ++i) (void)QueueDpbSlotLocked(ctx, i);
    for (uint32_t i = 0U; i < d.opbCount; ++i) (void)QueueOpbSlotLocked(ctx, i);

    if (d.sessionError) return false;
    d.reconfigured = true;
    ++d.reconfigCount;
    return true;
}

void PumpDecodeMessagesOnceLocked(DeviceContext* ctx) noexcept {
    if (!ctx->MsgScratch) return;
    KernelMmioIo io{ctx->GccVa, ctx->VenusVa};
    AckVenusIntr(ctx);

    uint32_t bytes = 0U;
    bool txReq = false;
    uint32_t remaining = 256U;
    while (remaining-- && ReadQueue(ctx->Queues, kIfaceqMsgIdx, ctx->MsgScratch, kIfaceqVarHugePktSize, bytes, txReq, []() { KeMemoryBarrier(); })) {
        ++ctx->Diag.hfiMsgCount;
        if (txReq) io.WriteVenus(kRegCpuIcSoftIntV6, 1U);
        if (bytes < sizeof(PktHdr)) continue;

        const uint32_t ptype = reinterpret_cast<const PktHdr*>(ctx->MsgScratch)->pkt_type;
        ctx->Diag.lastMsgType = ptype;
        auto& d = ctx->Dec;

        if (ptype == kMsgSessionEmptyBuffer && bytes >= sizeof(MsgSessionEbdPkt)) {
            const auto* ebd = reinterpret_cast<const MsgSessionEbdPkt*>(ctx->MsgScratch);
            if (ebd->shdr.session_id == d.sessionId && ebd->input_tag == d.inputTagSeq - 1U &&
                ebd->packet_buffer == d.inputMap.Iova) {
                if (!CompleteBuffer(d, ebd->error_type, true)) return;
            }
        } else if (ptype == kMsgSessionFillBuffer && bytes >= sizeof(MsgSessionFbdUncompressedPkt)) {
            const auto* fbd = reinterpret_cast<const MsgSessionFbdUncompressedPkt*>(ctx->MsgScratch);
            if (fbd->shdr.session_id == d.sessionId) {
                if (!CompleteBuffer(d, fbd->error_type, false)) return;
                const uint32_t slot = fbd->stream_id == 0U ? fbd->output_tag - kDpbTagBase : fbd->output_tag;
                if (fbd->stream_id == 0U && slot < d.dpbCount && d.dpbQueued[slot] &&
                    fbd->packet_buffer == d.dpbMaps[slot].Iova) {
                    d.dpbQueued[slot] = false;
                    if (fbd->flags & kBufFlagReadOnly) {
                        d.dpbHeldRef[slot] = true;
                    } else if (!d.eosReached && !(fbd->flags & kBufFlagEos)) {
                        (void)QueueDpbSlotLocked(ctx, slot);
                    }
                } else if (fbd->stream_id == 1U && slot < d.opbCount && d.opbQueued[slot] &&
                           fbd->packet_buffer == d.opbMaps[slot].Iova) {
                    d.opbQueued[slot] = false;
                    d.opbHeldRef[slot] = (fbd->flags & kBufFlagReadOnly) != 0U;
                    if (fbd->filled_len && (fbd->offset > d.opbSize || fbd->filled_len > d.opbSize - fbd->offset ||
                        fbd->frame_width > d.width || fbd->frame_height > AlignUp(d.height, 32U))) {
                        d.sessionError = true;
                        return;
                    }
                    if (fbd->flags & kBufFlagEos) d.eosReached = true;
                    if (fbd->filled_len > 0U) {
                        ReadyFrameMeta m{};
                        m.opbSlot     = slot;
                        m.width       = (fbd->frame_width > 0U) ? fbd->frame_width : d.width;
                        m.height      = (fbd->frame_height > 0U && fbd->frame_height < d.height) ? fbd->frame_height : d.height;
                        m.cropX       = (d.cropW > 0U) ? d.cropX : fbd->start_x_coord;
                        m.cropY       = (d.cropH > 0U) ? d.cropY : fbd->start_y_coord;
                        m.cropW       = (d.cropW > 0U) ? d.cropW : m.width;
                        m.cropH       = (d.cropH > 0U) ? d.cropH : m.height;
                        const uint64_t fwTs = (static_cast<uint64_t>(fbd->time_stamp_hi) << 32) | fbd->time_stamp_lo;
                        ResolveFrameTag(d, fwTs, m.timestampUs, m.userTag);
                        m.flags       = fbd->flags;
                        m.pictureType = fbd->picture_type;
                        m.offset      = fbd->offset;
                        m.filledLen   = fbd->filled_len;
                        if (!PushReadyFrame(d, m)) { d.sessionError = true; return; }
                        d.opbReady[slot] = true;
                    } else if (RecycleEmptyOutput(fbd->filled_len, fbd->flags, d.eosReached)) {
                        (void)QueueOpbSlotLocked(ctx, slot);
                    }
                }
            }
        } else if (ptype == kMsgEventNotify && bytes >= sizeof(MsgEventNotifyHdr)) {
            const auto* ev = reinterpret_cast<const MsgEventNotifyHdr*>(ctx->MsgScratch);
            if (RecordFirmwareError(ctx, *ev)) return;
            if (ev->shdr.session_id != d.sessionId) {
                continue;
            } else if (ev->event_id == kEventSessionSeqChanged) {
                ParsedSeqChange sc{};
                if (!ParseEventSeqChanged(ctx->MsgScratch, bytes, sc) || !HandleSequenceChangeLocked(ctx, sc)) {
                    d.sessionError = true;
                    return;
                }
            } else if (ev->event_id == kEventReleaseBufferRef &&
                       bytes >= sizeof(MsgEventNotifyHdr) + sizeof(EventReleaseBufferRefData)) {
                const auto* rel = reinterpret_cast<const EventReleaseBufferRefData*>(
                    ctx->MsgScratch + sizeof(MsgEventNotifyHdr));
                if (ReleaseReference(d, *rel)) {
                    if (rel->output_tag < kDpbTagBase) (void)QueueOpbSlotLocked(ctx, rel->output_tag);
                    else (void)QueueDpbSlotLocked(ctx, rel->output_tag - kDpbTagBase);
                }
            }
        }
    }
    DrainDebugQueue(ctx);
}

void CloseDecodeSessionLocked(DeviceContext* ctx, bool sendHfiStop) noexcept {
    auto& d = ctx->Dec;
    if (!d.active) return;

    if (sendHfiStop && ctx->HfiReady && ctx->MsgScratch) {
        ctx->Diag.lastStep = EPIVENUS_STEP_DEC_STOP;
        auto finish = [&](const void* cmd, uint32_t msg) {
            uint32_t rb = 0U;
            if (!SendHfiCmd(ctx, cmd, true) ||
                !WaitHfiMsg(ctx, msg, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 750U)) return false;
            return rb >= sizeof(MsgSessionSimpleDonePkt) &&
                reinterpret_cast<const MsgSessionSimpleDonePkt*>(ctx->MsgScratch)->error_type == kErrNone;
        };
        SessionSimpleCmdPkt cmd{};
        bool ok = !d.sessionError;
        if (ok && d.started) {
            BuildSessionSimple(cmd, d.sessionId, kCmdSessionStop);
            ok = finish(&cmd, kMsgSessionStop);
        }
        if (ok && d.loaded) {
            BuildSessionSimple(cmd, d.sessionId, kCmdSessionReleaseResources);
            ok = finish(&cmd, kMsgSessionReleaseResources);
        }
        // Unregister while the session exists. Pin backing pages until PAS is down.
        for (uint32_t i = 0; ok && i < d.intBufCount; ++i) {
            const auto& b = d.intBufs[i];
            if (!b.map.Iova) continue;
            SessionReleaseInternalBufferPkt rel{};
            BuildSessionReleaseInternalBuf(rel, d.sessionId, b.bufType, b.registeredSize, b.map.Iova);
            ok = finish(&rel, kMsgSessionReleaseBuffers);
        }
        if (ok) {
            BuildSessionSimple(cmd, d.sessionId, kCmdSysSessionEnd);
            ok = finish(&cmd, kMsgSysSessionEnd);
        }
        if (!ok) ctx->Diag.closeStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
    }
    d.active = false;
    ctx->Diag.flags &= ~EPIVENUS_FLAG_SESSION_OPEN;
}

NTSTATUS OpenDecodeSessionLocked(DeviceContext* ctx, const EPIVENUS_DEC_OPEN_IN& in, EPIVENUS_DEC_OPEN_OUT& out) noexcept {
    RtlZeroMemory(&out, sizeof(out));
    const uint32_t phase = in.flags & 3U;
    constexpr uint32_t kAllowedOpenFlags =
        EPIVENUS_FORCE_OPP | EPIVENUS_LINUX_DEBUG |
        EPIVENUS_OPEN_FLAG_DECODE_ORDER | EPIVENUS_OPEN_FLAG_UNCACHED_OPB | 3U;
    if (in.abiVersion != EPIVENUS_ABI_VERSION || !OppAllowed(in.oppIndex, (in.flags & EPIVENUS_FORCE_OPP) != 0U) ||
        (in.flags & ~kAllowedOpenFlags) ||
        (in.codec && in.codec != kCodecH264 && in.codec != kCodecHevc &&
         in.codec != kCodecVp8 && in.codec != kCodecVp9 && in.codec != kCodecMpeg2)) {
        out.ntStatus = static_cast<uint32_t>(STATUS_INVALID_PARAMETER);
        return STATUS_INVALID_PARAMETER;
    }
    // Never inherit a previous forced clock from a KEEP_UP probe.
    {
        EPIVENUS_PROBE_IN probe{};
        probe.abiVersion = EPIVENUS_ABI_VERSION;
        probe.flags      = EPIVENUS_PROBE_FULL_BOOT | EPIVENUS_PROBE_KEEP_UP;
        probe.flags |= in.flags & (EPIVENUS_FORCE_OPP | EPIVENUS_LINUX_DEBUG);
        probe.oppIndex = in.oppIndex;
        const NTSTATUS bootSt = RunProbeLocked(ctx, probe);
        if (!NT_SUCCESS(bootSt) || !ctx->HfiReady) {
            out.ntStatus = static_cast<uint32_t>(bootSt);
            out.rawError = ctx->Diag.lastRawError;
            out.failStep = ctx->Diag.lastStep;
            return bootSt;
        }
    }

    auto& d = ctx->Dec;
    RtlZeroMemory(&d, sizeof(d));
    const uint32_t sid = (++ctx->NextSessionId == 0U) ? (++ctx->NextSessionId) : ctx->NextSessionId;
    const uint32_t codec = (in.codec != 0U) ? in.codec : EPIVENUS_CODEC_H264;
    const uint32_t initW = (in.initWidth >= 128U && in.initWidth <= 4096U) ? in.initWidth : 1280U;
    const uint32_t initH = (in.initHeight >= 96U && in.initHeight <= 2176U) ? in.initHeight : 720U;

    if (!(ctx->Diag.decCodecMask & codec)) {
        out.ntStatus = static_cast<uint32_t>(STATUS_NOT_SUPPORTED);
        ShutdownVenusLocked(ctx);
        return STATUS_NOT_SUPPORTED;
    }
    d.inputTagSeq = 1U;
    d.sessionId = sid;
    d.codec     = codec;
    d.width     = initW;
    d.height    = initH;
    d.requestDecodeOrder = (in.flags & EPIVENUS_OPEN_FLAG_DECODE_ORDER) != 0U;
    d.uncachedOpb        = (in.flags & EPIVENUS_OPEN_FLAG_UNCACHED_OPB) != 0U;
    d.opbCached          = !d.uncachedOpb;
    ResetInputTags(d);
    d.active    = true;
    ctx->Diag.flags |= EPIVENUS_FLAG_SESSION_OPEN;

    auto fillOpenCaps = [&]() noexcept {
        out.sessionId    = d.sessionId;
        out.abiVersion   = EPIVENUS_ABI_VERSION;
        out.decCodecMask = ctx->Diag.decCodecMask ? ctx->Diag.decCodecMask : kActiveSocProfile.decCodecMask;
        out.maxWidth     = kActiveSocProfile.maxWidth;
        out.maxHeight    = kActiveSocProfile.maxHeight;
        out.flags        = 0U;
        if (!d.decodeOrderFallback) out.flags |= EPIVENUS_OPEN_OUT_DECODE_ORDER_SUPPORTED;
        if (d.decodeOrderActive)    out.flags |= EPIVENUS_OPEN_OUT_DECODE_ORDER_ACTIVE;
        if (d.decodeOrderFallback)  out.flags |= EPIVENUS_OPEN_OUT_DECODE_ORDER_FALLBACK;
        if (d.opbCached)            out.flags |= EPIVENUS_OPEN_OUT_OPB_CACHED;
    };

    // 1. HFI_CMD_SYS_SESSION_INIT
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_INIT;
    SessionInitPkt sInit{};
    BuildSessionInit(sInit, sid, kSessionTypeDec, codec);
    uint32_t rb = 0U;
    if (!SendHfiCmd(ctx, &sInit, true) ||
        !WaitHfiMsg(ctx, kMsgSysSessionInit, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 2000U) ||
        rb < sizeof(MsgSessionInitDoneHdr)) {
        const NTSTATUS failure = d.sessionError ? STATUS_DEVICE_PROTOCOL_ERROR : STATUS_IO_TIMEOUT;
        out.ntStatus = static_cast<uint32_t>(failure);
        out.rawError = d.lastError;
        out.failStep = EPIVENUS_STEP_DEC_INIT;
        CloseDecodeSessionLocked(ctx, false);
        ShutdownVenusLocked(ctx);
        return failure;
    }
    const uint32_t initErr = reinterpret_cast<const MsgSessionInitDoneHdr*>(ctx->MsgScratch)->error_type;
    if (initErr != kErrNone) {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = initErr;
        out.failStep = EPIVENUS_STEP_DEC_INIT;
        CloseDecodeSessionLocked(ctx, false);
        ShutdownVenusLocked(ctx);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }

    auto failProps = [&]() -> NTSTATUS {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = d.lastError;
        out.failStep = EPIVENUS_STEP_DEC_PROPS;
        SnapshotLiveRegs(ctx);
        SnapshotSfr(ctx);
        ShutdownVenusLocked(ctx);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    };

    // 2. Mandatory IRIS2_1 (HFI v6) decode properties
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_PROPS;
    SessionSetProp1U32Pkt p1{};
    SessionSetFrameSizePkt input{};
    BuildSessionSetFrameSize(input, sid, kBufInput, initW, initH);
    if (!SendDecodeProperty(ctx, input)) return failProps();
    // vdec_start_streaming acquires core 1 before vdec_start_output.
    BuildSessionSetProp1(p1, sid, kPropConfigVideoCoresUsage, 1U);
    if (!SendDecodeProperty(ctx, p1)) return failProps();
    if (d.requestDecodeOrder) {
        d.probingOptionalProp  = true;
        d.optionalPropRejected = false;
        d.optionalPropError    = 0U;
        BuildSessionSetOutputOrder(p1, sid, kOutputOrderDecode);
        const bool ok = SendDecodeProperty(ctx, p1);
        d.probingOptionalProp = false;
        if (d.sessionError) return failProps();
        if (d.optionalPropRejected) {
            d.decodeOrderActive   = false;
            d.decodeOrderFallback = true;
        } else if (!ok) {
            return failProps();
        } else {
            d.decodeOrderActive   = true;
            d.decodeOrderFallback = false;
        }
    }
    if (SupportsSufficientSeqChange(ctx->Diag.fwImageVersion)) {
        BuildSessionSetProp1(p1, sid, kPropParamVdecEnableSuffSeqChg, 1U);
        if (!SendDecodeProperty(ctx, p1)) return failProps();
    }
    SessionSetProp2U32Pkt conceal{};
    BuildSessionSetProp2(conceal, sid, kPropParamVdecConcealColor, 0x808010U, 0x08020010U);
    if (!SendDecodeProperty(ctx, conceal)) return failProps();
    BuildSessionSetProp1(p1, sid, kPropParamWorkRoute, 1U);
    if (!SendDecodeProperty(ctx, p1)) return failProps();

    ParsedBufReqs reqs{};
    if (!ConfigureDecodeOutputPropsLocked(ctx, initW, initH, MinimumOutputCount(codec), MinimumOutputCount(codec), reqs)) return failProps();

    fillOpenCaps();
    if (phase == EPIVENUS_STOP_OPEN) return STATUS_SUCCESS;

    // 3. Register SCRATCH, SCRATCH_1, PERSIST_1 in Linux v6 order and allocate input staging.
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_INTBUFS;
    if (!AllocAndRegisterInternalBufsLocked(ctx, reqs, true) ||
        !NT_SUCCESS(ctx->Smmu.AllocAndMap(kInputBufBytes, d.inputMap))) {
        out.ntStatus = static_cast<uint32_t>(STATUS_INSUFFICIENT_RESOURCES);
        out.failStep = EPIVENUS_STEP_DEC_INTBUFS;
        ShutdownVenusLocked(ctx);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    // 4. HFI_CMD_SESSION_LOAD_RESOURCES
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_LOAD_RES;
    SessionSimpleCmdPkt scmd{};
    BuildSessionSimple(scmd, sid, kCmdSessionLoadResources);
    if (!SendHfiCmd(ctx, &scmd, true) ||
        !WaitHfiMsg(ctx, kMsgSessionLoadResources, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 2000U) ||
        rb < sizeof(MsgSessionSimpleDonePkt)) {
        const NTSTATUS failure = d.sessionError ? STATUS_DEVICE_PROTOCOL_ERROR : STATUS_IO_TIMEOUT;
        out.ntStatus = static_cast<uint32_t>(failure);
        out.rawError = d.lastError;
        out.failStep = EPIVENUS_STEP_DEC_LOAD_RES;
        ShutdownVenusLocked(ctx);
        return failure;
    }
    const uint32_t loadErr = reinterpret_cast<const MsgSessionSimpleDonePkt*>(ctx->MsgScratch)->error_type;
    if (loadErr != kErrNone) {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = loadErr;
        out.failStep = EPIVENUS_STEP_DEC_LOAD_RES;
        ShutdownVenusLocked(ctx);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }

    d.loaded = true;
    fillOpenCaps();
    if (phase == EPIVENUS_STOP_LOAD) return STATUS_SUCCESS;

    // 5. HFI_CMD_SESSION_START
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_START;
    BuildSessionSimple(scmd, sid, kCmdSessionStart);
    if (!SendHfiCmd(ctx, &scmd, true) ||
        !WaitHfiMsg(ctx, kMsgSessionStart, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 2000U) ||
        rb < sizeof(MsgSessionSimpleDonePkt)) {
        const NTSTATUS failure = d.sessionError ? STATUS_DEVICE_PROTOCOL_ERROR : STATUS_IO_TIMEOUT;
        out.ntStatus = static_cast<uint32_t>(failure);
        out.rawError = d.lastError;
        out.failStep = EPIVENUS_STEP_DEC_START;
        ShutdownVenusLocked(ctx);
        return failure;
    }
    const uint32_t startErr = reinterpret_cast<const MsgSessionSimpleDonePkt*>(ctx->MsgScratch)->error_type;
    if (startErr != kErrNone) {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = startErr;
        out.failStep = EPIVENUS_STEP_DEC_START;
        ShutdownVenusLocked(ctx);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }
    d.started = true;
    fillOpenCaps();
    if (phase == EPIVENUS_STOP_START) return STATUS_SUCCESS;

    const Nv12Geometry g = CalcNv12Linear(d.width, d.height);
    fillOpenCaps();
    out.ntStatus   = 0U;
    out.width      = d.width;
    out.height     = d.height;
    out.yStride    = g.yStride;
    out.yScanlines = g.yScanlines;
    out.nv12Size   = d.opbSize;
    out.dpbSize    = d.dpbSize;
    out.dpbCount   = d.dpbCount;
    out.opbCount   = d.opbCount;
    ctx->Diag.lastStep = EPIVENUS_STEP_DONE;
    return STATUS_SUCCESS;
}

NTSTATUS SubmitDecodeInputLocked(DeviceContext* ctx, const EPIVENUS_DEC_SUBMIT_IN& hdr,
                                 const uint8_t* payload, EPIVENUS_DEC_SUBMIT_OUT& out) noexcept {
    RtlZeroMemory(&out, sizeof(out));
    auto& d = ctx->Dec;
    if (!d.active || !d.started || hdr.sessionId != d.sessionId) {
        out.ntStatus = static_cast<uint32_t>(STATUS_INVALID_HANDLE);
        return STATUS_INVALID_HANDLE;
    }
    if (d.draining || d.sessionError || d.eosReached) {
        out.ntStatus = static_cast<uint32_t>(STATUS_INVALID_DEVICE_STATE);
        return STATUS_INVALID_DEVICE_STATE;
    }
    d.draining = (hdr.flags & kBufFlagEos) != 0U;
    if (hdr.dataBytes > kInputBufBytes) {
        out.ntStatus = static_cast<uint32_t>(STATUS_BUFFER_OVERFLOW);
        return STATUS_BUFFER_OVERFLOW;
    }

    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_ETB;
    if (hdr.dataBytes > 0U && payload) {
        memcpy(d.inputMap.Va, payload, hdr.dataBytes);
        KeMemoryBarrier();
    }

    d.ebdReceived = false;
    const bool pureEos = (hdr.dataBytes == 0U && (hdr.flags & kBufFlagEos) != 0U);
    const uint64_t fwTs = pureEos ? hdr.timestampUs : RecordSubmitTag(d, hdr.timestampUs, hdr.userTag);
    SessionEmptyBufferCompressedPkt etb{};
    BuildSessionEtbDecoder(etb, d.sessionId, d.inputMap.Iova, kInputBufBytes, hdr.dataBytes,
                           fwTs, hdr.flags, d.inputTagSeq++);
    if (!SendHfiCmd(ctx, &etb, true)) {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.failStep = EPIVENUS_STEP_DEC_ETB;
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }

    const uint32_t budgetMs = (hdr.timeoutMs > 0U && hdr.timeoutMs <= 10000U) ? hdr.timeoutMs : 1500U;
    const bool waitInitialReconfig =
        !d.reconfigured && d.initialReconfigWaits == 0U &&
        !(hdr.flags & (kBufFlagEos | kBufFlagCodecConfig));
    PollBudget budget(budgetMs, true);
    do {
        PumpDecodeMessagesOnceLocked(ctx);
        if (d.sessionError) break;
        if (d.ebdReceived && (!waitInitialReconfig || d.reconfigured ||
            PollBudget::Now() - budget.start >= 1500000ULL)) break;
    } while (HasPendingMsg(ctx) || budget.Pause());
    if (waitInitialReconfig && d.ebdReceived) ++d.initialReconfigWaits;

    const Nv12Geometry g = CalcNv12Linear(d.width, d.height);
    out.ntStatus      = d.sessionError ? static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR)
                      : (!d.ebdReceived ? static_cast<uint32_t>(STATUS_IO_TIMEOUT) : 0U);
    out.rawError      = d.lastError;
    out.failStep      = out.ntStatus ? ctx->Diag.lastStep : 0U;
    out.reconfigCount = d.reconfigCount;
    out.width         = d.width;
    out.height        = d.height;
    out.yStride       = g.yStride;
    out.yScanlines    = g.yScanlines;
    out.nv12Size      = d.opbSize;
    out.readyFrames   = d.readyCount;
    out.eosReached    = d.eosReached ? 1U : 0U;
    return STATUS_SUCCESS;
}

NTSTATUS DequeueDecodeOutputLocked(DeviceContext* ctx, const EPIVENUS_DEC_DEQUEUE_IN& in,
                                   uint8_t* outBuf, size_t outBufSize, size_t& outWritten) noexcept {
    // METHOD_OUT_DIRECT maps user pages directly; stage header in kernel memory to avoid TOCTOU.
    outWritten = sizeof(EPIVENUS_DEC_DEQUEUE_OUT);
    EPIVENUS_DEC_DEQUEUE_OUT reply{};
    auto& d = ctx->Dec;
    if (!d.active || !d.started || in.sessionId != d.sessionId) {
        reply.ntStatus = static_cast<uint32_t>(STATUS_INVALID_HANDLE);
        memcpy(outBuf, &reply, sizeof(reply));
        return STATUS_SUCCESS;
    }

    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_FTB;
    const uint32_t budgetMs = (in.timeoutMs <= 5000U) ? in.timeoutMs : 5000U;
    PollBudget budget(budgetMs, true);
    do {
        PumpDecodeMessagesOnceLocked(ctx);
        if (d.readyCount || d.eosReached || d.sessionError) break;
    } while (HasPendingMsg(ctx) || budget.Pause());

    reply.rawError       = d.lastError;
    reply.eosReached     = DrainComplete(d) ? 1U : 0U;
    reply.readyRemaining = d.readyCount;
    if (d.sessionError) {
        reply.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        memcpy(outBuf, &reply, sizeof(reply));
        return STATUS_SUCCESS;
    }
    if (d.readyCount == 0U) {
        reply.ntStatus = 0U;
        reply.hasFrame = 0U;
        memcpy(outBuf, &reply, sizeof(reply));
        return STATUS_SUCCESS;
    }

    ReadyFrameMeta meta{};
    (void)PopReadyFrame(d, meta);
    const Nv12Geometry g = CalcNv12Linear(meta.width, meta.height);
    const size_t availOut = outBufSize - sizeof(EPIVENUS_DEC_DEQUEUE_OUT);
    const uint32_t payloadCap = (availOut > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : static_cast<uint32_t>(availOut);
    uint32_t copied = 0U;
    if (meta.opbSlot < d.opbCount && d.opbMaps[meta.opbSlot].Va != nullptr) {
        // Invalidate stale/prefetched CPU cache lines after Venus DMA writes the FBD and before PackLinearNv12 reads.
        smmu::InvalidateCachedMapping(d.opbMaps[meta.opbSlot]);
        copied = PackLinearNv12(d.opbMaps[meta.opbSlot].Va, d.opbMaps[meta.opbSlot].Size, meta.offset,
                                g, in.packTightNv12 != 0U, outBuf + sizeof(EPIVENUS_DEC_DEQUEUE_OUT), payloadCap);
        d.opbReady[meta.opbSlot] = false;
        if (!d.eosReached) (void)QueueOpbSlotLocked(ctx, meta.opbSlot);
    }

    reply.ntStatus       = (copied > 0U) ? 0U : static_cast<uint32_t>(STATUS_BUFFER_TOO_SMALL);
    reply.hasFrame       = (copied > 0U) ? 1U : 0U;
    reply.width          = meta.width;
    reply.height         = meta.height;
    reply.yStride        = g.yStride;
    reply.yScanlines     = g.yScanlines;
    reply.cropX          = meta.cropX;
    reply.cropY          = meta.cropY;
    reply.cropW          = meta.cropW;
    reply.cropH          = meta.cropH;
    reply.timestampUs    = meta.timestampUs;
    reply.flags          = meta.flags;
    reply.pictureType    = meta.pictureType;
    reply.payloadBytes   = copied;
    reply.readyRemaining = d.readyCount;
    reply.userTag        = meta.userTag;
    memcpy(outBuf, &reply, sizeof(reply));
    outWritten           = sizeof(EPIVENUS_DEC_DEQUEUE_OUT) + copied;
    return STATUS_SUCCESS;
}

NTSTATUS FlushDecodeSessionLocked(DeviceContext* ctx, uint32_t sessionId) noexcept {
    auto& d = ctx->Dec;
    if (!d.active || !d.started || sessionId != d.sessionId) return STATUS_INVALID_HANDLE;
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_FLUSH;
    SessionFlushPkt fl{};
    BuildSessionFlush(fl, d.sessionId, kFlushAll);
    uint32_t rb = 0U;
    if (!SendHfiCmd(ctx, &fl, true) ||
        !WaitHfiMsg(ctx, kMsgSessionFlush, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 1500U)) {
        return STATUS_IO_TIMEOUT;
    }
    if (rb < sizeof(MsgSessionFlushDonePkt) ||
        reinterpret_cast<const MsgSessionFlushDonePkt*>(ctx->MsgScratch)->error_type ||
        reinterpret_cast<const MsgSessionFlushDonePkt*>(ctx->MsgScratch)->flush_type != kFlushAll)
        return STATUS_DEVICE_PROTOCOL_ERROR;
    d.draining = false;
    d.eosReached = false;
    d.readyHead = d.readyTail = d.readyCount = 0U;
    ResetInputTags(d);
    for (uint32_t i = 0U; i < d.dpbCount; ++i) {
        d.dpbQueued[i] = false;
        d.dpbHeldRef[i] = false;
        if (!QueueDpbSlotLocked(ctx, i)) return STATUS_DEVICE_PROTOCOL_ERROR;
    }
    for (uint32_t i = 0U; i < d.opbCount; ++i) {
        d.opbQueued[i] = d.opbReady[i] = d.opbHeldRef[i] = false;
        if (!QueueOpbSlotLocked(ctx, i)) return STATUS_DEVICE_PROTOCOL_ERROR;
    }
    return STATUS_SUCCESS;
}

// ============================================================================
// Stage 0: Full Probe & Boot Routine
// ============================================================================
NTSTATUS RunProbeLocked(DeviceContext* ctx, const EPIVENUS_PROBE_IN& req) noexcept {
    const bool force = (req.flags & EPIVENUS_FORCE_OPP) != 0U;
    if (req.abiVersion != EPIVENUS_ABI_VERSION || !OppAllowed(req.oppIndex, force)) {
        ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_INVALID_PARAMETER);
        return STATUS_INVALID_PARAMETER;
    }
    ShutdownVenusLocked(ctx);
    if (ctx->PasBooted || ctx->Smmu.IsActive()) return STATUS_DEVICE_HARDWARE_ERROR;

    const uint32_t savedFlags = ctx->Diag.flags & EPIVENUS_FLAG_MMIO_MAPPED;
    ctx->DebugErrorSeen = false;
    RtlZeroMemory(&ctx->Diag, sizeof(ctx->Diag));
    ctx->Diag.abiVersion = EPIVENUS_ABI_VERSION;
    ctx->Diag.structSize = sizeof(EPIVENUS_DIAG_OUT);
    ctx->Diag.flags      = savedFlags;

    const uint32_t modeFlags = (req.flags != 0U) ? req.flags : EPIVENUS_PROBE_FULL_BOOT;
    const uint32_t oppIdx    = req.oppIndex;
    const uint64_t fwAddr    = (req.fwCarveoutAddr != 0ULL) ? req.fwCarveoutAddr : kActiveSocProfile.fwCarveoutDefault;
    const uint32_t fwSize    = (req.fwCarveoutSize != 0U) ? req.fwCarveoutSize : kActiveSocProfile.fwCarveoutSizeDef;
    const bool useDefaultFw  = (req.fwPath[0] == L'\0');
    PCWSTR fwPath            = useDefaultFw ? kActiveSocProfile.defaultFwPath : req.fwPath;

    ctx->Diag.lastStep = EPIVENUS_STEP_MAP_MMIO;
    NTSTATUS st = EnsureMmioMapped(ctx);
    if (!NT_SUCCESS(st)) { ctx->Diag.lastNtStatus = static_cast<uint32_t>(st); return st; }

    KernelMmioIo io{ctx->GccVa, ctx->VenusVa};
    VenusClockCtrl<KernelMmioIo> clk(io, ctx->ClkState);
    ClockFailInfo clkFail{};
    if (!clk.EnableAll(oppIdx, clkFail, force)) {
        ctx->Diag.lastStep     = clkFail.step;
        ctx->Diag.lastFailAddr = clkFail.failAddr;
        ctx->Diag.lastFailVal  = clkFail.failVal;
        ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_IO_TIMEOUT);
        ShutdownVenusLocked(ctx);
        return STATUS_IO_TIMEOUT;
    }
    ctx->Diag.flags |= EPIVENUS_FLAG_CLOCKS_ON | EPIVENUS_FLAG_MVS0_HW_CTRL;
    SnapshotLiveRegs(ctx);

    if (modeFlags & EPIVENUS_PROBE_CLOCKS_ONLY) {
        ctx->Diag.lastStep = EPIVENUS_STEP_DONE;
        if (!(modeFlags & EPIVENUS_PROBE_KEEP_UP)) ShutdownVenusLocked(ctx);
        return STATUS_SUCCESS;
    }

    ctx->Diag.lastStep = EPIVENUS_STEP_SMMU_OPEN;
    ctx->Diag.smmuSctlrBefore = ReadSmmuCb10Reg(ctx, 0x000U);
    st = ctx->Smmu.OpenAndActivate();
    ctx->Diag.smmuBankCount = ctx->Smmu.BankCount();
    ctx->Diag.smmuCb10Found = ctx->Smmu.IsOpen() ? 1U : 0U;
    if (!NT_SUCCESS(st)) { ctx->Diag.lastNtStatus = static_cast<uint32_t>(st); ShutdownVenusLocked(ctx); return st; }
    ctx->Diag.flags |= EPIVENUS_FLAG_SMMU_OPEN | EPIVENUS_FLAG_SMMU_ACTIVE;

    ctx->Diag.lastStep = EPIVENUS_STEP_SMMU_MAP;
    st = ctx->Smmu.AllocAndMap(kSharedQSize, ctx->QueueMap);
    if (!NT_SUCCESS(st)) { ctx->Diag.lastNtStatus = static_cast<uint32_t>(st); ShutdownVenusLocked(ctx); return st; }
    ctx->Diag.smmuSctlrAfter = ReadSmmuCb10Reg(ctx, 0x000U);
    if (!InitIfaceQueues(ctx->QueueMap.Va, ctx->QueueMap.Iova, ctx->QueueMap.Size, ctx->Queues)) {
        ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_INTERNAL_ERROR);
        ShutdownVenusLocked(ctx);
        return STATUS_INTERNAL_ERROR;
    }
    ctx->Diag.ifaceqIova = ctx->Queues.baseDa;
    ctx->Diag.sfrIova    = ctx->Queues.sfrDa;
    ctx->Diag.flags     |= EPIVENUS_FLAG_QUEUE_MAPPED;
    KeMemoryBarrier();

    if (modeFlags & EPIVENUS_PROBE_SMMU_ONLY) {
        ctx->Diag.lastStep = EPIVENUS_STEP_DONE;
        if (!(modeFlags & EPIVENUS_PROBE_KEEP_UP)) ShutdownVenusLocked(ctx);
        return STATUS_SUCCESS;
    }

    ctx->Diag.lastStep = EPIVENUS_STEP_FW_READ;
    if (!IsValidVenusCarveout(fwAddr, fwSize)) {
        ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_INVALID_ADDRESS);
        ShutdownVenusLocked(ctx);
        return STATUS_INVALID_ADDRESS;
    }
    ctx->Diag.fwLoadPhysAddr = fwAddr;
    ctx->Diag.fwCarveoutSize = fwSize;

    uint8_t* elfBuf = nullptr;
    uint32_t elfLen = 0U;
    st = ReadFileToPool(fwPath, &elfBuf, &elfLen);
    if (useDefaultFw &&
        (st == STATUS_OBJECT_NAME_NOT_FOUND || st == STATUS_OBJECT_PATH_NOT_FOUND) &&
        kActiveSocProfile.legacyFwPath != nullptr && kActiveSocProfile.legacyFwPath[0] != L'\0') {
        st = ReadFileToPool(kActiveSocProfile.legacyFwPath, &elfBuf, &elfLen);
    }
    if (!NT_SUCCESS(st) || !elfBuf) { ctx->Diag.lastNtStatus = static_cast<uint32_t>(st); ShutdownVenusLocked(ctx); return st; }
    ctx->Diag.fwFileSize = elfLen;

    ctx->Diag.lastStep = EPIVENUS_STEP_FW_ELF;
    ParsedVenusElf parsed{};
    const VenusElfStatus elfSt = ParseVenusElf32(elfBuf, elfLen, fwSize, parsed);
    if (elfSt != VenusElfStatus::Ok) {
        ExFreePoolWithTag(elfBuf, kPoolTag);
        ctx->Diag.lastRawError = static_cast<uint32_t>(elfSt);
        ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_INVALID_IMAGE_FORMAT);
        ShutdownVenusLocked(ctx);
        return STATUS_INVALID_IMAGE_FORMAT;
    }
    ctx->Diag.fwMdtBytes     = parsed.mdtBytes;
    ctx->Diag.fwLoadSegCount = parsed.loadSegCount;

    ctx->Diag.lastStep = EPIVENUS_STEP_TREE_OPEN;
    st = ctx->Tree.Open();
    if (!NT_SUCCESS(st)) { ExFreePoolWithTag(elfBuf, kPoolTag); ctx->Diag.lastNtStatus = static_cast<uint32_t>(st); ShutdownVenusLocked(ctx); return st; }
    ctx->Diag.flags |= EPIVENUS_FLAG_TREE_OPEN;

    ctx->Diag.lastStep = EPIVENUS_STEP_PAS_INIT;
    const uint32_t mdtAllocBytes = (parsed.mdtBytes + (kPageSize - 1U)) & ~(kPageSize - 1U);
    PHYSICAL_ADDRESS low{}, high{}, bound{};
    high.QuadPart = static_cast<LONGLONG>(kMaxPhysAddr32);
    PVOID mdtVa = MmAllocateContiguousMemorySpecifyCache(mdtAllocBytes, low, high, bound, MmWriteCombined);
    if (!mdtVa) { ExFreePoolWithTag(elfBuf, kPoolTag); ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_INSUFFICIENT_RESOURCES); ShutdownVenusLocked(ctx); return STATUS_INSUFFICIENT_RESOURCES; }
    RtlZeroMemory(mdtVa, mdtAllocBytes);
    (void)AssembleVenusMdt(elfBuf, parsed, static_cast<uint8_t*>(mdtVa), mdtAllocBytes);
    KeMemoryBarrier();
    KeInvalidateRangeAllCaches(mdtVa, mdtAllocBytes);
    const uint64_t mdtPa = static_cast<uint64_t>(MmGetPhysicalAddress(mdtVa).QuadPart);

    VenusSmcCall smc{};
    uint32_t rawErr = 0U;
    (void)BuildPasInitImageSmc(kActiveSocProfile.pasId, mdtPa, smc);
    st = ctx->Tree.InvokeSip(smc, rawErr);
    MmFreeContiguousMemorySpecifyCache(mdtVa, mdtAllocBytes, MmWriteCombined);
    if (!NT_SUCCESS(st)) { ExFreePoolWithTag(elfBuf, kPoolTag); ctx->Diag.lastRawError = rawErr; ctx->Diag.lastNtStatus = static_cast<uint32_t>(st); ShutdownVenusLocked(ctx); return st; }

    ctx->Diag.lastStep = EPIVENUS_STEP_PAS_MEM_SETUP;
    (void)BuildPasMemSetupSmc(kActiveSocProfile.pasId, fwAddr, fwSize, smc);
    st = ctx->Tree.InvokeSip(smc, rawErr);
    if (!NT_SUCCESS(st)) { ExFreePoolWithTag(elfBuf, kPoolTag); ctx->Diag.lastRawError = rawErr; ctx->Diag.lastNtStatus = static_cast<uint32_t>(st); ShutdownVenusLocked(ctx); return st; }

    ctx->Diag.lastStep = EPIVENUS_STEP_FW_COPY;
    PHYSICAL_ADDRESS carvePa{};
    carvePa.QuadPart = static_cast<LONGLONG>(fwAddr);
    auto* carveVa = static_cast<volatile uint8_t*>(MmMapIoSpaceEx(carvePa, fwSize, PAGE_READWRITE | PAGE_NOCACHE));
    if (!carveVa) { ExFreePoolWithTag(elfBuf, kPoolTag); ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_INSUFFICIENT_RESOURCES); ShutdownVenusLocked(ctx); return STATUS_INSUFFICIENT_RESOURCES; }
    const bool copied = CopyVenusLoadSegments32(elfBuf, parsed, fwSize, [carveVa](uint32_t off, uint32_t val) {
        WRITE_REGISTER_ULONG(reinterpret_cast<volatile ULONG*>(carveVa + off), val);
    });
    KeMemoryBarrier();
    MmUnmapIoSpace(const_cast<uint8_t*>(carveVa), fwSize);
    ExFreePoolWithTag(elfBuf, kPoolTag);
    if (!copied) { ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_INVALID_IMAGE_FORMAT); ShutdownVenusLocked(ctx); return STATUS_INVALID_IMAGE_FORMAT; }

    ctx->Diag.lastStep = EPIVENUS_STEP_PAS_AUTH;
    BuildPasAuthResetSmc(kActiveSocProfile.pasId, smc);
    st = ctx->Tree.InvokeSip(smc, rawErr);
    if (!NT_SUCCESS(st)) { ctx->Diag.lastRawError = rawErr; ctx->Diag.lastNtStatus = static_cast<uint32_t>(st); ShutdownVenusLocked(ctx); return st; }
    ctx->PasBooted = true;
    ctx->Diag.flags |= EPIVENUS_FLAG_PAS_BOOTED;

    if (!(modeFlags & EPIVENUS_PROBE_SKIP_MP_VAR)) {
        ctx->Diag.lastStep = EPIVENUS_STEP_MP_VIDEO_VAR;
        BuildMpVideoVarSmc(kVenusCpStart, kVenusCpSize, kVenusCpNonPixStart, kVenusCpNonPixSize, smc);
        st = ctx->Tree.InvokeSip(smc, rawErr);
        if (!NT_SUCCESS(st)) { ctx->Diag.lastRawError = rawErr; ctx->Diag.lastNtStatus = static_cast<uint32_t>(st); ShutdownVenusLocked(ctx); return st; }
        ctx->Diag.flags |= EPIVENUS_FLAG_MP_VAR_OK;
    }

    ctx->Diag.lastStep = EPIVENUS_STEP_BOOT_CORE;
    io.WriteVenus(kRegSm7280Preset, 0U);
    io.WriteVenus(kRegUcRegionAddr, ctx->Queues.baseDa);
    io.WriteVenus(kRegUcRegionSize, kSharedQSize);
    io.WriteVenus(kRegSciaCmdArg2, ctx->Queues.baseDa);
    io.WriteVenus(kRegSciaCmdArg1, 1U);
    io.WriteVenus(kRegSfrAddr, ctx->Queues.sfrDa);

    uint32_t intrMask = 0U;
    if (!StartVenusPollingCore(io, intrMask)) {
        ctx->Diag.lastFailAddr = static_cast<uint32_t>(kVenusBasePa + kRegWrapperIntrMask);
        ctx->Diag.lastFailVal = intrMask;
        ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_DEVICE_HARDWARE_ERROR);
        ShutdownVenusLocked(ctx);
        return STATUS_DEVICE_HARDWARE_ERROR;
    }

    uint32_t arg0 = 0U;
    for (uint32_t tries = 0U; tries < 200U; ++tries) {
        arg0 = io.ReadVenus(kRegSciaCmdArg0);
        if (arg0 != 0U) break;
        SleepMs(1U);
    }
    ctx->Diag.sciaCmdArg0 = arg0;
    if (arg0 == 0U || (arg0 & kSciaArg0ErrStatusMask) == 4U) {
        ctx->Diag.lastFailAddr = static_cast<uint32_t>(kVenusBasePa + kRegSciaCmdArg0);
        ctx->Diag.lastFailVal  = arg0;
        ctx->Diag.lastNtStatus = static_cast<uint32_t>(arg0 == 0U ? STATUS_IO_TIMEOUT : STATUS_INVALID_ADDRESS);
        SnapshotLiveRegs(ctx); SnapshotSfr(ctx); ShutdownVenusLocked(ctx);
        return (arg0 == 0U) ? STATUS_IO_TIMEOUT : STATUS_INVALID_ADDRESS;
    }

    io.WriteVenus(kRegH2xSoftIntEnV6, 1U);
    io.WriteVenus(kRegX2RpmhV6, 0U);
    ctx->Diag.wrapperHwVersion = io.ReadVenus(kRegWrapperHwVersion);
    ctx->CoreBooted = true;
    ctx->Diag.flags |= EPIVENUS_FLAG_CORE_BOOTED;

    ctx->Diag.lastStep = EPIVENUS_STEP_HFI_SYS_INIT;
    SysInitPkt initPkt{};
    BuildSysInit(initPkt);
    uint32_t msgBytes = 0U;
    if (!SendHfiCmd(ctx, &initPkt, true) ||
        !WaitHfiMsg(ctx, kMsgSysInit, ctx->MsgScratch, kIfaceqVarHugePktSize, msgBytes, 2000U)) {
        ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_IO_TIMEOUT);
        SnapshotLiveRegs(ctx); ShutdownVenusLocked(ctx); return STATUS_IO_TIMEOUT;
    }
    if (!ParseSysInitDone(ctx->MsgScratch, msgBytes, ctx->Diag.hfiSysInitError,
                          ctx->Diag.decCodecMask, ctx->Diag.encCodecMask) || ctx->Diag.hfiSysInitError != kErrNone) {
        ctx->Diag.lastRawError = ctx->Diag.hfiSysInitError;
        ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        SnapshotLiveRegs(ctx); ShutdownVenusLocked(ctx); return STATUS_DEVICE_PROTOCOL_ERROR;
    }
    ctx->HfiReady = true;
    ctx->Diag.flags |= EPIVENUS_FLAG_HFI_READY;

    ctx->Diag.lastStep = EPIVENUS_STEP_HFI_IMG_VER;
    SysGetPropertyPkt verPkt{};
    BuildSysImageVersion(verPkt);
    if (SendHfiCmd(ctx, &verPkt, true) &&
        WaitHfiMsg(ctx, kMsgSysPropertyInfo, ctx->MsgScratch, kIfaceqVarHugePktSize, msgBytes, 1500U)) {
        (void)ParseSysImageVersion(ctx->MsgScratch, msgBytes, ctx->Diag.fwImageVersion, sizeof(ctx->Diag.fwImageVersion));
    }

    ctx->Diag.lastStep = EPIVENUS_STEP_HFI_PROPS;
    SysSetDebugConfigPkt dbgPkt{};
    BuildSysDebugConfig(dbgPkt, (modeFlags & EPIVENUS_LINUX_DEBUG) ? kDebugLinuxMask : kDebugBringupMask);


    SysSetEnablePkt pwrPkt{};
    BuildSysPowerControl(pwrPkt, 1U);


    SysSetUbwcConfigPkt ubwcPkt{};
    BuildSysUbwcConfigSc7280(ubwcPkt);
    if (!SendHfiCmd(ctx, &dbgPkt, false) || !SendHfiCmd(ctx, &pwrPkt, false) ||
        !SendHfiCmd(ctx, &ubwcPkt, false)) {
        ctx->Diag.lastNtStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        ShutdownVenusLocked(ctx);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }

    SnapshotLiveRegs(ctx);
    ctx->Diag.lastStep = EPIVENUS_STEP_DONE;

    if (!(modeFlags & EPIVENUS_PROBE_KEEP_UP)) {
        ShutdownVenusLocked(ctx);
        if (ctx->Diag.closeStatus) return static_cast<NTSTATUS>(ctx->Diag.closeStatus);
        ctx->Diag.lastStep = EPIVENUS_STEP_DONE;
    }
    return STATUS_SUCCESS;
}

VOID EvtIoDeviceControl(WDFQUEUE queue, WDFREQUEST request, size_t outLen, size_t inLen, ULONG ioctl) {
    WDFDEVICE dev = WdfIoQueueGetDevice(queue);
    auto* ctx = GetDevCtx(dev);
    NTSTATUS st = STATUS_INVALID_DEVICE_REQUEST;
    size_t written = 0U;

    switch (ioctl) {
    case IOCTL_EPIVENUS_GET_DIAG: {
        if (outLen < sizeof(EPIVENUS_DIAG_OUT)) { st = STATUS_BUFFER_TOO_SMALL; break; }
        EPIVENUS_DIAG_OUT* outBuf = nullptr;
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(EPIVENUS_DIAG_OUT), reinterpret_cast<PVOID*>(&outBuf), nullptr);
        if (!NT_SUCCESS(st)) break;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        SnapshotLiveRegs(ctx);
        *outBuf = ctx->Diag;
        WdfWaitLockRelease(ctx->HwLock);
        written = sizeof(EPIVENUS_DIAG_OUT);
        st = STATUS_SUCCESS;
        break;
    }
    case IOCTL_EPIVENUS_GET_INFO: {
        if (outLen < sizeof(EPIVENUS_INFO_OUT)) { st = STATUS_BUFFER_TOO_SMALL; break; }
        EPIVENUS_INFO_OUT* outBuf = nullptr;
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(EPIVENUS_INFO_OUT), reinterpret_cast<PVOID*>(&outBuf), nullptr);
        if (!NT_SUCCESS(st)) break;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        EPIVENUS_INFO_OUT info{};
        info.abiVersion         = EPIVENUS_ABI_VERSION;
        info.structSize         = sizeof(EPIVENUS_INFO_OUT);
        info.supportedDecCodecs = ctx->Diag.decCodecMask ? ctx->Diag.decCodecMask : kActiveSocProfile.decCodecMask;
        info.supportedEncCodecs = ctx->Diag.encCodecMask ? ctx->Diag.encCodecMask : kActiveSocProfile.encCodecMask;
        info.maxWidth           = kActiveSocProfile.maxWidth;
        info.maxHeight          = kActiveSocProfile.maxHeight;
        info.capFlags           = EPIVENUS_CAP_DECODE_ORDER | EPIVENUS_CAP_CACHED_OPB |
                                  EPIVENUS_CAP_DIRECT_DEQ | EPIVENUS_CAP_USER_TAG;
        info.maxOppIndex        = kActiveSocProfile.maxOppIndex;
        info.defaultOppIndex    = kActiveSocProfile.defaultOppIndex;
        CopyCString(info.socName, sizeof(info.socName), kActiveSocProfile.name, strlen(kActiveSocProfile.name));
        *outBuf = info;
        WdfWaitLockRelease(ctx->HwLock);
        written = sizeof(EPIVENUS_INFO_OUT);
        st = STATUS_SUCCESS;
        break;
    }
    case IOCTL_EPIVENUS_PROBE: {
        if (outLen < sizeof(EPIVENUS_DIAG_OUT)) { st = STATUS_BUFFER_TOO_SMALL; break; }
        EPIVENUS_PROBE_IN probeIn{};
        if (inLen >= sizeof(EPIVENUS_PROBE_IN)) {
            EPIVENUS_PROBE_IN* inPtr = nullptr;
            st = WdfRequestRetrieveInputBuffer(request, sizeof(EPIVENUS_PROBE_IN), reinterpret_cast<PVOID*>(&inPtr), nullptr);
            if (!NT_SUCCESS(st)) break;
            probeIn = *inPtr;
            probeIn.fwPath[259] = L'\0';
        } else {
            probeIn.abiVersion = EPIVENUS_ABI_VERSION;
            probeIn.flags      = EPIVENUS_PROBE_FULL_BOOT;
            probeIn.oppIndex   = 0U;
        }
        EPIVENUS_DIAG_OUT* outBuf = nullptr;
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(EPIVENUS_DIAG_OUT), reinterpret_cast<PVOID*>(&outBuf), nullptr);
        if (!NT_SUCCESS(st)) break;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        (void)RunProbeLocked(ctx, probeIn);
        *outBuf = ctx->Diag;
        WdfWaitLockRelease(ctx->HwLock);
        written = sizeof(EPIVENUS_DIAG_OUT);
        st = STATUS_SUCCESS;
        break;
    }
    case IOCTL_EPIVENUS_SHUTDOWN: {
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        ShutdownVenusLocked(ctx);
        if (outLen >= sizeof(EPIVENUS_DIAG_OUT)) {
            EPIVENUS_DIAG_OUT* outBuf = nullptr;
            if (NT_SUCCESS(WdfRequestRetrieveOutputBuffer(request, sizeof(EPIVENUS_DIAG_OUT), reinterpret_cast<PVOID*>(&outBuf), nullptr))) {
                *outBuf = ctx->Diag;
                written = sizeof(EPIVENUS_DIAG_OUT);
            }
        }
        WdfWaitLockRelease(ctx->HwLock);
        st = STATUS_SUCCESS;
        break;
    }
    case IOCTL_EPIVENUS_DEC_OPEN: {
        if (inLen < sizeof(EPIVENUS_DEC_OPEN_IN) || outLen < sizeof(EPIVENUS_DEC_OPEN_OUT)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        EPIVENUS_DEC_OPEN_IN* inPtr = nullptr;
        EPIVENUS_DEC_OPEN_OUT* outPtr = nullptr;
        st = WdfRequestRetrieveInputBuffer(request, sizeof(EPIVENUS_DEC_OPEN_IN), reinterpret_cast<PVOID*>(&inPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(EPIVENUS_DEC_OPEN_OUT), reinterpret_cast<PVOID*>(&outPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        EPIVENUS_DEC_OPEN_IN inCopy = *inPtr;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        (void)OpenDecodeSessionLocked(ctx, inCopy, *outPtr);
        if (outPtr->ntStatus) {
            ctx->Diag.lastNtStatus = outPtr->ntStatus;
            if (!outPtr->rawError) outPtr->rawError = ctx->Diag.lastRawError;
        }
        WdfWaitLockRelease(ctx->HwLock);
        written = sizeof(EPIVENUS_DEC_OPEN_OUT);
        st = STATUS_SUCCESS;
        break;
    }
    case IOCTL_EPIVENUS_DEC_SUBMIT: {
        if (inLen < sizeof(EPIVENUS_DEC_SUBMIT_IN) || outLen < sizeof(EPIVENUS_DEC_SUBMIT_OUT)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        uint8_t* inPtr = nullptr;
        EPIVENUS_DEC_SUBMIT_OUT* outPtr = nullptr;
        st = WdfRequestRetrieveInputBuffer(request, sizeof(EPIVENUS_DEC_SUBMIT_IN), reinterpret_cast<PVOID*>(&inPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(EPIVENUS_DEC_SUBMIT_OUT), reinterpret_cast<PVOID*>(&outPtr), nullptr);
        if (!NT_SUCCESS(st)) break;

        EPIVENUS_DEC_SUBMIT_IN hdr{};
        memcpy(&hdr, inPtr, sizeof(hdr));
        if (static_cast<size_t>(hdr.dataBytes) > inLen - sizeof(EPIVENUS_DEC_SUBMIT_IN)) {
            st = STATUS_INVALID_PARAMETER;
            break;
        }
        const uint8_t* payload = (hdr.dataBytes > 0U) ? (inPtr + sizeof(EPIVENUS_DEC_SUBMIT_IN)) : nullptr;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        // METHOD_BUFFERED aliases payload and reply. Do not zero the AU prefix.
        EPIVENUS_DEC_SUBMIT_OUT reply{};
        (void)SubmitDecodeInputLocked(ctx, hdr, payload, reply);
        *outPtr = reply;
        if (reply.ntStatus && ctx->Dec.active && hdr.sessionId == ctx->Dec.sessionId) {
            ctx->Diag.lastNtStatus = reply.ntStatus;
            ShutdownVenusLocked(ctx);
        }
        WdfWaitLockRelease(ctx->HwLock);
        written = sizeof(EPIVENUS_DEC_SUBMIT_OUT);
        st = STATUS_SUCCESS;
        break;
    }
    case IOCTL_EPIVENUS_DEC_DEQUEUE: {
        if (inLen < sizeof(EPIVENUS_DEC_DEQUEUE_IN) || outLen < sizeof(EPIVENUS_DEC_DEQUEUE_OUT)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        EPIVENUS_DEC_DEQUEUE_IN* inPtr = nullptr;
        uint8_t* outPtr = nullptr;
        st = WdfRequestRetrieveInputBuffer(request, sizeof(EPIVENUS_DEC_DEQUEUE_IN), reinterpret_cast<PVOID*>(&inPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(EPIVENUS_DEC_DEQUEUE_OUT), reinterpret_cast<PVOID*>(&outPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        EPIVENUS_DEC_DEQUEUE_IN inCopy = *inPtr;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        st = DequeueDecodeOutputLocked(ctx, inCopy, outPtr, outLen, written);
        if (ctx->Dec.sessionError) ShutdownVenusLocked(ctx);
        WdfWaitLockRelease(ctx->HwLock);
        break;
    }
    case IOCTL_EPIVENUS_DEC_FLUSH: {
        if (inLen < sizeof(EPIVENUS_DEC_SESSION_ID_IN)) { st = STATUS_BUFFER_TOO_SMALL; break; }
        EPIVENUS_DEC_SESSION_ID_IN* inPtr = nullptr;
        st = WdfRequestRetrieveInputBuffer(request, sizeof(EPIVENUS_DEC_SESSION_ID_IN), reinterpret_cast<PVOID*>(&inPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        const uint32_t sid = inPtr->sessionId;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        st = FlushDecodeSessionLocked(ctx, sid);
        if (!NT_SUCCESS(st) && ctx->Dec.active && ctx->Dec.sessionId == sid) ShutdownVenusLocked(ctx);
        WdfWaitLockRelease(ctx->HwLock);
        break;
    }
    case IOCTL_EPIVENUS_DEC_CLOSE: {
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        ShutdownVenusLocked(ctx);
        st = static_cast<NTSTATUS>(ctx->Diag.closeStatus);
        WdfWaitLockRelease(ctx->HwLock);
        break;
    }
    default:
        break;
    }

    WdfRequestCompleteWithInformation(request, st, written);
}

NTSTATUS EvtDeviceD0Exit(WDFDEVICE dev, WDF_POWER_DEVICE_STATE targetState) {
    UNREFERENCED_PARAMETER(targetState);
    auto* ctx = GetDevCtx(dev);
    WdfWaitLockAcquire(ctx->HwLock, nullptr);
    ShutdownVenusLocked(ctx);
    ctx->Tree.Close();
    UnmapAllMmio(ctx);
    WdfWaitLockRelease(ctx->HwLock);
    return STATUS_SUCCESS;
}

VOID EvtDeviceCleanup(WDFOBJECT obj) {
    auto* ctx = GetDevCtx(static_cast<WDFDEVICE>(obj));
    if (ctx->HwLock) WdfWaitLockAcquire(ctx->HwLock, nullptr);
    ShutdownVenusLocked(ctx);
    ctx->Tree.Close();
    UnmapAllMmio(ctx);
    if (ctx->MsgScratch) {
        ExFreePoolWithTag(ctx->MsgScratch, kPoolTag);
        ctx->MsgScratch = nullptr;
    }
    if (ctx->HwLock) WdfWaitLockRelease(ctx->HwLock);
}

NTSTATUS EvtDeviceAdd(WDFDRIVER driver, PWDFDEVICE_INIT devInit) {
    UNREFERENCED_PARAMETER(driver);

    WDF_PNPPOWER_EVENT_CALLBACKS pnp{};
    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDeviceD0Exit = EvtDeviceD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(devInit, &pnp);

    // Grant SYSTEM, Admins, Everyone, AppContainer (AC / S-1-15-2-1), and Restricted Code (RC)
    // access so Chrome/Edge's sandboxed GPU process can open GUID_DEVINTERFACE_EPIVENUS.
    // WdfDeviceInitAssignSDDLString requires a named device or FILE_AUTOGENERATED_DEVICE_NAME.
    WdfDeviceInitSetCharacteristics(devInit, FILE_DEVICE_SECURE_OPEN | FILE_AUTOGENERATED_DEVICE_NAME, TRUE);
    WdfDeviceInitSetDeviceClass(devInit, &kEpiVenusSecClassGuid);
    DECLARE_CONST_UNICODE_STRING(sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)(A;;GRGW;;;WD)(A;;GRGW;;;AC)(A;;GRGW;;;RC)");
    NTSTATUS st = WdfDeviceInitAssignSDDLString(devInit, &sddl);
    if (!NT_SUCCESS(st)) return st;

    WDF_OBJECT_ATTRIBUTES attrs{};
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attrs, DeviceContext);
    attrs.EvtCleanupCallback = EvtDeviceCleanup;

    WDFDEVICE dev = nullptr;
    st = WdfDeviceCreate(&devInit, &attrs, &dev);
    if (!NT_SUCCESS(st)) return st;

    auto* ctx = GetDevCtx(dev);
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Device = dev;
    ctx->Diag.abiVersion = EPIVENUS_ABI_VERSION;
    ctx->Diag.structSize = sizeof(EPIVENUS_DIAG_OUT);
    ctx->Tree.Init(dev);
    ctx->MsgScratch = static_cast<uint8_t*>(ExAllocatePool2(POOL_FLAG_NON_PAGED, kIfaceqVarHugePktSize, kPoolTag));
    if (!ctx->MsgScratch) return STATUS_INSUFFICIENT_RESOURCES;

    WDF_OBJECT_ATTRIBUTES lockAttrs{};
    WDF_OBJECT_ATTRIBUTES_INIT(&lockAttrs);
    lockAttrs.ParentObject = dev;
    st = WdfWaitLockCreate(&lockAttrs, &ctx->HwLock);
    if (!NT_SUCCESS(st)) return st;

    st = WdfDeviceCreateDeviceInterface(dev, &GUID_DEVINTERFACE_EPIVENUS, nullptr);
    if (!NT_SUCCESS(st)) return st;

    DECLARE_CONST_UNICODE_STRING(symName, L"\\DosDevices\\EpiVenus");
    st = WdfDeviceCreateSymbolicLink(dev, &symName);
    if (!NT_SUCCESS(st)) return st;

    WDF_IO_QUEUE_CONFIG qCfg{};
    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&qCfg, WdfIoQueueDispatchSequential);
    qCfg.EvtIoDeviceControl = EvtIoDeviceControl;
    return WdfIoQueueCreate(dev, &qCfg, WDF_NO_OBJECT_ATTRIBUTES, nullptr);
}

} // namespace

extern "C" NTSTATUS DriverEntry(PDRIVER_OBJECT driverObj, PUNICODE_STRING regPath) {
    WDF_DRIVER_CONFIG cfg{};
    WDF_DRIVER_CONFIG_INIT(&cfg, EvtDeviceAdd);
    return WdfDriverCreate(driverObj, regPath, WDF_NO_OBJECT_ATTRIBUTES, &cfg, WDF_NO_HANDLE);
}
