// SPDX-License-Identifier: MIT
// EpiVenus.sys - Open-source KMDF 1.31 driver for Nothing Phone (1) (SM7325 / SC7280)
// Qualcomm Venus VPU (IRIS2_1, HFI v6, vpu20_1v.mbn, PAS ID 9, SMMU CB10).
//
// Stage 0: Clocks/PLL0/GDSCs, SMMU CB10, TrustZone PAS 9 auth, HFI v6 boot & clean power-collapse.
// Stage 1/2: Hardware H.264 / HEVC / VP9 / VP8 / MPEG-2 decode (NV12_UBWC DPB + linear NV12 OPB).
// Stage 3A: Multi-session concurrent VPU sessions (up to 4 simultaneous sessions, per-handle cleanup).
// Stage 3B: Hardware H.264 / HEVC video encode (linear NV12 -> Annex-B).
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
#include "encode_session.hxx"
#include "session_mgr.hxx"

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
    SessionTable      Sess;
    uint8_t*          MsgScratch;      // 12 KiB non-paged reply buffer for matched HFI responses
    uint8_t*          DispatchScratch; // 12 KiB non-paged read buffer for MSGQ demux (no aliasing)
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
// fastPoll keeps hot decode/encode waits spinning up to 8 ms to avoid coarse 15.6 ms timer overshoot.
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

void UpdateSessionOpenFlag(DeviceContext* ctx) noexcept {
    if (LiveSessionCount(ctx->Sess) > 0U) {
        ctx->Diag.flags |= EPIVENUS_FLAG_SESSION_OPEN;
    } else {
        ctx->Diag.flags &= ~EPIVENUS_FLAG_SESSION_OPEN;
    }
}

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
    if (LiveSessionCount(ctx->Sess) > 0U &&
        ctx->Diag.lastStep != EPIVENUS_STEP_DEC_STOP &&
        ctx->Diag.lastStep != EPIVENUS_STEP_ENC_STOP) {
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

// Forward declarations
bool QueueDpbSlotLocked(DeviceContext* ctx, DecodeSession& d, uint32_t slot) noexcept;
bool QueueOpbSlotLocked(DeviceContext* ctx, DecodeSession& d, uint32_t slot) noexcept;
bool QueueEncOutputSlotLocked(DeviceContext* ctx, EncodeSession& e, uint32_t slot) noexcept;
bool HandleSequenceChangeLocked(DeviceContext* ctx, DecodeSession& d, const ParsedSeqChange& sc) noexcept;
bool FreeDecodePoolsLocked(DeviceContext* ctx, DecodeSession& d, bool includePersist, bool sendReleaseCmd) noexcept;
bool FreeEncodePoolsLocked(DeviceContext* ctx, EncodeSession& e, bool sendReleaseCmd) noexcept;
void CloseSessionSlotLocked(DeviceContext* ctx, SessionSlot& slot, bool sendHfiStop) noexcept;
NTSTATUS RunProbeLocked(DeviceContext* ctx, const EPIVENUS_PROBE_IN& req) noexcept;

struct MsgWaitCtx {
    uint32_t expectPktType;
    uint32_t expectSessionId; // 0 for system commands
    uint8_t* outPkt;
    uint32_t outCap;
    uint32_t outBytes;
    bool     matched;
};

constexpr uint32_t kWaitPropertyQuiet = 0U;

void RecordEventErrorLocked(DeviceContext* ctx, const MsgEventNotifyHdr& ev) noexcept {
    auto& diag = ctx->Diag;
    diag.lastMsgType    = kMsgEventNotify;
    diag.lastEventId    = ev.event_id;
    diag.lastEventData1 = ev.event_data1;
    diag.lastEventData2 = ev.event_data2;
    DrainDebugQueue(ctx);

    if (ev.event_id == kEventSysError) {
        diag.lastRawError = ev.event_data1;
        diag.lastNtStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        BroadcastSysError(ctx->Sess, ev.event_data1);
        return;
    }

    if (ev.event_id != kEventSessionError) return;
    SessionSlot* slot = FindSlotById(ctx->Sess, ev.shdr.session_id);
    if (!slot || slot->zombie) return;

    if (IsProbingOptionalProp(*slot) &&
        (ev.event_data1 == kErrSessionUnsupportedProperty ||
         ev.event_data1 == kErrSessionUnsupportedSetting)) {
        if (slot->isEncode) {
            slot->enc.optionalPropRejected = true;
            slot->enc.optionalPropError    = ev.event_data1;
        } else {
            slot->dec.optionalPropRejected = true;
            slot->dec.optionalPropError    = ev.event_data1;
        }
        return;
    }

    diag.lastRawError = ev.event_data1;
    diag.lastNtStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
    if (slot->isEncode) {
        slot->enc.sessionError = true;
        slot->enc.lastError    = ev.event_data1;
    } else {
        slot->dec.sessionError = true;
        slot->dec.lastError    = ev.event_data1;
    }
}

void DispatchIncomingMsgLocked(DeviceContext* ctx, const uint8_t* pkt, uint32_t bytes,
                               MsgWaitCtx* waitCtx) noexcept {
    if (bytes < sizeof(PktHdr)) return;
    const uint32_t ptype = reinterpret_cast<const PktHdr*>(pkt)->pkt_type;

    if (LiveSessionCount(ctx->Sess) > 0U &&
        ctx->Diag.lastStep != EPIVENUS_STEP_DEC_STOP &&
        ctx->Diag.lastStep != EPIVENUS_STEP_ENC_STOP) {
        ctx->Diag.lastMsgType = ptype;
    }

    // 1. Check EVENT_NOTIFY (system or per-session demux)
    if (ptype == kMsgEventNotify && bytes >= sizeof(MsgEventNotifyHdr)) {
        const auto* ev = reinterpret_cast<const MsgEventNotifyHdr*>(pkt);
        if (ev->event_id == kEventSysError || ev->event_id == kEventSessionError) {
            RecordEventErrorLocked(ctx, *ev);
            return;
        }
        SessionSlot* slot = FindSlotById(ctx->Sess, ev->shdr.session_id);
        if (slot && !slot->zombie && !slot->isEncode) {
            if (ev->event_id == kEventSessionSeqChanged) {
                ParsedSeqChange sc{};
                if (ParseEventSeqChanged(pkt, bytes, sc)) {
                    slot->dec.pendingSc        = sc;
                    slot->dec.pendingSeqChange = true;
                } else {
                    slot->dec.sessionError = true;
                }
            } else if (ev->event_id == kEventReleaseBufferRef &&
                       bytes >= sizeof(MsgEventNotifyHdr) + sizeof(EventReleaseBufferRefData)) {
                const auto* rel = reinterpret_cast<const EventReleaseBufferRefData*>(
                    pkt + sizeof(MsgEventNotifyHdr));
                if (ReleaseReference(slot->dec, *rel)) {
                    if (rel->output_tag < kDpbTagBase) (void)QueueOpbSlotLocked(ctx, slot->dec, rel->output_tag);
                    else (void)QueueDpbSlotLocked(ctx, slot->dec, rel->output_tag - kDpbTagBase);
                }
            }
        }
        return;
    }

    // 2. Demux session data messages by hdr.session_id
    if (bytes >= sizeof(SessionHdrPkt)) {
        const auto* sh = reinterpret_cast<const SessionHdrPkt*>(pkt);
        SessionSlot* slot = FindSlotById(ctx->Sess, sh->session_id);
        if (slot && !slot->zombie) {
            if (!slot->isEncode) {
                auto& d = slot->dec;
                if (ptype == kMsgSessionEmptyBuffer && bytes >= sizeof(MsgSessionEbdPkt)) {
                    const auto* ebd = reinterpret_cast<const MsgSessionEbdPkt*>(pkt);
                    if (ebd->input_tag == d.inputTagSeq - 1U && ebd->packet_buffer == d.inputMap.Iova) {
                        (void)CompleteBuffer(d, ebd->error_type, true);
                    }
                } else if (ptype == kMsgSessionFillBuffer && bytes >= sizeof(MsgSessionFbdUncompressedPkt)) {
                    const auto* fbd = reinterpret_cast<const MsgSessionFbdUncompressedPkt*>(pkt);
                    const bool isFlushWait = waitCtx && waitCtx->expectPktType == kMsgSessionFlush &&
                                             waitCtx->expectSessionId == d.sessionId;
                    if (!CompleteBuffer(d, fbd->error_type, false)) {
                        // error recorded on this session only
                    } else if (fbd->stream_id == 0U) {
                        const uint32_t dpbIdx = fbd->output_tag - kDpbTagBase;
                        if (dpbIdx < d.dpbCount && fbd->packet_buffer == d.dpbMaps[dpbIdx].Iova) {
                            d.dpbQueued[dpbIdx] = false;
                            if (fbd->flags & kBufFlagReadOnly) {
                                d.dpbHeldRef[dpbIdx] = true;
                            } else if (!isFlushWait && !d.eosReached && !(fbd->flags & kBufFlagEos)) {
                                (void)QueueDpbSlotLocked(ctx, d, dpbIdx);
                            }
                        }
                    } else if (fbd->stream_id == 1U) {
                        const uint32_t opbIdx = fbd->output_tag;
                        if (opbIdx < d.opbCount && d.opbQueued[opbIdx] &&
                            fbd->packet_buffer == d.opbMaps[opbIdx].Iova) {
                            d.opbQueued[opbIdx]  = false;
                            d.opbHeldRef[opbIdx] = (fbd->flags & kBufFlagReadOnly) != 0U;
                            if (fbd->filled_len &&
                                (fbd->offset > d.opbSize || fbd->filled_len > d.opbSize - fbd->offset ||
                                 fbd->frame_width > d.width || fbd->frame_height > AlignUp(d.height, 32U))) {
                                d.sessionError = true;
                            } else {
                                if (fbd->flags & kBufFlagEos) d.eosReached = true;
                                if (fbd->filled_len > 0U) {
                                    ReadyFrameMeta m{};
                                    m.opbSlot     = opbIdx;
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
                                    if (!PushReadyFrame(d, m)) d.sessionError = true;
                                    else d.opbReady[opbIdx] = true;
                                } else if (!isFlushWait && RecycleEmptyOutput(fbd->filled_len, fbd->flags, d.eosReached)) {
                                    (void)QueueOpbSlotLocked(ctx, d, opbIdx);
                                }
                            }
                        }
                    }
                }
            } else {
                auto& e = slot->enc;
                if (ptype == kMsgSessionEmptyBuffer && bytes >= sizeof(MsgSessionEbdPkt)) {
                    const auto* ebd = reinterpret_cast<const MsgSessionEbdPkt*>(pkt);
                    HandleEncEbd(e, *ebd);
                } else if (ptype == kMsgSessionFillBuffer && bytes >= sizeof(MsgSessionFbdCompressedPkt)) {
                    const auto* fbd = reinterpret_cast<const MsgSessionFbdCompressedPkt*>(pkt);
                    if (CompleteEncBuffer(e, fbd->error_type, false)) {
                        const uint32_t outIdx = fbd->output_tag;
                        if (outIdx < e.outputCount && e.outputQueued[outIdx] &&
                            fbd->packet_buffer == e.outputMaps[outIdx].Iova) {
                            e.outputQueued[outIdx] = false;
                            if (fbd->filled_len &&
                                (fbd->offset > e.outputBufSize || fbd->filled_len > e.outputBufSize - fbd->offset)) {
                                e.sessionError = true;
                            } else {
                                if (fbd->flags & kBufFlagEos) e.eosReached = true;
                                if (fbd->filled_len > 0U) {
                                    ReadyEncPacketMeta m{};
                                    m.outSlot = outIdx;
                                    const uint64_t fwTs = (static_cast<uint64_t>(fbd->time_stamp_hi) << 32) | fbd->time_stamp_lo;
                                    ResolveEncPacketTag(e, fwTs, m.timestampUs, m.userTag);
                                    uint32_t outFlags = 0U;
                                    if (fbd->flags & kBufFlagEos)         outFlags |= EPIVENUS_FRAME_EOS;
                                    if (fbd->flags & kBufFlagDataCorrupt) outFlags |= EPIVENUS_FRAME_DATACORRUPT;
                                    if (fbd->flags & kBufFlagCodecConfig) outFlags |= EPIVENUS_FRAME_CODECCONFIG;
                                    if ((fbd->flags & kBufFlagSyncFrame) ||
                                        fbd->picture_type == kPictureI ||
                                        fbd->picture_type == kPictureIdr) {
                                        outFlags |= EPIVENUS_FRAME_KEYFRAME;
                                    }
                                    m.flags       = outFlags;
                                    m.pictureType = fbd->picture_type;
                                    m.offset      = fbd->offset;
                                    m.filledLen   = fbd->filled_len;
                                    if (!PushReadyEncPacket(e, m)) e.sessionError = true;
                                    else e.outputReady[outIdx] = true;
                                } else if (RecycleEncOutput(e, fbd->flags)) {
                                    (void)QueueEncOutputSlotLocked(ctx, e, outIdx);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    // 3. Check if this message completes the active waitCtx
    if (waitCtx && waitCtx->expectPktType != kWaitPropertyQuiet && ptype == waitCtx->expectPktType) {
        if (waitCtx->expectSessionId == 0U) {
            if (waitCtx->outPkt && bytes <= waitCtx->outCap) {
                memcpy(waitCtx->outPkt, pkt, bytes);
                waitCtx->outBytes = bytes;
                waitCtx->matched  = true;
            }
        } else if (bytes >= sizeof(SessionHdrPkt) &&
                   reinterpret_cast<const SessionHdrPkt*>(pkt)->session_id == waitCtx->expectSessionId &&
                   bytes >= sizeof(MsgSessionSimpleDonePkt)) {
            if (waitCtx->outPkt && bytes <= waitCtx->outCap) {
                memcpy(waitCtx->outPkt, pkt, bytes);
                waitCtx->outBytes = bytes;
                waitCtx->matched  = true;
            }
        }
    }
}

void DrainMsgQueueLocked(DeviceContext* ctx, MsgWaitCtx* waitCtx) noexcept {
    if (!ctx->DispatchScratch) return;
    KernelMmioIo io{ctx->GccVa, ctx->VenusVa};
    AckVenusIntr(ctx);
    uint32_t bytes = 0U;
    bool txReq = false;
    uint32_t remaining = 256U;
    while (remaining-- && ReadQueue(ctx->Queues, kIfaceqMsgIdx, ctx->DispatchScratch, kIfaceqVarHugePktSize,
                                    bytes, txReq, []() { KeMemoryBarrier(); })) {
        ++ctx->Diag.hfiMsgCount;
        if (txReq) io.WriteVenus(kRegCpuIcSoftIntV6, 1U);
        DispatchIncomingMsgLocked(ctx, ctx->DispatchScratch, bytes, waitCtx);
        if (waitCtx && waitCtx->matched) break;
    }
    DrainDebugQueue(ctx);
}

void ProcessPendingSeqChangeLocked(DeviceContext* ctx, DecodeSession& d) noexcept {
    if (!d.pendingSeqChange || d.sessionError || !d.active) return;
    const ParsedSeqChange sc = d.pendingSc;
    d.pendingSeqChange = false;
    if (!HandleSequenceChangeLocked(ctx, d, sc)) {
        d.sessionError = true;
    }
}

bool TargetWaitFailed(const DeviceContext* ctx, uint32_t expectSessionId) noexcept {
    if (ctx->Sess.sysError) return true;
    if (expectSessionId == 0U) return false;
    for (uint32_t i = 0U; i < kMaxSessions; ++i) {
        const auto& s = ctx->Sess.slots[i];
        if (s.inUse && s.sessionId == expectSessionId) {
            return SessionHasError(s);
        }
    }
    return false;
}

bool WaitHfiMsg(DeviceContext* ctx, uint32_t expectPktType, uint32_t expectSessionId,
                uint8_t* outPkt, uint32_t outCap, uint32_t& outBytes, uint32_t timeoutMs) noexcept {
    MsgWaitCtx wc{ expectPktType, expectSessionId, outPkt, outCap, 0U, false };
    outBytes = 0U;

    bool isProbing = false;
    if (expectSessionId != 0U) {
        if (SessionSlot* slot = FindSlotById(ctx->Sess, expectSessionId)) {
            isProbing = IsProbingOptionalProp(*slot);
        }
    }

    PollBudget budget(timeoutMs);
    uint64_t quietUntil = 0U;
    do {
        DrainMsgQueueLocked(ctx, &wc);
        if (wc.matched) {
            outBytes = wc.outBytes;
            return true;
        }
        if (expectSessionId != 0U) {
            if (SessionSlot* slot = FindSlotById(ctx->Sess, expectSessionId)) {
                if ((slot->isEncode && slot->enc.optionalPropRejected) ||
                    (!slot->isEncode && slot->dec.optionalPropRejected)) {
                    return false;
                }
            }
        }
        if (TargetWaitFailed(ctx, expectSessionId)) return false;

        if (expectPktType == kWaitPropertyQuiet) {
            const auto* q = ctx->Queues.qhdr[kIfaceqCmdIdx];
            KeMemoryBarrier();
            if (q->read_idx == q->write_idx) {
                const auto now = PollBudget::Now();
                const uint64_t quietSpan = isProbing ? 50000ULL : 20000ULL;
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
    if (ctx->Smmu.IsActive())
        ctx->Diag.reserved0 = (ctx->Smmu.PresentBankMask() << 16) | (ctx->Smmu.ActiveBankMask() & 0xFFFFU);
    if (ctx->SmmuVa && ctx->Smmu.IsActive()) {
        ctx->Diag.smmuFsr = ReadSmmuCb10Reg(ctx, 0x058U); // ARM SMMU-500 CBn_FSR = +0x058
    }
}

void ShutdownVenusLocked(DeviceContext* ctx) noexcept {
    for (uint32_t i = 0U; i < kMaxSessions; ++i) {
        auto& slot = ctx->Sess.slots[i];
        if (slot.inUse && !slot.zombie) {
            SnapshotLiveRegs(ctx);
            SnapshotSfr(ctx);
            ctx->Diag.lastRawError = slot.isEncode ? slot.enc.lastError : slot.dec.lastError;
            CloseSessionSlotLocked(ctx, slot, ctx->HfiReady && ctx->CoreBooted && !ctx->Sess.sysError);
        }
    }
    KernelMmioIo io{ctx->GccVa, ctx->VenusVa};

    if (!ctx->Diag.closeStatus && ctx->HfiReady && ctx->CoreBooted && ctx->VenusVa) {
        ctx->Diag.lastStep = EPIVENUS_STEP_PC_PREP;
        SysPcPrepPkt pcPkt{};
        BuildSysPcPrep(pcPkt);
        if (SendHfiCmd(ctx, &pcPkt, true)) {
            uint8_t rspBuf[256]{};
            uint32_t rspBytes = 0U;
            if (WaitHfiMsg(ctx, kMsgSysPcPrep, 0U, rspBuf, sizeof(rspBuf), rspBytes, 1000U) &&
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

    // PAS is now shut down; safe to release all active and zombie session mappings.
    for (uint32_t i = 0U; i < kMaxSessions; ++i) {
        auto& slot = ctx->Sess.slots[i];
        if (!slot.inUse) continue;
        bool ok = true;
        if (slot.isEncode) {
            ok = FreeEncodePoolsLocked(ctx, slot.enc, false);
        } else {
            ok = FreeDecodePoolsLocked(ctx, slot.dec, true, false) &&
                 ctx->Smmu.UnmapAndFree(slot.dec.inputMap);
        }
        if (!ok) {
            ctx->Diag.closeStatus = static_cast<uint32_t>(STATUS_DEVICE_HARDWARE_ERROR);
            return;
        }
        ReleaseSlotRecord(slot);
    }
    ctx->Sess.sysError = false;
    UpdateSessionOpenFlag(ctx);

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
        if (!ctx->Smmu.DeactivateAndClose()) {
            ctx->Diag.closeStatus = static_cast<uint32_t>(STATUS_DEVICE_HARDWARE_ERROR);
            return;
        }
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
// Shared Property Sender & Core Refcount Boot Helper
// ============================================================================
template <typename Packet>
bool SendSessionProperty(DeviceContext* ctx, uint32_t sid, bool waitQuiet, const Packet& pkt) noexcept {
    static_assert(offsetof(Packet, property) == 16 && sizeof(Packet) >= 20);
    if (!SendHfiCmd(ctx, &pkt, waitQuiet, waitQuiet)) return false;
    auto& diag = ctx->Diag;
    diag.lastProperty     = pkt.property;
    diag.lastPropertyArg0 = 0U;
    diag.lastPropertyArg1 = 0U;
    const auto* payload = reinterpret_cast<const uint8_t*>(&pkt) + 20U;
    if constexpr (sizeof(Packet) >= 24U) memcpy(&diag.lastPropertyArg0, payload, 4U);
    if constexpr (sizeof(Packet) >= 28U) memcpy(&diag.lastPropertyArg1, payload + 4U, 4U);
    if (!waitQuiet) return true;
    uint32_t ignored = 0U;
    return WaitHfiMsg(ctx, kWaitPropertyQuiet, sid, ctx->MsgScratch, kIfaceqVarHugePktSize, ignored, 100U);
}

NTSTATUS EnsureCoreBootedLocked(DeviceContext* ctx, uint32_t oppIndex, uint32_t flags) noexcept {
    if (LiveSessionCount(ctx->Sess) > 0U && ctx->HfiReady && ctx->CoreBooted && ctx->PasBooted) {
        if (ctx->Sess.sysError) return STATUS_DEVICE_HARDWARE_ERROR;
        return STATUS_SUCCESS;
    }
    if (LiveSessionCount(ctx->Sess) > 0U) {
        return STATUS_DEVICE_HARDWARE_ERROR;
    }
    EPIVENUS_PROBE_IN probe{};
    probe.abiVersion = EPIVENUS_ABI_VERSION;
    probe.flags      = EPIVENUS_PROBE_FULL_BOOT | EPIVENUS_PROBE_KEEP_UP |
                       (flags & (EPIVENUS_FORCE_OPP | EPIVENUS_LINUX_DEBUG));
    probe.oppIndex   = oppIndex;
    return RunProbeLocked(ctx, probe);
}

// ============================================================================
// Stage 1/2: HFI v6 Video Decoder Session Implementation (per SessionSlot)
// ============================================================================
bool FreeDecodePoolsLocked(DeviceContext* ctx, DecodeSession& d, bool includePersist, bool sendReleaseCmd) noexcept {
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
                !WaitHfiMsg(ctx, kMsgSessionReleaseBuffers, d.sessionId, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 500U) ||
                rb < sizeof(MsgSessionReleaseBuffersDoneHdr) ||
                reinterpret_cast<const MsgSessionReleaseBuffersDoneHdr*>(ctx->MsgScratch)->error_type) {
                return false;
            }
        }
        if (!ctx->Smmu.UnmapAndFree(d.intBufs[i].map)) return false;
        d.intBufs[i] = {};
    }
    d.intBufCount = keep;
    return true;
}

bool AllocAndRegisterInternalBufsLocked(DeviceContext* ctx, uint32_t sid,
                                        InternalBufSlot* intBufs, uint32_t& intBufCount, uint32_t intCap,
                                        const ParsedBufReqs& reqs, bool includePersist) noexcept {
    for (uint32_t i = 0U; i < reqs.count; ++i) {
        const auto& br = reqs.items[i];
        const bool isPersist = (br.type == kBufInternalPersist || br.type == kBufInternalPersist1);
        const bool isScratch = (br.type == kBufInternalScratch || br.type == kBufInternalScratch1 || br.type == kBufInternalScratch2);
        if (!isScratch && !(includePersist && isPersist)) continue;
        if (br.size == 0U) continue;
        const uint32_t cnt = (br.count_actual > 0U) ? br.count_actual : ((br.count_min > 0U) ? br.count_min : 1U);
        for (uint32_t n = 0U; n < cnt; ++n) {
            if (intBufCount >= intCap) return false;
            auto& slot = intBufs[intBufCount];
            slot.bufType = br.type;
            slot.registeredSize = br.size;
            if (!NT_SUCCESS(ctx->Smmu.AllocAndMap(br.size, slot.map))) return false;
            SessionSetInternalBufferPkt sp{};
            BuildSessionSetInternalBuf(sp, sid, br.type, br.size, slot.map.Iova);
            if (!SendHfiCmd(ctx, &sp, false)) {
                (void)ctx->Smmu.UnmapAndFree(slot.map);
                slot = {};
                return false;
            }
            ++intBufCount;
        }
    }
    return true;
}

bool ConfigureDecodeOutputPropsLocked(DeviceContext* ctx, DecodeSession& d, uint32_t w, uint32_t h,
                                      uint32_t dpbCnt, uint32_t opbCnt,
                                      ParsedBufReqs& outReqs) noexcept {
    if (dpbCnt > kMaxDpbBufs || opbCnt > kMaxOpbBufs) return false;
    const bool opening = !d.started;
    d.width   = w;
    d.height  = h;
    const uint32_t captureH = AlignUp(h, 32U);
    const Nv12Geometry nv12 = CalcNv12Linear(w, captureH);
    d.dpbSize = CalcNv12UbwcSize(w, captureH);
    d.opbSize = nv12.totalBytes;

    SessionSetProp1U32Pkt work{};
    BuildSessionSetProp1(work, d.sessionId, kPropParamWorkMode, DecoderWorkMode(d.codec, w, captureH, d.interlaced));
    if (!SendSessionProperty(ctx, d.sessionId, opening, work)) return false;

    SessionSetProp2U32Pkt p2{};
    BuildSessionSetProp2(p2, d.sessionId, kPropParamUncompFmtSelect, kBufOutput2, kColorFmtNv12);
    if (!SendSessionProperty(ctx, d.sessionId, opening, p2)) return false;

    SessionSetPlaneConstraintsPkt pc{};
    BuildSessionSetNv12ConstraintsV6(pc, d.sessionId, kBufOutput2);
    if (!SendSessionProperty(ctx, d.sessionId, opening, pc)) return false;

    SessionSetMultiStreamPkt ms{};
    BuildSessionSetMultiStream(ms, d.sessionId, kBufOutput, 0U);
    if (!SendSessionProperty(ctx, d.sessionId, opening, ms)) return false;
    BuildSessionSetMultiStream(ms, d.sessionId, kBufOutput2, 1U);
    if (!SendSessionProperty(ctx, d.sessionId, opening, ms)) return false;

    BuildSessionSetProp2(p2, d.sessionId, kPropParamUncompFmtSelect, kBufOutput, kColorFmtNv12Ubwc);
    if (!SendSessionProperty(ctx, d.sessionId, opening, p2)) return false;

    SessionSetFrameSizePkt fs{};
    BuildSessionSetFrameSize(fs, d.sessionId, kBufOutput2, w, captureH);
    if (!SendSessionProperty(ctx, d.sessionId, opening, fs)) return false;

    // Host-side Venus v6 buffer requirements (NEVER call GET_PROPERTY(BUFFER_REQUIREMENTS) on vpu20_1v.mbn).
    CalcVenusV6DecBufReqs(d.codec, w, captureH, dpbCnt, true, kActiveSocProfile.numVppPipes, outReqs);
    for (uint32_t i = 0U; i < outReqs.count; ++i) {
        if (outReqs.items[i].type == kBufOutput && outReqs.items[i].size > d.dpbSize) {
            d.dpbSize = AlignUp(outReqs.items[i].size, 4096U);
        }
        if (outReqs.items[i].type == kBufOutput2 && outReqs.items[i].size > d.opbSize) {
            d.opbSize = AlignUp(outReqs.items[i].size, 4096U);
        }
    }

    BuildSessionSetProp2(p2, d.sessionId, kPropParamBufferSizeActual, kBufOutput2, d.opbSize);
    if (!SendSessionProperty(ctx, d.sessionId, opening, p2)) return false;
    BuildSessionSetProp2(p2, d.sessionId, kPropParamBufferSizeActual, kBufOutput, d.dpbSize);
    if (!SendSessionProperty(ctx, d.sessionId, opening, p2)) return false;

    SessionSetProp3U32Pkt p3{};
    BuildSessionSetBufCount4xx(p3, d.sessionId, kBufInput, 4U, 4U);
    if (!SendSessionProperty(ctx, d.sessionId, opening, p3)) return false;
    BuildSessionSetBufCount4xx(p3, d.sessionId, kBufOutput, 32U, 32U);
    if (!SendSessionProperty(ctx, d.sessionId, opening, p3)) return false;
    BuildSessionSetBufCount4xx(p3, d.sessionId, kBufOutput2, 32U, 32U);
    if (!SendSessionProperty(ctx, d.sessionId, opening, p3)) return false;

    return true;
}

bool QueueDpbSlotLocked(DeviceContext* ctx, DecodeSession& d, uint32_t slot) noexcept {
    if (slot >= d.dpbCount || d.dpbMaps[slot].Iova == 0U || d.dpbQueued[slot] || d.dpbHeldRef[slot]) return true;
    SessionFillBufferPkt ftb{};
    BuildSessionFtb(ftb, d.sessionId, kBufOutput, d.dpbMaps[slot].Iova, d.dpbSize, kDpbTagBase + slot);
    if (!SendHfiCmd(ctx, &ftb, false)) { d.sessionError = true; return false; }
    d.dpbQueued[slot] = true;
    return true;
}

bool QueueOpbSlotLocked(DeviceContext* ctx, DecodeSession& d, uint32_t slot) noexcept {
    if (slot >= d.opbCount || d.opbMaps[slot].Iova == 0U || d.opbQueued[slot] || d.opbReady[slot] || d.opbHeldRef[slot]) return true;
    SessionFillBufferPkt ftb{};
    BuildSessionFtb(ftb, d.sessionId, kBufOutput2, d.opbMaps[slot].Iova, d.opbSize, slot);
    if (!SendHfiCmd(ctx, &ftb, false)) { d.sessionError = true; return false; }
    d.opbQueued[slot] = true;
    return true;
}

bool HandleSequenceChangeLocked(DeviceContext* ctx, DecodeSession& d, const ParsedSeqChange& sc) noexcept {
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

    if (d.reconfigured) {
        SessionFlushPkt flush{};
        BuildSessionFlush(flush, d.sessionId, kFlushOutput);
        uint32_t rb = 0U;
        if (!SendHfiCmd(ctx, &flush, true) ||
            !WaitHfiMsg(ctx, kMsgSessionFlush, d.sessionId, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 1500U) ||
            rb < sizeof(MsgSessionFlushDonePkt) ||
            reinterpret_cast<const MsgSessionFlushDonePkt*>(ctx->MsgScratch)->error_type ||
            reinterpret_cast<const MsgSessionFlushDonePkt*>(ctx->MsgScratch)->flush_type != kFlushOutput) return false;
        for (uint32_t i = 0; i < d.dpbCount; ++i)
            if (d.dpbQueued[i] || d.dpbHeldRef[i]) return false;
        for (uint32_t i = 0; i < d.opbCount; ++i)
            if (d.opbHeldRef[i]) return false;
    }

    ParsedBufReqs reqs{};
    if (!ConfigureDecodeOutputPropsLocked(ctx, d, newW, newH, wantDpb, wantOpb, reqs)) {
        d.sessionError = true;
        return false;
    }
    if (!FreeDecodePoolsLocked(ctx, d, false, true)) return false;
    if (!AllocAndRegisterInternalBufsLocked(ctx, d.sessionId, d.intBufs, d.intBufCount, kMaxInternalBufs, reqs, false)) {
        d.sessionError = true;
        return false;
    }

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

    SessionSimpleCmdPkt cont{};
    BuildSessionSimple(cont, d.sessionId, kCmdSessionContinue);
    if (!SendHfiCmd(ctx, &cont, false)) {
        d.sessionError = true;
        return false;
    }
    for (uint32_t i = 0U; i < d.dpbCount; ++i) (void)QueueDpbSlotLocked(ctx, d, i);
    for (uint32_t i = 0U; i < d.opbCount; ++i) (void)QueueOpbSlotLocked(ctx, d, i);

    if (d.sessionError) return false;
    d.reconfigured = true;
    ++d.reconfigCount;
    return true;
}

// ============================================================================
// Stage 3B: HFI v6 Video Encoder Pool Helpers
// ============================================================================
// Transfer the payload separately from qcsmmu's page-table sharing.
// No CPU access to the payload, including on an ambiguous SCM failure.
NTSTATUS TransferArpLocked(DeviceContext* ctx, smmu::Mapping& m, bool reclaim) noexcept {
    if (!m.Mdl || !ArpTransitionAllowed(m.Backed, m.NeedsReclaim, reclaim) ||
        !ValidCpNpRange(m.Iova, m.Size)) return STATUS_INVALID_DEVICE_STATE;
    PHYSICAL_ADDRESS low{}, high{}, boundary{};
    high.QuadPart = kMaxPhysAddr32;
    void* page = MmAllocateContiguousMemorySpecifyCache(PAGE_SIZE, low, high, boundary, MmWriteCombined);
    if (!page) return STATUS_INSUFFICIENT_RESOURCES;
    ArpAssignment desc{};
    VenusSmcCall smc{};
    const uint64_t pa = static_cast<uint64_t>(MmGetMdlPfnArray(m.Mdl)[0]) << PAGE_SHIFT;
    NTSTATUS st = STATUS_INVALID_ADDRESS;
    if (BuildArpAssignment(pa, m.Size, static_cast<uint64_t>(MmGetPhysicalAddress(page).QuadPart),
                           reclaim, desc, smc)) {
        RtlCopyMemory(page, &desc, sizeof(desc));
        KeMemoryBarrier();
        m.NeedsReclaim = true;
        uint32_t raw = 0U;
        uint64_t result = 0ULL;
        st = ctx->Tree.InvokeSip(smc, raw, &result);
        KeMemoryBarrier();
        if (NT_SUCCESS(st) && result != 0ULL) {
            raw = static_cast<uint32_t>(result);
            st = STATUS_TRUST_FAILURE;
        }
        if (!NT_SUCCESS(st)) ctx->Diag.lastRawError = raw;
        else m.NeedsReclaim = !reclaim;
    }
    MmFreeContiguousMemorySpecifyCache(page, PAGE_SIZE, MmWriteCombined);
    return st;
}

NTSTATUS RegisterEncArpLocked(DeviceContext* ctx, EncodeSession& e) noexcept {
    if (e.intBufCount >= kEncInternalBufs) return STATUS_INSUFFICIENT_RESOURCES;
    NTSTATUS st = ctx->Smmu.ActivateNonPixel();
    if (!NT_SUCCESS(st)) return st;
    // Retain partial allocations for orderly unwind even if SCM fails.
    auto& slot = e.intBufs[e.intBufCount++];
    slot.bufType = kBufInternalPersist;
    st = ctx->Smmu.MapArpPages(kIris2EncPersistSize, slot.map);
    if (!NT_SUCCESS(st)) return st;
    st = TransferArpLocked(ctx, slot.map, false);
    if (!NT_SUCCESS(st)) return st;
    SessionSetInternalBufferPkt pkt{};
    BuildSessionSetInternalBuf(pkt, e.sessionId, slot.bufType, kIris2EncPersistSize, slot.map.Iova);
    if (!SendHfiCmd(ctx, &pkt, false)) return STATUS_DEVICE_PROTOCOL_ERROR;
    slot.registeredSize = kIris2EncPersistSize;
    return STATUS_SUCCESS;
}

bool FreeEncodePoolsLocked(DeviceContext* ctx, EncodeSession& e, bool sendReleaseCmd) noexcept {
    for (uint32_t i = 0U; i < e.inputCount && i < kEncInputBufCount; ++i) {
        if (!ctx->Smmu.UnmapAndFree(e.inputMaps[i])) return false;
        e.inputQueued[i] = false;
    }
    e.inputCount = 0U;

    for (uint32_t i = 0U; i < e.outputCount && i < kEncOutputBufCount; ++i) {
        if (!ctx->Smmu.UnmapAndFree(e.outputMaps[i])) return false;
        e.outputQueued[i] = e.outputReady[i] = false;
    }
    e.outputCount = 0U;
    e.readyHead = e.readyTail = e.readyCount = 0U;

    for (uint32_t i = 0U; i < e.intBufCount && i < kEncInternalBufs; ++i) {
        if (sendReleaseCmd && e.intBufs[i].map.Iova != 0U) {
            SessionReleaseInternalBufferPkt rel{};
            BuildSessionReleaseInternalBuf(rel, e.sessionId, e.intBufs[i].bufType,
                                           e.intBufs[i].registeredSize, e.intBufs[i].map.Iova);
            uint32_t rb = 0U;
            if (!SendHfiCmd(ctx, &rel, true) || !ctx->MsgScratch ||
                !WaitHfiMsg(ctx, kMsgSessionReleaseBuffers, e.sessionId, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 500U) ||
                rb < sizeof(MsgSessionReleaseBuffersDoneHdr) ||
                reinterpret_cast<const MsgSessionReleaseBuffersDoneHdr*>(ctx->MsgScratch)->error_type) {
                return false;
            }
        }
        auto& map = e.intBufs[i].map;
        if (map.NeedsReclaim && (!ctx->Smmu.Unback(map) ||
            !NT_SUCCESS(TransferArpLocked(ctx, map, true)))) return false;
        if (!ctx->Smmu.UnmapAndFree(map)) return false;
        e.intBufs[i] = {};
    }
    e.intBufCount = 0U;
    return true;
}

bool QueueEncOutputSlotLocked(DeviceContext* ctx, EncodeSession& e, uint32_t slot) noexcept {
    if (slot >= e.outputCount || e.outputMaps[slot].Iova == 0U || e.outputQueued[slot] || e.outputReady[slot]) return true;
    SessionFillBufferPkt ftb{};
    BuildSessionFtb(ftb, e.sessionId, kBufOutput, e.outputMaps[slot].Iova, e.outputBufSize, slot);
    if (!SendHfiCmd(ctx, &ftb, false)) { e.sessionError = true; return false; }
    e.outputQueued[slot] = true;
    return true;
}

// ============================================================================
// Per-Slot Session Teardown (preserves sibling sessions!)
// ============================================================================
void CloseSessionSlotLocked(DeviceContext* ctx, SessionSlot& slot, bool sendHfiStop) noexcept {
    if (!slot.inUse || slot.zombie) return;
    const uint32_t sid = slot.sessionId;
    const bool isEnc   = slot.isEncode;
    const bool hasErr  = SessionHasError(slot);
    bool started       = isEnc ? slot.enc.started : slot.dec.started;
    bool loaded        = isEnc ? slot.enc.loaded : slot.dec.loaded;
    bool ok            = false; // Only END or PAS shutdown authorizes unmapping.
    bool unmapOk       = false;

    if (sendHfiStop && ctx->HfiReady && ctx->MsgScratch && !ctx->Sess.sysError) {
        ok = !hasErr;
        if (isEnc) slot.enc.closing = true;
        ctx->Diag.lastStep = isEnc ? EPIVENUS_STEP_ENC_STOP : EPIVENUS_STEP_DEC_STOP;
        auto finish = [&](const void* cmd, uint32_t msg) {
            uint32_t rb = 0U;
            if (!SendHfiCmd(ctx, cmd, true) ||
                !WaitHfiMsg(ctx, msg, sid, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 750U)) return false;
            return rb >= sizeof(MsgSessionSimpleDonePkt) &&
                reinterpret_cast<const MsgSessionSimpleDonePkt*>(ctx->MsgScratch)->error_type == kErrNone;
        };
        SessionSimpleCmdPkt cmd{};
        if (ok && isEnc && started && EncHasQueuedBuffers(slot.enc)) {
            SessionFlushPkt flush{};
            BuildSessionFlush(flush, sid, kFlushAll);
            uint32_t rb = 0U;
            ok = SendHfiCmd(ctx, &flush, true) &&
                 WaitHfiMsg(ctx, kMsgSessionFlush, sid, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 1500U) &&
                 rb >= sizeof(MsgSessionFlushDonePkt) && !slot.enc.sessionError &&
                 reinterpret_cast<const MsgSessionFlushDonePkt*>(ctx->MsgScratch)->error_type == kErrNone &&
                 reinterpret_cast<const MsgSessionFlushDonePkt*>(ctx->MsgScratch)->flush_type == kFlushAll;
        }
        if (ok && started) {
            BuildSessionSimple(cmd, sid, kCmdSessionStop);
            ok = finish(&cmd, kMsgSessionStop);
        }
        if (ok && loaded) {
            BuildSessionSimple(cmd, sid, kCmdSessionReleaseResources);
            ok = finish(&cmd, kMsgSessionReleaseResources);
        }
        if (ok) {
            const InternalBufSlot* ib = isEnc ? slot.enc.intBufs : slot.dec.intBufs;
            const uint32_t ic = isEnc ? slot.enc.intBufCount : slot.dec.intBufCount;
            for (uint32_t i = 0; ok && i < ic; ++i) {
                if (!ib[i].map.Iova || !ib[i].registeredSize) continue;
                SessionReleaseInternalBufferPkt rel{};
                BuildSessionReleaseInternalBuf(rel, sid, ib[i].bufType, ib[i].registeredSize, ib[i].map.Iova);
                ok = finish(&rel, kMsgSessionReleaseBuffers);
            }
        }
        if (ok) {
            BuildSessionSimple(cmd, sid, kCmdSysSessionEnd);
            ok = finish(&cmd, kMsgSysSessionEnd);
        }
        if (!ok) {
            ctx->Diag.closeStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        }
    }

    if (CanReleaseSessionMappings(ctx->PasBooted, ok)) {
        // Firmware has confirmed this session ended (or core is down): safe to unmap immediately.
        if (isEnc) {
            unmapOk = FreeEncodePoolsLocked(ctx, slot.enc, false);
        } else {
            unmapOk = FreeDecodePoolsLocked(ctx, slot.dec, true, false) &&
                      ctx->Smmu.UnmapAndFree(slot.dec.inputMap);
        }
        if (unmapOk) {
            ReleaseSlotRecord(slot);
        } else {
            ctx->Diag.closeStatus = static_cast<uint32_t>(STATUS_DEVICE_HARDWARE_ERROR);
            MarkSlotZombie(slot);
        }
    } else {
        // Defer unmapping until last live session exits and PAS shuts down.
        MarkSlotZombie(slot);
    }

    UpdateSessionOpenFlag(ctx);
}

// ============================================================================
// Stage 1/2: Decode Open / Submit / Dequeue / Flush (Multi-Session Aware)
// ============================================================================
NTSTATUS OpenDecodeSessionLocked(DeviceContext* ctx, void* owner,
                                 const EPIVENUS_DEC_OPEN_IN& in, EPIVENUS_DEC_OPEN_OUT& out) noexcept {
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

    const NTSTATUS bootSt = EnsureCoreBootedLocked(ctx, in.oppIndex, in.flags);
    if (!NT_SUCCESS(bootSt) || !ctx->HfiReady) {
        out.ntStatus = static_cast<uint32_t>(bootSt);
        out.rawError = ctx->Diag.lastRawError;
        out.failStep = ctx->Diag.lastStep;
        return bootSt;
    }

    const uint32_t codec = (in.codec != 0U) ? in.codec : EPIVENUS_CODEC_H264;
    if (!(ctx->Diag.decCodecMask & codec)) {
        out.ntStatus = static_cast<uint32_t>(STATUS_NOT_SUPPORTED);
        if (LiveSessionCount(ctx->Sess) == 0U) ShutdownVenusLocked(ctx);
        return STATUS_NOT_SUPPORTED;
    }

    SessionSlot* slot = AllocSessionSlot(ctx->Sess, owner, false);
    if (!slot) {
        out.ntStatus = static_cast<uint32_t>(STATUS_TOO_MANY_OPENED_FILES);
        return STATUS_TOO_MANY_OPENED_FILES;
    }

    auto& d = slot->dec;
    const uint32_t sid = slot->sessionId;
    const uint32_t initW = (in.initWidth >= 128U && in.initWidth <= 4096U) ? in.initWidth : 1280U;
    const uint32_t initH = (in.initHeight >= 96U && in.initHeight <= 2176U) ? in.initHeight : 720U;

    d.inputTagSeq        = 1U;
    d.sessionId          = sid;
    d.codec              = codec;
    d.width              = initW;
    d.height             = initH;
    d.requestDecodeOrder = (in.flags & EPIVENUS_OPEN_FLAG_DECODE_ORDER) != 0U;
    d.uncachedOpb        = (in.flags & EPIVENUS_OPEN_FLAG_UNCACHED_OPB) != 0U;
    d.opbCached          = !d.uncachedOpb;
    ResetInputTags(d);
    d.active             = true;
    UpdateSessionOpenFlag(ctx);

    auto cleanupOnFail = [&](bool sendStop) noexcept {
        SnapshotLiveRegs(ctx);
        SnapshotSfr(ctx);
        CloseSessionSlotLocked(ctx, *slot, sendStop);
        if (LiveSessionCount(ctx->Sess) == 0U) ShutdownVenusLocked(ctx);
    };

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
        !WaitHfiMsg(ctx, kMsgSysSessionInit, sid, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 2000U) ||
        rb < sizeof(MsgSessionInitDoneHdr)) {
        const NTSTATUS failure = d.sessionError ? STATUS_DEVICE_PROTOCOL_ERROR : STATUS_IO_TIMEOUT;
        out.ntStatus = static_cast<uint32_t>(failure);
        out.rawError = d.lastError;
        out.failStep = EPIVENUS_STEP_DEC_INIT;
        cleanupOnFail(false);
        return failure;
    }
    const uint32_t initErr = reinterpret_cast<const MsgSessionInitDoneHdr*>(ctx->MsgScratch)->error_type;
    if (initErr != kErrNone) {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = initErr;
        out.failStep = EPIVENUS_STEP_DEC_INIT;
        cleanupOnFail(false);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }

    auto failProps = [&]() -> NTSTATUS {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = d.lastError;
        out.failStep = EPIVENUS_STEP_DEC_PROPS;
        cleanupOnFail(true);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    };

    // 2. Mandatory IRIS2_1 (HFI v6) decode properties
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_PROPS;
    SessionSetProp1U32Pkt p1{};
    SessionSetFrameSizePkt input{};
    BuildSessionSetFrameSize(input, sid, kBufInput, initW, initH);
    if (!SendSessionProperty(ctx, sid, true, input)) return failProps();
    BuildSessionSetProp1(p1, sid, kPropConfigVideoCoresUsage, 1U);
    if (!SendSessionProperty(ctx, sid, true, p1)) return failProps();
    if (d.requestDecodeOrder) {
        d.probingOptionalProp  = true;
        d.optionalPropRejected = false;
        d.optionalPropError    = 0U;
        BuildSessionSetOutputOrder(p1, sid, kOutputOrderDecode);
        const bool ok = SendSessionProperty(ctx, sid, true, p1);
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
        if (!SendSessionProperty(ctx, sid, true, p1)) return failProps();
    }
    SessionSetProp2U32Pkt conceal{};
    BuildSessionSetProp2(conceal, sid, kPropParamVdecConcealColor, 0x808010U, 0x08020010U);
    if (!SendSessionProperty(ctx, sid, true, conceal)) return failProps();
    BuildSessionSetProp1(p1, sid, kPropParamWorkRoute, 1U);
    if (!SendSessionProperty(ctx, sid, true, p1)) return failProps();

    ParsedBufReqs reqs{};
    if (!ConfigureDecodeOutputPropsLocked(ctx, d, initW, initH, MinimumOutputCount(codec), MinimumOutputCount(codec), reqs)) {
        return failProps();
    }

    fillOpenCaps();
    if (phase == EPIVENUS_STOP_OPEN) return STATUS_SUCCESS;

    // 3. Register SCRATCH, SCRATCH_1, PERSIST_1 and allocate input staging
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_INTBUFS;
    if (!AllocAndRegisterInternalBufsLocked(ctx, sid, d.intBufs, d.intBufCount, kMaxInternalBufs, reqs, true) ||
        !NT_SUCCESS(ctx->Smmu.AllocAndMap(kInputBufBytes, d.inputMap))) {
        out.ntStatus = static_cast<uint32_t>(STATUS_INSUFFICIENT_RESOURCES);
        out.failStep = EPIVENUS_STEP_DEC_INTBUFS;
        cleanupOnFail(true);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    // 4. HFI_CMD_SESSION_LOAD_RESOURCES
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_LOAD_RES;
    SessionSimpleCmdPkt scmd{};
    BuildSessionSimple(scmd, sid, kCmdSessionLoadResources);
    if (!SendHfiCmd(ctx, &scmd, true) ||
        !WaitHfiMsg(ctx, kMsgSessionLoadResources, sid, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 2000U) ||
        rb < sizeof(MsgSessionSimpleDonePkt)) {
        const NTSTATUS failure = d.sessionError ? STATUS_DEVICE_PROTOCOL_ERROR : STATUS_IO_TIMEOUT;
        out.ntStatus = static_cast<uint32_t>(failure);
        out.rawError = d.lastError;
        out.failStep = EPIVENUS_STEP_DEC_LOAD_RES;
        cleanupOnFail(false);
        return failure;
    }
    const uint32_t loadErr = reinterpret_cast<const MsgSessionSimpleDonePkt*>(ctx->MsgScratch)->error_type;
    if (loadErr != kErrNone) {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = loadErr;
        out.failStep = EPIVENUS_STEP_DEC_LOAD_RES;
        cleanupOnFail(false);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }

    d.loaded = true;
    fillOpenCaps();
    if (phase == EPIVENUS_STOP_LOAD) return STATUS_SUCCESS;

    // 5. HFI_CMD_SESSION_START
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_START;
    BuildSessionSimple(scmd, sid, kCmdSessionStart);
    if (!SendHfiCmd(ctx, &scmd, true) ||
        !WaitHfiMsg(ctx, kMsgSessionStart, sid, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 2000U) ||
        rb < sizeof(MsgSessionSimpleDonePkt)) {
        const NTSTATUS failure = d.sessionError ? STATUS_DEVICE_PROTOCOL_ERROR : STATUS_IO_TIMEOUT;
        out.ntStatus = static_cast<uint32_t>(failure);
        out.rawError = d.lastError;
        out.failStep = EPIVENUS_STEP_DEC_START;
        cleanupOnFail(false);
        return failure;
    }
    const uint32_t startErr = reinterpret_cast<const MsgSessionSimpleDonePkt*>(ctx->MsgScratch)->error_type;
    if (startErr != kErrNone) {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = startErr;
        out.failStep = EPIVENUS_STEP_DEC_START;
        cleanupOnFail(false);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }
    d.started = true;
    fillOpenCaps();
    if (phase == EPIVENUS_STOP_START) return STATUS_SUCCESS;

    const Nv12Geometry g = CalcNv12Linear(d.width, d.height);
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

NTSTATUS SubmitDecodeInputLocked(DeviceContext* ctx, void* owner, const EPIVENUS_DEC_SUBMIT_IN& hdr,
                                 const uint8_t* payload, EPIVENUS_DEC_SUBMIT_OUT& out) noexcept {
    RtlZeroMemory(&out, sizeof(out));
    SessionSlot* slot = FindOwnedSlot(ctx->Sess, hdr.sessionId, owner, false);
    if (!slot || !slot->dec.active || !slot->dec.started) {
        out.ntStatus = static_cast<uint32_t>(STATUS_INVALID_HANDLE);
        return STATUS_INVALID_HANDLE;
    }
    auto& d = slot->dec;
    if (d.draining || d.sessionError || d.eosReached || ctx->Sess.sysError) {
        out.ntStatus = static_cast<uint32_t>(STATUS_INVALID_DEVICE_STATE);
        return STATUS_INVALID_DEVICE_STATE;
    }
    if (hdr.dataBytes > kInputBufBytes) {
        out.ntStatus = static_cast<uint32_t>(STATUS_BUFFER_OVERFLOW);
        return STATUS_BUFFER_OVERFLOW;
    }

    // Apply any sequence change received while another sibling session was polling MSGQ.
    ProcessPendingSeqChangeLocked(ctx, d);
    if (d.sessionError) {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = d.lastError;
        out.failStep = EPIVENUS_STEP_DEC_RECONFIG;
        return STATUS_SUCCESS;
    }

    d.draining = (hdr.flags & kBufFlagEos) != 0U;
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
        DrainMsgQueueLocked(ctx, nullptr);
        ProcessPendingSeqChangeLocked(ctx, d);
        if (d.sessionError || ctx->Sess.sysError) break;
        if (d.ebdReceived && (!waitInitialReconfig || d.reconfigured ||
            PollBudget::Now() - budget.start >= 1500000ULL)) break;
    } while (HasPendingMsg(ctx) || budget.Pause());
    if (waitInitialReconfig && d.ebdReceived) ++d.initialReconfigWaits;

    const Nv12Geometry g = CalcNv12Linear(d.width, d.height);
    out.ntStatus      = (d.sessionError || ctx->Sess.sysError) ? static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR)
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

NTSTATUS DequeueDecodeOutputLocked(DeviceContext* ctx, void* owner, const EPIVENUS_DEC_DEQUEUE_IN& in,
                                   uint8_t* outBuf, size_t outBufSize, size_t& outWritten,
                                   bool& outFailed) noexcept {
    // METHOD_OUT_DIRECT maps user pages directly; stage header in kernel memory to avoid TOCTOU.
    outWritten = sizeof(EPIVENUS_DEC_DEQUEUE_OUT);
    outFailed  = false;
    EPIVENUS_DEC_DEQUEUE_OUT reply{};
    SessionSlot* slot = FindOwnedSlot(ctx->Sess, in.sessionId, owner, false);
    if (!slot || !slot->dec.active || !slot->dec.started) {
        reply.ntStatus = static_cast<uint32_t>(STATUS_INVALID_HANDLE);
        memcpy(outBuf, &reply, sizeof(reply));
        return STATUS_SUCCESS;
    }
    auto& d = slot->dec;

    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_FTB;
    const uint32_t budgetMs = (in.timeoutMs <= 5000U) ? in.timeoutMs : 5000U;
    PollBudget budget(budgetMs, true);
    do {
        DrainMsgQueueLocked(ctx, nullptr);
        ProcessPendingSeqChangeLocked(ctx, d);
        if (d.readyCount || d.eosReached || d.sessionError || ctx->Sess.sysError) break;
    } while (HasPendingMsg(ctx) || budget.Pause());

    reply.rawError       = d.lastError;
    reply.eosReached     = DrainComplete(d) ? 1U : 0U;
    reply.readyRemaining = d.readyCount;
    if (d.sessionError || ctx->Sess.sysError) {
        outFailed      = true;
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
        smmu::InvalidateCachedMapping(d.opbMaps[meta.opbSlot]);
        copied = PackLinearNv12(d.opbMaps[meta.opbSlot].Va, d.opbMaps[meta.opbSlot].Size, meta.offset,
                                g, in.packTightNv12 != 0U, outBuf + sizeof(EPIVENUS_DEC_DEQUEUE_OUT), payloadCap);
        d.opbReady[meta.opbSlot] = false;
        if (!d.eosReached) (void)QueueOpbSlotLocked(ctx, d, meta.opbSlot);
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

NTSTATUS FlushDecodeSessionLocked(DeviceContext* ctx, void* owner, uint32_t sessionId) noexcept {
    SessionSlot* slot = FindOwnedSlot(ctx->Sess, sessionId, owner, false);
    if (!slot || !slot->dec.active || !slot->dec.started) return STATUS_INVALID_HANDLE;
    auto& d = slot->dec;
    ctx->Diag.lastStep = EPIVENUS_STEP_DEC_FLUSH;
    SessionFlushPkt fl{};
    BuildSessionFlush(fl, d.sessionId, kFlushAll);
    uint32_t rb = 0U;
    if (!SendHfiCmd(ctx, &fl, true) ||
        !WaitHfiMsg(ctx, kMsgSessionFlush, d.sessionId, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 1500U)) {
        return STATUS_IO_TIMEOUT;
    }
    if (rb < sizeof(MsgSessionFlushDonePkt) ||
        reinterpret_cast<const MsgSessionFlushDonePkt*>(ctx->MsgScratch)->error_type ||
        reinterpret_cast<const MsgSessionFlushDonePkt*>(ctx->MsgScratch)->flush_type != kFlushAll) {
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }
    d.draining = false;
    d.eosReached = false;
    d.pendingSeqChange = false;
    d.readyHead = d.readyTail = d.readyCount = 0U;
    ResetInputTags(d);
    for (uint32_t i = 0U; i < d.dpbCount; ++i) {
        d.dpbQueued[i] = false;
        d.dpbHeldRef[i] = false;
        if (!QueueDpbSlotLocked(ctx, d, i)) return STATUS_DEVICE_PROTOCOL_ERROR;
    }
    for (uint32_t i = 0U; i < d.opbCount; ++i) {
        d.opbQueued[i] = d.opbReady[i] = d.opbHeldRef[i] = false;
        if (!QueueOpbSlotLocked(ctx, d, i)) return STATUS_DEVICE_PROTOCOL_ERROR;
    }
    return STATUS_SUCCESS;
}

// ============================================================================
// Stage 3B: H.264 / HEVC Hardware Video Encode Implementation (IRIS2_1 HFI v6)
// ============================================================================
template <typename Packet>
bool SendOptionalEncProperty(DeviceContext* ctx, EncodeSession& e, const Packet& pkt) noexcept {
    e.probingOptionalProp  = true;
    e.optionalPropRejected = false;
    e.optionalPropError    = 0U;
    const bool ok = SendSessionProperty(ctx, e.sessionId, true, pkt);
    e.probingOptionalProp = false;
    if (e.sessionError || ctx->Sess.sysError) return false;
    if (e.optionalPropRejected) {
        e.optionalPropRejected = false;
        return true;
    }
    return ok;
}

NTSTATUS OpenEncodeSessionLocked(DeviceContext* ctx, void* owner,
                                 const EPIVENUS_ENC_OPEN_IN& in, EPIVENUS_ENC_OPEN_OUT& out) noexcept {
    RtlZeroMemory(&out, sizeof(out));
    constexpr uint32_t kAllowedEncFlags =
        EPIVENUS_ENC_FLAG_CBR | EPIVENUS_ENC_FLAG_NO_INLINE_HDR |
        EPIVENUS_ENC_FLAG_WORK_MODE_1 | EPIVENUS_ENC_FLAG_NO_REQ_SYNC |
        EPIVENUS_ENC_STOP_MASK | EPIVENUS_FORCE_OPP | EPIVENUS_LINUX_DEBUG;
    const uint32_t stopPhase = (in.flags & EPIVENUS_ENC_STOP_MASK) >> EPIVENUS_ENC_STOP_SHIFT;

    const uint32_t w = (in.width > 0U) ? in.width : 1280U;
    const uint32_t h = (in.height > 0U) ? in.height : 720U;
    if (in.abiVersion != EPIVENUS_ABI_VERSION ||
        !OppAllowed(in.oppIndex, (in.flags & EPIVENUS_FORCE_OPP) != 0U) ||
        (in.flags & ~kAllowedEncFlags) ||
        stopPhase > EPIVENUS_ENC_STOP_FTB ||
        (in.codec != kCodecH264 && in.codec != kCodecHevc) ||
        w < 128U || w > 4096U || h < 96U || h > 2176U || ((w | h) & 1U)) {
        out.ntStatus = static_cast<uint32_t>(STATUS_INVALID_PARAMETER);
        return STATUS_INVALID_PARAMETER;
    }

    const NTSTATUS bootSt = EnsureCoreBootedLocked(ctx, in.oppIndex, in.flags);
    if (!NT_SUCCESS(bootSt) || !ctx->HfiReady) {
        out.ntStatus = static_cast<uint32_t>(bootSt);
        out.rawError = ctx->Diag.lastRawError;
        out.failStep = ctx->Diag.lastStep;
        return bootSt;
    }

    if (!(ctx->Diag.encCodecMask & in.codec)) {
        out.ntStatus = static_cast<uint32_t>(STATUS_NOT_SUPPORTED);
        if (LiveSessionCount(ctx->Sess) == 0U) ShutdownVenusLocked(ctx);
        return STATUS_NOT_SUPPORTED;
    }

    SessionSlot* slot = AllocSessionSlot(ctx->Sess, owner, true);
    if (!slot) {
        out.ntStatus = static_cast<uint32_t>(STATUS_TOO_MANY_OPENED_FILES);
        return STATUS_TOO_MANY_OPENED_FILES;
    }

    auto& e = slot->enc;
    const uint32_t sid = slot->sessionId;
    const uint32_t fps = (in.fps >= 1U && in.fps <= 240U) ? in.fps : 30U;
    const uint32_t bitrate = (in.bitrate >= 64000U && in.bitrate <= 160000000U) ? in.bitrate : 4000000U;
    const uint32_t gop = (in.gopLength >= 1U && in.gopLength <= 600U) ? in.gopLength : 30U;
    // Default VIDC_WORK_MODE_2 for H.264/HEVC enc (matches Linux venc.c); optional mode 1 override
    // matches qcom/iris STAGE_1 for CBR / safe silicon bisection.
    const uint32_t workMode = ((in.flags & EPIVENUS_ENC_FLAG_WORK_MODE_1) != 0U) ? 1U : 2U;
    const uint32_t alignedW = AlignUp(w, 128U);
    const uint32_t alignedH = AlignUp(h, 32U);
    const Nv12Geometry nv12 = CalcNv12Linear(w, h);

    e.sessionId     = sid;
    e.codec         = in.codec;
    e.width         = w;
    e.height        = h;
    e.alignedW      = alignedW;
    e.alignedH      = alignedH;
    e.fps           = fps;
    e.bitrate       = bitrate;
    e.gopLength     = gop;
    e.encFlags      = in.flags;
    e.inputTagSeq   = 1U;
    e.lastInputTag  = 0U;
    e.inputBufSize  = CalcEncInputFrameSize(alignedW, alignedH);
    e.outputBufSize = CalcEncOutputFrameSize(alignedW, alignedH, kRateControlOff);
    ResetEncInputTags(e);
    e.active = true;
    UpdateSessionOpenFlag(ctx);

    auto cleanupOnFail = [&](bool sendStop) noexcept {
        SnapshotLiveRegs(ctx);
        SnapshotSfr(ctx);
        CloseSessionSlotLocked(ctx, *slot, sendStop);
        if (LiveSessionCount(ctx->Sess) == 0U) ShutdownVenusLocked(ctx);
    };

    auto fillEncOpenOut = [&]() noexcept {
        out.sessionId     = sid;
        out.ntStatus      = 0U;
        out.width         = w;
        out.height        = h;
        out.yStride       = nv12.yStride;
        out.yScanlines    = nv12.yScanlines;
        out.inputBufSize  = e.inputBufSize;
        out.outputBufSize = e.outputBufSize;
        out.flags         = in.flags;
        out.abiVersion    = EPIVENUS_ABI_VERSION;
        out.encCodecMask  = ctx->Diag.encCodecMask ? ctx->Diag.encCodecMask : kActiveSocProfile.encCodecMask;
    };

    // 1. HFI_CMD_SYS_SESSION_INIT (HFI_SESSION_TYPE_ENC = 1)
    ctx->Diag.lastStep = EPIVENUS_STEP_ENC_INIT;
    SessionInitPkt sInit{};
    BuildSessionInit(sInit, sid, kSessionTypeEnc, e.codec);
    uint32_t rb = 0U;
    if (!SendHfiCmd(ctx, &sInit, true) ||
        !WaitHfiMsg(ctx, kMsgSysSessionInit, sid, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 2000U) ||
        rb < sizeof(MsgSessionInitDoneHdr)) {
        const NTSTATUS failure = e.sessionError ? STATUS_DEVICE_PROTOCOL_ERROR : STATUS_IO_TIMEOUT;
        out.ntStatus = static_cast<uint32_t>(failure);
        out.rawError = e.lastError;
        out.failStep = EPIVENUS_STEP_ENC_INIT;
        cleanupOnFail(false);
        return failure;
    }
    const uint32_t initErr = reinterpret_cast<const MsgSessionInitDoneHdr*>(ctx->MsgScratch)->error_type;
    if (initErr != kErrNone) {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = initErr;
        out.failStep = EPIVENUS_STEP_ENC_INIT;
        cleanupOnFail(false);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }
    if (stopPhase == EPIVENUS_ENC_STOP_INIT) {
        SnapshotLiveRegs(ctx);
        SnapshotSfr(ctx);
        fillEncOpenOut();
        return STATUS_SUCCESS;
    }

    auto failProps = [&]() -> NTSTATUS {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = e.lastError;
        out.failStep = EPIVENUS_STEP_ENC_PROPS;
        cleanupOnFail(true);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    };

    // 2. HFI v6 Encoder Properties (aligned with Linux qcom/venus venc.c & qcom/iris on IRIS2_1)
    ctx->Diag.lastStep = EPIVENUS_STEP_ENC_PROPS;
    SessionSetPlaneActualInfoPkt pa{};
    BuildSessionSetPlaneActualInfo(pa, sid, kBufInput, alignedW, alignedH);
    if (!SendSessionProperty(ctx, sid, true, pa)) return failProps();

    SessionSetFrameSizePkt fs{};
    BuildSessionSetFrameSize(fs, sid, kBufInput, w, h);
    if (!SendSessionProperty(ctx, sid, true, fs)) return failProps();
    BuildSessionSetFrameSize(fs, sid, kBufOutput, w, h);
    if (!SendSessionProperty(ctx, sid, true, fs)) return failProps();

    SessionSetProp2U32Pkt p2{};
    BuildSessionSetProp2(p2, sid, kPropParamUncompFmtSelect, kBufInput, kColorFmtNv12);
    if (!SendSessionProperty(ctx, sid, true, p2)) return failProps();

    SessionSetProp1U32Pkt p1{};
    BuildSessionSetProp1(p1, sid, kPropConfigVideoCoresUsage, 1U);
    if (!SendSessionProperty(ctx, sid, true, p1)) return failProps();
    BuildSessionSetProp1(p1, sid, kPropParamWorkMode, workMode);
    if (!SendSessionProperty(ctx, sid, true, p1)) return failProps();

    // msm_vidc_decide_work_route_iris2 forces one pipe on IRIS2_1.
    BuildSessionSetProp1(p1, sid, kPropParamWorkRoute, kActiveSocProfile.numVppPipes);
    if (!SendSessionProperty(ctx, sid, true, p1)) return failProps();

    // Frame rate (Q16 fixed-point, zero FP)
    BuildSessionSetProp2(p2, sid, kPropConfigFrameRate, kBufOutput, fps << 16);
    if (!SendSessionProperty(ctx, sid, true, p2)) return failProps();

    SessionSetProp3U32Pkt p3{};
    if (e.codec == kCodecH264) {
        BuildSessionSetProp3(p3, sid, kPropParamVencH264VuiTimingInfo, 1U, 1U, 1000000000U);
        if (!SendOptionalEncProperty(ctx, e, p3)) return failProps();
        BuildSessionSetProp2(p2, sid, kPropParamVencH264EntropyControl, kH264EntropyCabac, kH264CabacModel0);
        if (!SendSessionProperty(ctx, sid, true, p2)) return failProps();
        BuildSessionSetProp3(p3, sid, kPropParamVencH264DeblockControl, kH264DbModeAllBoundary, 0U, 0U);
        if (!SendOptionalEncProperty(ctx, e, p3)) return failProps();
        BuildSessionSetProp1(p1, sid, kPropParamVencH264Transform8x8, 1U);
        if (!SendOptionalEncProperty(ctx, e, p1)) return failProps();
    }

    // Every I-frame is an IDR with inline SPS/PPS/VPS (unless caller passed NO_INLINE_HDR).
    BuildSessionSetProp1(p1, sid, kPropConfigVencIdrPeriod, 1U);
    if (!SendSessionProperty(ctx, sid, true, p1)) return failProps();

    BuildSessionSetProp2(p2, sid, kPropConfigVencIntraPeriod, (gop > 0U) ? (gop - 1U) : 29U, 0U);
    if (!SendSessionProperty(ctx, sid, true, p2)) return failProps();

    const uint32_t rcMode = (in.flags & EPIVENUS_ENC_FLAG_CBR) ? kRateControlCbrCfr : kRateControlVbrCfr;
    BuildSessionSetProp1(p1, sid, kPropParamVencRateControl, rcMode);
    if (!SendSessionProperty(ctx, sid, true, p1)) return failProps();

    BuildSessionSetProp2(p2, sid, kPropConfigVencTargetBitrate, bitrate, 0U);
    if (!SendSessionProperty(ctx, sid, true, p2)) return failProps();

    const uint32_t inlineHdr = (in.flags & EPIVENUS_ENC_FLAG_NO_INLINE_HDR) ? 0U : 1U;
    BuildSessionSetProp1(p1, sid, kPropConfigVencSyncFrameSeqHeader, inlineHdr);
    if (!SendSessionProperty(ctx, sid, true, p1)) return failProps();

    // HFI v6 uses SESSION_QP_RANGE_V2 (0x02005009); v1 SESSION_QP / MAX_BITRATE are unsupported on 4xx/6xx.
    // LTRMODE is omitted when disabled (matches qcom/iris when ltr_count == 0).
    SessionSetQpRangeV2Pkt qp{};
    BuildSessionSetQpRangeV2(qp, sid, 10U, 51U);
    if (!SendOptionalEncProperty(ctx, e, qp)) return failProps();

    const uint32_t profile = (e.codec == kCodecHevc) ? kHevcProfileMain : kH264ProfileHigh;
    const uint32_t level   = PickEncLevel(e.codec, w, h);
    BuildSessionSetProp2(p2, sid, kPropParamProfileLevelCurrent, profile, level);
    if (!SendSessionProperty(ctx, sid, true, p2)) return failProps();

    BuildSessionSetProp1(p1, sid, kPropParamVencH264GenerateAudNal, 0U);
    if (!SendOptionalEncProperty(ctx, e, p1)) return failProps();

    // Host-side buffer requirements (matching Linux hfi_plat_bufs_v6.c; never GET_PROPERTY on vpu20_1v.mbn).
    ParsedBufReqs reqs{};
    CalcVenusV6EncBufReqs(e.codec, alignedW, alignedH, workMode, 0U, false,
                          kActiveSocProfile.numVppPipes, kRateControlOff, reqs);
    for (uint32_t i = 0U; i < reqs.count; ++i) {
        if (reqs.items[i].type == kBufInput && reqs.items[i].size > e.inputBufSize) {
            e.inputBufSize = AlignUp(reqs.items[i].size, 4096U);
        }
        if (reqs.items[i].type == kBufOutput && reqs.items[i].size > e.outputBufSize) {
            e.outputBufSize = AlignUp(reqs.items[i].size, 4096U);
        }
    }

    BuildSessionSetBufCount4xx(p3, sid, kBufInput, kEncInputBufCount, kEncInputBufCount);
    if (!SendSessionProperty(ctx, sid, true, p3)) return failProps();
    BuildSessionSetBufCount4xx(p3, sid, kBufOutput, kEncOutputBufCount, kEncOutputBufCount);
    if (!SendSessionProperty(ctx, sid, true, p3)) return failProps();
    if (stopPhase == EPIVENUS_ENC_STOP_PROPS) {
        SnapshotLiveRegs(ctx);
        SnapshotSfr(ctx);
        fillEncOpenOut();
        return STATUS_SUCCESS;
    }

    // 3. Register SCRATCH, SCRATCH_1, SCRATCH_2, PERSIST & allocate input/output CB10 pools
    ctx->Diag.lastStep = EPIVENUS_STEP_ENC_INTBUFS;
    // Only scratch buffers use CB10. Encoder PERSIST requires CP_NON_PIXEL even for nonsecure video.
    const NTSTATUS internalSt = AllocAndRegisterInternalBufsLocked(ctx, sid, e.intBufs, e.intBufCount,
        kEncInternalBufs, reqs, false) ? RegisterEncArpLocked(ctx, e) : STATUS_INSUFFICIENT_RESOURCES;
    SnapshotLiveRegs(ctx);
    if (!NT_SUCCESS(internalSt)) {
        ctx->Diag.lastNtStatus = out.ntStatus = static_cast<uint32_t>(internalSt);
        out.rawError = ctx->Diag.lastRawError;
        out.failStep = EPIVENUS_STEP_ENC_INTBUFS;
        cleanupOnFail(true);
        return internalSt;
    }
    for (uint32_t i = 0U; i < kEncInputBufCount; ++i) {
        if (!NT_SUCCESS(ctx->Smmu.AllocAndMap(e.inputBufSize, e.inputMaps[i], MmWriteCombined))) {
            out.ntStatus = static_cast<uint32_t>(STATUS_INSUFFICIENT_RESOURCES);
            out.failStep = EPIVENUS_STEP_ENC_INTBUFS;
            cleanupOnFail(true);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        e.inputQueued[i] = false;
        ++e.inputCount;
    }
    // Use MmWriteCombined for encoder output buffers to match Linux vb2_dma_contig (DMA_ATTR_WRITE_COMBINE).
    for (uint32_t i = 0U; i < kEncOutputBufCount; ++i) {
        if (!NT_SUCCESS(ctx->Smmu.AllocAndMap(e.outputBufSize, e.outputMaps[i], MmWriteCombined))) {
            out.ntStatus = static_cast<uint32_t>(STATUS_INSUFFICIENT_RESOURCES);
            out.failStep = EPIVENUS_STEP_ENC_INTBUFS;
            cleanupOnFail(true);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        e.outputQueued[i] = e.outputReady[i] = false;
        ++e.outputCount;
    }
    if (stopPhase == EPIVENUS_ENC_STOP_INTBUFS) {
        SnapshotLiveRegs(ctx);
        SnapshotSfr(ctx);
        fillEncOpenOut();
        return STATUS_SUCCESS;
    }

    // 4. HFI_CMD_SESSION_LOAD_RESOURCES
    ctx->Diag.lastStep = EPIVENUS_STEP_ENC_LOAD_RES;
    SessionSimpleCmdPkt scmd{};
    BuildSessionSimple(scmd, sid, kCmdSessionLoadResources);
    if (!SendHfiCmd(ctx, &scmd, true) ||
        !WaitHfiMsg(ctx, kMsgSessionLoadResources, sid, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 2000U) ||
        rb < sizeof(MsgSessionSimpleDonePkt)) {
        const NTSTATUS failure = e.sessionError ? STATUS_DEVICE_PROTOCOL_ERROR : STATUS_IO_TIMEOUT;
        out.ntStatus = static_cast<uint32_t>(failure);
        out.rawError = e.lastError;
        out.failStep = EPIVENUS_STEP_ENC_LOAD_RES;
        cleanupOnFail(false);
        return failure;
    }
    const uint32_t loadErr = reinterpret_cast<const MsgSessionSimpleDonePkt*>(ctx->MsgScratch)->error_type;
    if (loadErr != kErrNone) {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = loadErr;
        out.failStep = EPIVENUS_STEP_ENC_LOAD_RES;
        cleanupOnFail(false);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }
    e.loaded = true;
    if (stopPhase == EPIVENUS_ENC_STOP_LOAD) {
        SnapshotLiveRegs(ctx);
        SnapshotSfr(ctx);
        fillEncOpenOut();
        return STATUS_SUCCESS;
    }

    // 5. HFI_CMD_SESSION_START
    ctx->Diag.lastStep = EPIVENUS_STEP_ENC_START;
    BuildSessionSimple(scmd, sid, kCmdSessionStart);
    if (!SendHfiCmd(ctx, &scmd, true) ||
        !WaitHfiMsg(ctx, kMsgSessionStart, sid, ctx->MsgScratch, kIfaceqVarHugePktSize, rb, 2000U) ||
        rb < sizeof(MsgSessionSimpleDonePkt)) {
        const NTSTATUS failure = e.sessionError ? STATUS_DEVICE_PROTOCOL_ERROR : STATUS_IO_TIMEOUT;
        out.ntStatus = static_cast<uint32_t>(failure);
        out.rawError = e.lastError;
        out.failStep = EPIVENUS_STEP_ENC_START;
        cleanupOnFail(false);
        return failure;
    }
    const uint32_t startErr = reinterpret_cast<const MsgSessionSimpleDonePkt*>(ctx->MsgScratch)->error_type;
    if (startErr != kErrNone) {
        out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        out.rawError = startErr;
        out.failStep = EPIVENUS_STEP_ENC_START;
        cleanupOnFail(false);
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }
    e.started = true;
    if (stopPhase == EPIVENUS_ENC_STOP_START) {
        SnapshotLiveRegs(ctx);
        SnapshotSfr(ctx);
        fillEncOpenOut();
        return STATUS_SUCCESS;
    }

    // Queue all compressed output buffers so firmware can emit SPS/PPS + first IDR immediately.
    for (uint32_t i = 0U; i < e.outputCount; ++i) {
        if (!QueueEncOutputSlotLocked(ctx, e, i)) {
            out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
            out.rawError = e.lastError;
            out.failStep = EPIVENUS_STEP_ENC_START;
            cleanupOnFail(false);
            return STATUS_DEVICE_PROTOCOL_ERROR;
        }
    }
    if (stopPhase == EPIVENUS_ENC_STOP_FTB) {
        ctx->Diag.lastStep = EPIVENUS_STEP_ENC_FTB;
        PollBudget budget(50U, true);
        do {
            DrainMsgQueueLocked(ctx, nullptr);
            if (e.sessionError || ctx->Sess.sysError) break;
        } while (HasPendingMsg(ctx) || budget.Pause());
        SnapshotLiveRegs(ctx);
        SnapshotSfr(ctx);
        if (e.sessionError || ctx->Sess.sysError) {
            out.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
            out.rawError = e.lastError;
            out.failStep = EPIVENUS_STEP_ENC_FTB;
            cleanupOnFail(false);
            return STATUS_DEVICE_PROTOCOL_ERROR;
        }
        fillEncOpenOut();
        return STATUS_SUCCESS;
    }

    fillEncOpenOut();
    ctx->Diag.lastStep = EPIVENUS_STEP_DONE;
    return STATUS_SUCCESS;
}

NTSTATUS SubmitEncodeInputLocked(DeviceContext* ctx, void* owner, const EPIVENUS_ENC_SUBMIT_IN& hdr,
                                 const uint8_t* nv12Src, size_t nv12Avail, bool& outFailed) noexcept {
    outFailed = false;
    SessionSlot* slot = FindOwnedSlot(ctx->Sess, hdr.sessionId, owner, true);
    if (!slot || !slot->enc.active || !slot->enc.started) return STATUS_INVALID_HANDLE;
    auto& e = slot->enc;
    if (e.draining || e.sessionError || e.eosReached || ctx->Sess.sysError) {
        return STATUS_INVALID_DEVICE_STATE;
    }
    const bool pureEos = (hdr.dataBytes == 0U && (hdr.flags & EPIVENUS_FRAME_EOS) != 0U);
    if (!pureEos && (hdr.dataBytes == 0U || !nv12Src || nv12Avail < hdr.dataBytes)) {
        return STATUS_INVALID_PARAMETER;
    }

    const uint32_t budgetMs = (hdr.timeoutMs > 0U && hdr.timeoutMs <= 10000U) ? hdr.timeoutMs : 1500U;
    auto findFreeInput = [&]() noexcept -> uint32_t {
        for (uint32_t i = 0U; i < e.inputCount && i < kEncInputBufCount; ++i) {
            if (!e.inputQueued[i]) return i;
        }
        return kEncInputBufCount;
    };

    uint32_t inIdx = findFreeInput();
    if (inIdx >= kEncInputBufCount) {
        PollBudget waitSlot(budgetMs, true);
        do {
            DrainMsgQueueLocked(ctx, nullptr);
            if (e.sessionError || ctx->Sess.sysError) { outFailed = true; return STATUS_DEVICE_PROTOCOL_ERROR; }
            inIdx = findFreeInput();
            if (inIdx < kEncInputBufCount) break;
        } while (HasPendingMsg(ctx) || waitSlot.Pause());
        if (inIdx >= kEncInputBufCount) return STATUS_IO_TIMEOUT;
    }

    uint32_t filledLen = 0U;
    if (!pureEos) {
        filledLen = PackTightNv12ToAligned(nv12Src, hdr.dataBytes, e.width, e.height,
                                           e.inputMaps[inIdx].Va, e.inputBufSize);
        if (filledLen == 0U) return STATUS_INVALID_PARAMETER;
        KeMemoryBarrier();
    }

    ctx->Diag.lastStep = EPIVENUS_STEP_ENC_ETB;
    if (ShouldSendEncReqSync(e.inputTagSeq,
                             (e.encFlags & EPIVENUS_ENC_FLAG_NO_REQ_SYNC) != 0U,
                             (hdr.flags & EPIVENUS_FRAME_KEYFRAME) != 0U,
                             pureEos)) {
        SessionSetNoArgPropPkt reqSync{};
        BuildSessionSetNoArgProp(reqSync, e.sessionId, kPropConfigVencRequestSyncFrame);
        (void)SendHfiCmd(ctx, &reqSync, false);
    }

    e.draining = (hdr.flags & EPIVENUS_FRAME_EOS) != 0U;
    e.ebdReceived = false;
    const uint64_t fwTs = pureEos ? hdr.timestampUs : RecordEncSubmitTag(e, hdr.timestampUs, hdr.userTag);
    uint32_t hfiFlags = 0U;
    if (hdr.flags & EPIVENUS_FRAME_EOS)      hfiFlags |= kBufFlagEos;
    // SYNCFRAME describes compressed output. IDR requests use REQUEST_SYNC_FRAME above.
    uint32_t tag = e.inputTagSeq++;
    if (tag == 0U) tag = e.inputTagSeq++;
    e.lastInputTag = tag;
    e.inputQueued[inIdx] = true;

    SessionEmptyBufferUncompressedPkt etb{};
    BuildSessionEtbEncoder(etb, e.sessionId, e.inputMaps[inIdx].Iova,
                           e.inputBufSize, filledLen, fwTs, hfiFlags, tag);
    if (!SendHfiCmd(ctx, &etb, true)) {
        e.inputQueued[inIdx] = false;
        e.sessionError = true;
        outFailed = true;
        return STATUS_DEVICE_PROTOCOL_ERROR;
    }

    PollBudget budget(budgetMs, true);
    do {
        DrainMsgQueueLocked(ctx, nullptr);
        if (e.sessionError || ctx->Sess.sysError) { outFailed = true; return STATUS_DEVICE_PROTOCOL_ERROR; }
        if (e.ebdReceived) break;
    } while (HasPendingMsg(ctx) || budget.Pause());

    if (!e.ebdReceived) {
        outFailed = true;
        return STATUS_IO_TIMEOUT;
    }
    return STATUS_SUCCESS;
}

NTSTATUS DequeueEncodeOutputLocked(DeviceContext* ctx, void* owner, const EPIVENUS_ENC_DEQUEUE_IN& in,
                                   uint8_t* outBuf, size_t outBufSize, size_t& outWritten,
                                   bool& outFailed) noexcept {
    outWritten = sizeof(EPIVENUS_ENC_DEQUEUE_OUT);
    outFailed  = false;
    EPIVENUS_ENC_DEQUEUE_OUT reply{};
    SessionSlot* slot = FindOwnedSlot(ctx->Sess, in.sessionId, owner, true);
    if (!slot || !slot->enc.active || !slot->enc.started) {
        reply.ntStatus = static_cast<uint32_t>(STATUS_INVALID_HANDLE);
        memcpy(outBuf, &reply, sizeof(reply));
        return STATUS_SUCCESS;
    }
    auto& e = slot->enc;

    ctx->Diag.lastStep = EPIVENUS_STEP_ENC_FTB;
    const uint32_t budgetMs = (in.timeoutMs <= 5000U) ? in.timeoutMs : 5000U;
    PollBudget budget(budgetMs, true);
    do {
        DrainMsgQueueLocked(ctx, nullptr);
        if (e.readyCount || e.eosReached || e.sessionError || ctx->Sess.sysError) break;
    } while (HasPendingMsg(ctx) || budget.Pause());

    reply.rawError       = e.lastError;
    reply.eosReached     = EncDrainComplete(e) ? 1U : 0U;
    reply.readyRemaining = e.readyCount;
    if (e.sessionError || ctx->Sess.sysError) {
        outFailed      = true;
        reply.ntStatus = static_cast<uint32_t>(STATUS_DEVICE_PROTOCOL_ERROR);
        memcpy(outBuf, &reply, sizeof(reply));
        return STATUS_SUCCESS;
    }
    if (e.readyCount == 0U) {
        reply.ntStatus  = 0U;
        reply.hasPacket = 0U;
        memcpy(outBuf, &reply, sizeof(reply));
        return STATUS_SUCCESS;
    }

    ReadyEncPacketMeta meta{};
    (void)PopReadyEncPacket(e, meta);
    const size_t availOut = outBufSize - sizeof(EPIVENUS_ENC_DEQUEUE_OUT);
    uint32_t copied = 0U;
    if (meta.outSlot < e.outputCount && e.outputMaps[meta.outSlot].Va != nullptr) {
        smmu::InvalidateCachedMapping(e.outputMaps[meta.outSlot]);
        const auto& m = e.outputMaps[meta.outSlot];
        if (meta.filledLen > 0U && meta.offset <= m.Size && meta.filledLen <= m.Size - meta.offset &&
            meta.filledLen <= availOut) {
            memcpy(outBuf + sizeof(EPIVENUS_ENC_DEQUEUE_OUT), m.Va + meta.offset, meta.filledLen);
            copied = meta.filledLen;
        }
        e.outputReady[meta.outSlot] = false;
        if (!e.eosReached) (void)QueueEncOutputSlotLocked(ctx, e, meta.outSlot);
    }

    reply.ntStatus       = (copied > 0U) ? 0U : static_cast<uint32_t>(STATUS_BUFFER_TOO_SMALL);
    reply.hasPacket      = (copied > 0U) ? 1U : 0U;
    reply.timestampUs    = meta.timestampUs;
    reply.flags          = meta.flags;
    reply.pictureType    = meta.pictureType;
    reply.payloadBytes   = copied;
    reply.readyRemaining = e.readyCount;
    reply.userTag        = meta.userTag;
    memcpy(outBuf, &reply, sizeof(reply));
    outWritten           = sizeof(EPIVENUS_ENC_DEQUEUE_OUT) + copied;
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
    ctx->Diag.reserved0     = (ctx->Smmu.PresentBankMask() << 16) | (ctx->Smmu.ActiveBankMask() & 0xFFFFU);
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

    // CRITICAL: Keep WRAPPER_INTR_MASK A2H/WD bits masked (1) at all times (GSI 206 belongs to display!).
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
        !WaitHfiMsg(ctx, kMsgSysInit, 0U, ctx->MsgScratch, kIfaceqVarHugePktSize, msgBytes, 2000U)) {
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
        WaitHfiMsg(ctx, kMsgSysPropertyInfo, 0U, ctx->MsgScratch, kIfaceqVarHugePktSize, msgBytes, 1500U)) {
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

VOID EvtFileClose(WDFFILEOBJECT fileObj) {
    WDFDEVICE dev = WdfFileObjectGetDevice(fileObj);
    auto* ctx = GetDevCtx(dev);
    WdfWaitLockAcquire(ctx->HwLock, nullptr);
    const bool closedAny = CloseSessionsForOwner(
        ctx->Sess, static_cast<void*>(fileObj),
        [ctx](SessionSlot& slot) {
            CloseSessionSlotLocked(ctx, slot, ctx->HfiReady && ctx->CoreBooted && !ctx->Sess.sysError);
        });
    if (closedAny && LiveSessionCount(ctx->Sess) == 0U) {
        ShutdownVenusLocked(ctx);
    } else {
        UpdateSessionOpenFlag(ctx);
    }
    WdfWaitLockRelease(ctx->HwLock);
}

VOID EvtIoDeviceControl(WDFQUEUE queue, WDFREQUEST request, size_t outLen, size_t inLen, ULONG ioctl) {
    WDFDEVICE dev = WdfIoQueueGetDevice(queue);
    auto* ctx = GetDevCtx(dev);
    void* owner = static_cast<void*>(WdfRequestGetFileObject(request));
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
                                  EPIVENUS_CAP_DIRECT_DEQ | EPIVENUS_CAP_USER_TAG |
                                  EPIVENUS_CAP_MULTI_SESSION | EPIVENUS_CAP_ENCODE;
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
        if (LiveSessionCount(ctx->Sess) > 0U) {
            st = STATUS_DEVICE_BUSY;
        } else {
            (void)RunProbeLocked(ctx, probeIn);
            *outBuf = ctx->Diag;
            written = sizeof(EPIVENUS_DIAG_OUT);
            st = STATUS_SUCCESS;
        }
        WdfWaitLockRelease(ctx->HwLock);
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
        (void)OpenDecodeSessionLocked(ctx, owner, inCopy, *outPtr);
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
        (void)SubmitDecodeInputLocked(ctx, owner, hdr, payload, reply);
        *outPtr = reply;
        if (reply.ntStatus) {
            if (SessionSlot* slot = FindOwnedSlot(ctx->Sess, hdr.sessionId, owner, false)) {
                ctx->Diag.lastNtStatus = reply.ntStatus;
                CloseSessionSlotLocked(ctx, *slot, ctx->HfiReady && ctx->CoreBooted && !ctx->Sess.sysError);
                if (ctx->Sess.sysError || LiveSessionCount(ctx->Sess) == 0U) ShutdownVenusLocked(ctx);
            }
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
        bool failed = false;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        st = DequeueDecodeOutputLocked(ctx, owner, inCopy, outPtr, outLen, written, failed);
        if (failed) {
            if (SessionSlot* slot = FindOwnedSlot(ctx->Sess, inCopy.sessionId, owner, false)) {
                CloseSessionSlotLocked(ctx, *slot, ctx->HfiReady && ctx->CoreBooted && !ctx->Sess.sysError);
            }
            if (ctx->Sess.sysError || LiveSessionCount(ctx->Sess) == 0U) ShutdownVenusLocked(ctx);
        }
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
        st = FlushDecodeSessionLocked(ctx, owner, sid);
        if (!NT_SUCCESS(st)) {
            if (SessionSlot* slot = FindOwnedSlot(ctx->Sess, sid, owner, false)) {
                CloseSessionSlotLocked(ctx, *slot, ctx->HfiReady && ctx->CoreBooted && !ctx->Sess.sysError);
                if (ctx->Sess.sysError || LiveSessionCount(ctx->Sess) == 0U) ShutdownVenusLocked(ctx);
            }
        }
        WdfWaitLockRelease(ctx->HwLock);
        break;
    }
    case IOCTL_EPIVENUS_DEC_CLOSE: {
        uint32_t sid = 0U;
        if (inLen >= sizeof(EPIVENUS_DEC_SESSION_ID_IN)) {
            EPIVENUS_DEC_SESSION_ID_IN* inPtr = nullptr;
            st = WdfRequestRetrieveInputBuffer(request, sizeof(EPIVENUS_DEC_SESSION_ID_IN), reinterpret_cast<PVOID*>(&inPtr), nullptr);
            if (!NT_SUCCESS(st)) break;
            sid = inPtr->sessionId;
        }
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        bool closedAny = false;
        if (sid != 0U) {
            SessionSlot* slot = FindOwnedSlot(ctx->Sess, sid, owner, false);
            if (slot) {
                CloseSessionSlotLocked(ctx, *slot, ctx->HfiReady && ctx->CoreBooted && !ctx->Sess.sysError);
                closedAny = true;
            }
        } else {
            closedAny = CloseSessionsForOwner(
                ctx->Sess, owner,
                [ctx](SessionSlot& s) {
                    if (!s.isEncode) {
                        CloseSessionSlotLocked(ctx, s, ctx->HfiReady && ctx->CoreBooted && !ctx->Sess.sysError);
                    }
                });
        }
        if (closedAny && LiveSessionCount(ctx->Sess) == 0U) {
            ShutdownVenusLocked(ctx);
            st = static_cast<NTSTATUS>(ctx->Diag.closeStatus);
        } else if (sid != 0U && !closedAny) {
            st = STATUS_INVALID_HANDLE;
        } else {
            st = STATUS_SUCCESS;
        }
        WdfWaitLockRelease(ctx->HwLock);
        break;
    }
    case IOCTL_EPIVENUS_ENC_OPEN: {
        if (inLen < sizeof(EPIVENUS_ENC_OPEN_IN) || outLen < sizeof(EPIVENUS_ENC_OPEN_OUT)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        EPIVENUS_ENC_OPEN_IN* inPtr = nullptr;
        EPIVENUS_ENC_OPEN_OUT* outPtr = nullptr;
        st = WdfRequestRetrieveInputBuffer(request, sizeof(EPIVENUS_ENC_OPEN_IN), reinterpret_cast<PVOID*>(&inPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(EPIVENUS_ENC_OPEN_OUT), reinterpret_cast<PVOID*>(&outPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        EPIVENUS_ENC_OPEN_IN inCopy = *inPtr;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        (void)OpenEncodeSessionLocked(ctx, owner, inCopy, *outPtr);
        if (outPtr->ntStatus) {
            ctx->Diag.lastNtStatus = outPtr->ntStatus;
            if (!outPtr->rawError) outPtr->rawError = ctx->Diag.lastRawError;
        }
        WdfWaitLockRelease(ctx->HwLock);
        written = sizeof(EPIVENUS_ENC_OPEN_OUT);
        st = STATUS_SUCCESS;
        break;
    }
    case IOCTL_EPIVENUS_ENC_SUBMIT: {
        if (inLen < sizeof(EPIVENUS_ENC_SUBMIT_IN)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        EPIVENUS_ENC_SUBMIT_IN* inPtr = nullptr;
        st = WdfRequestRetrieveInputBuffer(request, sizeof(EPIVENUS_ENC_SUBMIT_IN), reinterpret_cast<PVOID*>(&inPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        EPIVENUS_ENC_SUBMIT_IN hdr = *inPtr;

        const uint8_t* nv12Ptr = nullptr;
        size_t nv12Avail = 0U;
        if (hdr.dataBytes > 0U) {
            if (outLen < hdr.dataBytes) { st = STATUS_BUFFER_TOO_SMALL; break; }
            PVOID directBuf = nullptr;
            st = WdfRequestRetrieveOutputBuffer(request, hdr.dataBytes, &directBuf, &nv12Avail);
            if (!NT_SUCCESS(st)) break;
            nv12Ptr = static_cast<const uint8_t*>(directBuf);
        }

        bool failed = false;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        st = SubmitEncodeInputLocked(ctx, owner, hdr, nv12Ptr, nv12Avail, failed);
        if (failed) {
            ctx->Diag.lastNtStatus = static_cast<uint32_t>(st);
            if (SessionSlot* slot = FindOwnedSlot(ctx->Sess, hdr.sessionId, owner, true)) {
                CloseSessionSlotLocked(ctx, *slot, ctx->HfiReady && ctx->CoreBooted && !ctx->Sess.sysError);
            }
            if (ctx->Sess.sysError || LiveSessionCount(ctx->Sess) == 0U) ShutdownVenusLocked(ctx);
        }
        WdfWaitLockRelease(ctx->HwLock);
        break;
    }
    case IOCTL_EPIVENUS_ENC_DEQUEUE: {
        if (inLen < sizeof(EPIVENUS_ENC_DEQUEUE_IN) || outLen < sizeof(EPIVENUS_ENC_DEQUEUE_OUT)) {
            st = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        EPIVENUS_ENC_DEQUEUE_IN* inPtr = nullptr;
        uint8_t* outPtr = nullptr;
        st = WdfRequestRetrieveInputBuffer(request, sizeof(EPIVENUS_ENC_DEQUEUE_IN), reinterpret_cast<PVOID*>(&inPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        st = WdfRequestRetrieveOutputBuffer(request, sizeof(EPIVENUS_ENC_DEQUEUE_OUT), reinterpret_cast<PVOID*>(&outPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        EPIVENUS_ENC_DEQUEUE_IN inCopy = *inPtr;
        bool failed = false;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        st = DequeueEncodeOutputLocked(ctx, owner, inCopy, outPtr, outLen, written, failed);
        if (failed) {
            if (SessionSlot* slot = FindOwnedSlot(ctx->Sess, inCopy.sessionId, owner, true)) {
                CloseSessionSlotLocked(ctx, *slot, ctx->HfiReady && ctx->CoreBooted && !ctx->Sess.sysError);
            }
            if (ctx->Sess.sysError || LiveSessionCount(ctx->Sess) == 0U) ShutdownVenusLocked(ctx);
        }
        WdfWaitLockRelease(ctx->HwLock);
        break;
    }
    case IOCTL_EPIVENUS_ENC_CLOSE: {
        if (inLen < sizeof(EPIVENUS_DEC_SESSION_ID_IN)) { st = STATUS_BUFFER_TOO_SMALL; break; }
        EPIVENUS_DEC_SESSION_ID_IN* inPtr = nullptr;
        st = WdfRequestRetrieveInputBuffer(request, sizeof(EPIVENUS_DEC_SESSION_ID_IN), reinterpret_cast<PVOID*>(&inPtr), nullptr);
        if (!NT_SUCCESS(st)) break;
        const uint32_t sid = inPtr->sessionId;
        WdfWaitLockAcquire(ctx->HwLock, nullptr);
        SessionSlot* slot = FindOwnedSlot(ctx->Sess, sid, owner, true);
        if (!slot) {
            st = STATUS_INVALID_HANDLE;
        } else {
            CloseSessionSlotLocked(ctx, *slot, ctx->HfiReady && ctx->CoreBooted && !ctx->Sess.sysError);
            if (LiveSessionCount(ctx->Sess) == 0U) {
                ShutdownVenusLocked(ctx);
                st = static_cast<NTSTATUS>(ctx->Diag.closeStatus);
            } else {
                st = STATUS_SUCCESS;
            }
        }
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
    if (ctx->DispatchScratch) {
        ExFreePoolWithTag(ctx->DispatchScratch, kPoolTag);
        ctx->DispatchScratch = nullptr;
    }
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

    WDF_FILEOBJECT_CONFIG fileCfg{};
    WDF_FILEOBJECT_CONFIG_INIT(&fileCfg, WDF_NO_EVENT_CALLBACK, EvtFileClose, WDF_NO_EVENT_CALLBACK);
    WdfDeviceInitSetFileObjectConfig(devInit, &fileCfg, WDF_NO_OBJECT_ATTRIBUTES);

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
    ctx->DispatchScratch = static_cast<uint8_t*>(ExAllocatePool2(POOL_FLAG_NON_PAGED, kIfaceqVarHugePktSize, kPoolTag));
    if (!ctx->DispatchScratch) return STATUS_INSUFFICIENT_RESOURCES;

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
