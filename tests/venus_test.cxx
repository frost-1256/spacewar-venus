// SPDX-License-Identifier: MIT
// x64 AddressSanitizer host unit tests for spacewar-venus core logic
// (clocks/PLL0/GDSCs/ownership, IRIS2_1 halt_axi quirk, ELF32 vpu20_1v.mbn & MDT, HFI v6 IFACEQ).
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <vector>
#include <windows.h>
#include <winioctl.h>
#include "../src/common/epivenus_ioctl.h"
#include "../src/mft/mft_core.hxx"
#include "../src/common/frame_split.hxx"
#define EPIVENUS_HOST_TEST
#include "../src/driver/decode_session.hxx"
#include "../src/driver/encode_session.hxx"
#include "../src/driver/session_mgr.hxx"
#include <map>
#include <fstream>

#include "../src/core/venus_regs.hxx"
#include "../src/core/venus_elf.hxx"
#include "../src/core/venus_hfi.hxx"

using namespace epi::venus;
using namespace epi::venus::hfi;

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond) do { \
    if (cond) { ++g_pass; } \
    else { ++g_fail; fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond); } \
} while (0)

struct FakeHwIo {
    std::map<uint32_t, uint32_t> gcc;
    std::map<uint32_t, uint32_t> venus;
    bool touchedAonLpi = false;
    uint32_t delayCalls = 0;

    FakeHwIo() {
        // Initialize gates OFF (CLK_OFF=1, ENABLE=0), GDSCs collapsed (SW_COLLAPSE=1, PWR_ON=0)
        gcc[kGccVideoAhbClk]         = kCbcrClkOff;
        gcc[kGccVideoAxi0Clk]        = kCbcrClkOff;
        gcc[kGccVideoMvpThrottleClk] = kCbcrClkOff;
        gcc[kGccVideoXoClk]          = kCbcrClkOff;
        gcc[kGccHlos1MmuGdscSf0]     = kGdscSwCollapse;
        gcc[kGccHlos1MmuClkSf0]      = kCbcrClkOff;
        gcc[kGccHlos1MmuClkAll]      = kCbcrClkEnable; // Already ON by another driver! Must NOT be turned off!
        gcc[kGccHlos1MmuClkTcu]      = kCbcrClkEnable; // Already ON by another driver!

        venus[kVideoCcOff + kPllModeOff]       = 0U; // Needs calibration first time
        venus[kVideoCcOff + kMvscGdscOff]      = kGdscSwCollapse;
        venus[kVideoCcOff + kMvs0GdscOff]      = kGdscSwCollapse;
        venus[kVideoCcOff + kVenusAhbClkOff]   = kCbcrClkOff;
        venus[kVideoCcOff + kMvscCtlAxiClkOff] = kCbcrClkOff;
        venus[kVideoCcOff + kMvscCoreClkOff]   = kCbcrClkOff;
        venus[kVideoCcOff + kIrisAhbClkOff]    = kCbcrClkOff;
        venus[kVideoCcOff + kSleepClkOff]      = kCbcrClkOff;
        venus[kVideoCcOff + kMvs0AxiClkOff]    = kCbcrClkOff;
        venus[kVideoCcOff + kMvs0CoreClkOff]   = kCbcrClkOff;
        venus[kRegWrapperDbgLpiStatV6]         = 0U;
    }

    uint32_t ReadGcc(uint32_t off) const {
        auto it = gcc.find(off);
        return it == gcc.end() ? 0U : it->second;
    }
    void WriteGcc(uint32_t off, uint32_t val) {
        if (off == kGccHlos1MmuGdscSf0) {
            gcc[off] = (val & kGdscSwCollapse) ? kGdscSwCollapse : kGdscPwrOn;
        } else {
            gcc[off] = (val & kCbcrClkEnable) ? (val & ~kCbcrVotedNotOnMask) : (val | kCbcrClkOff);
        }
    }
    uint32_t ReadVenus(uint32_t off) const {
        auto it = venus.find(off);
        return it == venus.end() ? 0U : it->second;
    }
    void WriteVenus(uint32_t off, uint32_t val) {
        if (off >= kAonBaseV6 && off < kAonBaseV6 + 0x100U) {
            touchedAonLpi = true;
        }
        if (off == kVideoCcOff + kPllOpmodeOff) {
            venus[off] = val;
            if (val & 1U) {
                venus[kVideoCcOff + kPllModeOff] |= (kPllModeLockDet | kPllModePcalDone);
            } else {
                venus[kVideoCcOff + kPllModeOff] &= ~kPllModeLockDet;
            }
            return;
        }
        if (off == kVideoCcOff + kIrisRcgCmdOff || off == kVideoCcOff + kSleepRcgCmdOff) {
            venus[off] = val & ~(kRcgCmdUpdate | kRcgCmdRootOff);
            return;
        }
        if (off == kVideoCcOff + kMvscGdscOff || off == kVideoCcOff + kMvs0GdscOff) {
            uint32_t nv = val;
            if (val & kGdscSwCollapse) nv &= ~kGdscPwrOn;
            else nv |= kGdscPwrOn;
            venus[off] = nv;
            return;
        }
        if (off >= kVideoCcOff + 0x2000U && off <= kVideoCcOff + 0x9000U) {
            venus[off] = (val & kCbcrClkEnable) ? (val & ~kCbcrVotedNotOnMask) : (val | kCbcrClkOff);
            return;
        }
        venus[off] = val;
    }
    void DelayUs(uint32_t) { ++delayCalls; }
};

static void TestVideoGateReadback() {
    struct GateIo : FakeHwIo {
        uint32_t gate = kVideoCcOff + kIrisAhbClkOff;
        uint32_t readback = 0U;
        uint32_t status = 0U;
        unsigned reads = 0;
        uint32_t ReadVenus(uint32_t off) {
            if (off != gate) return FakeHwIo::ReadVenus(off);
            ++reads;
            return reads == 1 ? 0U : reads == 2 ? readback : status;
        }
        void WriteVenus(uint32_t off, uint32_t value) {
            if (off != gate) FakeHwIo::WriteVenus(off, value);
        }
    };
    auto run = [](uint32_t gate, uint32_t readback, uint32_t status, bool expected) {
        GateIo io;
        io.gate = kVideoCcOff + gate;
        io.readback = readback;
        io.status = status;
        VenusClockState state{};
        VenusClockCtrl<GateIo> ctrl(io, state);
        ClockFailInfo fail{};
        CHECK(ctrl.EnableAll(0U, fail) == expected);
        if (expected) {
            CHECK(io.reads >= 3 && fail.step == 0U);
        } else {
            CHECK(fail.step == 7U && fail.failAddr == kVenusBasePa + io.gate);
            CHECK(fail.failVal == (io.reads > 2 ? status : readback));
        }
        ctrl.DisableAllOwned();
    };
    run(kIrisAhbClkOff, 0U, 0U, true);
    run(kIrisAhbClkOff, 0xFFFFFFFFU, 0U, false);
    run(kIrisAhbClkOff, 0U, kCbcrClkOff, false);
    run(kIrisAhbClkOff, 0U, 0x10000000U, false);
    run(kVenusAhbClkOff, 0U, 0U, false);
}

static void TestClocksAndOwnership() {
    FakeHwIo io;
    VenusClockState st{};
    VenusClockCtrl<FakeHwIo> ctrl(io, st);
    ClockFailInfo fail{};

    CHECK(!ctrl.EnableAll(3U, fail) && !st.ownedGcc && !st.ownedVideoCc);
    CHECK(ctrl.EnableAll(0U, fail));
    CHECK(io.ReadVenus(kVideoCcOff + kPllAlphaValOff)==0xd555);
    CHECK(io.ReadVenus(kVideoCcOff + kPllCalLValOff)==0x44);
    CHECK((io.ReadVenus(kVideoCcOff + kPllUserCtlOff)&0xf03)==3);
    CHECK(io.ReadVenus(kVideoCcOff + kPllOpmodeOff)==1);
    CHECK((io.ReadVenus(kVideoCcOff + kIrisRcgCfgOff)&kRcgCfgMask)==0x305);
    ctrl.DisableAllOwned();
    CHECK(ctrl.EnableAll(1U, fail)); // 240 MHz OPP
    CHECK(fail.step == 0U);
    CHECK((st.ownedGcc & kOwnGccAhb) != 0U);
    CHECK((st.ownedGcc & kOwnMmuClkSf0) != 0U);
    CHECK((st.ownedGcc & kOwnMmuClkAll) == 0U); // Was already ON!
    CHECK((st.ownedGcc & kOwnMmuClkTcu) == 0U); // Was already ON!
    CHECK((st.ownedGdsc & kMvs0InHwMode) != 0U);
    CHECK((io.ReadVenus(kVideoCcOff + kMvs0GdscOff) & kGdscHwControl) != 0U);
    CHECK((io.ReadVenus(kVideoCcOff + kPllLValOff)) == 0x19U); // 480 MHz
    CHECK((io.ReadVenus(kVideoCcOff + kIrisRcgCfgOff) & kRcgCfgMask) == ((3U << 8) | 3U));

    // Teardown must release ONLY owned clocks and leave pre-existing MMU ALL/TCU intact
    ctrl.DisableAllOwned();
    CHECK(st.ownedGcc == 0U);
    CHECK(st.ownedVideoCc == 0U);
    CHECK(st.ownedGdsc == 0U);
    CHECK((io.ReadGcc(kGccHlos1MmuClkAll) & kCbcrClkEnable) != 0U);
    CHECK((io.ReadGcc(kGccHlos1MmuClkTcu) & kCbcrClkEnable) != 0U);
    CHECK((io.ReadGcc(kGccVideoAhbClk) & kCbcrClkEnable) == 0U);
    CHECK((io.ReadVenus(kVideoCcOff + kMvscGdscOff) & kGdscSwCollapse) != 0U);
    CHECK((io.ReadVenus(kVideoCcOff + kMvs0GdscOff) & kGdscSwCollapse) != 0U);
    CHECK((io.ReadVenus(kVideoCcOff + kMvs0GdscOff) & kGdscHwControl) == 0U);
}

static void TestPollingInterruptMask() {
    struct TraceIo : FakeHwIo {
        bool ignoreMask = false;
        unsigned starts = 0U;
        unsigned masks = 0U;
        void WriteVenus(uint32_t off, uint32_t value) {
            if (off == kRegWrapperIntrMask) {
                ++masks;
                CHECK((value & 0xCU) == 0xCU);
                if (ignoreMask) return;
            }
            if (off == kRegVidcCtrlInit) {
                ++starts;
                CHECK(value == 1U && masks == 1U);
                CHECK((ReadVenus(kRegWrapperIntrMask) & 0xCU) == 0xCU);
            }
            FakeHwIo::WriteVenus(off, value);
        }
    };
    for (uint32_t initial : {0U, 4U, 8U, 12U, 0xA5000011U}) {
        TraceIo io;
        io.venus[kRegWrapperIntrMask] = initial;
        uint32_t mask = 0U;
        CHECK(StartVenusPollingCore(io, mask));
        CHECK(mask == (initial | 0xCU) && io.starts == 1U);
        io.WriteVenus(kRegCpuCsA2hSoftIntClr, 1U);
        CHECK(MaskVenusPollingIrqs(io, mask));
        CHECK(VenusHaltAxiIris2_1(io));
        CHECK(io.masks == 2U && io.ReadVenus(kRegWrapperIntrMask) == (initial | 0xCU));
    }
    TraceIo stuck;
    stuck.ignoreMask = true;
    stuck.venus[kRegWrapperIntrMask] = 4U;
    uint32_t mask = 0U;
    CHECK(!StartVenusPollingCore(stuck, mask));
    CHECK(stuck.starts == 0U && mask == 4U);
    CHECK(!MaskVenusPollingIrqs(stuck, mask));
}

static void TestIris21HaltAxiQuirk() {
    FakeHwIo io;
    uint32_t lpi = 99U;
    CHECK(VenusHaltAxiIris2_1(io, &lpi));
    CHECK(lpi == 0U);
    CHECK(io.ReadVenus(kRegX2RpmhV6) == 0x3U);
    CHECK(io.ReadVenus(kRegWrapperDbgLpiCtrlV6) == 0x0U);
    CHECK(!io.touchedAonLpi); // CRITICAL IRIS2_1 QUIRK!
}

static void TestCarveoutAndSmc() {
    CHECK(IsValidVenusCarveout(0x8A700000ULL, 0x00500000U));  // qcpilEXT7325.inf VENUS
    CHECK(!IsValidVenusCarveout(0x88900000ULL, 0x00500000U)); // Overlaps CDSP
    CHECK(!IsValidVenusCarveout(0x8A600000ULL, 0x00500000U)); // Overlaps tail of CDSP
    CHECK(!IsValidVenusCarveout(0x8B200000ULL, 0x00500000U)); // Overlaps DHMS
    CHECK(!IsValidVenusCarveout(0x8B100000ULL, 0x00500000U)); // Overlaps IPA & DHMS
    CHECK(!IsValidVenusCarveout(0x8B800000ULL, 0x00500000U)); // Overlaps MPSS

    VenusSmcCall smc{};
    CHECK(BuildPasInitImageSmc(kVenusPasId, 0x80001000ULL, smc));
    CHECK(smc.smc_id == 0x02000201U && smc.param_id == 0x82U && smc.args[0] == 9ULL);
    CHECK(BuildPasMemSetupSmc(kVenusPasId, 0x8A700000ULL, 0x00500000U, smc));
    CHECK(smc.smc_id == 0x02000202U && smc.param_id == 0x03U && smc.args[1] == 0x8A700000ULL);
    BuildMpVideoVarSmc(kVenusCpStart, kVenusCpSize, kVenusCpNonPixStart, kVenusCpNonPixSize, smc);
    CHECK(smc.smc_id == 0x02000C08U && smc.param_id == 0x04U && smc.args[1] == 0x25800000ULL);
}

static void TestRealVpu20ElfIfPresent() {
    // Test synthetic ELF32 first, plus verify against local stock vpu20_1v.mbn if present on dev PC
    std::ifstream f("C:\\Users\\spring\\Desktop\\spacewar_woa\\stock-rom\\vx\\firmware\\vpu20_1v.mbn", std::ios::binary);
    if (!f) return;
    std::vector<uint8_t> mbn((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    ParsedVenusElf parsed{};
    CHECK(ParseVenusElf32(mbn.data(), static_cast<uint32_t>(mbn.size()), kVenusCarveoutSizeDef, parsed) == VenusElfStatus::Ok);
    CHECK(parsed.entry == 0x0F500000U);
    CHECK(parsed.mdtBytes == 8068U);
    CHECK(parsed.totalSpan == 0x00500000U);
    CHECK(parsed.loadSegCount == 14U);

    std::vector<uint8_t> mdtBuf(parsed.mdtBytes);
    CHECK(AssembleVenusMdt(mbn.data(), parsed, mdtBuf.data(), static_cast<uint32_t>(mdtBuf.size())));

    std::ifstream fm("C:\\Users\\spring\\Desktop\\spacewar_woa\\stock-rom\\vx\\firmware\\vpu20_1v.mdt", std::ios::binary);
    if (fm) {
        std::vector<uint8_t> refMdt((std::istreambuf_iterator<char>(fm)), std::istreambuf_iterator<char>());
        CHECK(refMdt.size() == mdtBuf.size());
        CHECK(memcmp(refMdt.data(), mdtBuf.data(), mdtBuf.size()) == 0);
    }

    // Verify 32-bit aligned segment copy places PH[19] at 0x004FF000 without overflow
    std::vector<uint8_t> carve(kVenusCarveoutSizeDef, 0xCC);
    CHECK(CopyVenusLoadSegments32(mbn.data(), parsed, kVenusCarveoutSizeDef, [&](uint32_t off, uint32_t val) {
        memcpy(carve.data() + off, &val, 4U);
    }));
    CHECK(memcmp(carve.data(), mbn.data() + 0x100000U, 0x12CU) == 0);
    CHECK(carve[0x00106000U] == 0U); // BSS zeroed
}

static void TestHfiQueuesAndPackets() {
    std::vector<uint8_t> shared(kSharedQSize, 0xAA);
    IfaceQueueMem q{};
    CHECK(InitIfaceQueues(shared.data(), 0x25800000U, kSharedQSize, q));
    CHECK(q.baseDa == 0x25800000U);
    CHECK(q.sfrDa == 0x25800000U + kAlignedQueueSize);
    CHECK(q.qhdr[kIfaceqCmdIdx]->rx_req == 1U);
    CHECK(q.qhdr[kIfaceqMsgIdx]->rx_req == 1U);
    CHECK(q.qhdr[kIfaceqDbgIdx]->rx_req == 0U); // Must be 0!

    // Push SYS_INIT + UBWC_CONFIG + PING and wrap-around test near end of ring
    SysInitPkt initPkt{};
    BuildSysInit(initPkt);
    bool ring = false;
    CHECK(WriteCmdQueue(q, &initPkt, true, ring, []() {}));
    CHECK(ring);
    CHECK(q.qhdr[kIfaceqCmdIdx]->write_idx == 3U);

    // Simulate wrap-around on MSGQ
    q.qhdr[kIfaceqMsgIdx]->read_idx  = kIfaceqQueueDwords - 2U;
    q.qhdr[kIfaceqMsgIdx]->write_idx = kIfaceqQueueDwords - 2U;
    // Write a 24-byte MsgSysInitDoneHdr + codec_supported property wrapped across end of ring
    uint32_t synth[7] = { 28U, kMsgSysInit, kErrNone, 1U, kPropParamCodecSupported, kCodecH264 | kCodecHevc | kCodecVp9, kCodecH264 | kCodecHevc };
    memcpy(q.qbuf[kIfaceqMsgIdx] + ((kIfaceqQueueDwords - 2U) << 2), &synth[0], 8U);
    memcpy(q.qbuf[kIfaceqMsgIdx], &synth[2], 20U);
    q.qhdr[kIfaceqMsgIdx]->write_idx = 5U;

    uint8_t rxBuf[128]{};
    uint32_t rxBytes = 0U;
    bool txReq = false;
    CHECK(ReadQueue(q, kIfaceqMsgIdx, rxBuf, sizeof(rxBuf), rxBytes, txReq, []() {}));
    CHECK(rxBytes == 28U);
    auto mq = q.qhdr[kIfaceqMsgIdx];
    mq->write_idx = 6U;
    uint32_t invalid = 0x100U;
    memcpy(q.qbuf[kIfaceqMsgIdx]+20,&invalid,4);
    uint32_t rejected = 0;
    CHECK(!ReadQueue(q,kIfaceqMsgIdx,rxBuf,sizeof(rxBuf),rejected,txReq,[](){}));
    invalid = 12U;
    memcpy(q.qbuf[kIfaceqMsgIdx]+20,&invalid,4);
    CHECK(!ReadQueue(q,kIfaceqMsgIdx,rxBuf,sizeof(rxBuf),rejected,txReq,[](){}));
    CHECK(mq->read_idx == 5U);
    mq->write_idx = 5U;
    CHECK(q.qhdr[kIfaceqMsgIdx]->read_idx == 5U);
    uint32_t err = 99U, dec = 0U, enc = 0U;
    CHECK(ParseSysInitDone(rxBuf, rxBytes, err, dec, enc));
    CHECK(err == kErrNone);
    CHECK(dec == (kCodecH264 | kCodecHevc | kCodecVp9));
    CHECK(enc == (kCodecH264 | kCodecHevc));

    // Image version parser
    uint8_t verMsg[64]{};
    auto* vh = reinterpret_cast<MsgSysPropertyInfoHdr*>(verMsg);
    vh->hdr.size = 36U;
    vh->hdr.pkt_type = kMsgSysPropertyInfo;
    vh->num_properties = 1U;
    vh->property = kPropSysImageVersion;
    memcpy(verMsg + sizeof(MsgSysPropertyInfoHdr), "VIDEO.VE.5.4-00060", 18U);
    char outVer[64]{};
    CHECK(ParseSysImageVersion(verMsg, 36U, outVer, sizeof(outVer)));
    CHECK(strcmp(outVer, "VIDEO.VE.5.4-00060") == 0);
}

static void TestDecodeHelpersAndParsers() {
    // 1920x1080 linear NV12 geometry: yStride=1920 (128-aligned), yScanlines=1088 (32-aligned), uvScanlines=544
    const Nv12Geometry g1080 = CalcNv12Linear(1920U, 1080U);
    CHECK(g1080.yStride == 1920U);
    CHECK(g1080.yScanlines == 1088U);
    CHECK(g1080.uvScanlines == 544U);
    CHECK(g1080.totalBytes == AlignUp(1920U * 1088U + 1920U * 544U, 4096U));
    CHECK(CalcNv12UbwcSize(1920U, 1080U) > g1080.totalBytes);

    // 1280x720 linear NV12
    const Nv12Geometry g720 = CalcNv12Linear(1280U, 720U);
    CHECK(g720.yStride == 1280U && g720.yScanlines == 736U && g720.uvScanlines == 368U);

    // Session packet builders
    SessionInitPkt si{};
    BuildSessionInit(si, 42U, kSessionTypeDec, kCodecHevc);
    CHECK(si.shdr.hdr.size == 20U && si.shdr.session_id == 42U && si.session_domain == 2U && si.session_codec == kCodecHevc);

    SessionSetPlaneConstraintsPkt pc{};
    BuildSessionSetNv12ConstraintsV6(pc, 42U, kBufOutput2);
    CHECK(pc.property == kPropParamPlaneConstraints && pc.num_planes == 2U);
    CHECK(pc.plane[0].stride_multiples == 128U && pc.plane[0].min_plane_buffer_height_multiple == 32U);
    CHECK(pc.plane[1].min_plane_buffer_height_multiple == 16U);

    SessionFillBufferPkt ftb{};
    BuildSessionFtb(ftb, 42U, kBufOutput2, 0x26000000U, g1080.totalBytes, 3U);
    CHECK(ftb.stream_id == 1U && ftb.output_tag == 3U && ftb.packet_buffer == 0x26000000U);

    // Sequence-changed parser
    uint32_t evBuf[32]{};
    auto* eh = reinterpret_cast<MsgEventNotifyHdr*>(evBuf);
    eh->shdr.hdr.pkt_type = kMsgEventNotify;
    eh->shdr.session_id   = 42U;
    eh->event_id          = kEventSessionSeqChanged;
    eh->event_data1       = kEventSeqChangedInsufficient;
    eh->event_data2       = 2U;
    uint32_t* p = reinterpret_cast<uint32_t*>(reinterpret_cast<uint8_t*>(evBuf) + sizeof(MsgEventNotifyHdr));
    p[0] = kPropParamFrameSize; p[1] = kBufOutput; p[2] = 1920U; p[3] = 1080U;
    p[4] = kPropParamVdecDpbCounts; p[5] = 4U; p[6] = 6U; p[7] = 2U; p[8] = 3U; p[9] = 7U;
    eh->shdr.hdr.size = sizeof(MsgEventNotifyHdr) + 10U * 4U;
    ParsedSeqChange sc{};
    CHECK(ParseEventSeqChanged(reinterpret_cast<uint8_t*>(evBuf), eh->shdr.hdr.size, sc));
    CHECK(sc.insufficient && sc.width == 1920U && sc.height == 1080U && sc.minBufCount == 7U);
}

template<class T>
static void Wire(const T& pkt, std::initializer_list<uint32_t> expected) {
    CHECK(sizeof(T) == expected.size() * 4 && !memcmp(&pkt, expected.begin(), sizeof(T)));
}

static void TestV6Wire() {
    SysInitPkt init{}; BuildSysInit(init); Wire(init,{12,0x10001,1});
    SysPcPrepPkt pc{}; BuildSysPcPrep(pc); Wire(pc,{8,0x10002});
    SysPingPkt ping{}; BuildSysPing(ping,9); Wire(ping,{12,0x210002,9});
    SysGetPropertyPkt ver{}; BuildSysImageVersion(ver); Wire(ver,{16,0x10006,1,6});
    SysSetDebugConfigPkt dbg{}; BuildSysDebugConfig(dbg,7,2); Wire(dbg,{24,0x10005,1,1,7,2});
    BuildSysDebugConfig(dbg); Wire(dbg,{24,0x10005,1,1,7,1});
    BuildSysDebugConfig(dbg,kDebugLinuxMask); Wire(dbg,{24,0x10005,1,1,0x1c,1});
    bool sticky = false;
    CHECK(KeepFirmwareLine(sticky,"Host cmd",8) && !sticky);
    CHECK(KeepFirmwareLine(sticky,"VFW_E",5) && sticky);
    CHECK(!KeepFirmwareLine(sticky,"Host cmd",8) && sticky);
    CHECK(KeepFirmwareLine(sticky,"VFW_F",5) && sticky);
    MsgEventNotifyHdr failure{{{24,kMsgEventNotify},7},kEventSessionError,0x1008,0x201002};
    CHECK(IsDecodeError(failure,7) && !IsDecodeError(failure,8));
    failure.event_id=kEventSysError;
    CHECK(IsDecodeError(failure,8));
    failure.event_id=kEventSessionSeqChanged;
    CHECK(!IsDecodeError(failure,7));
    CHECK(IsFirmwareErrorLine("VFW_E bad setting", 5));
    CHECK(IsFirmwareErrorLine(" vfw_F", 6));
    CHECK(IsFirmwareErrorLine("FAIL err", 8));
    CHECK(IsFirmwareErrorLine("UnSupported", 5));
    CHECK(!IsFirmwareErrorLine("Host cmd", 8));
    CHECK(!IsFirmwareErrorLine("ERR", 2));
    CHECK(SupportsSufficientSeqChange("14:VIDEO.VPU.5.4-00051"));
    CHECK(SupportsSufficientSeqChange("14:video-firmware.5.5-1"));
    CHECK(SupportsSufficientSeqChange("VIDEO.VE.5.4-00060-x"));
    CHECK(!SupportsSufficientSeqChange("14:VIDEO.VE.5.4-00050"));
    CHECK(!SupportsSufficientSeqChange("14:VIDEO.VE.5.4-"));
    CHECK(!SupportsSufficientSeqChange(""));
    SysSetEnablePkt en{}; BuildSysPowerControl(en,1); Wire(en,{20,0x10005,1,5,1});
    SysSetUbwcConfigPkt ub{}; BuildSysUbwcConfigSc7280(ub);
    Wire(ub,{56,0x10005,1,8,0,0,7,8,32,14,0,0,0,0});
    SessionInitPkt si{}; BuildSessionInit(si,9,kSessionTypeDec,kCodecH264); Wire(si,{20,0x10007,9,2,2});
    const uint32_t commands[] = {kCmdSessionLoadResources,kCmdSessionStart,kCmdSessionStop,
                                 kCmdSessionContinue,kCmdSessionReleaseResources,kCmdSysSessionEnd};
    const uint32_t ids[] = {0x211001,0x211002,0x211003,0x21100d,0x21100c,0x10008};
    for (unsigned i=0;i<6;i++) {
        SessionSimpleCmdPkt cmd{}; BuildSessionSimple(cmd,9,commands[i]); Wire(cmd,{12,ids[i],9});
    }
    SessionFlushPkt fl{}; BuildSessionFlush(fl,9,kFlushAll); Wire(fl,{16,0x211008,9,0x1000004});
    SessionGetPropertyPkt get{}; BuildSessionGetProp(get,9,kPropConfigBufferRequirements);
    Wire(get,{20,0x211009,9,1,0x202001});
    SessionSetProp1U32Pkt a{}; BuildSessionSetProp1(a,9,kPropParamWorkMode,1); Wire(a,{24,0x11001,9,1,0x1015,1});
    BuildSessionSetProp1(a,9,kPropConfigVideoCoresUsage,1); Wire(a,{24,0x11001,9,1,0x2002,1});
    BuildSessionSetProp1(a,9,kPropParamWorkRoute,1); Wire(a,{24,0x11001,9,1,0x1017,1});
    BuildSessionSetProp1(a,9,kPropParamVdecEnableSuffSeqChg,1); Wire(a,{24,0x11001,9,1,0x100300b,1});
    CHECK(kPropParamVdecOutputOrder == 0x01203005U);
    CHECK(kOutputOrderDisplay == 0x01000001U && kOutputOrderDecode == 0x01000002U);
    BuildSessionSetOutputOrder(a,9,kOutputOrderDecode); Wire(a,{24,0x11001,9,1,0x01203005U,0x01000002U});
    BuildSessionSetOutputOrder(a,9,kOutputOrderDisplay); Wire(a,{24,0x11001,9,1,0x01203005U,0x01000001U});
    SessionSetProp2U32Pkt b{}; BuildSessionSetProp2(b,9,kPropParamBufferSizeActual,kBufOutput2,4096);
    Wire(b,{28,0x11001,9,1,0x20100c,3,4096});
    BuildSessionSetProp2(b,9,kPropParamVdecConcealColor,0x808010,0x08020010);
    Wire(b,{28,0x11001,9,1,0x1003002,0x808010,0x08020010});
    BuildSessionSetProp2(b,9,kPropParamUncompFmtSelect,kBufOutput2,kColorFmtNv12);
    Wire(b,{28,0x11001,9,1,0x1003,3,2});
    BuildSessionSetProp2(b,9,kPropParamUncompFmtSelect,kBufOutput,kColorFmtNv12Ubwc);
    Wire(b,{28,0x11001,9,1,0x1003,2,0x8002});
    SessionSetProp3U32Pkt c{}; BuildSessionSetBufCount4xx(c,9,kBufOutput,32,32);
    Wire(c,{32,0x11001,9,1,0x201001,2,32,32});
    SessionSetFrameSizePkt fs{}; BuildSessionSetFrameSize(fs,9,kBufInput,1280,720);
    Wire(fs,{32,0x11001,9,1,0x1001,1,1280,720});
    BuildSessionSetFrameSize(fs,9,kBufOutput2,1280,AlignUp(720,32));
    Wire(fs,{32,0x11001,9,1,0x1001,3,1280,736});
    SessionSetMultiStreamPkt ms{}; BuildSessionSetMultiStream(ms,9,kBufOutput2,1);
    Wire(ms,{28,0x11001,9,1,0x1003001,3,1});
    SessionSetPlaneConstraintsPkt planes{}; BuildSessionSetNv12ConstraintsV6(planes,9);
    Wire(planes,{60,0x11001,9,1,0x201002,3,2,128,8192,32,256,128,8192,16,256});
    SessionSetInternalBufferPkt set{}; BuildSessionSetInternalBuf(set,9,kBufInternalScratch,5000,0x26000000);
    Wire(set,{36,0x11002,9,6,5000,0,5000,1,0x26000000});
    SessionReleaseInternalBufferPkt rel{}; BuildSessionReleaseInternalBuf(rel,9,kBufInternalScratch1,5000,0x26000000);
    Wire(rel,{36,0x21100b,9,7,5000,0,1,1,0x26000000});
    SessionEmptyBufferCompressedPkt etb{}; BuildSessionEtbDecoder(etb,9,0x26000000,4096,55,0x100000002ULL,16,77);
    Wire(etb,{60,0x211004,9,1,2,16,0,0,0,4096,55,77,0x26000000,0,0});
    SessionFillBufferPkt ftb{}; BuildSessionFtb(ftb,9,kBufOutput2,0x26000000,4096,77);
    Wire(ftb,{44,0x211005,9,1,0,4096,0,77,0x26000000,0,0});
    Wire(MsgSysInitDoneHdr{{16,kMsgSysInit},2,3},{16,0x20001,2,3});
    Wire(MsgSysPcPrepDonePkt{{12,kMsgSysPcPrep},1},{12,0x20002,1});
    Wire(MsgSysPingAckPkt{{12,kMsgSysPingAck},1},{12,0x220002,1});
    Wire(MsgSysPropertyInfoHdr{{16,kMsgSysPropertyInfo},1,6},{16,0x2000a,1,6});
    Wire(MsgSysDebugHdr{{24,kMsgSysDebug},1,2,3,4},{24,0x20004,1,2,3,4});
    Wire(MsgSessionInitDoneHdr{{{20,kMsgSysSessionInit},9},0,1},{20,0x20006,9,0,1});
    Wire(MsgSessionReleaseBuffersDoneHdr{{{20,kMsgSessionReleaseBuffers},9},0,1},{20,0x22100c,9,0,1});
    Wire(MsgSessionSimpleDonePkt{{{16,kMsgSessionStart},9},1},{16,0x221002,9,1});
    Wire(MsgSessionFlushDonePkt{{{20,kMsgSessionFlush},9},1,2},{20,0x221006,9,1,2});
    Wire(MsgSessionPropertyInfoHdr{{{20,kMsgSessionPropertyInfo},9},1,2},{20,0x221009,9,1,2});
    Wire(MsgEventNotifyHdr{{{24,kMsgEventNotify},9},kEventReleaseBufferRef,1,2},{24,0x21001,9,0x1000006,1,2});
    Wire(EventReleaseBufferRefData{1,2,3},{1,2,3});
    Wire(BufferRequirements{1,2,3,4,5,6,7,8},{1,2,3,4,5,6,7,8});
    MsgSessionEbdPkt e{}; e.shdr={ {36,kMsgSessionEmptyBuffer},9 }; e.input_tag=7; e.packet_buffer=8;
    Wire(e,{36,0x221007,9,0,0,0,7,8,0});
    MsgSessionFbdUncompressedPkt f{}; f.shdr={ {100,kMsgSessionFillBuffer},9 }; f.stream_id=1;
    f.flags=kBufFlagReadOnly; f.alloc_len=8; f.filled_len=7; f.offset=6; f.output_tag=5; f.packet_buffer=4;
    Wire(f,{100,0x221008,9,1,0,0,0,0,512,0,0,0,8,7,6,0,0,0,0,0,0,5,0,4,0});
}

static void TestV6Golden() {
    // Compiled hfi_plat_bufs_v6.c, progressive split mode, one VPP pipe, VB2_MAX_FRAME=32.
    const uint32_t rows[][5] = {
        {kCodecH264,18,278528,18661888,39113984}, {kCodecHevc,18,250112,33061376,71409152},
        {kCodecVp9,11,9068288,217088,324608}, {kCodecVp8,6,23040,264448,441856}
    };
    for (const auto& row : rows) for (unsigned i=0;i<2;i++) {
        ParsedBufReqs p{}; CalcVenusV6DecBufReqs(row[0],i?1920:1280,i?1080:720,0,true,1,p);
        CHECK(p.count==5 && p.items[0].count_min==row[1] && p.items[1].count_min==row[1]);
        CHECK(p.items[0].size==(i?3248128U:1507328U) && p.items[1].size==(i?3133440U:1413120U));
        CHECK(p.items[2].type==6 && p.items[2].size==(i?12533760U:5652480U));
        CHECK(p.items[3].type==7 && p.items[3].size==row[3+i]);
        CHECK(p.items[4].type==5 && p.items[4].size==row[2]);
    }
    CHECK(kPllAlphaValOff==0x40 && kPllOpmodeOff==0x38 && kPllCalLValOff==8 && kPllUserCtlOff==12);
    CHECK(kVideoPll0CalL==0x44 && kVenusOpps[0].pllAlpha==0xd555 && kVenusOpps[0].rcgHidDiv==5);
    for (unsigned i=0;i<=5;i++) { CHECK(OppAllowed(i,false)==(i<2)); CHECK(OppAllowed(i,true)==(i<5)); }
    CHECK(ValidCb10Range(kVenusIovaBase,0x8000000) && !ValidCb10Range(kVenusIovaBase+1,4096));
    CHECK(!ValidCb10Range(0xdffff000ULL,8192) && !ValidCb10Range(UINT64_MAX,4096));
}

static void TestDecodeState() {
    using namespace epi::venus::drv;
    DecodeSession d{}; d.dpbCount=1; d.dpbHeldRef[0]=true; d.dpbMaps[0].Iova=4096;
    CHECK(!ReleaseReference(d,{8192,0,32}) && d.dpbHeldRef[0]);
    CHECK(ReleaseReference(d,{4096,0,32}) && !ReleaseReference(d,{4096,0,32}));
    d.opbCount=1; d.opbMaps[0].Iova=8192; d.opbHeldRef[0]=true; d.opbReady[0]=true;
    CHECK(!ReleaseReference(d,{8192,0,0}) && !d.opbHeldRef[0]);
    d.opbHeldRef[0]=true; d.opbReady[0]=false;
    CHECK(ReleaseReference(d,{8192,0,0}));
    CHECK(DecoderWorkMode(kCodecH264,1280,720,false)==1 && DecoderWorkMode(kCodecHevc,1920,1080,false)==2);
    CHECK(DecoderWorkMode(kCodecH264,1920,1080,true)==1 && DecoderWorkMode(kCodecMpeg2,1920,1080,false)==1);
    ReadyFrameMeta m{};
    for (unsigned i=0;i<kReadyFifoCap;i++) { m.opbSlot=i; CHECK(PushReadyFrame(d,m)); }
    CHECK(!PushReadyFrame(d,m)); d.eosReached=true; d.dpbHeldRef[0]=true;
    CHECK(!ReleaseReference(d,{4096,0,32}) && !d.dpbHeldRef[0]);
    for (unsigned i=0;i<kReadyFifoCap;i++) {
        CHECK(!DrainComplete(d) && PopReadyFrame(d,m) && m.opbSlot==i);
    }
    CHECK(DrainComplete(d) && !PopReadyFrame(d,m));
    auto g=CalcNv12Linear(2,2); std::vector<uint8_t> src(g.totalBytes+1);
    src[1]=1; src[129]=2; src[1+g.yPlaneBytes]=3; uint8_t dst[6]{};
    CHECK(PackLinearNv12(src.data(),g.totalBytes+1,1,g,true,dst,6)==6);
    CHECK(dst[0]==1 && dst[2]==2 && dst[4]==3);
    CHECK(!PackLinearNv12(src.data(),g.totalBytes,1,g,true,dst,5));
    CHECK(!PackLinearNv12(src.data(),g.yPlaneBytes,0,g,true,dst,6));
    uint32_t event[]={56,0x21001,9,0x1000003,0x1000002,1,0x700000e,28,1,2,4,6,1280,720};
    ParsedSeqChange sc{}; auto bytes=reinterpret_cast<uint8_t*>(event);
    CHECK(ParseEventSeqChanged(bytes,56,sc) && sc.cropX==4 && sc.cropY==6 && sc.cropW==1280 && sc.cropH==720);
    for (uint32_t n=0;n<56;n++) { event[0]=n; CHECK(!ParseEventSeqChanged(bytes,n,sc)); }
}

static void TestBufferInformation() {
    using namespace epi::venus::drv;
    DecodeSession s{};
    for (uint32_t code : {0x01001001U,0x01001002U,0x01001003U,0x01001004U,0x01001005U,0x01001fffU}) {
        s.ebdReceived=false;
        CHECK(CompleteBuffer(s,code,true) && s.ebdReceived && !s.sessionError);
        CHECK(CompleteBuffer(s,code,false) && s.lastInfo==code && s.lastError==0);
    }
    CHECK(s.infoCount==12 && CompleteBuffer(s,0,true) && !s.sessionError);
    CHECK(RecycleEmptyOutput(0,0,false) && s.readyCount==0);
    CHECK(!RecycleEmptyOutput(0,kBufFlagEos,false));
    CHECK(!RecycleEmptyOutput(0,kBufFlagReadOnly,false));
    CHECK(!RecycleEmptyOutput(1,0,false));
    CHECK(!RecycleEmptyOutput(0,0,true));
    CHECK(!CompleteBuffer(s,0x1008,false) && s.sessionError && s.lastError==0x1008);
    DecodeSession other{};
    CHECK(!CompleteBuffer(other,0x01002000,true) && other.sessionError);
}

static void TestAbi5AndSocProfile() {
    CHECK(EPIVENUS_ABI_VERSION == 5U);
    CHECK((IOCTL_EPIVENUS_DEC_DEQUEUE & 3U) == METHOD_OUT_DIRECT);
    CHECK((IOCTL_EPIVENUS_DEC_SUBMIT & 3U) == METHOD_BUFFERED);
    CHECK((IOCTL_EPIVENUS_GET_INFO & 3U) == METHOD_BUFFERED);
    CHECK((IOCTL_EPIVENUS_DEC_OPEN & 3U) == METHOD_BUFFERED);
    CHECK(sizeof(EPIVENUS_INFO_OUT) == 72U);
    CHECK(sizeof(EPIVENUS_DEC_OPEN_OUT) == 72U);
    CHECK(sizeof(EPIVENUS_DEC_SUBMIT_IN) == 32U && offsetof(EPIVENUS_DEC_SUBMIT_IN, userTag) == 24U);
    CHECK(sizeof(EPIVENUS_DEC_DEQUEUE_OUT) == 80U && offsetof(EPIVENUS_DEC_DEQUEUE_OUT, userTag) == 72U);
    CHECK((EPIVENUS_OPEN_FLAG_DECODE_ORDER & EPIVENUS_OPEN_FLAG_UNCACHED_OPB) == 0U);
    CHECK((EPIVENUS_OPEN_FLAG_DECODE_ORDER & (EPIVENUS_FORCE_OPP | EPIVENUS_LINUX_DEBUG | 3U)) == 0U);
    CHECK((EPIVENUS_OPEN_FLAG_UNCACHED_OPB & (EPIVENUS_FORCE_OPP | EPIVENUS_LINUX_DEBUG | 3U)) == 0U);
    CHECK(GUID_DEVINTERFACE_EPIVENUS.Data1 == 0x7A4E9C21U);

    // Multi-SoC profile sanity & unified firmware paths
    CHECK(kActiveSocProfile.defaultFwPath != nullptr);
    CHECK(wcscmp(kActiveSocProfile.defaultFwPath,
                 L"\\SystemRoot\\System32\\drivers\\Firmware\\EpiVenus\\vpu20_1v.mbn") == 0);
    CHECK(kActiveSocProfile.legacyFwPath != nullptr);
    CHECK(wcscmp(kActiveSocProfile.legacyFwPath,
                 L"\\??\\C:\\ProgramData\\spacewar-venus\\vpu20_1v.mbn") == 0);
    CHECK(wcscmp(kActiveSocProfile.defaultFwPath, kActiveSocProfile.legacyFwPath) != 0);
    CHECK(wcslen(kActiveSocProfile.defaultFwPath) < RTL_NUMBER_OF(EPIVENUS_PROBE_IN::fwPath));
    CHECK(wcslen(kActiveSocProfile.legacyFwPath) < RTL_NUMBER_OF(EPIVENUS_PROBE_IN::fwPath));
    CHECK(kActiveSocProfile.pasId == kVenusPasId);
    CHECK(kActiveSocProfile.smmuClientId == 0x04U && kActiveSocProfile.smmuCbIndex == 0x0AU);
    CHECK(kActiveSocProfile.gccBasePa == kGccBasePa && kActiveSocProfile.venusBasePa == kVenusBasePa);
    CHECK(kActiveSocProfile.fwCarveoutDefault == 0x8A700000ULL && kActiveSocProfile.fwCarveoutSizeDef == 0x00500000U);
    CHECK(kActiveSocProfile.maxWidth == 4096U && kActiveSocProfile.maxHeight == 2176U);
    CHECK(kActiveSocProfile.decCodecMask == (EPIVENUS_CODEC_H264 | EPIVENUS_CODEC_MPEG2 | EPIVENUS_CODEC_VP8 | EPIVENUS_CODEC_HEVC | EPIVENUS_CODEC_VP9));
    CHECK(kActiveSocProfile.oppCount == 5U && kActiveSocProfile.opps[0].pllL == 0x14U);

    // UserTag round-trip (duplicate timestamps, out-of-order B-frames, wrap-around, fallback)
    using namespace epi::venus::drv;
    DecodeSession s{};
    ResetInputTags(s);
    const uint64_t t0 = RecordSubmitTag(s, 1000ULL, 0x1111222233334444ULL);
    const uint64_t t1 = RecordSubmitTag(s, 1000ULL, 0xAAAABBBBCCCCDDDDULL);
    const uint64_t t2 = RecordSubmitTag(s, 0ULL, 0xFFFFFFFF00000001ULL);
    uint64_t ts = 0ULL, tag = 0ULL;
    ResolveFrameTag(s, t2, ts, tag);
    CHECK(ts == 0ULL && tag == 0xFFFFFFFF00000001ULL);
    ResolveFrameTag(s, t0, ts, tag);
    CHECK(ts == 1000ULL && tag == 0x1111222233334444ULL);
    ResolveFrameTag(s, t1, ts, tag);
    CHECK(ts == 1000ULL && tag == 0xAAAABBBBCCCCDDDDULL);
    // Missing/evicted fallback
    ResolveFrameTag(s, t0, ts, tag);
    CHECK(ts == t0 && tag == 0ULL);
    // Wrap past kMaxTagEntries
    uint64_t lastTok = 0ULL;
    for (uint32_t i = 0; i < kMaxTagEntries + 5U; ++i) {
        lastTok = RecordSubmitTag(s, 5000ULL + i, 9000ULL + i);
    }
    ResolveFrameTag(s, lastTok, ts, tag);
    CHECK(ts == 5000ULL + kMaxTagEntries + 4U && tag == 9000ULL + kMaxTagEntries + 4U);

    // PackLinearNv12 contiguous fast-path (width aligned to 128)
    const auto g128 = CalcNv12Linear(128U, 96U);
    CHECK(g128.yStride == 128U && g128.uvStride == 128U);
    std::vector<uint8_t> src(g128.totalBytes, 0xEE);
    for (uint32_t r = 0; r < 96U; ++r) memset(src.data() + r * 128U, static_cast<int>(r & 0xFF), 128U);
    for (uint32_t r = 0; r < 48U; ++r) memset(src.data() + g128.yPlaneBytes + r * 128U, static_cast<int>((r + 100U) & 0xFF), 128U);
    std::vector<uint8_t> dst(128U * 96U * 3U / 2U, 0);
    CHECK(PackLinearNv12(src.data(), static_cast<uint32_t>(src.size()), 0U, g128, true,
                         dst.data(), static_cast<uint32_t>(dst.size())) == dst.size());
    CHECK(dst[0] == 0 && dst[95U * 128U] == 95 && dst[128U * 96U] == 100 && dst[128U * 96U + 47U * 128U] == 147);
}

static void TestMediaCore() {
    using namespace epi::mft;
    Converter c;
    Bytes out;
    const Bytes avcc{1,100,0,31,0xff,0xe1,0,2,0x67,1,1,0,2,0x68,2};
    const Bytes headers{0,0,0,1,0x67,1,0,0,0,1,0x68,2};
    const Bytes idr{0,0,0,1,0x65,0x80};
    const Bytes p{0,0,1,0x41,0x80};
    CHECK(c.configure(Codec::H264,{}));
    CHECK(c.convert(p,false,out) && out==p);
    CHECK(c.configure(Codec::H264,avcc) && c.length==4 && c.header==headers);
    CHECK(c.convert(p,false,out) && out==p && c.pending);
    Bytes joined=headers; joined.insert(joined.end(),idr.begin(),idr.end());
    CHECK(c.convert({0,0,0,2,0x65,0x80},false,out) && out==joined && !c.pending);
    CHECK(c.convert({0,0,0,2,0x65,0x80},false,out) && out==idr);
    CHECK(c.configure(Codec::H264,headers) && c.convert(joined,true,out) && out==joined);
    CHECK(c.configure(Codec::H264,headers) && c.convert(idr,false,out) && out==joined);
    Bytes two=avcc; two[4]=0xfd;
    CHECK(c.configure(Codec::H264,two) && c.length==2);
    CHECK(c.convert({0,2,0x65,0x80,0,2,0x41,0x40},false,out) && out.size()==joined.size()+6);
    CHECK(!c.convert({0,9,0x65,0x80},false,out));
    CHECK(!c.convert({0,0},false,out));
    CHECK(!c.convert({},false,out));
    CHECK(!c.convert(Bytes(maxAU+1,1),false,out));
    for (size_t i=1;i<avcc.size();++i) CHECK(!c.configure(Codec::H264,Bytes(avcc.begin(),avcc.begin()+i)));
    Bytes hvcc(23,0); hvcc[0]=1; hvcc[21]=3; hvcc[22]=3;
    for (uint8_t t=32;t<=34;t++) hvcc.insert(hvcc.end(),{t,0,1,0,2,uint8_t(t<<1),1});
    CHECK(c.configure(Codec::HEVC,hvcc) && c.header.size()==18);
    CHECK(c.convert({0,0,0,3,0x26,1,0x80},false,out) && out.size()==25 && out[4]==0x40 && out[22]==0x26);
    CHECK(c.convert({0,0,0,3,0x26,1,0x80},false,out) && out.size()==7);
    for (size_t i=1;i<hvcc.size();++i) CHECK(!c.configure(Codec::HEVC,Bytes(hvcc.begin(),hvcc.begin()+i)));
    const Bytes super{0x82,0x41,0x86,0x44,0xc1,2,2,0xc1};
    CHECK(c.configure(Codec::VP9,{1}) && c.convert(super,false,out) && out==super);
    Bytes ivf(44,0); memcpy(ivf.data(),"DKIF",4); ivf[6]=32; memcpy(ivf.data()+8,"VP90",4);
    ivf[16]=25; ivf[20]=1; ivf[32]=8; ivf[36]=3;
    ivf.insert(ivf.end(),super.begin(),super.end());
    auto frames=epi::video::SplitIvf(ivf);
    CHECK(frames.size()==1 && frames[0].offset==44 && frames[0].length==8 && frames[0].ptsUs==120000);
    ivf.pop_back(); CHECK(epi::video::SplitIvf(ivf).empty());
    CHECK(epi::video::SplitAnnexB(joined,false).size()==1);
    Geometry g{1280,736,0,8,1280,720};
    CHECK(g.valid() && g.bytes()==1413120);
    g.y=18; CHECK(!g.valid() && !g.bytes());
    g.y=0; g.w=1279; CHECK(!g.valid());
    g.w=0xffffffffU; CHECK(!g.valid());
    Tracker ts;
    const auto first=ts.add({-100,111}),second=ts.add({222,333});
    CHECK(ts.take(second,{}).duration==333);
    CHECK(ts.take(first,{}).pts==-100);
    CHECK(ts.take(first,{999,20}).pts==999);
    for (int i=0;i<200;++i) ts.add({i,1});
    CHECK(ts.entries.size()==128);
    Flow f;
    f.need(); CHECK(f.events.empty() && !f.accept());
    f.running=true; f.need(); f.need();
    CHECK(f.events.size()==1 && f.events.front()==Signal::Need && f.inputCredits==1);
    // Pipelining allows up to maxInFlight concurrent inputs while keeping at most 1 queued Need event
    f.maxInFlight=3; f.maxOutputs=2;
    CHECK(f.accept() && f.inFlightInputs==1 && f.inputCredits==1);
    CHECK(f.accept() && f.inFlightInputs==2 && f.inputCredits==1);
    CHECK(f.accept() && f.inFlightInputs==3 && f.inputCredits==0);
    CHECK(!f.accept());
    // Completing an input frees a credit
    f.inputDone(); CHECK(f.inFlightInputs==2 && f.inputCredits==1);
    // Output backpressure pauses input requests once queuedOutputs == maxOutputs
    f.publish(); CHECK(f.queuedOutputs==1 && f.events.back()==Signal::Have);
    f.publish(); CHECK(f.queuedOutputs==2);
    CHECK(f.accept() && f.inFlightInputs==3 && f.inputCredits==0);
    f.inputDone(); CHECK(f.inFlightInputs==2 && f.inputCredits==0); // blocked by maxOutputs
    // Dynamic format change blocks new Need events until renegotiated
    f.beginChange(); CHECK(f.change && f.events.back()==Signal::Change);
    f.outputTaken(); CHECK(f.queuedOutputs==1 && f.inputCredits==0);
    f.renegotiated(); CHECK(!f.change && f.events.back()==Signal::Need && f.inputCredits==1);
    f.end(); CHECK(!f.accept() && !f.hasCredit());
    f.drain(); f.need(); CHECK(f.draining && !f.hasCredit());
    f.outputTaken(); f.complete();
    CHECK(!f.draining && !f.hasOutput() && f.events.back()==Signal::Drained);
    f.reset(); CHECK(f.events.empty() && !f.hasCredit() && !f.hasOutput() && !f.running);

    // Padded NV12 stride packing & Geometry::bytesForStride
    Geometry gp{4,4,0,0,4,4};
    CHECK(gp.bytes()==24U && gp.bytesForStride(4U)==24U && gp.bytesForStride(8U)==48U);
    CHECK(gp.bytesForStride(2U)==0U && gp.bytesForStride(9000U)==0U);
    const uint8_t tight[24]={
        0,1,2,3, 4,5,6,7, 8,9,10,11, 12,13,14,15,
        16,17,18,19, 20,21,22,23
    };
    uint8_t padded[48]{};
    CHECK(CopyNv12Strided(tight,4,4,padded,8,sizeof(padded)));
    CHECK(padded[0]==0 && padded[3]==3 && padded[8]==4 && padded[24]==12 && padded[32]==16 && padded[40]==20 && padded[43]==23);
    CHECK(!CopyNv12Strided(tight,4,4,padded,8,47));
    CHECK(!CopyNv12Strided(tight,4,4,padded,3,sizeof(padded)));
    uint8_t same[24]{};
    CHECK(CopyNv12Strided(tight,4,4,same,4,sizeof(same)) && memcmp(same,tight,24)==0);

    // MF_MT_USER_DATA fallback selection
    const Bytes seq{1,2,3}, ud{4,5};
    CHECK(SelectExtradataBlob(seq,ud)==seq);
    CHECK(SelectExtradataBlob({},ud)==ud);
    CHECK(SelectExtradataBlob({},{}).empty());
}

static void TestEncArpAndFirstFrame() {
    using namespace epi::venus::drv;
    CHECK(sizeof(EPIVENUS_DIAG_OUT) == 720U);
    CHECK(sizeof(EPIVENUS_ENC_SUBMIT_IN) == 32U && offsetof(EPIVENUS_ENC_SUBMIT_IN, dataBytes) == 16U);
    CHECK(kCpNpVcmFlag == 0x40U && kVenusCpNonPixStart + kVenusCpNonPixSize == kVenusIovaBase);
    constexpr uint32_t reserved = 0x34000U;
    CHECK(ValidCpNpRange(0x01000000U, reserved) && !ValidCb10Range(0x01000000U, reserved));
    CHECK(ValidCpNpRange(kVenusIovaBase - reserved, reserved));
    CHECK(!ValidCpNpRange(kVenusIovaBase - reserved + 4096U, reserved));
    CHECK(!ValidCpNpRange(kVenusIovaBase, reserved) && !ValidCpNpRange(UINT64_MAX, reserved));
    CHECK(!ValidCpNpRange(0x00FFF000U, reserved) && !ValidCpNpRange(0x01000001U, reserved));
    CHECK(!ValidCpNpRange(0x01000000U, 0U) && !ValidCpNpRange(0x01000000U, 1U));

    ArpAssignment d{};
    VenusSmcCall smc{};
    for (bool reclaim : {false, true}) {
        CHECK(BuildArpAssignment(0x90000000U, reserved, 0xA0000000U, reclaim, d, smc));
        CHECK(d.address == 0x90000000U && d.bytes == reserved);
        CHECK(d.source == (reclaim ? 11U : 3U) && d.destination == (reclaim ? 3U : 11U));
        CHECK(d.permissions == (reclaim ? 7U : 6U) && !d.context && !d.contextSize && !d.reserved);
        CHECK(smc.smc_id == 0x02000C16U && smc.param_id == 0x1117U);
        CHECK(smc.args[0] == 0xA0000000U && smc.args[1] == 16U);
        CHECK(smc.args[2] == 0xA0000040U && smc.args[3] == 4U);
        CHECK(smc.args[4] == 0xA0000080U && smc.args[5] == 24U && !smc.args[6]);
        CHECK(ArpTransitionAllowed(!reclaim, reclaim, reclaim));
        CHECK(!ArpTransitionAllowed(reclaim, reclaim, reclaim));
        CHECK(!ArpTransitionAllowed(!reclaim, !reclaim, reclaim));
    }
    CHECK(!BuildArpAssignment(0xFFFFF000U, reserved, 0x1000U, false, d, smc));
    CHECK(!BuildArpAssignment(0x1000U, reserved, 0x2000U, false, d, smc));
    CHECK(!BuildArpAssignment(0x1001U, reserved, 0x80000U, false, d, smc));
    CHECK(!BuildArpAssignment(0x1000U, reserved, 0x100000000ULL, false, d, smc));
    CHECK(!smc.smc_id && !d.address);
    CHECK(!CanReleaseSessionMappings(true, false));
    CHECK(CanReleaseSessionMappings(false, false) && CanReleaseSessionMappings(true, true));

    SessionSetInternalBufferPkt arp{};
    BuildSessionSetInternalBuf(arp, 17, kBufInternalPersist, kIris2EncPersistSize, 0x01000000);
    Wire(arp, {36,0x11002,17,4,204800,0,204800,1,0x01000000});
    SessionSetProp1U32Pkt route{};
    BuildSessionSetProp1(route, 17, kPropParamWorkRoute, kActiveSocProfile.numVppPipes);
    Wire(route, {24,0x11001,17,1,0x1017,1});
    SessionFillBufferPkt ftb{};
    BuildSessionFtb(ftb, 17, kBufOutput, 0x27000000, 1769472, 0);
    Wire(ftb, {44,0x211005,17,0,0,1769472,0,0,0x27000000,0,0});
    std::vector<uint8_t> src(1382401, 0x33), dst(1425408, 0xAA);
    src[921601] = 0x44;
    CHECK(!PackTightNv12ToAligned(src.data()+1, 1382400, 1280, 720, dst.data(), 1413119));
    CHECK(dst[0] == 0xAA);
    CHECK(PackTightNv12ToAligned(src.data()+1, 1382400, 1280, 720, dst.data(), 1425408) == 1413120);
    CHECK(dst[942079] == 0x33 && dst[942080] == 0x44 && dst[1413119] == 0x33 && dst[1413120] == 0xAA);
    SessionEmptyBufferUncompressedPkt etb{};
    BuildSessionEtbEncoder(etb, 17, 0x26000000, 1425408, 1413120, 1, 0, 1);
    Wire(etb, {64,0x211004,17,0,0,1,0,0,0,1425408,1413120,0,1,0x26000000,0,0});

    EncodeSession e{};
    CHECK(!EncHasQueuedBuffers(e) && RecycleEncOutput(e, 0));
    e.outputQueued[3] = true;
    CHECK(EncHasQueuedBuffers(e) && !RecycleEncOutput(e, kBufFlagEos));
    e.closing = true;
    CHECK(!RecycleEncOutput(e, 0));
    e.outputQueued[3] = false;
    e.inputQueued[1] = true;
    CHECK(EncHasQueuedBuffers(e));
    e.closing = false;
    e.inputCount = 2;
    e.lastInputTag = 9;
    e.inputMaps[1].Iova = 0x26000000;
    MsgSessionEbdPkt ebd{};
    ebd.packet_buffer = e.inputMaps[1].Iova;
    ebd.input_tag = 8;
    HandleEncEbd(e, ebd);
    CHECK(e.inputQueued[1] && !e.ebdReceived);
    ebd.input_tag = 9;
    ebd.packet_buffer += 4096;
    HandleEncEbd(e, ebd);
    CHECK(e.inputQueued[1] && !e.ebdReceived);
    ebd.packet_buffer = e.inputMaps[1].Iova;
    HandleEncEbd(e, ebd);
    CHECK(!EncHasQueuedBuffers(e) && e.ebdReceived);
    SessionFlushPkt flush{};
    BuildSessionFlush(flush, 17, kFlushAll);
    Wire(flush, {16,0x211008,17,0x1000004});
}

static void TestStage3MultiSessionAndEncode() {
    using namespace epi::venus::drv;

    // 1. ABI v5 backward compatibility + Stage 3A/3B additive IOCTLs (static_asserts + runtime checks)
    static_assert(EPIVENUS_ABI_VERSION == 5U, "ABI v5 must remain unchanged");
    static_assert(sizeof(EPIVENUS_INFO_OUT) == 72U, "EPIVENUS_INFO_OUT size must stay 72 B");
    static_assert(sizeof(EPIVENUS_DEC_OPEN_OUT) == 72U, "EPIVENUS_DEC_OPEN_OUT size");
    static_assert(sizeof(EPIVENUS_DEC_SUBMIT_IN) == 32U, "EPIVENUS_DEC_SUBMIT_IN size");
    static_assert(sizeof(EPIVENUS_DEC_DEQUEUE_OUT) == 80U, "EPIVENUS_DEC_DEQUEUE_OUT size");
    static_assert(sizeof(EPIVENUS_ENC_OPEN_IN) == 40U, "EPIVENUS_ENC_OPEN_IN size");
    static_assert(sizeof(EPIVENUS_ENC_OPEN_OUT) == 56U, "EPIVENUS_ENC_OPEN_OUT size");
    static_assert(sizeof(EPIVENUS_ENC_SUBMIT_IN) == 32U, "EPIVENUS_ENC_SUBMIT_IN size");
    static_assert(sizeof(EPIVENUS_ENC_DEQUEUE_IN) == 8U, "EPIVENUS_ENC_DEQUEUE_IN size");
    static_assert(sizeof(EPIVENUS_ENC_DEQUEUE_OUT) == 48U, "EPIVENUS_ENC_DEQUEUE_OUT size");

    CHECK((IOCTL_EPIVENUS_ENC_OPEN & 3U) == METHOD_BUFFERED);
    CHECK((IOCTL_EPIVENUS_ENC_SUBMIT & 3U) == METHOD_IN_DIRECT);
    CHECK((IOCTL_EPIVENUS_ENC_DEQUEUE & 3U) == METHOD_OUT_DIRECT);
    CHECK((IOCTL_EPIVENUS_ENC_CLOSE & 3U) == METHOD_BUFFERED);
    CHECK(((IOCTL_EPIVENUS_ENC_OPEN >> 2) & 0xFFFU) == 0x820U);
    CHECK(((IOCTL_EPIVENUS_ENC_SUBMIT >> 2) & 0xFFFU) == 0x821U);
    CHECK(((IOCTL_EPIVENUS_ENC_DEQUEUE >> 2) & 0xFFFU) == 0x822U);
    CHECK(((IOCTL_EPIVENUS_ENC_CLOSE >> 2) & 0xFFFU) == 0x823U);
    CHECK((EPIVENUS_CAP_MULTI_SESSION & EPIVENUS_CAP_ENCODE) == 0U);
    CHECK((EPIVENUS_CAP_MULTI_SESSION & 0x0FU) == 0U);
    CHECK((EPIVENUS_CAP_ENCODE & 0x0FU) == 0U);
    CHECK(EPIVENUS_STEP_DEC_STOP == 38U && EPIVENUS_STEP_ENC_INIT == 39U && EPIVENUS_STEP_ENC_STOP == 46U);
    CHECK(EPIVENUS_ABI_VERSION == 5U);
    CHECK(EPIVENUS_ENC_FLAG_WORK_MODE_1 == 0x00000004U);
    CHECK(EPIVENUS_ENC_FLAG_NO_REQ_SYNC == 0x00000008U);
    CHECK(EPIVENUS_ENC_STOP_SHIFT == 4U && EPIVENUS_ENC_STOP_MASK == 0x00000070U);
    const uint32_t encKnownBits = EPIVENUS_ENC_FLAG_CBR | EPIVENUS_ENC_FLAG_NO_INLINE_HDR |
                                  EPIVENUS_ENC_FLAG_WORK_MODE_1 | EPIVENUS_ENC_FLAG_NO_REQ_SYNC |
                                  EPIVENUS_ENC_STOP_MASK | EPIVENUS_FORCE_OPP | EPIVENUS_LINUX_DEBUG;
    CHECK((EPIVENUS_ENC_FLAG_CBR & EPIVENUS_ENC_FLAG_NO_INLINE_HDR) == 0U);
    CHECK(((EPIVENUS_ENC_FLAG_CBR | EPIVENUS_ENC_FLAG_NO_INLINE_HDR) & EPIVENUS_ENC_FLAG_WORK_MODE_1) == 0U);
    CHECK(((EPIVENUS_ENC_FLAG_CBR | EPIVENUS_ENC_FLAG_NO_INLINE_HDR | EPIVENUS_ENC_FLAG_WORK_MODE_1) & EPIVENUS_ENC_FLAG_NO_REQ_SYNC) == 0U);
    CHECK(((EPIVENUS_ENC_FLAG_CBR | EPIVENUS_ENC_FLAG_NO_INLINE_HDR | EPIVENUS_ENC_FLAG_WORK_MODE_1 | EPIVENUS_ENC_FLAG_NO_REQ_SYNC) & EPIVENUS_ENC_STOP_MASK) == 0U);
    CHECK(((EPIVENUS_FORCE_OPP | EPIVENUS_LINUX_DEBUG) & (EPIVENUS_ENC_STOP_MASK | EPIVENUS_ENC_FLAG_WORK_MODE_1 | EPIVENUS_ENC_FLAG_NO_REQ_SYNC)) == 0U);
    CHECK((encKnownBits & 0x0000007FU) == 0x0000007FU);
    const uint32_t stopVals[] = {
        EPIVENUS_ENC_STOP_FULL, EPIVENUS_ENC_STOP_INIT, EPIVENUS_ENC_STOP_PROPS,
        EPIVENUS_ENC_STOP_INTBUFS, EPIVENUS_ENC_STOP_LOAD, EPIVENUS_ENC_STOP_START,
        EPIVENUS_ENC_STOP_FTB
    };
    for (uint32_t i = 0U; i < 7U; ++i) {
        CHECK(stopVals[i] == i);
        const uint32_t f = EPIVENUS_ENC_FLAG_CBR | EPIVENUS_ENC_FLAG_WORK_MODE_1 |
                           EPIVENUS_ENC_FLAG_NO_REQ_SYNC | (stopVals[i] << EPIVENUS_ENC_STOP_SHIFT);
        CHECK(((f & EPIVENUS_ENC_STOP_MASK) >> EPIVENUS_ENC_STOP_SHIFT) == stopVals[i]);
        CHECK((f & EPIVENUS_ENC_FLAG_WORK_MODE_1) != 0U);
        CHECK((f & EPIVENUS_ENC_FLAG_NO_REQ_SYNC) != 0U);
    }

    // 2. Multi-session slot allocation, unique IDs (1..0xFFFF), owner isolation, selective close, refcount & zombies
    SessionTable tbl{};
    ResetSessionTable(tbl);
    int ownerA = 1, ownerB = 2, ownerC = 3;
    SessionSlot* s0 = AllocSessionSlot(tbl, &ownerA, false);
    SessionSlot* s1 = AllocSessionSlot(tbl, &ownerA, true);
    SessionSlot* s2 = AllocSessionSlot(tbl, &ownerB, false);
    SessionSlot* s3 = AllocSessionSlot(tbl, &ownerC, false);
    CHECK(s0 && s1 && s2 && s3);
    CHECK(AllocSessionSlot(tbl, &ownerC, false) == nullptr); // kMaxSessions == 4 enforced
    CHECK(LiveSessionCount(tbl) == 4U && OccupiedSlotCount(tbl) == 4U);
    CHECK(s0->sessionId >= 1U && s0->sessionId <= 0xFFFFU);
    CHECK(s0->sessionId != s1->sessionId && s1->sessionId != s2->sessionId && s2->sessionId != s3->sessionId);

    // Owner and encode/decode type verification
    CHECK(FindOwnedSlot(tbl, s0->sessionId, &ownerA, false) == s0);
    CHECK(FindOwnedSlot(tbl, s0->sessionId, &ownerB, false) == nullptr); // Wrong owner
    CHECK(FindOwnedSlot(tbl, s0->sessionId, &ownerA, true) == nullptr);  // Wrong domain
    CHECK(FindOwnedSlot(tbl, s1->sessionId, &ownerA, true) == s1);

    // EvtFileClose on ownerA closes s0 & s1 ONLY; s2 & s3 remain alive!
    uint32_t closedIds[4]{};
    uint32_t closedCnt = 0U;
    CHECK(CloseSessionsForOwner(tbl, &ownerA, [&](SessionSlot& s) {
        closedIds[closedCnt++] = s.sessionId;
        ReleaseSlotRecord(s);
    }));
    CHECK(closedCnt == 2U && LiveSessionCount(tbl) == 2U);
    CHECK(FindOwnedSlot(tbl, s2->sessionId, &ownerB, false) == s2);
    CHECK(FindOwnedSlot(tbl, s3->sessionId, &ownerC, false) == s3);
    // Closing an owner with no sessions returns false
    CHECK(!CloseSessionsForOwner(tbl, &ownerA, [&](SessionSlot&) { CHECK(false); }));

    // Zombie slot drops live count (so core can shut down) while staying occupied until PAS shutdown
    MarkSlotZombie(*s2);
    CHECK(LiveSessionCount(tbl) == 1U && OccupiedSlotCount(tbl) == 2U);
    CHECK(FindOwnedSlot(tbl, s2->sessionId, &ownerB, false) == nullptr);

    // BroadcastSysError hits remaining live slots only
    BroadcastSysError(tbl, 0xDEADU);
    CHECK(tbl.sysError && s3->dec.sessionError && s3->dec.lastError == 0xDEADU);
    ReleaseSlotRecord(*s2);
    ReleaseSlotRecord(*s3);
    CHECK(LiveSessionCount(tbl) == 0U && OccupiedSlotCount(tbl) == 0U);

    // Wrap session ID past 0xFFFF without producing 0 or colliding
    tbl.nextSessionId = 0xFFFEU;
    SessionSlot* w0 = AllocSessionSlot(tbl, &ownerA, false);
    SessionSlot* w1 = AllocSessionSlot(tbl, &ownerB, false);
    SessionSlot* w2 = AllocSessionSlot(tbl, &ownerC, false);
    CHECK(w0->sessionId == 0xFFFFU && w1->sessionId == 1U && w2->sessionId == 2U);

    // 3. Encoder HFI v6 packet wire layouts (exact match to Linux hfi_cmds.c / hfi_msgs.h)
    SessionInitPkt eInit{};
    BuildSessionInit(eInit, 17U, kSessionTypeEnc, kCodecH264);
    Wire(eInit, {20, 0x10007, 17, 1, 2});

    SessionSetPlaneActualInfoPkt pa{};
    BuildSessionSetPlaneActualInfo(pa, 17U, kBufInput, 1280U, 736U);
    Wire(pa, {44, 0x11001, 17, 1, 0x1002, 1, 2, 1280, 736, 1280, 368});

    SessionSetNoArgPropPkt syncReq{};
    BuildSessionSetNoArgProp(syncReq, 17U, kPropConfigVencRequestSyncFrame);
    Wire(syncReq, {20, 0x11001, 17, 1, 0x2006004});

    SessionSetQpRangeV2Pkt qp{};
    BuildSessionSetQpRangeV2(qp, 17U, 10U, 51U);
    CHECK(qp.shdr.hdr.size == 84U && qp.property == 0x2005009U);
    CHECK(qp.min_qp.qp_packed == 0x0A0A0AU && qp.min_qp.layer_id == 0xFFU && qp.min_qp.enable == 7U);
    CHECK(qp.max_qp.qp_packed == 0x333333U && qp.max_qp.layer_id == 0xFFU && qp.max_qp.enable == 7U);

    SessionEmptyBufferUncompressedPkt eEtb{};
    BuildSessionEtbEncoder(eEtb, 17U, 0x26000000U, 1425408U, 1413120U, 0x100000002ULL, kBufFlagSyncFrame, 99U);
    Wire(eEtb, {64, 0x211004, 17, 0, 1, 2, 0x20, 0, 0, 1425408, 1413120, 0, 99, 0x26000000, 0, 0});

    MsgSessionFbdCompressedPkt fbdC{};
    CHECK(sizeof(fbdC) == 72U);
    CHECK(offsetof(MsgSessionFbdCompressedPkt, error_type) == 20U);
    CHECK(offsetof(MsgSessionFbdCompressedPkt, offset) == 40U);
    CHECK(offsetof(MsgSessionFbdCompressedPkt, filled_len) == 48U);
    CHECK(offsetof(MsgSessionFbdCompressedPkt, output_tag) == 56U);
    CHECK(offsetof(MsgSessionFbdCompressedPkt, picture_type) == 60U);
    CHECK(offsetof(MsgSessionFbdCompressedPkt, packet_buffer) == 64U);

    // 4. Encoder CalcVenusV6EncBufReqs golden values (Linux v6 + Yupik MB-based colRC, 1 VPP pipe, work_mode=2, 0 B-frames)
    struct EncGolden { uint32_t codec, w, h, inSz, outSz, s, s1, s2, p; };
    const EncGolden encRows[] = {
        { kCodecH264, 1280U,  736U, 1425408U, 1769472U,  9215744U,  8802176U,  5804032U, 204800U },
        { kCodecHevc, 1280U,  736U, 1425408U, 1769472U,  9215744U,  2827216U,  5804032U, 204800U },
        { kCodecH264, 1920U, 1088U, 3145728U, 3919872U, 20403968U, 18755200U, 12636160U, 204800U },
        { kCodecHevc, 1920U, 1088U, 3145728U, 3919872U, 20403968U,  5507344U, 12636160U, 204800U },
    };
    for (const auto& g : encRows) {
        ParsedBufReqs reqs{};
        CalcVenusV6EncBufReqs(g.codec, g.w, g.h, 2U, 0U, false, 1U, kRateControlOff, reqs);
        CHECK(reqs.count == 6U);
        CHECK(reqs.items[0].type == kBufInput            && reqs.items[0].size == g.inSz && reqs.items[0].count_min == 4U);
        CHECK(reqs.items[1].type == kBufOutput           && reqs.items[1].size == g.outSz && reqs.items[1].count_min == 4U);
        CHECK(reqs.items[2].type == kBufInternalScratch  && reqs.items[2].size == g.s);
        CHECK(reqs.items[3].type == kBufInternalScratch1 && reqs.items[3].size == g.s1);
        CHECK(reqs.items[4].type == kBufInternalScratch2 && reqs.items[4].size == g.s2);
        CHECK(reqs.items[5].type == kBufInternalPersist  && reqs.items[5].size == g.p);
    }
    // work_mode=1 (STAGE_1) reduces SCRATCH size (1 bin vs 3 bins in work_mode=2) while keeping other buffers identical.
    for (uint32_t codec : { kCodecH264, kCodecHevc }) {
        ParsedBufReqs reqs1{};
        CalcVenusV6EncBufReqs(codec, 1280U, 736U, 1U, 0U, false, 1U, kRateControlOff, reqs1);
        CHECK(reqs1.count == 6U);
        CHECK(reqs1.items[0].type == kBufInput            && reqs1.items[0].size == 1425408U);
        CHECK(reqs1.items[1].type == kBufOutput           && reqs1.items[1].size == 1769472U);
        CHECK(reqs1.items[2].type == kBufInternalScratch  && reqs1.items[2].size == 2890240U);
        CHECK(reqs1.items[3].type == kBufInternalScratch1 && reqs1.items[3].size == (codec == kCodecH264 ? 8802176U : 2827216U));
        CHECK(reqs1.items[4].type == kBufInternalScratch2 && reqs1.items[4].size == 5804032U);
        CHECK(reqs1.items[5].type == kBufInternalPersist  && reqs1.items[5].size == 204800U);
    }

    // 5. Encoder PackTightNv12ToAligned (unaligned 320x180 -> 384x192 edge-replicated)
    const uint32_t w = 320U, h = 180U;
    const uint32_t srcLen = w * h * 3U / 2U;
    std::vector<uint8_t> src(srcLen, 0);
    for (uint32_t r = 0; r < h; ++r) {
        memset(src.data() + r * w, static_cast<int>(r & 0xFF), w);
        src[r * w + (w - 1U)] = 0x77U;
    }
    for (uint32_t r = 0; r < h / 2U; ++r) {
        uint8_t* row = src.data() + w * h + r * w;
        for (uint32_t c = 0; c < w; c += 2U) { row[c] = 0x40U; row[c + 1U] = 0xC0U; }
    }
    const auto g320 = CalcNv12Linear(w, h);
    CHECK(g320.yStride == 384U && g320.yScanlines == 192U && g320.uvScanlines == 96U);
    std::vector<uint8_t> dst(CalcEncInputFrameSize(w, h), 0xAA);
    CHECK(PackTightNv12ToAligned(src.data(), srcLen, w, h, dst.data(), static_cast<uint32_t>(dst.size())) == g320.yPlaneBytes + g320.uvPlaneBytes);
    CHECK(dst[0] == 0U && dst[319] == 0x77U && dst[383] == 0x77U); // Right-edge replicated
    CHECK(dst[191U * 384U] == 179U);                              // Bottom-edge replicated
    CHECK(dst[g320.yPlaneBytes + 320U] == 0x40U && dst[g320.yPlaneBytes + 321U] == 0xC0U); // UV edge pair replicated
    CHECK(dst[g320.yPlaneBytes + 95U * 384U] == 0x40U && dst[g320.yPlaneBytes + 95U * 384U + 1U] == 0xC0U);
    CHECK(PackTightNv12ToAligned(src.data(), srcLen - 1U, w, h, dst.data(), static_cast<uint32_t>(dst.size())) == 0U);
    CHECK(PackTightNv12ToAligned(src.data(), srcLen, 127U, 96U, dst.data(), static_cast<uint32_t>(dst.size())) == 0U);

    // 6. Encoder state helpers (tags, FIFO, completion, drain, level picker)
    EncodeSession e{};
    ResetEncInputTags(e);
    const uint64_t et0 = RecordEncSubmitTag(e, 33333ULL, 0xCAFEBABE00000001ULL);
    uint64_t ots = 0ULL, otag = 0ULL;
    ResolveEncPacketTag(e, et0, ots, otag);
    CHECK(ots == 33333ULL && otag == 0xCAFEBABE00000001ULL);
    CHECK(CompleteEncBuffer(e, 0x01001005U, true) && e.ebdReceived && !e.sessionError && e.infoCount == 1U);
    CHECK(!CompleteEncBuffer(e, 0x100CU, false) && e.sessionError && e.lastError == 0x100CU);
    ReadyEncPacketMeta pm{};
    for (uint32_t i = 0U; i < kEncReadyFifoCap; ++i) { pm.outSlot = i; CHECK(PushReadyEncPacket(e, pm)); }
    CHECK(!PushReadyEncPacket(e, pm));
    e.eosReached = true;
    CHECK(!EncDrainComplete(e));
    for (uint32_t i = 0U; i < kEncReadyFifoCap; ++i) CHECK(PopReadyEncPacket(e, pm) && pm.outSlot == i);
    CHECK(EncDrainComplete(e));
    CHECK(PickEncLevel(kCodecH264, 1280U, 720U) == kH264Level41);
    CHECK(PickEncLevel(kCodecH264, 3840U, 2160U) == kH264Level51);
    CHECK(PickEncLevel(kCodecHevc, 1920U, 1080U) == kHevcLevel41);
    CHECK(PickEncLevel(kCodecHevc, 3840U, 2160U) == kHevcLevel51);
    CHECK(!ShouldSendEncReqSync(1U, false, true, false));  // Frame 0 skips REQUEST_SYNC_FRAME
    CHECK(ShouldSendEncReqSync(2U, false, true, false));   // Mid-stream keyframe sends REQUEST_SYNC_FRAME
    CHECK(!ShouldSendEncReqSync(2U, true, true, false));   // NO_REQ_SYNC suppresses it
    CHECK(!ShouldSendEncReqSync(2U, false, false, false)); // Non-keyframe skips it
    CHECK(!ShouldSendEncReqSync(2U, false, true, true));   // Pure EOS skips it
}

int main() {
    TestAbi5AndSocProfile();
    TestEncArpAndFirstFrame();
    TestStage3MultiSessionAndEncode();
    TestBufferInformation();
    TestMediaCore();
    TestV6Wire();
    TestV6Golden();
    TestDecodeState();
    TestVideoGateReadback();
    TestClocksAndOwnership();
    TestPollingInterruptMask();
    TestIris21HaltAxiQuirk();
    TestCarveoutAndSmc();
    TestRealVpu20ElfIfPresent();
    TestHfiQueuesAndPackets();
    TestDecodeHelpersAndParsers();
    printf("venus_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
