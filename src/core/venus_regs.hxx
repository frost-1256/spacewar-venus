// SPDX-License-Identifier: MIT
// SM7325 / SC7280 Qualcomm Venus VPU (IRIS2_1, HFI v6) hardware register definitions,
// GCC / VIDEO_CC Lucid PLL0 / RCG2 / GDSC clock controller, and IRIS2_1 power-collapse helpers.
// Pure C++17 (no WDK headers) so host unit tests exercise the exact kernel code paths.
#pragma once

#include <stdint.h>
#include <stddef.h>

namespace epi::venus {

// ============================================================================
// 1. Physical Memory Map (SM7325 / spacewar.dts / DSDT.dsl / videocc-sc7280.c)
// ============================================================================
constexpr uint64_t kGccBasePa        = 0x00100000ULL;
constexpr uint32_t kGccSpan          = 0x00080000U;  // Covers 0x00100000..0x0017FFFF (video + HLOS1 MMU votes)

constexpr uint64_t kVenusBasePa      = 0x0AA00000ULL;
constexpr uint32_t kVenusSpan        = 0x00100000U;  // 0x0AA00000..0x0AAFFFFF (CPU_CS + WRAPPER + TZ + AON + VIDEO_CC)
constexpr uint32_t kVideoCcOff       = 0x000F0000U;  // 0x0AAF0000 relative to kVenusBasePa (64 KiB)

constexpr uint64_t kAppsSmmuBasePa   = 0x15000000ULL;
constexpr uint32_t kAppsSmmuSpan     = 0x00100000U;

// ============================================================================
// 2. GCC Video & MMNOC SF0 TBU Registers (offsets from kGccBasePa)
// ============================================================================
constexpr uint32_t kGccVideoAhbClk         = 0x00028004U;
constexpr uint32_t kGccVideoAxi0Clk        = 0x0002800CU; // BRANCH_HALT_SKIP, hwcg_bit=1
constexpr uint32_t kGccVideoMvpThrottleClk = 0x00028010U; // BRANCH_HALT_SKIP, hwcg_bit=1
constexpr uint32_t kGccVideoXoClk          = 0x00028014U;

constexpr uint32_t kGccHlos1MmuClkSf0      = 0x0007D014U; // mnoc_sf_0_tbu clock vote
constexpr uint32_t kGccHlos1MmuClkAll      = 0x0007D028U; // all MMU vote
constexpr uint32_t kGccHlos1MmuClkTcu      = 0x0007D02CU; // TCU vote
constexpr uint32_t kGccHlos1MmuGdscSf0     = 0x0007D054U; // mnoc_sf_0_tbu GDSC vote

// CBCR & GDSC common bits
constexpr uint32_t kCbcrClkEnable          = (1U << 0);
constexpr uint32_t kCbcrHwCtl              = (1U << 1);
constexpr uint32_t kCbcrClkOff             = (1U << 31);
constexpr uint32_t kCbcrVotedNotOnMask     = 0xD0000000U; // CLK_OFF | NOC_FSM bits (matches epicam_clock.c)

constexpr uint32_t kGdscSwCollapse         = (1U << 0);
constexpr uint32_t kGdscHwControl          = (1U << 1);
constexpr uint32_t kGdscRetainFfEnable     = (1U << 11);
constexpr uint32_t kGdscPwrOn              = (1U << 31);

// ============================================================================
// 3. VIDEO_CC Registers (offsets from kVenusBasePa + kVideoCcOff = 0x0AAF0000)
// ============================================================================
// Lucid Alpha PLL0 (VIDEO_PLL0 @ 0x0AAF0000) — matches videocc-sc7280.c & clk-alpha-pll.c
constexpr uint32_t kPllModeOff             = 0x0000U;
constexpr uint32_t kPllLValOff             = 0x0004U;
constexpr uint32_t kPllCalLValOff          = 0x0008U;
constexpr uint32_t kPllUserCtlOff          = 0x000CU;
constexpr uint32_t kPllUserCtlUOff         = 0x0010U;
constexpr uint32_t kPllUserCtlU1Off        = 0x0014U;
constexpr uint32_t kPllConfigCtlOff        = 0x0018U;
constexpr uint32_t kPllConfigCtlUOff       = 0x001CU;
constexpr uint32_t kPllConfigCtlU1Off      = 0x0020U;
constexpr uint32_t kPllTestCtlOff          = 0x0024U;
constexpr uint32_t kPllOpmodeOff           = 0x0038U;
constexpr uint32_t kPllAlphaValOff         = 0x0040U;

constexpr uint32_t kPllModeOutctrl         = (1U << 0);
constexpr uint32_t kPllModeResetN          = (1U << 2);
constexpr uint32_t kPllModeVoteFsm         = (1U << 20);
constexpr uint32_t kPllModeUpdateBypass    = (1U << 21);
constexpr uint32_t kPllModePcalDone        = (1U << 27);
constexpr uint32_t kPllModeActive          = (1U << 30);
constexpr uint32_t kPllModeLockDet         = (1U << 31);

constexpr uint32_t kPllUserOutMain         = (1U << 0);
constexpr uint32_t kPllUserOutEven         = (1U << 1);

// Lucid PLL0 constant ctl values from videocc-sc7280.c
constexpr uint32_t kVideoPll0ConfigCtl     = 0x20485699U;
constexpr uint32_t kVideoPll0ConfigCtlHi   = 0x00002261U;
constexpr uint32_t kVideoPll0ConfigCtlHi1  = 0x329A299CU;
constexpr uint32_t kVideoPll0UserCtl       = 0x00000001U;
constexpr uint32_t kVideoPll0UserCtlHi     = 0x00000805U;
constexpr uint32_t kVideoPll0UserCtlHi1    = 0x00000000U;
constexpr uint32_t kVideoPll0CalL          = 0x00000044U;

// RCG2: video_cc_iris_clk_src (@ 0x0AAF1000) & video_cc_sleep_clk_src (@ 0x0AAF701C)
constexpr uint32_t kIrisRcgCmdOff          = 0x1000U;
constexpr uint32_t kIrisRcgCfgOff          = 0x1004U;
constexpr uint32_t kSleepRcgCmdOff         = 0x701CU;
constexpr uint32_t kSleepRcgCfgOff         = 0x7020U;

constexpr uint32_t kRcgCmdUpdate           = (1U << 0);
constexpr uint32_t kRcgCmdRootEn           = (1U << 1);
constexpr uint32_t kRcgCmdRootOff          = (1U << 31);
constexpr uint32_t kRcgCfgSrcShift         = 8U;
constexpr uint32_t kRcgCfgMask             = 0x0000071FU; // SRC_SEL[10:8] | SRC_DIV[4:0]
constexpr uint32_t kIrisParentTcxo         = 0U;
constexpr uint32_t kIrisParentPll0Even     = 3U;

// VIDEO_CC GDSCs & Branch CBCRs
constexpr uint32_t kMvscGdscOff            = 0x2004U;
constexpr uint32_t kMvscCoreClkOff         = 0x2014U;
constexpr uint32_t kMvs0GdscOff            = 0x3004U;
constexpr uint32_t kMvs0CoreClkOff         = 0x3010U; // BRANCH_HALT_VOTED, hwcg_bit=1
constexpr uint32_t kIrisAhbClkOff          = 0x5004U; // BRANCH_HALT_VOTED
constexpr uint32_t kSleepClkOff            = 0x7034U;
constexpr uint32_t kMvscCtlAxiClkOff       = 0x8004U;
constexpr uint32_t kMvs0AxiClkOff          = 0x800CU;
constexpr uint32_t kVenusAhbClkOff         = 0x801CU;

// OPP table matching videocc-sc7280.c & spacewar.dts (bi_tcxo = 19.2 MHz)
// OUT_EVEN divides VCO by 2 (when post_div_even = 0 -> /2, or user_ctl default even div = 2).
// Note: videocc-sc7280.c default 400 MHz config has L=0x14 (20), alpha=0xD555 (54613/65536 = 0.83333)
// => 19.2 * 20.833333 = 400.0 MHz VCO! With OUT_EVEN default /1 (user_ctl bits[11:8]=0 => div 1):
// 400 MHz / 3 = 133.33 MHz, 480 MHz / 2 = 240 MHz, 670 / 2 = 335 MHz, 848 / 2 = 424 MHz, 920 / 2 = 460 MHz.
constexpr bool OppAllowed(uint32_t index, bool force) noexcept {
    return index < 5U && (index <= 1U || force);
}

struct VenusOpp {
    uint32_t freqHz;
    uint32_t pllL;
    uint32_t pllAlpha;
    uint32_t rcgHidDiv; // 2 * div - 1: div=3 -> 5, div=2 -> 3
};

constexpr VenusOpp kVenusOpps[5] = {
    { 133333333U, 0x14U, 0xD555U, 5U }, // 400.00 MHz / 3 = 133.33 MHz (exact videocc-sc7280 default)
    { 240000000U, 0x19U, 0x0000U, 3U }, // 480.00 MHz / 2 = 240.00 MHz
    { 335000000U, 0x22U, 0xE555U, 3U }, // 670.00 MHz / 2 = 335.00 MHz
    { 424000000U, 0x2CU, 0x2AAAU, 3U }, // 848.00 MHz / 2 = 424.00 MHz
    { 460000000U, 0x2FU, 0xEAAAU, 3U }, // 920.00 MHz / 2 = 460.00 MHz
};

// SoC hardware profile table for multi-SoC generalization (SM7325/SC7280/SM8250/SM8350).
// Adding a new Venus/Iris SoC entry requires only a new profile record without modifying
// HFI packetization, session state, or the SoC-agnostic ABI v5 IOCTL contract.
struct VenusSocProfile {
    const char*     name;
    const wchar_t*  defaultFwPath;
    const wchar_t*  legacyFwPath;
    uint32_t        pasId;
    uint32_t        smmuClientId;
    uint8_t         smmuCbIndex;
    uint8_t         pad[3];

    uint64_t        gccBasePa;
    uint32_t        gccSpan;
    uint64_t        venusBasePa;
    uint32_t        venusSpan;
    uint32_t        videoCcOff;
    uint64_t        appsSmmuBasePa;
    uint32_t        appsSmmuSpan;

    uint64_t        fwCarveoutDefault;
    uint32_t        fwCarveoutSizeDef;

    uint32_t        pllModeOff;
    uint32_t        pllLValOff;
    uint32_t        pllCalLValOff;
    uint32_t        pllUserCtlOff;
    uint32_t        pllUserCtlUOff;
    uint32_t        pllUserCtlU1Off;
    uint32_t        pllConfigCtlOff;
    uint32_t        pllConfigCtlUOff;
    uint32_t        pllConfigCtlU1Off;
    uint32_t        pllTestCtlOff;
    uint32_t        pllOpmodeOff;
    uint32_t        pllAlphaValOff;

    uint32_t        pllConfigCtl;
    uint32_t        pllConfigCtlHi;
    uint32_t        pllConfigCtlHi1;
    uint32_t        pllUserCtl;
    uint32_t        pllUserCtlHi;
    uint32_t        pllUserCtlHi1;
    uint32_t        pllCalL;

    bool            skipAonLpiOnHalt;
    uint32_t        maxWidth;
    uint32_t        maxHeight;
    uint32_t        numVppPipes;
    uint32_t        defaultOppIndex;
    uint32_t        maxSafeOppIndex;
    uint32_t        maxOppIndex;
    uint32_t        decCodecMask;
    uint32_t        encCodecMask;
    const VenusOpp* opps;
    uint32_t        oppCount;
};

constexpr VenusSocProfile kSocProfileSm7325 = {
    "SM7325-IRIS2_1",
    L"\\SystemRoot\\System32\\drivers\\Firmware\\EpiVenus\\vpu20_1v.mbn",
    L"\\??\\C:\\ProgramData\\spacewar-venus\\vpu20_1v.mbn",
    9U,           // TrustZone PAS ID
    0x04U,        // qcsmmu7325 0\S2CB\0x04 (VIDEO)
    0x0AU,        // CB10 = S1_VIDEO_HLOS
    {0, 0, 0},
    kGccBasePa, kGccSpan,
    kVenusBasePa, kVenusSpan, kVideoCcOff,
    kAppsSmmuBasePa, kAppsSmmuSpan,
    0x8A700000ULL, 0x00500000U,
    kPllModeOff, kPllLValOff, kPllCalLValOff,
    kPllUserCtlOff, kPllUserCtlUOff, kPllUserCtlU1Off,
    kPllConfigCtlOff, kPllConfigCtlUOff, kPllConfigCtlU1Off,
    kPllTestCtlOff, kPllOpmodeOff, kPllAlphaValOff,
    kVideoPll0ConfigCtl, kVideoPll0ConfigCtlHi, kVideoPll0ConfigCtlHi1,
    kVideoPll0UserCtl, kVideoPll0UserCtlHi, kVideoPll0UserCtlHi1,
    kVideoPll0CalL,
    true,         // IRIS2_1 quirk: skip AON_WRAPPER_MVP_NOC_LPI
    4096U, 2176U,
    1U,           // num_vpp_pipes
    0U,           // defaultOppIndex
    1U,           // maxSafeOppIndex (without EPIVENUS_FORCE_OPP)
    4U,           // maxOppIndex
    0x00007012U,  // H264(0x2) | MPEG2(0x10) | VP8(0x1000) | HEVC(0x2000) | VP9(0x4000)
    0x00002002U,  // H264 | HEVC
    kVenusOpps,
    5U,
};

constexpr const VenusSocProfile* kVenusSocProfiles[] = {
    &kSocProfileSm7325,
};

constexpr const VenusSocProfile& kActiveSocProfile = kSocProfileSm7325;

// ============================================================================
// 4. Venus VPU HFI v6 / IRIS2_1 Core Registers (offsets from kVenusBasePa = 0x0AA00000)
// ============================================================================
constexpr uint32_t kCpuCsBaseV6            = 0x000A0000U;
constexpr uint32_t kCpuIcBaseV6            = 0x000A0138U;
constexpr uint32_t kWrapperBaseV6          = 0x000B0000U;
constexpr uint32_t kWrapperTzBaseV6        = 0x000C0000U;
constexpr uint32_t kAonBaseV6              = 0x000E0000U; // DO NOT touch MVP_NOC_LPI on IRIS2_1!

// CPU_CS_BASE_V6 (0x0AAA0000)
constexpr uint32_t kRegCpuCsA2hSoftIntClr  = kCpuCsBaseV6 + 0x01CU;
constexpr uint32_t kRegVidcCtrlInit        = kCpuCsBaseV6 + 0x048U;
constexpr uint32_t kRegSciaCmdArg0         = kCpuCsBaseV6 + 0x04CU;
constexpr uint32_t kRegSciaCmdArg1         = kCpuCsBaseV6 + 0x050U;
constexpr uint32_t kRegSciaCmdArg2         = kCpuCsBaseV6 + 0x054U;
constexpr uint32_t kRegSciaCmdArg3         = kCpuCsBaseV6 + 0x058U;
constexpr uint32_t kRegSfrAddr             = kCpuCsBaseV6 + 0x05CU;
constexpr uint32_t kRegUcRegionAddr        = kCpuCsBaseV6 + 0x064U;
constexpr uint32_t kRegUcRegionSize        = kCpuCsBaseV6 + 0x068U;
constexpr uint32_t kRegH2xSoftIntEnV6      = kCpuCsBaseV6 + 0x148U;
constexpr uint32_t kRegCpuIcSoftIntV6      = kCpuCsBaseV6 + 0x150U; // CPU_IC_BASE_V6 + 0x18
constexpr uint32_t kRegX2RpmhV6            = kCpuCsBaseV6 + 0x168U;

constexpr uint32_t kSciaArg0ErrStatusMask  = 0x000000FEU;
constexpr uint32_t kSciaArg0PcReady        = (1U << 8);
constexpr uint32_t kSciaArg0InitIdleMask   = (1U << 30);

// WRAPPER_BASE_V6 (0x0AAB0000)
constexpr uint32_t kRegWrapperHwVersion    = kWrapperBaseV6 + 0x000U;
constexpr uint32_t kRegWrapperIntrStatus   = kWrapperBaseV6 + 0x00CU;
constexpr uint32_t kRegWrapperIntrMask     = kWrapperBaseV6 + 0x010U;
constexpr uint32_t kRegWrapperDbgLpiCtrlV6 = kWrapperBaseV6 + 0x054U;
constexpr uint32_t kRegWrapperDbgLpiStatV6 = kWrapperBaseV6 + 0x058U;
constexpr uint32_t kRegWrapperCorePwrStat  = kWrapperBaseV6 + 0x080U;
constexpr uint32_t kRegWrapperCorePwrCtrl  = kWrapperBaseV6 + 0x084U;
constexpr uint32_t kRegSm7280Preset        = kWrapperBaseV6 + 0x088U; // sm7280_reg_preset: write 0

constexpr uint32_t kWrapperIntrA2hMask     = 0x00000004U;
constexpr uint32_t kWrapperIntrA2hWdV6Mask = 0x00000008U;

// GSI 206 belongs to the display driver. Poll HFI with both level sources
// masked, including during shutdown. Never restore an unmasked boot value.
template <typename Io>
inline bool MaskVenusPollingIrqs(Io& io, uint32_t& readback) noexcept {
    constexpr uint32_t bits = kWrapperIntrA2hMask | kWrapperIntrA2hWdV6Mask;
    const uint32_t mask = io.ReadVenus(kRegWrapperIntrMask);
    io.WriteVenus(kRegWrapperIntrMask, mask | bits);
    readback = io.ReadVenus(kRegWrapperIntrMask);
    return (readback & bits) == bits;
}

template <typename Io>
inline bool StartVenusPollingCore(Io& io, uint32_t& readback) noexcept {
    if (!MaskVenusPollingIrqs(io, readback)) return false;
    io.WriteVenus(kRegVidcCtrlInit, 1U);
    return true;
}

// WRAPPER_TZ_BASE_V6 (0x0AAC0000)
constexpr uint32_t kRegWrapperTzCpuStatus  = kWrapperTzBaseV6 + 0x010U;
constexpr uint32_t kWrapperCpuStatusWfi    = (1U << 0);

// ============================================================================
// 5. Ownership Bitmasks & Clock/GDSC State Machine (Pure C++17 Template)
// ============================================================================
enum OwnedGccBits : uint32_t {
    kOwnGccAhb         = (1U << 0),
    kOwnGccAxi0        = (1U << 1),
    kOwnGccMvpThrottle = (1U << 2),
    kOwnGccXo          = (1U << 3),
    kOwnMmuClkSf0      = (1U << 4),
    kOwnMmuClkAll      = (1U << 5),
    kOwnMmuClkTcu      = (1U << 6),
    kOwnMmuGdscSf0     = (1U << 7),
};

enum OwnedVideoCcBits : uint32_t {
    kOwnPll0           = (1U << 0),
    kOwnIrisRcg        = (1U << 1),
    kOwnSleepRcg       = (1U << 2),
    kOwnVenusAhb       = (1U << 3),
    kOwnMvscCtlAxi     = (1U << 4),
    kOwnMvscCore       = (1U << 5),
    kOwnIrisAhb        = (1U << 6),
    kOwnSleepClk       = (1U << 7),
    kOwnMvs0Axi        = (1U << 8),
    kOwnMvs0Core       = (1U << 9),
};

enum OwnedGdscBits : uint32_t {
    kOwnMvscGdsc       = (1U << 0),
    kOwnMvs0Gdsc       = (1U << 1),
    kMvs0InHwMode      = (1U << 2),
};

struct ClockFailInfo {
    uint32_t step;
    uint32_t failAddr;
    uint32_t failVal;
};

struct VenusClockState {
    uint32_t ownedGcc     = 0;
    uint32_t ownedVideoCc = 0;
    uint32_t ownedGdsc    = 0;
    uint32_t oppIndex     = 0;
};

// Io concept:
//   uint32_t ReadGcc(uint32_t off);
//   void     WriteGcc(uint32_t off, uint32_t val);
//   uint32_t ReadVenus(uint32_t off);
//   void     WriteVenus(uint32_t off, uint32_t val);
//   void     DelayUs(uint32_t us);
template <typename Io>
class VenusClockCtrl {
public:
    VenusClockCtrl(Io& io, VenusClockState& st) noexcept : m_io(io), m_st(st) {}

    bool EnableAll(uint32_t oppIdx, ClockFailInfo& fail, bool force = false) noexcept {
        fail = {0, 0, 0};
        if (!OppAllowed(oppIdx, force)) return false;
        m_st.oppIndex = oppIdx;

        // 1. GCC video clocks (GCC_VIDEO_AHB & XO are HWCG keep-alive in gcc-sc7280.c;
        //    AXI0 & MVP_THROTTLE are BRANCH_HALT_SKIP with hwcg_bit=1).
        if (!EnableGccGate(kGccVideoAhbClk, kOwnGccAhb, true, false, 2U, fail)) return false;
        if (!EnableGccGate(kGccVideoXoClk, kOwnGccXo, true, false, 2U, fail)) return false;
        if (!EnableGccGate(kGccVideoAxi0Clk, kOwnGccAxi0, true, false, 2U, fail)) return false;
        if (!EnableGccGate(kGccVideoMvpThrottleClk, kOwnGccMvpThrottle, true, false, 2U, fail)) return false;

        // 2. HLOS1 MMNOC SF0 TBU GDSC + TCU/SF0 MMU clock votes
        if (!EnableGccGdsc(kGccHlos1MmuGdscSf0, kOwnMmuGdscSf0, 3U, fail)) return false;
        if (!EnableGccGate(kGccHlos1MmuClkTcu, kOwnMmuClkTcu, false, true, 3U, fail)) return false;
        if (!EnableGccGate(kGccHlos1MmuClkSf0, kOwnMmuClkSf0, true, true, 3U, fail)) return false;

        // 3. Configure & lock VIDEO_PLL0 (Lucid Alpha PLL)
        const auto& opp = kVenusOpps[oppIdx];
        if (!EnableVideoPll0(opp, fail)) return false;
        // No post-divider is registered between the Lucid even output and RCG.
        const uint32_t user = ReadCc(kPllUserCtlOff);
        if ((user & (0xF00U | kPllUserOutEven)) != kPllUserOutEven ||
            (ReadCc(kPllLValOff) & 0xFFFFU) != opp.pllL ||
            ReadCc(kPllAlphaValOff) != opp.pllAlpha || !(ReadCc(kPllOpmodeOff) & 1U)) {
            fail = {4U, static_cast<uint32_t>(kVenusBasePa + kVideoCcOff + kPllUserCtlOff), user};
            return false;
        }

        // 4. Configure video_cc_iris_clk_src & video_cc_sleep_clk_src RCG2
        if (!SetRcg(kIrisRcgCmdOff, kIrisRcgCfgOff, kIrisParentPll0Even, kVenusOpps[oppIdx].rcgHidDiv, kOwnIrisRcg, 5U, fail)) {
            return false;
        }
        if (!SetRcg(kSleepRcgCmdOff, kSleepRcgCfgOff, 0U, 1U, kOwnSleepRcg, 5U, fail)) {
            return false;
        }

        // 5. Power on MVSC GDSC (control core)
        if (!EnableVideoGdsc(kMvscGdscOff, kOwnMvscGdsc, 6U, fail)) return false;

        // 6. Enable MVSC / Iris / AHB / Sleep branches
        if (!EnableVideoGate(kVenusAhbClkOff, kOwnVenusAhb, false, 7U, fail)) return false;
        if (!EnableVideoGate(kMvscCtlAxiClkOff, kOwnMvscCtlAxi, false, 7U, fail)) return false;
        if (!EnableVideoGate(kMvscCoreClkOff, kOwnMvscCore, false, 7U, fail)) return false;
        if (!EnableVideoGate(kIrisAhbClkOff, kOwnIrisAhb, true, 7U, fail)) return false;
        if (!EnableVideoGate(kSleepClkOff, kOwnSleepClk, false, 7U, fail)) return false;

        // 7. Power on MVS0 GDSC in SW mode -> enable MVS0 clocks -> switch MVS0 to HW_CONTROL
        if (!EnableVideoGdsc(kMvs0GdscOff, kOwnMvs0Gdsc, 8U, fail)) return false;
        if (!EnableVideoGate(kMvs0AxiClkOff, kOwnMvs0Axi, false, 9U, fail)) return false;
        if (!EnableVideoGate(kMvs0CoreClkOff, kOwnMvs0Core, true, 9U, fail)) return false;

        // Hand MVS0 GDSC to Venus firmware HW control (pm_helpers.c poweron_coreid)
        uint32_t mvs0 = ReadCc(kMvs0GdscOff);
        WriteCc(kMvs0GdscOff, mvs0 | kGdscHwControl);
        m_st.ownedGdsc |= kMvs0InHwMode;
        const auto handoff = ReadCc(kMvs0GdscOff);
        if (handoff == 0xFFFFFFFFU || !(handoff & kGdscHwControl)) {
            fail = {8U, static_cast<uint32_t>(kVenusBasePa + kVideoCcOff + kMvs0GdscOff), handoff};
            return false;
        }
        m_io.DelayUs(2U);

        return true;
    }

    void DisableAllOwned() noexcept {
        // 1. Bring MVS0 back from HW control -> disable MVS0 clocks -> collapse MVS0 GDSC
        if (m_st.ownedGdsc & kMvs0InHwMode) {
            uint32_t v = ReadCc(kMvs0GdscOff);
            if (v != 0xFFFFFFFFU) {
                WriteCc(kMvs0GdscOff, v & ~kGdscHwControl);
                (void)ReadCc(kMvs0GdscOff);
                PollCc(kMvs0GdscOff, kGdscPwrOn, kGdscPwrOn, 5000U);
            }
            m_st.ownedGdsc &= ~kMvs0InHwMode;
        }
        DisableVideoGate(kMvs0CoreClkOff, kOwnMvs0Core, true);
        DisableVideoGate(kMvs0AxiClkOff, kOwnMvs0Axi, false);
        DisableVideoGdsc(kMvs0GdscOff, kOwnMvs0Gdsc);

        // 2. Disable MVSC / Iris / AHB / Sleep branches -> collapse MVSC GDSC
        DisableVideoGate(kSleepClkOff, kOwnSleepClk, false);
        DisableVideoGate(kIrisAhbClkOff, kOwnIrisAhb, true);
        DisableVideoGate(kMvscCoreClkOff, kOwnMvscCore, false);
        DisableVideoGate(kMvscCtlAxiClkOff, kOwnMvscCtlAxi, false);
        DisableVideoGate(kVenusAhbClkOff, kOwnVenusAhb, false);
        DisableVideoGdsc(kMvscGdscOff, kOwnMvscGdsc);

        // 3. Park iris_clk_src on bi_tcxo & disable VIDEO_PLL0
        if (m_st.ownedVideoCc & kOwnIrisRcg) {
            ClockFailInfo dummy{};
            (void)SetRcg(kIrisRcgCmdOff, kIrisRcgCfgOff, kIrisParentTcxo, 1U, 0U, 0U, dummy);
            m_st.ownedVideoCc &= ~kOwnIrisRcg;
        }
        m_st.ownedVideoCc &= ~kOwnSleepRcg;
        if (m_st.ownedVideoCc & kOwnPll0) {
            DisableVideoPll0();
            m_st.ownedVideoCc &= ~kOwnPll0;
        }

        // 4. Disable owned HLOS1 MMU clock/GDSC votes & GCC video gates (reverse order)
        DisableGccGate(kGccHlos1MmuClkAll, kOwnMmuClkAll, true);
        DisableGccGate(kGccHlos1MmuClkTcu, kOwnMmuClkTcu, true);
        DisableGccGate(kGccHlos1MmuClkSf0, kOwnMmuClkSf0, true);
        if (m_st.ownedGcc & kOwnMmuGdscSf0) {
            uint32_t v = m_io.ReadGcc(kGccHlos1MmuGdscSf0);
            if (v != 0xFFFFFFFFU) {
                m_io.WriteGcc(kGccHlos1MmuGdscSf0, v | kGdscSwCollapse);
                (void)m_io.ReadGcc(kGccHlos1MmuGdscSf0);
            }
            m_io.DelayUs(100U);
            m_st.ownedGcc &= ~kOwnMmuGdscSf0;
        }
        DisableGccGate(kGccVideoMvpThrottleClk, kOwnGccMvpThrottle, true);
        DisableGccGate(kGccVideoAxi0Clk, kOwnGccAxi0, true);
        DisableGccGate(kGccVideoXoClk, kOwnGccXo, false);
        DisableGccGate(kGccVideoAhbClk, kOwnGccAhb, false);
    }

private:
    Io&              m_io;
    VenusClockState& m_st;

    uint32_t ReadCc(uint32_t off) noexcept { return m_io.ReadVenus(kVideoCcOff + off); }
    void     WriteCc(uint32_t off, uint32_t val) noexcept { m_io.WriteVenus(kVideoCcOff + off, val); }

    bool PollGcc(uint32_t off, uint32_t mask, uint32_t expect, uint32_t timeoutUs, uint32_t* lastOut = nullptr) noexcept {
        uint32_t v = 0;
        for (uint32_t elapsed = 0; elapsed <= timeoutUs; elapsed += 10U) {
            v = m_io.ReadGcc(off);
            if ((v & mask) == expect) {
                if (lastOut) *lastOut = v;
                return true;
            }
            m_io.DelayUs(10U);
        }
        if (lastOut) *lastOut = v;
        return false;
    }

    bool PollCc(uint32_t off, uint32_t mask, uint32_t expect, uint32_t timeoutUs, uint32_t* lastOut = nullptr) noexcept {
        uint32_t v = 0;
        for (uint32_t elapsed = 0; elapsed <= timeoutUs; elapsed += 10U) {
            v = ReadCc(off);
            if ((v & mask) == expect) {
                if (lastOut) *lastOut = v;
                return true;
            }
            m_io.DelayUs(10U);
        }
        if (lastOut) *lastOut = v;
        return false;
    }

    bool EnableGccGate(uint32_t off, uint32_t ownerBit, bool noPoll, bool voted, uint32_t step, ClockFailInfo& fail) noexcept {
        uint32_t v = m_io.ReadGcc(off);
        if (v == 0xFFFFFFFFU) { fail = {step, static_cast<uint32_t>(kGccBasePa + off), v}; return false; }
        const uint32_t offMask = voted ? kCbcrVotedNotOnMask : kCbcrClkOff;
        if ((v & kCbcrClkEnable) && ((v & offMask) == 0U || (v & kCbcrHwCtl) != 0U)) return true;
        if (!(v & kCbcrClkEnable)) {
            m_st.ownedGcc |= ownerBit;
            m_io.WriteGcc(off, v | kCbcrClkEnable);
            const auto vote = m_io.ReadGcc(off);
            if (vote == 0xFFFFFFFFU || !(vote & kCbcrClkEnable)) {
                fail = {step, static_cast<uint32_t>(kGccBasePa + off), vote};
                return false;
            }
        }
        if (noPoll || (v & kCbcrHwCtl) != 0U) { m_io.DelayUs(10U); return true; }
        uint32_t last = 0;
        if (!PollGcc(off, offMask, 0U, 20000U, &last)) {
            fail = {step, static_cast<uint32_t>(kGccBasePa + off), last};
            return false;
        }
        return true;
    }

    void DisableGccGate(uint32_t off, uint32_t ownerBit, bool noPoll) noexcept {
        if (!(m_st.ownedGcc & ownerBit)) return;
        uint32_t v = m_io.ReadGcc(off);
        if (v != 0xFFFFFFFFU) {
            m_io.WriteGcc(off, v & ~kCbcrClkEnable);
            (void)m_io.ReadGcc(off);
        }
        m_st.ownedGcc &= ~ownerBit;
        if (noPoll) m_io.DelayUs(10U);
        else (void)PollGcc(off, kCbcrClkOff, kCbcrClkOff, 1000U);
    }

    bool EnableGccGdsc(uint32_t off, uint32_t ownerBit, uint32_t step, ClockFailInfo& fail) noexcept {
        uint32_t v = m_io.ReadGcc(off);
        if (v == 0xFFFFFFFFU) { fail = {step, static_cast<uint32_t>(kGccBasePa + off), v}; return false; }
        if (v & kGdscSwCollapse) {
            m_st.ownedGcc |= ownerBit;
            m_io.WriteGcc(off, v & ~kGdscSwCollapse);
            (void)m_io.ReadGcc(off);
            m_io.DelayUs(1U);
        }
        uint32_t last = 0;
        if (!PollGcc(off, kGdscPwrOn, kGdscPwrOn, 5000U, &last)) {
            fail = {step, static_cast<uint32_t>(kGccBasePa + off), last};
            return false;
        }
        m_io.DelayUs(2U);
        return true;
    }

    bool EnableVideoGate(uint32_t off, uint32_t ownerBit, bool voted, uint32_t step, ClockFailInfo& fail) noexcept {
        uint32_t v = ReadCc(off);
        if (v == 0xFFFFFFFFU) { fail = {step, static_cast<uint32_t>(kVenusBasePa + kVideoCcOff + off), v}; return false; }
        const uint32_t offMask = voted ? kCbcrVotedNotOnMask : kCbcrClkOff;
        if ((v & kCbcrClkEnable) && ((v & offMask) == 0U || (v & kCbcrHwCtl) != 0U)) return true;
        if (!(v & kCbcrClkEnable)) {
            m_st.ownedVideoCc |= ownerBit;
            WriteCc(off, v | kCbcrClkEnable);
            const auto vote = ReadCc(off);
            // SM7325 IRIS_AHB can read zero even after a vote. Require the
            // normal voted status poll below before accepting a zero readback.
            const bool votedZero = voted && vote == 0U;
            if (vote == 0xFFFFFFFFU || (!votedZero && !(vote & kCbcrClkEnable))) {
                fail = {step, static_cast<uint32_t>(kVenusBasePa + kVideoCcOff + off), vote};
                return false;
            }
            if (votedZero) v = vote;
        }
        if ((v & kCbcrHwCtl) != 0U) { m_io.DelayUs(10U); return true; }
        uint32_t last = 0;
        if (!PollCc(off, offMask, 0U, 20000U, &last)) {
            fail = {step, static_cast<uint32_t>(kVenusBasePa + kVideoCcOff + off), last};
            return false;
        }
        return true;
    }

    void DisableVideoGate(uint32_t off, uint32_t ownerBit, bool voted) noexcept {
        if (!(m_st.ownedVideoCc & ownerBit)) return;
        uint32_t v = ReadCc(off);
        if (v != 0xFFFFFFFFU) {
            WriteCc(off, v & ~kCbcrClkEnable);
            (void)ReadCc(off);
        }
        m_st.ownedVideoCc &= ~ownerBit;
        if (voted) m_io.DelayUs(10U);
        else (void)PollCc(off, kCbcrClkOff, kCbcrClkOff, 1000U);
    }

    bool EnableVideoGdsc(uint32_t off, uint32_t ownerBit, uint32_t step, ClockFailInfo& fail) noexcept {
        uint32_t v = ReadCc(off);
        if (v == 0xFFFFFFFFU) { fail = {step, static_cast<uint32_t>(kVenusBasePa + kVideoCcOff + off), v}; return false; }
        // If already in HW control and powered, bring to SW mode temporarily if it's MVS0, else accept.
        if (v & kGdscHwControl) {
            WriteCc(off, v & ~kGdscHwControl);
            (void)ReadCc(off);
            v = ReadCc(off);
        }
        if (v & kGdscSwCollapse) {
            m_st.ownedGdsc |= ownerBit;
            WriteCc(off, (v & ~kGdscSwCollapse) | kGdscRetainFfEnable);
            (void)ReadCc(off);
            m_io.DelayUs(2U);
        }
        uint32_t last = 0;
        if (!PollCc(off, kGdscPwrOn, kGdscPwrOn, 50000U, &last)) {
            fail = {step, static_cast<uint32_t>(kVenusBasePa + kVideoCcOff + off), last};
            return false;
        }
        m_io.DelayUs(2U);
        return true;
    }

    void DisableVideoGdsc(uint32_t off, uint32_t ownerBit) noexcept {
        if (!(m_st.ownedGdsc & ownerBit)) return;
        uint32_t v = ReadCc(off);
        if (v != 0xFFFFFFFFU) {
            WriteCc(off, (v & ~kGdscHwControl) | kGdscSwCollapse);
            (void)ReadCc(off);
        }
        m_st.ownedGdsc &= ~ownerBit;
        (void)PollCc(off, kGdscPwrOn, 0U, 50000U);
    }

    bool EnableVideoPll0(const VenusOpp& opp, ClockFailInfo& fail) noexcept {
        uint32_t mode = ReadCc(kPllModeOff);
        if (mode == 0xFFFFFFFFU) { fail = {4U, static_cast<uint32_t>(kVenusBasePa + kVideoCcOff), mode}; return false; }
        uint32_t opmode = ReadCc(kPllOpmodeOff);
        if ((mode & kPllModeLockDet) && (mode & kPllModeOutctrl) && (opmode & 1U)) {
            // Already running; if L/Alpha matches, reuse without disturbing
            if ((ReadCc(kPllLValOff) & 0xFFFFU) == opp.pllL && ReadCc(kPllAlphaValOff) == opp.pllAlpha &&
                (ReadCc(kPllUserCtlOff) & (0xF00U | kPllUserOutEven)) == kPllUserOutEven) {
                return true;
            }
        }

        m_st.ownedVideoCc |= kOwnPll0;
        // Disable cleanly before reconfiguring
        WriteCc(kPllModeOff, mode & ~kPllModeOutctrl);
        WriteCc(kPllOpmodeOff, 0U);
        (void)ReadCc(kPllOpmodeOff);

        WriteCc(kPllLValOff, opp.pllL);
        WriteCc(kPllCalLValOff, kVideoPll0CalL);
        WriteCc(kPllTestCtlOff, 0U);
        WriteCc(kPllAlphaValOff, opp.pllAlpha);
        WriteCc(kPllConfigCtlOff, kVideoPll0ConfigCtl);
        WriteCc(kPllConfigCtlUOff, kVideoPll0ConfigCtlHi);
        WriteCc(kPllConfigCtlU1Off, kVideoPll0ConfigCtlHi1);
        WriteCc(kPllUserCtlOff, kVideoPll0UserCtl);
        WriteCc(kPllUserCtlUOff, kVideoPll0UserCtlHi);
        WriteCc(kPllUserCtlU1Off, kVideoPll0UserCtlHi1);

        mode = ReadCc(kPllModeOff);
        mode |= kPllModeUpdateBypass | kPllModeResetN;
        mode &= ~kPllModeOutctrl;
        WriteCc(kPllModeOff, mode);
        (void)ReadCc(kPllModeOff);

        // First calibration pass if PCAL_DONE is clear (alpha_pll_lucid_prepare)
        if (!(ReadCc(kPllModeOff) & kPllModePcalDone)) {
            if (!LockVideoPll0(fail)) return false;
            DisableVideoPll0();
        }
        return LockVideoPll0(fail);
    }

    bool LockVideoPll0(ClockFailInfo& fail) noexcept {
        WriteCc(kPllOpmodeOff, 1U);
        uint32_t last = 0;
        if (!PollCc(kPllModeOff, kPllModeLockDet, kPllModeLockDet, 1000U, &last)) {
            fail = {4U, static_cast<uint32_t>(kVenusBasePa + kVideoCcOff + kPllModeOff), last};
            return false;
        }
        uint32_t user = ReadCc(kPllUserCtlOff);
        WriteCc(kPllUserCtlOff, user | kPllUserOutMain | kPllUserOutEven);
        uint32_t mode = ReadCc(kPllModeOff);
        WriteCc(kPllModeOff, mode | kPllModeOutctrl);
        (void)ReadCc(kPllModeOff);
        return true;
    }

    void DisableVideoPll0() noexcept {
        uint32_t mode = ReadCc(kPllModeOff);
        if (mode == 0xFFFFFFFFU) return;
        WriteCc(kPllModeOff, mode & ~kPllModeOutctrl);
        uint32_t user = ReadCc(kPllUserCtlOff);
        WriteCc(kPllUserCtlOff, user & ~(kPllUserOutMain | kPllUserOutEven));
        WriteCc(kPllOpmodeOff, 0U);
        WriteCc(kPllModeOff, (mode & ~kPllModeOutctrl) | kPllModeResetN);
        (void)ReadCc(kPllModeOff);
    }

    bool SetRcg(uint32_t cmdOff, uint32_t cfgOff, uint32_t parentSel, uint32_t hidDiv,
                uint32_t ownerBit, uint32_t step, ClockFailInfo& fail) noexcept {
        uint32_t cmd = ReadCc(cmdOff);
        if (cmd == 0xFFFFFFFFU) { fail = {step, static_cast<uint32_t>(kVenusBasePa + kVideoCcOff + cmdOff), cmd}; return false; }
        const bool forced = (cmd & kRcgCmdRootEn) != 0U;
        if (!forced) {
            WriteCc(cmdOff, cmd | kRcgCmdRootEn);
            (void)PollCc(cmdOff, kRcgCmdRootOff, 0U, 500U);
        }
        uint32_t cfg = ReadCc(cfgOff);
        cfg = (cfg & ~kRcgCfgMask) | ((parentSel & 0x7U) << kRcgCfgSrcShift) | (hidDiv & 0x1FU);
        WriteCc(cfgOff, cfg);
        WriteCc(cmdOff, ReadCc(cmdOff) | kRcgCmdUpdate);
        uint32_t last = 0;
        const bool ok = PollCc(cmdOff, kRcgCmdUpdate, 0U, 500U, &last);
        if (!forced) {
            WriteCc(cmdOff, ReadCc(cmdOff) & ~kRcgCmdRootEn);
        }
        if (!ok) {
            fail = {step, static_cast<uint32_t>(kVenusBasePa + kVideoCcOff + cmdOff), last};
            return false;
        }
        if (ownerBit != 0U) m_st.ownedVideoCc |= ownerBit;
        return true;
    }
};

// ============================================================================
// 6. IRIS2_1 Halt-AXI Sequence (strictly skips AON_WRAPPER_MVP_NOC_LPI!)
// ============================================================================
template <typename Io>
inline bool VenusHaltAxiIris2_1(Io& io, uint32_t* lastLpiStatusOut = nullptr) noexcept {
    io.WriteVenus(kRegX2RpmhV6, 0x3U);
    // CRITICAL IRIS2_1 QUIRK: Do NOT touch AON_WRAPPER_MVP_NOC_LPI_CONTROL (0x0AAE0000)!
    io.WriteVenus(kRegWrapperDbgLpiCtrlV6, 0x7U);
    io.WriteVenus(kRegWrapperDbgLpiCtrlV6, 0x0U);
    uint32_t val = 0xFFFFFFFFU;
    for (uint32_t elapsed = 0; elapsed <= 500000U; elapsed += 50U) {
        val = io.ReadVenus(kRegWrapperDbgLpiStatV6);
        if (val == 0U) {
            if (lastLpiStatusOut) *lastLpiStatusOut = 0U;
            return true;
        }
        io.DelayUs(50U);
    }
    if (lastLpiStatusOut) *lastLpiStatusOut = val;
    return false;
}

} // namespace epi::venus
