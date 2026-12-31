// SPDX-License-Identifier: MIT
// Relocatable ELF32 firmware parser for SM7325 Venus VPU (vpu20_1v.mbn, PAS ID 9)
// and QcTrEE PassThroughService SiP SMC command builders.
// Pure C++17 (no WDK headers) for host ASan unit testing.
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace epi::venus {

// ============================================================================
// 1. PIL Carveout Safety Constants (SM7325 / Windows qcpilEXT7325.inf)
// ============================================================================
constexpr uint32_t kVenusPasId            = 9U;
constexpr uint32_t kPageSize              = 0x1000U;
constexpr uint64_t kMaxPhysAddr32         = 0x00000000FFFFFFFFULL;

constexpr uint64_t kPilReservedBase       = 0x85800000ULL;
constexpr uint64_t kPilReservedEnd        = 0x9C700000ULL;

// Live Windows SM7325 PIL carveout map (qcpilEXT7325.inf):
//   CDSP:  [0x88900000, 0x8A700000)  (30 MiB)
//   VENUS: [0x8A700000, 0x8AC00000)  ( 5 MiB)  <-- default
//   EVA:   [0x8AC00000, 0x8B100000)  ( 5 MiB)
//   IPA:   [0x8B100000, 0x8B110000)  (64 KiB)
//   DHMS:  [0x8B200000, 0x8B800000)  ( 6 MiB, XPU excluded)
//   MPSS:  [0x8B800000, 0x9AE00000)  (246 MiB)
constexpr uint64_t kCdspCarveoutBase      = 0x88900000ULL;
constexpr uint64_t kCdspCarveoutEnd       = 0x8A700000ULL;
constexpr uint64_t kVenusCarveoutDefault  = 0x8A700000ULL;
constexpr uint32_t kVenusCarveoutSizeDef  = 0x00500000U; // 5 MiB
constexpr uint64_t kIpaCarveoutBase       = 0x8B100000ULL;
constexpr uint64_t kIpaCarveoutEnd        = 0x8B120000ULL;
constexpr uint64_t kDhmsCarveoutBase      = 0x8B200000ULL;
constexpr uint64_t kDhmsCarveoutEnd       = 0x8B800000ULL;
constexpr uint64_t kMpssCarveoutBase      = 0x8B800000ULL;
constexpr uint64_t kMpssCarveoutEnd       = 0x9AE00000ULL;

constexpr uint32_t kVenusCpStart          = 0x00000000U;
constexpr uint32_t kVenusCpSize           = 0x25800000U;
constexpr uint32_t kVenusCpNonPixStart    = 0x01000000U;
constexpr uint32_t kVenusCpNonPixSize     = 0x24800000U;

constexpr uint64_t kVenusIovaBase         = 0x25800000ULL;
constexpr uint64_t kVenusIovaSize         = 0xBA800000ULL; // 0x25800000 .. 0xE0000000
constexpr bool ValidCb10Range(uint64_t addr, uint64_t bytes) noexcept {
    return bytes && bytes <= kVenusIovaSize && addr >= kVenusIovaBase &&
           !(addr & 4095ULL) && addr - kVenusIovaBase <= kVenusIovaSize - bytes;
}


inline bool RangesOverlap(uint64_t a0, uint64_t a1, uint64_t b0, uint64_t b1) noexcept {
    return a0 < b1 && b0 < a1;
}

inline bool IsValidVenusCarveout(uint64_t addr, uint32_t size) noexcept {
    if (addr == 0ULL || size < 0x00100000U || size > 0x00800000U) return false;
    if ((addr & (kPageSize - 1U)) != 0ULL || (size & (kPageSize - 1U)) != 0U) return false;
    if (addr > kMaxPhysAddr32 || static_cast<uint64_t>(size) - 1ULL > kMaxPhysAddr32 - addr) return false;
    const uint64_t end = addr + static_cast<uint64_t>(size);
    if (addr < kPilReservedBase || end > kPilReservedEnd) return false;
    if (RangesOverlap(addr, end, kCdspCarveoutBase, kCdspCarveoutEnd)) return false;
    if (RangesOverlap(addr, end, kIpaCarveoutBase, kIpaCarveoutEnd)) return false;
    if (RangesOverlap(addr, end, kDhmsCarveoutBase, kDhmsCarveoutEnd)) return false;
    if (RangesOverlap(addr, end, kMpssCarveoutBase, kMpssCarveoutEnd)) return false;
    return true;
}

// ============================================================================
// 2. QcTrEE PassThroughService SiP SMC Constants & Builders
// ============================================================================
constexpr uint32_t kScmPasInitImage           = 0x02000201U;
constexpr uint32_t kScmPasInitImageParamId    = 0x00000082U; // 2 args: (VAL pas_id, RW meta_pa)
constexpr uint32_t kScmPasMemSetup            = 0x02000202U;
constexpr uint32_t kScmPasMemSetupParamId     = 0x00000003U; // 3 args: (VAL pas_id, VAL addr, VAL size)
constexpr uint32_t kScmPasAuthAndReset        = 0x02000205U;
constexpr uint32_t kScmPasAuthAndResetParamId = 0x00000001U; // 1 arg:  (VAL pas_id)
constexpr uint32_t kScmPasShutdown            = 0x02000206U;
constexpr uint32_t kScmPasShutdownParamId     = 0x00000001U; // 1 arg:  (VAL pas_id)
constexpr uint32_t kScmMpVideoVar             = 0x02000C08U;
constexpr uint32_t kScmMpVideoVarParamId      = 0x00000004U; // 4 args: (cp_start, cp_size, np_start, np_size)
constexpr uint32_t kScmSetRemoteState         = 0x0200010AU;
constexpr uint32_t kScmSetRemoteStateParamId  = 0x00000002U; // 2 args: (state, id)

#pragma pack(push, 1)
struct VenusSmcCall {
    uint32_t smc_id;
    uint32_t param_id;
    uint64_t args[10];
};
#pragma pack(pop)
static_assert(sizeof(VenusSmcCall) == 0x58, "QCTREE_SMC_IN ABI size");

// Encoder ARP (HFI INTERNAL_PERSIST) is the sole non-HLOS allocation.
// qcsmmu7325 VCM flags are masks, distinct from the hypervisor VMIDs.
constexpr uint32_t kCpNpVcmFlag = 0x40U;
constexpr bool ValidCpNpRange(uint64_t addr, uint64_t bytes) noexcept {
    return bytes && bytes <= kVenusCpNonPixSize && addr >= kVenusCpNonPixStart &&
        !((addr | bytes) & 4095ULL) && addr - kVenusCpNonPixStart <= kVenusCpNonPixSize - bytes;
}

// SCM MP_ASSIGN uses three individually cache-line-aligned input arrays.
struct ArpAssignment {
    uint64_t address, bytes;
    uint64_t pad0[6];
    uint32_t source;
    uint32_t pad1[15];
    uint32_t destination, permissions;
    uint64_t context;
    uint32_t contextSize, reserved;
};
static_assert(offsetof(ArpAssignment, source) == 64 && offsetof(ArpAssignment, destination) == 128 &&
              sizeof(ArpAssignment) == 152, "MP_ASSIGN descriptor ABI");

// Ownership can change only after mapping, and return only after unback.
// Mark pending before entering SCM, since a failed transport may lose the reply.
constexpr bool ArpTransitionAllowed(bool backed, bool needsReclaim, bool reclaim) noexcept {
    return needsReclaim == reclaim && backed != reclaim;
}

inline bool BuildArpAssignment(uint64_t pa, uint32_t size, uint64_t descPa, bool reclaim,
                               ArpAssignment& desc, VenusSmcCall& smc) noexcept {
    desc = {};
    smc = {};
    if (!pa || !descPa || !size || ((pa | size | descPa) & 4095ULL) ||
        pa > kMaxPhysAddr32 || size - 1ULL > kMaxPhysAddr32 - pa || descPa > kMaxPhysAddr32 ||
        (descPa >= pa && descPa < pa + size)) return false;
    desc.address = pa;
    desc.bytes = size;
    desc.source = reclaim ? 11U : 3U;
    desc.destination = reclaim ? 3U : 11U;
    desc.permissions = reclaim ? 7U : 6U; // HLOS RWX / CP_NON_PIXEL RW
    smc.smc_id = 0x02000C16U;
    smc.param_id = 0x1117U;
    smc.args[0] = descPa;
    smc.args[1] = 16U;
    smc.args[2] = descPa + offsetof(ArpAssignment, source);
    smc.args[3] = 4U;
    smc.args[4] = descPa + offsetof(ArpAssignment, destination);
    smc.args[5] = 24U;
    return true;
}

inline bool BuildPasInitImageSmc(uint32_t pasId, uint64_t metaPa, VenusSmcCall& out) noexcept {
    memset(&out, 0, sizeof(out));
    if (pasId == 0U || metaPa == 0ULL || metaPa > kMaxPhysAddr32) return false;
    out.smc_id   = kScmPasInitImage;
    out.param_id = kScmPasInitImageParamId;
    out.args[0]  = pasId;
    out.args[1]  = metaPa;
    return true;
}

inline bool BuildPasMemSetupSmc(uint32_t pasId, uint64_t loadPa, uint32_t size, VenusSmcCall& out) noexcept {
    memset(&out, 0, sizeof(out));
    if (pasId == 0U || !IsValidVenusCarveout(loadPa, size)) return false;
    out.smc_id   = kScmPasMemSetup;
    out.param_id = kScmPasMemSetupParamId;
    out.args[0]  = pasId;
    out.args[1]  = loadPa;
    out.args[2]  = size;
    return true;
}

inline void BuildPasAuthResetSmc(uint32_t pasId, VenusSmcCall& out) noexcept {
    memset(&out, 0, sizeof(out));
    out.smc_id   = kScmPasAuthAndReset;
    out.param_id = kScmPasAuthAndResetParamId;
    out.args[0]  = pasId;
}

inline void BuildPasShutdownSmc(uint32_t pasId, VenusSmcCall& out) noexcept {
    memset(&out, 0, sizeof(out));
    out.smc_id   = kScmPasShutdown;
    out.param_id = kScmPasShutdownParamId;
    out.args[0]  = pasId;
}

inline void BuildMpVideoVarSmc(uint32_t cpStart, uint32_t cpSize, uint32_t cpNonPixStart, uint32_t cpNonPixSize,
                               VenusSmcCall& out) noexcept {
    memset(&out, 0, sizeof(out));
    out.smc_id   = kScmMpVideoVar;
    out.param_id = kScmMpVideoVarParamId;
    out.args[0]  = cpStart;
    out.args[1]  = cpSize;
    out.args[2]  = cpNonPixStart;
    out.args[3]  = cpNonPixSize;
}

inline void BuildSetRemoteStateSmc(uint32_t state, uint32_t id, VenusSmcCall& out) noexcept {
    memset(&out, 0, sizeof(out));
    out.smc_id   = kScmSetRemoteState;
    out.param_id = kScmSetRemoteStateParamId;
    out.args[0]  = state;
    out.args[1]  = id;
}

// ============================================================================
// 3. ELF32 Relocatable Parser for vpu20_1v.mbn (EM_XTENSA = 0x5E)
// ============================================================================
enum class VenusElfStatus : uint32_t {
    Ok = 0,
    TooSmall,
    BadMagic,
    BadMachine,
    BadPhdrTable,
    NoHashSegment,
    NoLoadSegments,
    SegmentOutOfBounds,
    CarveoutOverflow,
};

struct VenusLoadSeg {
    uint32_t fileOff;
    uint32_t fileSz;
    uint32_t memSz;
    uint32_t relOffset; // relative to minPaddr
};

constexpr uint32_t kMaxVenusLoadSegs = 32U;

struct ParsedVenusElf {
    uint32_t entry;
    uint32_t ehdrPhdrBytes;  // PH[0].filesz (e.g. 0x2B4)
    uint32_t hashOff;        // PH[1].offset (e.g. 0x1000)
    uint32_t hashBytes;      // PH[1].filesz (e.g. 0x1CD0)
    uint32_t mdtBytes;       // ehdrPhdrBytes + hashBytes (8,068 B)
    uint32_t minPaddr;       // e.g. 0x0F500000
    uint32_t totalSpan;      // aligned span (0x00500000)
    uint32_t loadSegCount;
    VenusLoadSeg segs[kMaxVenusLoadSegs];
};

inline uint16_t ReadLe16(const uint8_t* p) noexcept {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t ReadLe32(const uint8_t* p) noexcept {
    return static_cast<uint32_t>(p[0])
         | (static_cast<uint32_t>(p[1]) << 8)
         | (static_cast<uint32_t>(p[2]) << 16)
         | (static_cast<uint32_t>(p[3]) << 24);
}

inline VenusElfStatus ParseVenusElf32(const uint8_t* buf, uint32_t bufSize, uint32_t carveoutSize,
                                      ParsedVenusElf& out) noexcept {
    memset(&out, 0, sizeof(out));
    if (!buf || bufSize < 52U) return VenusElfStatus::TooSmall;
    if (buf[0] != 0x7FU || buf[1] != 'E' || buf[2] != 'L' || buf[3] != 'F' || buf[4] != 1U || buf[5] != 1U) {
        return VenusElfStatus::BadMagic;
    }
    const uint16_t eMachine = ReadLe16(buf + 18U);
    if (eMachine != 0x5EU) return VenusElfStatus::BadMachine; // EM_XTENSA

    out.entry = ReadLe32(buf + 24U);
    const uint32_t ePhoff     = ReadLe32(buf + 28U);
    const uint16_t ePhentsize = ReadLe16(buf + 42U);
    const uint16_t ePhnum     = ReadLe16(buf + 44U);
    if (ePhentsize != 32U || ePhnum < 3U || ePhnum > 64U) return VenusElfStatus::BadPhdrTable;
    const uint64_t phEnd = static_cast<uint64_t>(ePhoff) + static_cast<uint64_t>(ePhnum) * 32ULL;
    if (phEnd > bufSize) return VenusElfStatus::BadPhdrTable;

    // PH[0]: ELF header + Phdr table; PH[1]: QCOM MBN hash segment (type=0, flags bit 0x02200000)
    const uint32_t ph0Off = ReadLe32(buf + ePhoff + 4U);
    const uint32_t ph0Fsz = ReadLe32(buf + ePhoff + 16U);
    if (ph0Off != 0U || ph0Fsz < phEnd || ph0Fsz > bufSize) return VenusElfStatus::BadPhdrTable;
    out.ehdrPhdrBytes = ph0Fsz;

    bool foundHash = false;
    uint32_t minPa = 0xFFFFFFFFU;
    uint32_t maxPa = 0U;
    uint32_t loadIdx[kMaxVenusLoadSegs];
    uint32_t loadCount = 0U;

    for (uint16_t i = 1U; i < ePhnum; ++i) {
        const uint8_t* ph = buf + ePhoff + static_cast<uint32_t>(i) * 32U;
        const uint32_t pType   = ReadLe32(ph + 0U);
        const uint32_t pOffset = ReadLe32(ph + 4U);
        const uint32_t pPaddr  = ReadLe32(ph + 12U);
        const uint32_t pFilesz = ReadLe32(ph + 16U);
        const uint32_t pMemsz  = ReadLe32(ph + 20U);
        const uint32_t pFlags  = ReadLe32(ph + 24U);

        // QCOM hash segment: pType == PT_NULL (0) and ((pFlags >> 24) & 0x7) == 2 (MI_PBT_HASH_SEGMENT)
        if (!foundHash && pType == 0U && ((pFlags >> 24) & 0x7U) == 2U && pFilesz > 0U) {
            if (static_cast<uint64_t>(pOffset) + pFilesz > bufSize) return VenusElfStatus::SegmentOutOfBounds;
            out.hashOff   = pOffset;
            out.hashBytes = pFilesz;
            foundHash = true;
            continue;
        }
        if (pType != 1U || pMemsz == 0U) continue; // PT_LOAD with non-zero memsz
        if (pFilesz > pMemsz) return VenusElfStatus::SegmentOutOfBounds;
        if (static_cast<uint64_t>(pOffset) + pFilesz > bufSize) return VenusElfStatus::SegmentOutOfBounds;
        if (static_cast<uint64_t>(pPaddr) + pMemsz > 0xFFFFFFFFULL) return VenusElfStatus::CarveoutOverflow;
        if (loadCount >= kMaxVenusLoadSegs) return VenusElfStatus::BadPhdrTable;

        if (pPaddr < minPa) minPa = pPaddr;
        if (pPaddr + pMemsz > maxPa) maxPa = pPaddr + pMemsz;
        loadIdx[loadCount++] = i;
    }

    if (!foundHash) return VenusElfStatus::NoHashSegment;
    if (loadCount == 0U || minPa >= maxPa) return VenusElfStatus::NoLoadSegments;

    const uint32_t rawSpan = maxPa - minPa;
    const uint32_t alignedSpan = (rawSpan + (kPageSize - 1U)) & ~(kPageSize - 1U);
    if (alignedSpan > carveoutSize) return VenusElfStatus::CarveoutOverflow;

    out.mdtBytes     = out.ehdrPhdrBytes + out.hashBytes;
    out.minPaddr     = minPa;
    out.totalSpan    = alignedSpan;
    out.loadSegCount = loadCount;

    for (uint32_t k = 0U; k < loadCount; ++k) {
        const uint8_t* ph = buf + ePhoff + loadIdx[k] * 32U;
        out.segs[k].fileOff   = ReadLe32(ph + 4U);
        out.segs[k].fileSz    = ReadLe32(ph + 16U);
        out.segs[k].memSz     = ReadLe32(ph + 20U);
        out.segs[k].relOffset = ReadLe32(ph + 12U) - minPa;
    }
    return VenusElfStatus::Ok;
}

inline bool AssembleVenusMdt(const uint8_t* elfBuf, const ParsedVenusElf& parsed,
                             uint8_t* dst, uint32_t dstCap) noexcept {
    if (!elfBuf || !dst || parsed.mdtBytes == 0U || parsed.mdtBytes > dstCap) return false;
    memcpy(dst, elfBuf, parsed.ehdrPhdrBytes);
    memcpy(dst + parsed.ehdrPhdrBytes, elfBuf + parsed.hashOff, parsed.hashBytes);
    return true;
}

// Writes all PT_LOAD segments into a zeroed carveout using a 32-bit aligned writer (safe for MMIO/uncached RAM).
template <typename Write32Fn>
inline bool CopyVenusLoadSegments32(const uint8_t* elfBuf, const ParsedVenusElf& parsed,
                                    uint32_t carveoutSize, Write32Fn&& write32) noexcept {
    if (!elfBuf || parsed.totalSpan > carveoutSize) return false;
    // Zero entire span in 32-bit stores first (covers BSS and inter-segment gaps)
    for (uint32_t off = 0U; off < parsed.totalSpan; off += 4U) {
        write32(off, 0U);
    }
    for (uint32_t k = 0U; k < parsed.loadSegCount; ++k) {
        const auto& s = parsed.segs[k];
        if (s.fileSz == 0U) continue;
        if ((s.relOffset & 3U) != 0U) return false;
        const uint8_t* src = elfBuf + s.fileOff;
        uint32_t i = 0U;
        for (; i + 4U <= s.fileSz; i += 4U) {
            write32(s.relOffset + i, ReadLe32(src + i));
        }
        if (i < s.fileSz) {
            uint32_t tail = 0U;
            for (uint32_t b = 0U; i + b < s.fileSz; ++b) {
                tail |= static_cast<uint32_t>(src[i + b]) << (b * 8U);
            }
            write32(s.relOffset + i, tail);
        }
    }
    return true;
}

} // namespace epi::venus
