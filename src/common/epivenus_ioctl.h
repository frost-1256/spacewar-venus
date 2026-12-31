// SPDX-License-Identifier: MIT
// Shared user/kernel IOCTL ABI for EpiVenus.sys (SM7325 / SC7280 Venus IRIS2_1 VPU).
#pragma once

#include <stdint.h>

#ifndef CTL_CODE
#include <winioctl.h>
#endif

#define FILE_DEVICE_EPIVENUS 0x0000800BU

#define EPIVENUS_ABI_VERSION 5U

// Device interface GUID for PnP discovery (including sandboxed GPU processes)
// {7A4E9C21-5B38-4D6F-A219-8C3E6F10B452}
#ifdef GUID_DEFINED
#ifdef __cplusplus
inline constexpr GUID GUID_DEVINTERFACE_EPIVENUS =
    {0x7A4E9C21, 0x5B38, 0x4D6F, {0xA2, 0x19, 0x8C, 0x3E, 0x6F, 0x10, 0xB4, 0x52}};
#else
static const GUID GUID_DEVINTERFACE_EPIVENUS =
    {0x7A4E9C21, 0x5B38, 0x4D6F, {0xA2, 0x19, 0x8C, 0x3E, 0x6F, 0x10, 0xB4, 0x52}};
#endif
#endif

// Core bring-up & diagnostic IOCTLs
#define IOCTL_EPIVENUS_GET_DIAG \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x800U, METHOD_BUFFERED, FILE_READ_ACCESS)

#define IOCTL_EPIVENUS_PROBE \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x801U, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

#define IOCTL_EPIVENUS_SHUTDOWN \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x802U, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

#define IOCTL_EPIVENUS_GET_INFO \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x803U, METHOD_BUFFERED, FILE_READ_ACCESS)

// Stage 1 / Stage 2 Hardware Decode Session IOCTLs (used by epivenusctl & EpiVenusMft.dll)
#define IOCTL_EPIVENUS_DEC_OPEN \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x810U, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

#define IOCTL_EPIVENUS_DEC_SUBMIT \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x811U, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

#define IOCTL_EPIVENUS_DEC_DEQUEUE \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x812U, METHOD_OUT_DIRECT, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

#define IOCTL_EPIVENUS_DEC_FLUSH \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x813U, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

#define IOCTL_EPIVENUS_DEC_CLOSE \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x814U, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

// Stage 3B Hardware Encode Session IOCTLs (additive; preserves 100% ABI v5 decode compatibility)
#define IOCTL_EPIVENUS_ENC_OPEN \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x820U, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

// Header (EPIVENUS_ENC_SUBMIT_IN) in input buffer; raw linear NV12 frame in output/direct MDL buffer.
#define IOCTL_EPIVENUS_ENC_SUBMIT \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x821U, METHOD_IN_DIRECT, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

// Header (EPIVENUS_ENC_DEQUEUE_OUT) + Annex-B bitstream in output/direct MDL buffer.
#define IOCTL_EPIVENUS_ENC_DEQUEUE \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x822U, METHOD_OUT_DIRECT, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

#define IOCTL_EPIVENUS_ENC_CLOSE \
    CTL_CODE(FILE_DEVICE_EPIVENUS, 0x823U, METHOD_BUFFERED, FILE_READ_ACCESS | FILE_WRITE_ACCESS)

// Codec IDs (matching Qualcomm HFI_VIDEO_CODEC_*)
#define EPIVENUS_CODEC_H264          0x00000002U
#define EPIVENUS_CODEC_MPEG2         0x00000010U
#define EPIVENUS_CODEC_VP8           0x00001000U
#define EPIVENUS_CODEC_HEVC          0x00002000U
#define EPIVENUS_CODEC_VP9           0x00004000U

// Submit / Dequeue frame flags
#define EPIVENUS_FRAME_EOS           0x00000001U
#define EPIVENUS_FRAME_CODECCONFIG   0x00000080U
#define EPIVENUS_FRAME_KEYFRAME      0x00000020U
#define EPIVENUS_FRAME_DATACORRUPT   0x00000008U

// High clocks require a separately verified MMCX voltage vote.
#define EPIVENUS_FORCE_OPP 0x80000000U
#define EPIVENUS_LINUX_DEBUG 0x40000000U
#define EPIVENUS_STOP_OPEN 1U
#define EPIVENUS_STOP_LOAD 2U
#define EPIVENUS_STOP_START 3U
// Optional EPIVENUS_DEC_OPEN_IN.flags bits
#define EPIVENUS_OPEN_FLAG_DECODE_ORDER 0x00000010U
#define EPIVENUS_OPEN_FLAG_UNCACHED_OPB 0x00000020U
// EPIVENUS_DEC_OPEN_OUT.flags bits
#define EPIVENUS_OPEN_OUT_DECODE_ORDER_ACTIVE    0x00000001U
#define EPIVENUS_OPEN_OUT_DECODE_ORDER_FALLBACK  0x00000002U
#define EPIVENUS_OPEN_OUT_OPB_CACHED             0x00000004U
#define EPIVENUS_OPEN_OUT_DECODE_ORDER_SUPPORTED 0x00000008U

// EPIVENUS_INFO_OUT.capFlags bits (SoC-agnostic capabilities)
#define EPIVENUS_CAP_DECODE_ORDER  0x00000001U
#define EPIVENUS_CAP_CACHED_OPB    0x00000002U
#define EPIVENUS_CAP_DIRECT_DEQ    0x00000004U
#define EPIVENUS_CAP_USER_TAG      0x00000008U
#define EPIVENUS_CAP_MULTI_SESSION 0x00000010U
#define EPIVENUS_CAP_ENCODE        0x00000020U

// Optional EPIVENUS_ENC_OPEN_IN.flags bits (in addition to EPIVENUS_FORCE_OPP / EPIVENUS_LINUX_DEBUG)
#define EPIVENUS_ENC_FLAG_CBR           0x00000001U
#define EPIVENUS_ENC_FLAG_NO_INLINE_HDR 0x00000002U
#define EPIVENUS_ENC_FLAG_WORK_MODE_1   0x00000004U
#define EPIVENUS_ENC_FLAG_NO_REQ_SYNC   0x00000008U
#define EPIVENUS_ENC_STOP_SHIFT         4U
#define EPIVENUS_ENC_STOP_MASK          0x00000070U
#define EPIVENUS_ENC_STOP_FULL          0U
#define EPIVENUS_ENC_STOP_INIT          1U
#define EPIVENUS_ENC_STOP_PROPS         2U
#define EPIVENUS_ENC_STOP_INTBUFS       3U
#define EPIVENUS_ENC_STOP_LOAD          4U
#define EPIVENUS_ENC_STOP_START         5U
#define EPIVENUS_ENC_STOP_FTB           6U
// Probe request flags
#define EPIVENUS_PROBE_CLOCKS_ONLY   0x00000001U
#define EPIVENUS_PROBE_SMMU_ONLY     0x00000002U
#define EPIVENUS_PROBE_FULL_BOOT     0x00000004U
#define EPIVENUS_PROBE_KEEP_UP       0x00000008U
#define EPIVENUS_PROBE_SKIP_MP_VAR   0x00000010U

// Live state flags
#define EPIVENUS_FLAG_MMIO_MAPPED    0x00000001U
#define EPIVENUS_FLAG_CLOCKS_ON      0x00000002U
#define EPIVENUS_FLAG_SMMU_OPEN      0x00000004U
#define EPIVENUS_FLAG_SMMU_ACTIVE    0x00000008U
#define EPIVENUS_FLAG_QUEUE_MAPPED   0x00000010U
#define EPIVENUS_FLAG_TREE_OPEN      0x00000020U
#define EPIVENUS_FLAG_PAS_BOOTED     0x00000040U
#define EPIVENUS_FLAG_MP_VAR_OK      0x00000080U
#define EPIVENUS_FLAG_CORE_BOOTED    0x00000100U
#define EPIVENUS_FLAG_HFI_READY      0x00000200U
#define EPIVENUS_FLAG_MVS0_HW_CTRL   0x00000400U
#define EPIVENUS_FLAG_SESSION_OPEN   0x00000800U

enum EpiVenusStep : uint32_t {
    EPIVENUS_STEP_NONE          = 0,
    EPIVENUS_STEP_MAP_MMIO      = 1,
    EPIVENUS_STEP_GCC_CLKS      = 2,
    EPIVENUS_STEP_TBU_CLKS      = 3,
    EPIVENUS_STEP_VIDEO_PLL0    = 4,
    EPIVENUS_STEP_IRIS_RCG      = 5,
    EPIVENUS_STEP_MVSC_GDSC     = 6,
    EPIVENUS_STEP_MVSC_CLKS     = 7,
    EPIVENUS_STEP_MVS0_GDSC     = 8,
    EPIVENUS_STEP_MVS0_CLKS     = 9,
    EPIVENUS_STEP_SMMU_OPEN     = 10,
    EPIVENUS_STEP_SMMU_MAP      = 11,
    EPIVENUS_STEP_FW_READ       = 12,
    EPIVENUS_STEP_FW_ELF        = 13,
    EPIVENUS_STEP_TREE_OPEN     = 14,
    EPIVENUS_STEP_PAS_INIT      = 15,
    EPIVENUS_STEP_PAS_MEM_SETUP = 16,
    EPIVENUS_STEP_FW_COPY       = 17,
    EPIVENUS_STEP_PAS_AUTH      = 18,
    EPIVENUS_STEP_MP_VIDEO_VAR  = 19,
    EPIVENUS_STEP_BOOT_CORE     = 20,
    EPIVENUS_STEP_HFI_SYS_INIT  = 21,
    EPIVENUS_STEP_HFI_IMG_VER   = 22,
    EPIVENUS_STEP_HFI_PROPS     = 23,
    EPIVENUS_STEP_HFI_PING      = 24,
    EPIVENUS_STEP_PC_PREP       = 25,
    EPIVENUS_STEP_HALT_AXI      = 26,
    EPIVENUS_STEP_PAS_SHUTDOWN  = 27,
    EPIVENUS_STEP_DONE          = 28,
    EPIVENUS_STEP_DEC_INIT      = 29,
    EPIVENUS_STEP_DEC_PROPS     = 30,
    EPIVENUS_STEP_DEC_INTBUFS   = 31,
    EPIVENUS_STEP_DEC_LOAD_RES  = 32,
    EPIVENUS_STEP_DEC_START     = 33,
    EPIVENUS_STEP_DEC_RECONFIG  = 34,
    EPIVENUS_STEP_DEC_ETB       = 35,
    EPIVENUS_STEP_DEC_FTB       = 36,
    EPIVENUS_STEP_DEC_FLUSH     = 37,
    EPIVENUS_STEP_DEC_STOP      = 38,
    EPIVENUS_STEP_ENC_INIT      = 39,
    EPIVENUS_STEP_ENC_PROPS     = 40,
    EPIVENUS_STEP_ENC_INTBUFS   = 41,
    EPIVENUS_STEP_ENC_LOAD_RES  = 42,
    EPIVENUS_STEP_ENC_START     = 43,
    EPIVENUS_STEP_ENC_ETB       = 44,
    EPIVENUS_STEP_ENC_FTB       = 45,
    EPIVENUS_STEP_ENC_STOP      = 46,
};

#pragma pack(push, 8)
struct EPIVENUS_PROBE_IN {
    uint32_t abiVersion;
    uint32_t flags;
    uint64_t fwCarveoutAddr;
    uint32_t fwCarveoutSize;
    uint32_t oppIndex;
    wchar_t  fwPath[260];
};

struct EPIVENUS_DIAG_OUT {
    uint32_t abiVersion;
    uint32_t structSize;
    uint32_t flags;
    uint32_t lastStep;
    uint32_t lastNtStatus;
    uint32_t lastRawError;
    uint32_t lastFailAddr;
    uint32_t lastFailVal;

    uint32_t ownedGccMask;
    uint32_t ownedVideoCcMask;
    uint32_t ownedGdscMask;
    uint32_t pll0Mode;
    uint32_t mvscGdsc;
    uint32_t mvs0Gdsc;
    uint32_t irisClkCmd;
    uint32_t irisClkCfg;

    uint32_t smmuBankCount;
    uint32_t smmuCb10Found;
    uint32_t ifaceqIova;
    uint32_t sfrIova;
    uint32_t smmuSctlrBefore;
    uint32_t smmuSctlrAfter;
    uint32_t smmuFsr;
    uint32_t reserved0;

    uint64_t fwLoadPhysAddr;
    uint32_t fwCarveoutSize;
    uint32_t fwFileSize;
    uint32_t fwMdtBytes;
    uint32_t fwLoadSegCount;
    uint32_t wrapperHwVersion;
    uint32_t sciaCmdArg0;
    uint32_t wrapperIntrStatus;
    uint32_t tzCpuStatus;

    uint32_t hfiCmdCount;
    uint32_t hfiMsgCount;
    uint32_t hfiDbgCount;
    uint32_t hfiSysInitError;
    uint32_t decCodecMask;
    uint32_t encCodecMask;
    uint32_t pingAckData;
    uint32_t pcPrepError;

    char     fwImageVersion[128];
    char     lastDbgMsg[256];
    uint32_t lastDecodeStep;
    uint32_t lastCmdType;
    uint32_t lastMsgType;
    uint32_t closeStatus;
    char     sfrMsg[128];
    uint32_t lastProperty;
    uint32_t lastPropertyArg0;
    uint32_t lastPropertyArg1;
    uint32_t lastEventId;
    uint32_t lastEventData1;
    uint32_t lastEventData2;
};

struct EPIVENUS_INFO_OUT {
    uint32_t abiVersion;
    uint32_t structSize;
    uint32_t supportedDecCodecs; // EPIVENUS_CODEC_* bitmask
    uint32_t supportedEncCodecs; // EPIVENUS_CODEC_* bitmask
    uint32_t maxWidth;
    uint32_t maxHeight;
    uint32_t capFlags;           // EPIVENUS_CAP_*
    uint32_t maxOppIndex;
    uint32_t defaultOppIndex;
    uint32_t reserved;
    char     socName[32];        // Informational only (e.g. "SM7325-IRIS2_1")
};

struct EPIVENUS_DEC_OPEN_IN {
    uint32_t abiVersion;
    uint32_t codec;       // EPIVENUS_CODEC_H264 / HEVC / VP9 / VP8 / MPEG2
    uint32_t initWidth;   // Initial hint (0 -> 1280)
    uint32_t initHeight;  // Initial hint (0 -> 720)
    uint32_t oppIndex;    // 0 by default, 2..4 require EPIVENUS_FORCE_OPP
    uint32_t flags; // optional STOP phase in low two bits
};

struct EPIVENUS_DEC_OPEN_OUT {
    uint32_t sessionId;
    uint32_t ntStatus;
    uint32_t rawError;
    uint32_t failStep;
    uint32_t width;
    uint32_t height;
    uint32_t yStride;
    uint32_t yScanlines;
    uint32_t nv12Size;
    uint32_t dpbSize;
    uint32_t dpbCount;
    uint32_t opbCount;
    uint32_t flags;        // EPIVENUS_OPEN_OUT_*
    uint32_t abiVersion;   // EPIVENUS_ABI_VERSION
    uint32_t decCodecMask; // EPIVENUS_CODEC_* supported by active VPU
    uint32_t maxWidth;
    uint32_t maxHeight;
    uint32_t reserved;
};

struct EPIVENUS_DEC_SUBMIT_IN {
    uint32_t sessionId;
    uint32_t flags;       // EPIVENUS_FRAME_EOS / CODECCONFIG
    uint64_t timestampUs;
    uint32_t dataBytes;   // Number of compressed bytes immediately following this header
    uint32_t timeoutMs;   // Wait budget for EBD + any reconfig (default 1000 ms)
    uint64_t userTag;     // Opaque 64-bit caller tag echoed verbatim on dequeued frame
    // Followed by uint8_t bitstream[dataBytes]
};

struct EPIVENUS_DEC_SUBMIT_OUT {
    uint32_t ntStatus;
    uint32_t rawError;
    uint32_t failStep;
    uint32_t reconfigCount;
    uint32_t width;
    uint32_t height;
    uint32_t yStride;
    uint32_t yScanlines;
    uint32_t nv12Size;
    uint32_t readyFrames;
    uint32_t eosReached;
    uint32_t reserved;
};

struct EPIVENUS_DEC_DEQUEUE_IN {
    uint32_t sessionId;
    uint32_t timeoutMs;
    uint32_t packTightNv12; // 1 = strip 128/32 padding into tight W*H*3/2 NV12; 0 = raw strided Venus NV12
    uint32_t reserved;
};

struct EPIVENUS_DEC_DEQUEUE_OUT {
    uint32_t ntStatus;
    uint32_t rawError;
    uint32_t hasFrame;
    uint32_t eosReached;
    uint32_t width;
    uint32_t height;
    uint32_t yStride;
    uint32_t yScanlines;
    uint32_t cropX;
    uint32_t cropY;
    uint32_t cropW;
    uint32_t cropH;
    uint64_t timestampUs;
    uint32_t flags;
    uint32_t pictureType;
    uint32_t payloadBytes; // Bytes of NV12 data immediately following this header
    uint32_t readyRemaining;
    uint64_t userTag;      // Opaque 64-bit tag echoed verbatim from matching submitted AU
    // Followed by uint8_t nv12[payloadBytes]
};

struct EPIVENUS_DEC_SESSION_ID_IN {
    uint32_t sessionId;
    uint32_t flags;
};

struct EPIVENUS_ENC_OPEN_IN {
    uint32_t abiVersion;
    uint32_t codec;       // EPIVENUS_CODEC_H264 / EPIVENUS_CODEC_HEVC
    uint32_t width;       // Visible width (even, 128..4096)
    uint32_t height;      // Visible height (even, 96..2176)
    uint32_t fps;         // Target fps (0 -> 30)
    uint32_t bitrate;     // Target bps (0 -> 4000000)
    uint32_t gopLength;   // Intra period in frames (0 -> 30)
    uint32_t oppIndex;    // 0 or 1; 2..4 require EPIVENUS_FORCE_OPP
    uint32_t flags;       // EPIVENUS_ENC_FLAG_* | EPIVENUS_FORCE_OPP | EPIVENUS_LINUX_DEBUG
    uint32_t reserved;
};

struct EPIVENUS_ENC_OPEN_OUT {
    uint32_t sessionId;
    uint32_t ntStatus;
    uint32_t rawError;
    uint32_t failStep;
    uint32_t width;
    uint32_t height;
    uint32_t yStride;
    uint32_t yScanlines;
    uint32_t inputBufSize;
    uint32_t outputBufSize;
    uint32_t flags;
    uint32_t abiVersion;
    uint32_t encCodecMask;
    uint32_t reserved;
};

struct EPIVENUS_ENC_SUBMIT_IN {
    uint32_t sessionId;
    uint32_t flags;       // EPIVENUS_FRAME_EOS / EPIVENUS_FRAME_KEYFRAME
    uint64_t timestampUs;
    uint32_t dataBytes;   // Tight linear NV12 bytes in the METHOD_IN_DIRECT buffer (0 for pure EOS)
    uint32_t timeoutMs;   // Wait budget for EBD (default 1500 ms)
    uint64_t userTag;     // Opaque 64-bit caller tag echoed on dequeued packet
};

struct EPIVENUS_ENC_DEQUEUE_IN {
    uint32_t sessionId;
    uint32_t timeoutMs;
};

struct EPIVENUS_ENC_DEQUEUE_OUT {
    uint32_t ntStatus;
    uint32_t rawError;
    uint32_t hasPacket;
    uint32_t eosReached;
    uint64_t timestampUs;
    uint32_t flags;        // EPIVENUS_FRAME_KEYFRAME / EOS / CODECCONFIG / DATACORRUPT
    uint32_t pictureType;  // HFI_PICTURE_* (I=1, P=2, B=4, IDR=8)
    uint32_t payloadBytes; // Annex-B bytes immediately following this header
    uint32_t readyRemaining;
    uint64_t userTag;
    // Followed by uint8_t bitstream[payloadBytes]
};
#pragma pack(pop)
