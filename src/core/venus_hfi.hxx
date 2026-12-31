// SPDX-License-Identifier: MIT
// Qualcomm Venus HFI v6 (IRIS2_1 / SM7325) shared-memory IFACEQ ring buffer,
// system + video decoder session packet codec, and NV12/UBWC buffer sizing formulas.
// Pure C++17 (no WDK headers) for x64 ASan host testing and ARM64 KMDF kernel use.
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace epi::venus::hfi {

// ============================================================================
// 1. Shared Queue Geometry (exact match to Linux hfi_venus.c & vpu20_1v.mbn)
// ============================================================================
constexpr uint32_t kIfaceqNum              = 3U;
constexpr uint32_t kIfaceqCmdIdx           = 0U;
constexpr uint32_t kIfaceqMsgIdx           = 1U;
constexpr uint32_t kIfaceqDbgIdx           = 2U;

constexpr uint32_t kIfaceqDfltQhdr         = 0x01010000U;
constexpr uint32_t kHostToCtrlCmdQ         = 0U;
constexpr uint32_t kCtrlToHostMsgQ         = 1U;
constexpr uint32_t kCtrlToHostDbgQ         = 2U;

constexpr uint32_t kIfaceqMaxPktSize       = 1024U;
constexpr uint32_t kIfaceqMaxBufCount      = 50U;
constexpr uint32_t kIfaceqMaxClients       = 16U;
constexpr uint32_t kIfaceqQueueSize        = kIfaceqMaxPktSize * kIfaceqMaxBufCount * kIfaceqMaxClients; // 819,200 B (0xC8000)
constexpr uint32_t kIfaceqQueueDwords      = kIfaceqQueueSize / 4U;
constexpr uint32_t kIfaceqVarHugePktSize   = 1024U * 12U;

#pragma pack(push, 4)
struct QueueTableHeader {
    uint32_t version;
    uint32_t size;
    uint32_t qhdr0_offset;
    uint32_t qhdr_size;
    uint32_t num_q;
    uint32_t num_active_q;
};

struct QueueHeader {
    uint32_t status;
    uint32_t start_addr;
    uint32_t type;
    uint32_t q_size;
    uint32_t pkt_size;
    uint32_t pkt_drop_cnt;
    uint32_t rx_wm;
    uint32_t tx_wm;
    uint32_t rx_req;
    uint32_t tx_req;
    uint32_t rx_irq_status;
    uint32_t tx_irq_status;
    uint32_t read_idx;
    uint32_t write_idx;
};
#pragma pack(pop)

static_assert(sizeof(QueueTableHeader) == 24U, "QueueTableHeader size");
static_assert(sizeof(QueueHeader) == 56U, "QueueHeader size");

constexpr uint32_t kIfaceqTableSize   = sizeof(QueueTableHeader) + sizeof(QueueHeader) * kIfaceqNum; // 192 B
constexpr uint32_t kQueueRawSize      = kIfaceqTableSize + kIfaceqQueueSize * kIfaceqNum;
constexpr uint32_t kAlignedQueueSize  = (kQueueRawSize + 0xFFFU) & ~0xFFFU; // 0x259000
constexpr uint32_t kSfrSize           = 0x1000U;
constexpr uint32_t kSharedQSize       = 0x00300000U; // 3 MiB

// ============================================================================
// 2. HFI v6 Constants (Commands, Messages, Properties, Buffers, Flags, Events)
// ============================================================================
constexpr uint32_t kErrNone                        = 0x0U;
constexpr uint32_t kErrSessionUnsupportedProperty  = 0x1007U;
constexpr uint32_t kErrSessionUnsupportedSetting   = 0x1008U;

// Session domains
constexpr uint32_t kSessionTypeEnc                 = 1U;
constexpr uint32_t kSessionTypeDec                 = 2U;

// Commands
constexpr uint32_t kCmdSysInit                     = 0x00010001U;
constexpr uint32_t kCmdSysPcPrep                   = 0x00010002U;
constexpr uint32_t kCmdSysSetProperty              = 0x00010005U;
constexpr uint32_t kCmdSysGetProperty              = 0x00010006U;
constexpr uint32_t kCmdSysSessionInit              = 0x00010007U;
constexpr uint32_t kCmdSysSessionEnd               = 0x00010008U;
constexpr uint32_t kCmdSysPing                     = 0x00210002U;

constexpr uint32_t kCmdSessionSetProperty          = 0x00011001U;
constexpr uint32_t kCmdSessionSetBuffers           = 0x00011002U;
constexpr uint32_t kCmdSessionLoadResources        = 0x00211001U;
constexpr uint32_t kCmdSessionStart                = 0x00211002U;
constexpr uint32_t kCmdSessionStop                 = 0x00211003U;
constexpr uint32_t kCmdSessionEmptyBuffer          = 0x00211004U;
constexpr uint32_t kCmdSessionFillBuffer           = 0x00211005U;
constexpr uint32_t kCmdSessionFlush                = 0x00211008U;
constexpr uint32_t kCmdSessionGetProperty          = 0x00211009U;
constexpr uint32_t kCmdSessionReleaseBuffers       = 0x0021100BU;
constexpr uint32_t kCmdSessionReleaseResources     = 0x0021100CU;
constexpr uint32_t kCmdSessionContinue             = 0x0021100DU;

// Messages
constexpr uint32_t kMsgSysInit                     = 0x00020001U;
constexpr uint32_t kMsgSysPcPrep                   = 0x00020002U;
constexpr uint32_t kMsgSysDebug                    = 0x00020004U;
constexpr uint32_t kMsgSysSessionInit              = 0x00020006U;
constexpr uint32_t kMsgSysSessionEnd               = 0x00020007U;
constexpr uint32_t kMsgSysIdle                     = 0x00020008U;
constexpr uint32_t kMsgSysCov                      = 0x00020009U;
constexpr uint32_t kMsgSysPropertyInfo             = 0x0002000AU;
constexpr uint32_t kMsgEventNotify                 = 0x00021001U;
constexpr uint32_t kMsgSysPingAck                  = 0x00220002U;
constexpr uint32_t kMsgSessionLoadResources        = 0x00221001U;
constexpr uint32_t kMsgSessionStart                = 0x00221002U;
constexpr uint32_t kMsgSessionStop                 = 0x00221003U;
constexpr uint32_t kMsgSessionFlush                = 0x00221006U;
constexpr uint32_t kMsgSessionEmptyBuffer          = 0x00221007U;
constexpr uint32_t kMsgSessionFillBuffer           = 0x00221008U;
constexpr uint32_t kMsgSessionPropertyInfo         = 0x00221009U;
constexpr uint32_t kMsgSessionReleaseResources     = 0x0022100AU;
constexpr uint32_t kMsgSessionReleaseBuffers       = 0x0022100CU;

// Events
constexpr uint32_t kEventSysError                  = 0x00000001U;
constexpr uint32_t kEventSessionError              = 0x00000002U;
constexpr uint32_t kEventSeqChangedSufficient      = 0x01000001U;
constexpr uint32_t kEventSeqChangedInsufficient    = 0x01000002U;
constexpr uint32_t kEventSessionSeqChanged         = 0x01000003U;
constexpr uint32_t kEventSessionPropChanged        = 0x01000004U;
constexpr uint32_t kEventReleaseBufferRef          = 0x01000006U;

// System & Session Properties
constexpr uint32_t kVideoArchOx                    = 0x1U;
constexpr uint32_t kPropSysDebugConfig             = 0x1U;
constexpr uint32_t kPropSysCodecPowerPlaneCtrl     = 0x5U;
constexpr uint32_t kPropSysImageVersion            = 0x6U;
constexpr uint32_t kPropSysUbwcConfig              = 0x8U;

constexpr uint32_t kPropParamFrameSize             = 0x00001001U;
constexpr uint32_t kPropParamUncompPlaneActualInfo = 0x00001002U;
constexpr uint32_t kPropParamUncompFmtSelect       = 0x00001003U;
constexpr uint32_t kPropParamProfileLevelCurrent   = 0x00001005U;
constexpr uint32_t kPropParamCodecSupported        = 0x00001009U;
constexpr uint32_t kPropParamWorkMode              = 0x00001015U;
constexpr uint32_t kPropParamWorkRoute             = 0x00001017U;
constexpr uint32_t kPropConfigFrameRate            = 0x00002001U;
constexpr uint32_t kPropConfigVideoCoresUsage      = 0x00002002U;

constexpr uint32_t kPropParamBufferCountActual     = 0x00201001U;
constexpr uint32_t kPropParamPlaneConstraints      = 0x00201002U;
constexpr uint32_t kPropParamBufferAllocMode       = 0x00201008U;
constexpr uint32_t kPropParamBufferSizeActual      = 0x0020100CU;
constexpr uint32_t kPropConfigBufferRequirements   = 0x00202001U;

constexpr uint32_t kPropParamVdecConcealColor = 0x01003002U;
constexpr uint32_t kPropParamVdecMultiStream       = 0x01003001U;
constexpr uint32_t kPropParamVdecPixelBitDepth     = 0x01003007U;
constexpr uint32_t kPropParamVdecPicStruct         = 0x01003009U;
constexpr uint32_t kPropParamVdecColourSpace       = 0x0100300AU;
constexpr uint32_t kPropParamVdecEnableSuffSeqChg  = 0x0100300BU;
constexpr uint32_t kPropParamVdecOutputOrder       = 0x01203005U;
constexpr uint32_t kPropParamVdecDpbCounts         = 0x0120300EU;
constexpr uint32_t kPropConfigVdecEntropy          = 0x01204004U;
constexpr uint32_t kPropParamCropOffsets           = 0x0700000EU;

// Encoder properties (Linux hfi_helper.h, HFI v6 / IRIS2_1)
// Note: MAX_BITRATE (0x02006007), SESSION_QP (0x02005006) & SESSION_QP_RANGE (0x02005008)
// are NOT implemented on Venus 4xx/6xx; use SESSION_QP_RANGE_V2 (0x02005009).
constexpr uint32_t kPropParamVencH264EntropyControl  = 0x02005002U;
constexpr uint32_t kPropParamVencH264DeblockControl  = 0x02005003U;
constexpr uint32_t kPropParamVencRateControl         = 0x02005004U;
constexpr uint32_t kPropParamVencSessionQpRangeV2    = 0x02005009U;
constexpr uint32_t kPropParamVencH264GenerateAudNal  = 0x02005016U;
constexpr uint32_t kPropParamVencLtrMode             = 0x0200501CU;
constexpr uint32_t kPropParamVencH264VuiTimingInfo   = 0x0200501EU;
constexpr uint32_t kPropParamVencMaxNumBFrames       = 0x02005020U;
constexpr uint32_t kPropParamVencH264Transform8x8    = 0x02005025U;
constexpr uint32_t kPropConfigVencTargetBitrate      = 0x02006001U;
constexpr uint32_t kPropConfigVencIdrPeriod          = 0x02006002U;
constexpr uint32_t kPropConfigVencIntraPeriod        = 0x02006003U;
constexpr uint32_t kPropConfigVencRequestSyncFrame   = 0x02006004U;
constexpr uint32_t kPropConfigVencSyncFrameSeqHeader = 0x02006008U;

constexpr uint32_t kRateControlOff                 = 0x01000001U;
constexpr uint32_t kRateControlVbrVfr              = 0x01000002U;
constexpr uint32_t kRateControlVbrCfr              = 0x01000003U;
constexpr uint32_t kRateControlCbrVfr              = 0x01000004U;
constexpr uint32_t kRateControlCbrCfr              = 0x01000005U;
constexpr uint32_t kRateControlCq                  = 0x01000008U;

constexpr uint32_t kH264ProfileBaseline            = 0x00000001U;
constexpr uint32_t kH264ProfileMain                = 0x00000002U;
constexpr uint32_t kH264ProfileHigh                = 0x00000004U;
constexpr uint32_t kH264Level31                    = 0x00000200U;
constexpr uint32_t kH264Level4                     = 0x00000800U;
constexpr uint32_t kH264Level41                    = 0x00001000U;
constexpr uint32_t kH264Level42                    = 0x00002000U;
constexpr uint32_t kH264Level5                     = 0x00004000U;
constexpr uint32_t kH264Level51                    = 0x00008000U;

constexpr uint32_t kHevcProfileMain                = 0x00000001U;
constexpr uint32_t kHevcLevel4                     = 0x00000020U;
constexpr uint32_t kHevcLevel41                    = 0x00000040U;
constexpr uint32_t kHevcLevel5                     = 0x00000080U;
constexpr uint32_t kHevcLevel51                    = 0x00000100U;
constexpr uint32_t kHevcTierMain                   = 0x00000001U;

constexpr uint32_t kH264EntropyCavlc               = 0x00000001U;
constexpr uint32_t kH264EntropyCabac               = 0x00000002U;
constexpr uint32_t kH264CabacModel0                = 0x00000001U;
constexpr uint32_t kH264DbModeDisable              = 0x00000001U;
constexpr uint32_t kH264DbModeSkipSliceBoundary    = 0x00000002U;
constexpr uint32_t kH264DbModeAllBoundary          = 0x00000003U;

constexpr uint32_t kLtrModeDisable                 = 0x00000000U;
constexpr uint32_t kPictureI                       = 0x00000001U;
constexpr uint32_t kPictureP                       = 0x00000002U;
constexpr uint32_t kPictureB                       = 0x00000004U;
constexpr uint32_t kPictureIdr                     = 0x00000008U;

constexpr uint32_t kIris2EncPersistSize            = 204800U;

constexpr uint32_t kOutputOrderDisplay             = 0x01000001U;
constexpr uint32_t kOutputOrderDecode              = 0x01000002U;

// Buffer Types (HFI v6)
constexpr uint32_t kBufInput                       = 0x1U;
constexpr uint32_t kBufOutput                      = 0x2U; // DPB (NV12_UBWC)
constexpr uint32_t kBufOutput2                     = 0x3U; // OPB (Linear NV12)
constexpr uint32_t kBufInternalPersist             = 0x4U;
constexpr uint32_t kBufInternalPersist1            = 0x5U;
constexpr uint32_t kBufInternalScratch             = 0x6U;
constexpr uint32_t kBufInternalScratch1            = 0x7U;
constexpr uint32_t kBufInternalScratch2            = 0x8U;

constexpr uint32_t kBufModeDynamic                 = 0x01000003U;
constexpr uint32_t kFlushInput                     = 0x01000001U;
constexpr uint32_t kFlushOutput                    = 0x01000002U;
constexpr uint32_t kFlushOutput2                   = 0x01000003U;
constexpr uint32_t kFlushAll                       = 0x01000004U;

constexpr uint32_t kColorFmtNv12                   = 0x0002U;
constexpr uint32_t kColorFmtNv12Ubwc               = 0x8002U;

constexpr uint32_t kBufFlagEos                     = 0x00000001U;
constexpr uint32_t kBufFlagDataCorrupt             = 0x00000008U;
constexpr uint32_t kBufFlagEndOfFrame              = 0x00000010U;
constexpr uint32_t kBufFlagSyncFrame               = 0x00000020U;
constexpr uint32_t kBufFlagCodecConfig             = 0x00000080U;
constexpr uint32_t kBufFlagTimestampInvalid        = 0x00000100U;
constexpr uint32_t kBufFlagReadOnly                = 0x00000200U;

// Linux hfi_helper.h names the low three bits LOW/MEDIUM/HIGH.
// Keep the requested 0x07 bring-up mask distinct from Linux ERROR/FATAL.
constexpr uint32_t kDebugMsgHigh = 0x04U;
constexpr uint32_t kDebugMsgError = 0x08U;
constexpr uint32_t kDebugMsgFatal = 0x10U;
constexpr uint32_t kDebugBringupMask = 0x03U | kDebugMsgHigh;
constexpr uint32_t kDebugLinuxMask = kDebugMsgHigh | kDebugMsgError | kDebugMsgFatal;
constexpr uint32_t kDebugModeQueue                 = 0x00000001U;

constexpr uint32_t kCodecH264                      = 0x00000002U;
constexpr uint32_t kCodecMpeg2                     = 0x00000010U;
constexpr uint32_t kCodecVp8                       = 0x00001000U;
constexpr uint32_t kCodecHevc                      = 0x00002000U;
constexpr uint32_t kCodecVp9                       = 0x00004000U;

// ============================================================================
// 3. NV12 / NV12_UBWC Exact Buffer Sizing Formulas (Linux venus/helpers.c)
// ============================================================================
constexpr uint32_t AlignUp(uint32_t v, uint32_t a) noexcept {
    return (v + (a - 1U)) & ~(a - 1U);
}
constexpr uint32_t DivRoundUp(uint32_t n, uint32_t d) noexcept {
    return (n + d - 1U) / d;
}

struct Nv12Geometry {
    uint32_t width;
    uint32_t height;
    uint32_t yStride;
    uint32_t yScanlines;
    uint32_t uvStride;
    uint32_t uvScanlines;
    uint32_t yPlaneBytes;
    uint32_t uvPlaneBytes;
    uint32_t totalBytes;
};

inline Nv12Geometry CalcNv12Linear(uint32_t width, uint32_t height) noexcept {
    Nv12Geometry g{};
    g.width        = width;
    g.height       = height;
    g.yStride      = AlignUp(width, 128U);
    g.uvStride     = AlignUp(width, 128U);
    g.yScanlines   = AlignUp(height, 32U);
    g.uvScanlines  = AlignUp((height + 1U) >> 1, 16U);
    g.yPlaneBytes  = g.yStride * g.yScanlines;
    g.uvPlaneBytes = g.uvStride * g.uvScanlines;
    g.totalBytes   = AlignUp(g.yPlaneBytes + g.uvPlaneBytes, 4096U);
    return g;
}

inline uint32_t CalcNv12UbwcSize(uint32_t width, uint32_t height) noexcept {
    const uint32_t yMetaStride  = AlignUp(DivRoundUp(width, 32U), 64U);
    const uint32_t yMetaPlane   = AlignUp(yMetaStride * AlignUp(DivRoundUp(height, 8U), 16U), 4096U);
    const uint32_t yStride      = AlignUp(width, 128U);
    const uint32_t yPlane       = AlignUp(yStride * AlignUp(height, 32U), 4096U);
    const uint32_t uvMetaStride = AlignUp(DivRoundUp(width / 2U, 16U), 64U);
    const uint32_t uvMetaPlane  = AlignUp(uvMetaStride * AlignUp(DivRoundUp(height / 2U, 8U), 16U), 4096U);
    const uint32_t uvStride     = AlignUp(width, 128U);
    const uint32_t uvPlane      = AlignUp(uvStride * AlignUp(height / 2U, 32U), 4096U);
    const uint32_t extra        = (16384U > yStride * 48U) ? 16384U : (yStride * 48U);
    return AlignUp(yMetaPlane + yPlane + uvMetaPlane + uvPlane + extra, 4096U);
}

// ============================================================================
// 4. HFI Packet Structures (System + Session Decode)
// ============================================================================
#pragma pack(push, 4)
struct PktHdr {
    uint32_t size;
    uint32_t pkt_type;
};

struct SessionHdrPkt {
    PktHdr   hdr;
    uint32_t session_id;
};

struct SysInitPkt { PktHdr hdr; uint32_t arch_type; };
struct SysPcPrepPkt { PktHdr hdr; };
struct SysPingPkt { PktHdr hdr; uint32_t client_data; };
struct SysGetPropertyPkt { PktHdr hdr; uint32_t num_properties; uint32_t property; };
struct SysSetDebugConfigPkt { PktHdr hdr; uint32_t num_properties; uint32_t property; uint32_t config; uint32_t mode; };
struct SysSetEnablePkt { PktHdr hdr; uint32_t num_properties; uint32_t property; uint32_t enable; };

struct UbwcConfig {
    uint32_t size;
    uint32_t packet_type;
    uint32_t override_bits;
    uint32_t max_channels;
    uint32_t mal_length;
    uint32_t highest_bank_bit;
    uint32_t bank_swzl_level;
    uint32_t bank_spreading;
    uint32_t reserved[2];
};

struct SysSetUbwcConfigPkt {
    PktHdr     hdr;
    uint32_t   num_properties;
    uint32_t   property;
    UbwcConfig ubwc;
};

struct SessionInitPkt {
    SessionHdrPkt shdr;
    uint32_t      session_domain;
    uint32_t      session_codec;
};

struct SessionSimpleCmdPkt {
    SessionHdrPkt shdr;
};

struct SessionFlushPkt {
    SessionHdrPkt shdr;
    uint32_t      flush_type;
};

struct SessionGetPropertyPkt {
    SessionHdrPkt shdr;
    uint32_t      num_properties;
    uint32_t      property;
};

struct SessionSetProp1U32Pkt {
    SessionHdrPkt shdr;
    uint32_t      num_properties;
    uint32_t      property;
    uint32_t      val0;
};

struct SessionSetProp2U32Pkt {
    SessionHdrPkt shdr;
    uint32_t      num_properties;
    uint32_t      property;
    uint32_t      val0;
    uint32_t      val1;
};

struct SessionSetProp3U32Pkt {
    SessionHdrPkt shdr;
    uint32_t      num_properties;
    uint32_t      property;
    uint32_t      val0;
    uint32_t      val1;
    uint32_t      val2;
};

struct SessionSetFrameSizePkt {
    SessionHdrPkt shdr;
    uint32_t      num_properties;
    uint32_t      property;
    uint32_t      buffer_type;
    uint32_t      width;
    uint32_t      height;
};

// Venus 3xx/4xx/6xx uses hfi_multi_stream_3x (buffer_type + enable only, no width/height).
struct SessionSetMultiStreamPkt {
    SessionHdrPkt shdr;
    uint32_t      num_properties;
    uint32_t      property;
    uint32_t      buffer_type;
    uint32_t      enable;
};

struct PlaneConstraints {
    uint32_t stride_multiples;
    uint32_t max_stride;
    uint32_t min_plane_buffer_height_multiple;
    uint32_t buffer_alignment;
};

struct SessionSetPlaneConstraintsPkt {
    SessionHdrPkt    shdr;
    uint32_t         num_properties;
    uint32_t         property;
    uint32_t         buffer_type;
    uint32_t         num_planes;
    PlaneConstraints plane[2];
};

struct PlaneActualInfo {
    int32_t  actual_stride;
    uint32_t actual_plane_buffer_height;
};

struct SessionSetPlaneActualInfoPkt {
    SessionHdrPkt   shdr;
    uint32_t        num_properties;
    uint32_t        property;
    uint32_t        buffer_type;
    uint32_t        num_planes;
    PlaneActualInfo plane[2];
};

struct QuantizationV2 {
    uint32_t qp_packed;
    uint32_t layer_id;
    uint32_t enable;
    uint32_t reserved[3];
};

struct SessionSetQpRangeV2Pkt {
    SessionHdrPkt  shdr;
    uint32_t       num_properties;
    uint32_t       property;
    QuantizationV2 min_qp;
    QuantizationV2 max_qp;
    uint32_t       reserved[4];
};

struct SessionSetNoArgPropPkt {
    SessionHdrPkt shdr;
    uint32_t      num_properties;
    uint32_t      property;
};

struct SessionEmptyBufferUncompressedPkt {
    SessionHdrPkt shdr;
    uint32_t      view_id;
    uint32_t      time_stamp_hi;
    uint32_t      time_stamp_lo;
    uint32_t      flags;
    uint32_t      mark_target;
    uint32_t      mark_data;
    uint32_t      alloc_len;
    uint32_t      filled_len;
    uint32_t      offset;
    uint32_t      input_tag;
    uint32_t      packet_buffer;
    uint32_t      extradata_buffer;
    uint32_t      data;
};

struct SessionSetInternalBufferPkt {
    SessionHdrPkt shdr;
    uint32_t      buffer_type;
    uint32_t      buffer_size;
    uint32_t      extradata_size;
    uint32_t      min_buffer_size;
    uint32_t      num_buffers;
    uint32_t      buffer_addr;
};

struct SessionReleaseInternalBufferPkt {
    SessionHdrPkt shdr;
    uint32_t      buffer_type;
    uint32_t      buffer_size;
    uint32_t      extradata_size;
    uint32_t      response_req;
    uint32_t      num_buffers;
    uint32_t      buffer_addr;
};

struct SessionEmptyBufferCompressedPkt {
    SessionHdrPkt shdr;
    uint32_t      time_stamp_hi;
    uint32_t      time_stamp_lo;
    uint32_t      flags;
    uint32_t      mark_target;
    uint32_t      mark_data;
    uint32_t      offset;
    uint32_t      alloc_len;
    uint32_t      filled_len;
    uint32_t      input_tag;
    uint32_t      packet_buffer;
    uint32_t      extradata_buffer;
    uint32_t      data;
};

struct SessionFillBufferPkt {
    SessionHdrPkt shdr;
    uint32_t      stream_id;
    uint32_t      offset;
    uint32_t      alloc_len;
    uint32_t      filled_len;
    uint32_t      output_tag;
    uint32_t      packet_buffer;
    uint32_t      extradata_buffer;
    uint32_t      data;
};

// Message Packets
struct MsgSysInitDoneHdr { PktHdr hdr; uint32_t error_type; uint32_t num_properties; };
struct MsgSysPcPrepDonePkt { PktHdr hdr; uint32_t error_type; };
struct MsgSysPingAckPkt { PktHdr hdr; uint32_t client_data; };
struct MsgSysPropertyInfoHdr { PktHdr hdr; uint32_t num_properties; uint32_t property; };
struct MsgSysDebugHdr { PktHdr hdr; uint32_t msg_type; uint32_t msg_size; uint32_t ts_hi; uint32_t ts_lo; };
struct SfrHeader { uint32_t buf_size; };

struct MsgSessionInitDoneHdr {
    SessionHdrPkt shdr;
    uint32_t error_type;
    uint32_t num_properties;
};

struct MsgSessionReleaseBuffersDoneHdr {
    SessionHdrPkt shdr;
    uint32_t error_type;
    uint32_t num_buffers;
};

struct MsgSessionSimpleDonePkt {
    SessionHdrPkt shdr;
    uint32_t      error_type;
};

struct MsgSessionFlushDonePkt {
    SessionHdrPkt shdr;
    uint32_t      error_type;
    uint32_t      flush_type;
};

struct MsgSessionPropertyInfoHdr {
    SessionHdrPkt shdr;
    uint32_t      num_properties;
    uint32_t      property;
};

struct BufferRequirements {
    uint32_t type;
    uint32_t size;
    uint32_t region_size;
    uint32_t hold_count;
    uint32_t count_min;
    uint32_t count_actual;
    uint32_t contiguous;
    uint32_t alignment;
};

struct MsgEventNotifyHdr {
    SessionHdrPkt shdr;
    uint32_t      event_id;
    uint32_t      event_data1;
    uint32_t      event_data2;
};

struct EventReleaseBufferRefData {
    uint32_t packet_buffer;
    uint32_t extradata_buffer;
    uint32_t output_tag;
};

struct MsgSessionEbdPkt {
    SessionHdrPkt shdr;
    uint32_t      error_type;
    uint32_t      offset;
    uint32_t      filled_len;
    uint32_t      input_tag;
    uint32_t      packet_buffer;
    uint32_t      extradata_buffer;
};

struct MsgSessionFbdCompressedPkt {
    SessionHdrPkt shdr;
    uint32_t      time_stamp_hi;
    uint32_t      time_stamp_lo;
    uint32_t      error_type;
    uint32_t      flags;
    uint32_t      mark_target;
    uint32_t      mark_data;
    uint32_t      stats;
    uint32_t      offset;
    uint32_t      alloc_len;
    uint32_t      filled_len;
    uint32_t      input_tag;
    uint32_t      output_tag;
    uint32_t      picture_type;
    uint32_t      packet_buffer;
    uint32_t      extradata_buffer;
};

struct MsgSessionFbdUncompressedPkt {
    SessionHdrPkt shdr;
    uint32_t      stream_id;
    uint32_t      view_id;
    uint32_t      error_type;
    uint32_t      time_stamp_hi;
    uint32_t      time_stamp_lo;
    uint32_t      flags;
    uint32_t      mark_target;
    uint32_t      mark_data;
    uint32_t      stats;
    uint32_t      alloc_len;
    uint32_t      filled_len;
    uint32_t      offset;
    uint32_t      frame_width;
    uint32_t      frame_height;
    uint32_t      start_x_coord;
    uint32_t      start_y_coord;
    uint32_t      input_tag;
    uint32_t      input_tag2;
    uint32_t      output_tag;
    uint32_t      picture_type;
    uint32_t      packet_buffer;
    uint32_t      extradata_buffer;
};
#pragma pack(pop)

static_assert(sizeof(SysInitPkt) == 12U, "SysInitPkt");
static_assert(sizeof(SysSetUbwcConfigPkt) == 56U, "SysSetUbwcConfigPkt");
static_assert(sizeof(SessionInitPkt) == 20U, "SessionInitPkt");
static_assert(sizeof(SessionEmptyBufferCompressedPkt) == 60U, "ETB pkt");
static_assert(sizeof(SessionFillBufferPkt) == 44U, "FTB pkt");
static_assert(sizeof(BufferRequirements) == 32U, "BufferRequirements");
static_assert(sizeof(SessionSetPlaneActualInfoPkt) == 44U, "PlaneActualInfo pkt");
static_assert(sizeof(SessionSetQpRangeV2Pkt) == 84U, "QpRangeV2 pkt");
static_assert(sizeof(SessionSetNoArgPropPkt) == 20U, "NoArgProp pkt");
static_assert(sizeof(SessionEmptyBufferUncompressedPkt) == 64U, "Enc ETB pkt");
static_assert(sizeof(MsgSessionFbdCompressedPkt) == 72U, "FBD compressed pkt");
static_assert(sizeof(MsgSessionFbdUncompressedPkt) == 100U, "FBD uncompressed pkt");

// ============================================================================
// 5. System & Session Packet Builders
// ============================================================================
inline void BuildSysInit(SysInitPkt& pkt) noexcept {
    pkt.hdr.size = sizeof(pkt); pkt.hdr.pkt_type = kCmdSysInit; pkt.arch_type = kVideoArchOx;
}
inline void BuildSysImageVersion(SysGetPropertyPkt& pkt) noexcept {
    pkt.hdr.size = sizeof(pkt); pkt.hdr.pkt_type = kCmdSysGetProperty; pkt.num_properties = 1U; pkt.property = kPropSysImageVersion;
}
inline bool IsFirmwareErrorLine(const char* text, size_t bytes) noexcept {
    if (!text) return false;
    for (size_t i = 0; i < bytes && text[i]; ++i) {
        auto matches = [&](const char* token) {
            for (size_t j = 0; token[j]; ++j) {
                if (j >= bytes - i || !text[i+j]) return false;
                char ch = text[i+j];
                if (ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch + ('a' - 'A'));
                if (ch != token[j]) return false;
            }
            return true;
        };
        if (matches("vfw_e") || matches("vfw_f") || matches("err") || matches("unsup")) return true;
    }
    return false;
}

inline bool KeepFirmwareLine(bool& errorSeen, const char* line, size_t bytes) noexcept {
    const bool error = IsFirmwareErrorLine(line, bytes);
    if (errorSeen && !error) return false;
    errorSeen = error;
    return true;
}

inline bool IsDecodeError(const MsgEventNotifyHdr& ev, uint32_t session) noexcept {
    return ev.event_id == kEventSysError ||
           (ev.event_id == kEventSessionError && ev.shdr.session_id == session);
}

// Matches the three image version formats in hfi_msgs.c, with optional SMEM prefix.
inline bool SupportsSufficientSeqChange(const char* ver) noexcept {
    if (!ver) return false;
    if (!strncmp(ver, "14:", 3)) ver += 3;
    if (!strncmp(ver, "VIDEO.VPU.", 10)) ver += 10;
    else if (!strncmp(ver, "VIDEO.VE.", 9)) ver += 9;
    else if (!strncmp(ver, "video-firmware.", 15)) ver += 15;
    else return false;
    uint32_t parts[3]{};
    for (unsigned i = 0; i < 3; ++i) {
        if (*ver < '0' || *ver > '9') return false;
        do {
            if (parts[i] > 999999U) return false;
            parts[i] = parts[i] * 10U + static_cast<unsigned>(*ver++ - '0');
        } while (*ver >= '0' && *ver <= '9');
        if (i < 2 && *ver++ != (i == 0 ? '.' : '-')) return false;
    }
    return parts[0] > 5 || (parts[0] == 5 && (parts[1] > 4 || (parts[1] == 4 && parts[2] >= 51)));
}

inline void BuildSysDebugConfig(SysSetDebugConfigPkt& pkt, uint32_t cfg = kDebugBringupMask, uint32_t mode = kDebugModeQueue) noexcept {
    pkt.hdr.size = sizeof(pkt); pkt.hdr.pkt_type = kCmdSysSetProperty; pkt.num_properties = 1U; pkt.property = kPropSysDebugConfig; pkt.config = cfg; pkt.mode = mode;
}
inline void BuildSysPowerControl(SysSetEnablePkt& pkt, uint32_t en) noexcept {
    pkt.hdr.size = sizeof(pkt); pkt.hdr.pkt_type = kCmdSysSetProperty; pkt.num_properties = 1U; pkt.property = kPropSysCodecPowerPlaneCtrl; pkt.enable = en;
}
inline void BuildSysUbwcConfigSc7280(SysSetUbwcConfigPkt& pkt) noexcept {
    memset(&pkt, 0, sizeof(pkt));
    pkt.hdr.size = sizeof(pkt); pkt.hdr.pkt_type = kCmdSysSetProperty; pkt.num_properties = 1U; pkt.property = kPropSysUbwcConfig;
    pkt.ubwc.override_bits = 0x7U; pkt.ubwc.max_channels = 8U; pkt.ubwc.mal_length = 32U; pkt.ubwc.highest_bank_bit = 14U;
}
inline void BuildSysPing(SysPingPkt& pkt, uint32_t cookie) noexcept {
    pkt.hdr.size = sizeof(pkt); pkt.hdr.pkt_type = kCmdSysPing; pkt.client_data = cookie;
}
inline void BuildSysPcPrep(SysPcPrepPkt& pkt) noexcept {
    pkt.hdr.size = sizeof(pkt); pkt.hdr.pkt_type = kCmdSysPcPrep;
}

inline void BuildSessionInit(SessionInitPkt& p, uint32_t sid, uint32_t domain, uint32_t codec) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSysSessionInit; p.shdr.session_id = sid;
    p.session_domain = domain; p.session_codec = codec;
}
inline void BuildSessionSimple(SessionSimpleCmdPkt& p, uint32_t sid, uint32_t pktType) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = pktType; p.shdr.session_id = sid;
}
inline void BuildSessionFlush(SessionFlushPkt& p, uint32_t sid, uint32_t flushType) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionFlush; p.shdr.session_id = sid; p.flush_type = flushType;
}
inline void BuildSessionGetProp(SessionGetPropertyPkt& p, uint32_t sid, uint32_t prop) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionGetProperty; p.shdr.session_id = sid;
    p.num_properties = 1U; p.property = prop;
}
inline void BuildSessionSetProp1(SessionSetProp1U32Pkt& p, uint32_t sid, uint32_t prop, uint32_t v0) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionSetProperty; p.shdr.session_id = sid;
    p.num_properties = 1U; p.property = prop; p.val0 = v0;
}
inline void BuildSessionSetOutputOrder(SessionSetProp1U32Pkt& p, uint32_t sid, uint32_t order) noexcept {
    BuildSessionSetProp1(p, sid, kPropParamVdecOutputOrder, order);
}
inline void BuildSessionSetProp2(SessionSetProp2U32Pkt& p, uint32_t sid, uint32_t prop, uint32_t v0, uint32_t v1) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionSetProperty; p.shdr.session_id = sid;
    p.num_properties = 1U; p.property = prop; p.val0 = v0; p.val1 = v1;
}
// Venus 4xx/6xx HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL uses hfi_buffer_count_actual_4xx (3 u32s).
inline void BuildSessionSetBufCount4xx(SessionSetProp3U32Pkt& p, uint32_t sid, uint32_t bufType, uint32_t countActual, uint32_t countMinHost) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionSetProperty; p.shdr.session_id = sid;
    p.num_properties = 1U; p.property = kPropParamBufferCountActual;
    p.val0 = bufType; p.val1 = countActual; p.val2 = countMinHost;
}
inline void BuildSessionSetFrameSize(SessionSetFrameSizePkt& p, uint32_t sid, uint32_t bufType, uint32_t w, uint32_t h) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionSetProperty; p.shdr.session_id = sid;
    p.num_properties = 1U; p.property = kPropParamFrameSize; p.buffer_type = bufType; p.width = w; p.height = h;
}
inline void BuildSessionSetMultiStream(SessionSetMultiStreamPkt& p, uint32_t sid, uint32_t bufType, uint32_t enable) noexcept {
    memset(&p, 0, sizeof(p));
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionSetProperty; p.shdr.session_id = sid;
    p.num_properties = 1U; p.property = kPropParamVdecMultiStream; p.buffer_type = bufType; p.enable = enable;
}
inline void BuildSessionSetNv12ConstraintsV6(SessionSetPlaneConstraintsPkt& p, uint32_t sid, uint32_t bufType = kBufOutput2) noexcept {
    memset(&p, 0, sizeof(p));
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionSetProperty; p.shdr.session_id = sid;
    p.num_properties = 1U; p.property = kPropParamPlaneConstraints; p.buffer_type = bufType; p.num_planes = 2U;
    p.plane[0] = { 128U, 8192U, 32U, 256U };
    p.plane[1] = { 128U, 8192U, 16U, 256U };
}
inline void BuildSessionSetInternalBuf(SessionSetInternalBufferPkt& p, uint32_t sid, uint32_t bufType, uint32_t bufSize, uint32_t iova) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionSetBuffers; p.shdr.session_id = sid;
    p.buffer_type = bufType; p.buffer_size = bufSize; p.extradata_size = 0U; p.min_buffer_size = bufSize;
    p.num_buffers = 1U; p.buffer_addr = iova;
}
inline void BuildSessionReleaseInternalBuf(SessionReleaseInternalBufferPkt& p, uint32_t sid, uint32_t bufType, uint32_t bufSize, uint32_t iova) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionReleaseBuffers; p.shdr.session_id = sid;
    p.buffer_type = bufType; p.buffer_size = bufSize; p.extradata_size = 0U; p.response_req = 1U;
    p.num_buffers = 1U; p.buffer_addr = iova;
}
inline void BuildSessionEtbDecoder(SessionEmptyBufferCompressedPkt& p, uint32_t sid, uint32_t iova,
                                   uint32_t allocLen, uint32_t filledLen, uint64_t tsUs, uint32_t flags, uint32_t tag) noexcept {
    memset(&p, 0, sizeof(p));
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionEmptyBuffer; p.shdr.session_id = sid;
    p.time_stamp_hi = static_cast<uint32_t>(tsUs >> 32);
    p.time_stamp_lo = static_cast<uint32_t>(tsUs & 0xFFFFFFFFULL);
    p.flags         = flags;
    p.alloc_len     = allocLen;
    p.filled_len    = filledLen;
    p.input_tag     = tag;
    p.packet_buffer = iova;
}
inline void BuildSessionSetProp3(SessionSetProp3U32Pkt& p, uint32_t sid, uint32_t prop, uint32_t v0, uint32_t v1, uint32_t v2) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionSetProperty; p.shdr.session_id = sid;
    p.num_properties = 1U; p.property = prop; p.val0 = v0; p.val1 = v1; p.val2 = v2;
}
inline void BuildSessionSetNoArgProp(SessionSetNoArgPropPkt& p, uint32_t sid, uint32_t prop) noexcept {
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionSetProperty; p.shdr.session_id = sid;
    p.num_properties = 1U; p.property = prop;
}
inline void BuildSessionSetPlaneActualInfo(SessionSetPlaneActualInfoPkt& p, uint32_t sid, uint32_t bufType,
                                           uint32_t stride, uint32_t alignedH) noexcept {
    memset(&p, 0, sizeof(p));
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionSetProperty; p.shdr.session_id = sid;
    p.num_properties = 1U; p.property = kPropParamUncompPlaneActualInfo;
    p.buffer_type = bufType; p.num_planes = 2U;
    p.plane[0] = { static_cast<int32_t>(stride), alignedH };
    p.plane[1] = { static_cast<int32_t>(stride), alignedH >> 1 };
}
inline void BuildSessionSetQpRangeV2(SessionSetQpRangeV2Pkt& p, uint32_t sid, uint32_t minQp, uint32_t maxQp) noexcept {
    memset(&p, 0, sizeof(p));
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionSetProperty; p.shdr.session_id = sid;
    p.num_properties = 1U; p.property = kPropParamVencSessionQpRangeV2;
    const uint32_t mn = minQp & 0xFFU;
    const uint32_t mx = maxQp & 0xFFU;
    p.min_qp.qp_packed = mn | (mn << 8) | (mn << 16);
    p.min_qp.layer_id  = 0xFFU;
    p.min_qp.enable    = 7U;
    p.max_qp.qp_packed = mx | (mx << 8) | (mx << 16);
    p.max_qp.layer_id  = 0xFFU;
    p.max_qp.enable    = 7U;
}
inline void BuildSessionEtbEncoder(SessionEmptyBufferUncompressedPkt& p, uint32_t sid, uint32_t iova,
                                   uint32_t allocLen, uint32_t filledLen, uint64_t tsUs, uint32_t flags, uint32_t tag) noexcept {
    memset(&p, 0, sizeof(p));
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionEmptyBuffer; p.shdr.session_id = sid;
    p.view_id       = 0U;
    p.time_stamp_hi = static_cast<uint32_t>(tsUs >> 32);
    p.time_stamp_lo = static_cast<uint32_t>(tsUs & 0xFFFFFFFFULL);
    p.flags         = flags;
    p.alloc_len     = allocLen;
    p.filled_len    = filledLen;
    p.offset        = 0U;
    p.input_tag     = tag;
    p.packet_buffer = iova;
}
inline void BuildSessionFtb(SessionFillBufferPkt& p, uint32_t sid, uint32_t bufType, uint32_t iova,
                            uint32_t allocLen, uint32_t tag) noexcept {
    memset(&p, 0, sizeof(p));
    p.shdr.hdr.size = sizeof(p); p.shdr.hdr.pkt_type = kCmdSessionFillBuffer; p.shdr.session_id = sid;
    p.stream_id     = (bufType == kBufOutput2) ? 1U : 0U;
    p.alloc_len     = allocLen;
    p.output_tag    = tag;
    p.packet_buffer = iova;
}

// ============================================================================
// 6. Shared-Memory IFACEQ Ring Manager
// ============================================================================
struct IfaceQueueMem {
    uint8_t* baseVa = nullptr;
    uint32_t baseDa = 0U;
    uint32_t sfrDa  = 0U;
    volatile QueueHeader* qhdr[kIfaceqNum] = {};
    uint8_t* qbuf[kIfaceqNum] = {};
};

inline bool InitIfaceQueues(uint8_t* sharedVa, uint32_t sharedDa, uint32_t sharedSize, IfaceQueueMem& out) noexcept {
    memset(&out, 0, sizeof(out));
    if (!sharedVa || sharedDa == 0U || sharedSize < kSharedQSize) return false;
    memset(sharedVa, 0, kAlignedQueueSize + kSfrSize);

    out.baseVa = sharedVa;
    out.baseDa = sharedDa;
    out.sfrDa  = sharedDa + kAlignedQueueSize;

    auto* tbl = reinterpret_cast<QueueTableHeader*>(sharedVa);
    tbl->version = 0U; tbl->size = kIfaceqTableSize; tbl->qhdr0_offset = sizeof(QueueTableHeader);
    tbl->qhdr_size = sizeof(QueueHeader); tbl->num_q = kIfaceqNum; tbl->num_active_q = kIfaceqNum;

    uint32_t offset = kIfaceqTableSize;
    for (uint32_t i = 0U; i < kIfaceqNum; ++i) {
        auto* qh = reinterpret_cast<volatile QueueHeader*>(sharedVa + sizeof(QueueTableHeader) + i * sizeof(QueueHeader));
        out.qhdr[i] = qh;
        out.qbuf[i] = sharedVa + offset;
        qh->status = 1U; qh->start_addr = sharedDa + offset; qh->type = kIfaceqDfltQhdr | i;
        qh->q_size = kIfaceqQueueDwords; qh->pkt_size = 0U; qh->pkt_drop_cnt = 0U;
        qh->rx_wm = 1U; qh->tx_wm = 1U; qh->rx_req = (i == kIfaceqDbgIdx) ? 0U : 1U;
        qh->tx_req = 0U; qh->rx_irq_status = 0U; qh->tx_irq_status = 0U;
        qh->read_idx = 0U; qh->write_idx = 0U;
        offset += kIfaceqQueueSize;
    }
    reinterpret_cast<SfrHeader*>(sharedVa + kAlignedQueueSize)->buf_size = kSfrSize;
    return true;
}

template <typename BarrierFn>
inline bool WriteCmdQueue(IfaceQueueMem& mem, const void* pkt, bool sync, bool& outShouldRing,
                          BarrierFn&& barrier) noexcept {
    outShouldRing = false;
    volatile QueueHeader* qh = mem.qhdr[kIfaceqCmdIdx];
    uint8_t* qbuf = mem.qbuf[kIfaceqCmdIdx];
    if (!qh || !qbuf || !pkt) return false;

    const uint32_t pktBytes = reinterpret_cast<const PktHdr*>(pkt)->size;
    if (pktBytes < sizeof(PktHdr) || (pktBytes & 3U) != 0U || pktBytes > kIfaceqVarHugePktSize) return false;
    const uint32_t dwords = pktBytes >> 2;

    const uint32_t rdIdx = qh->read_idx;
    const uint32_t wrIdx = qh->write_idx;
    const uint32_t qSize = qh->q_size;
    barrier();
    if (qSize == 0U || qSize > kIfaceqQueueDwords || rdIdx >= qSize || wrIdx >= qSize) return false;

    const uint32_t emptySpace = (wrIdx >= rdIdx) ? (qSize - (wrIdx - rdIdx)) : (rdIdx - wrIdx);
    if (emptySpace <= dwords) { qh->tx_req = 1U; barrier(); return false; }
    qh->tx_req = 0U;
    barrier();

    uint32_t newWr = wrIdx + dwords;
    const uint8_t* src = reinterpret_cast<const uint8_t*>(pkt);
    if (newWr < qSize) {
        memcpy(qbuf + (wrIdx << 2), src, pktBytes);
    } else {
        newWr -= qSize;
        const uint32_t firstBytes = (dwords - newWr) << 2;
        memcpy(qbuf + (wrIdx << 2), src, firstBytes);
        if (newWr > 0U) memcpy(qbuf, src + firstBytes, newWr << 2);
    }
    barrier();
    qh->write_idx = newWr;
    if (sync && mem.qhdr[kIfaceqMsgIdx]) mem.qhdr[kIfaceqMsgIdx]->rx_req = 1U;
    barrier();
    outShouldRing = (qh->rx_req != 0U);
    return true;
}

template <typename BarrierFn>
inline bool ReadQueue(IfaceQueueMem& mem, uint32_t qIdx, uint8_t* outBuf, uint32_t outCap,
                      uint32_t& outBytes, bool& outTxReq, BarrierFn&& barrier) noexcept {
    outBytes = 0U; outTxReq = false;
    if (qIdx >= kIfaceqNum || !outBuf || outCap < sizeof(PktHdr)) return false;
    volatile QueueHeader* qh = mem.qhdr[qIdx];
    const uint8_t* qbuf = mem.qbuf[qIdx];
    if (!qh || !qbuf) return false;

    const uint32_t qType = qh->type;
    const uint32_t rdIdx = qh->read_idx;
    const uint32_t wrIdx = qh->write_idx;
    const uint32_t qSize = qh->q_size;
    barrier();
    if (qSize == 0U || qSize > kIfaceqQueueDwords || rdIdx >= qSize || wrIdx >= qSize) return false;

    const uint32_t recvReq = (qType & kCtrlToHostMsgQ) ? 1U : 0U;
    if (rdIdx == wrIdx) { qh->rx_req = recvReq; barrier(); return false; }

    uint32_t firstWord = 0U;
    memcpy(&firstWord, qbuf + (rdIdx << 2), 4U);
    const uint32_t dwords = firstWord >> 2;
    const uint32_t pktBytes = dwords << 2;
    const uint32_t available = wrIdx >= rdIdx ? wrIdx - rdIdx : qSize - rdIdx + wrIdx;
    if ((firstWord & 3U) || dwords > available || dwords < 2U || pktBytes > outCap || pktBytes > kIfaceqVarHugePktSize) return false;

    uint32_t newRd = rdIdx + dwords;
    if (newRd < qSize) {
        memcpy(outBuf, qbuf + (rdIdx << 2), pktBytes);
    } else {
        newRd -= qSize;
        const uint32_t firstBytes = (dwords - newRd) << 2;
        memcpy(outBuf, qbuf + (rdIdx << 2), firstBytes);
        if (newRd > 0U) memcpy(outBuf + firstBytes, qbuf, newRd << 2);
    }
    barrier();
    qh->read_idx = newRd;
    qh->rx_req   = (newRd == qh->write_idx) ? recvReq : 0U;
    outTxReq     = (qh->tx_req != 0U);
    barrier();
    outBytes = pktBytes;
    return true;
}

// ============================================================================
// 7. Message Parsers (SysInit, ImageVersion, BufferRequirements, SeqChanged)
// ============================================================================
inline bool ParseSysInitDone(const uint8_t* pkt, uint32_t pktBytes, uint32_t& outErr,
                             uint32_t& outDecCodecs, uint32_t& outEncCodecs) noexcept {
    outErr = 0xFFFFFFFFU; outDecCodecs = 0U; outEncCodecs = 0U;
    if (!pkt || pktBytes < sizeof(MsgSysInitDoneHdr)) return false;
    const auto* hdr = reinterpret_cast<const MsgSysInitDoneHdr*>(pkt);
    if (hdr->hdr.pkt_type != kMsgSysInit) return false;
    outErr = hdr->error_type;
    if (outErr != kErrNone) return true;
    const uint8_t* cur = pkt + sizeof(MsgSysInitDoneHdr);
    const uint8_t* end = pkt + pktBytes;
    for (uint32_t i = 0U; i < hdr->num_properties && cur + 4U <= end; ++i) {
        uint32_t prop = 0U;
        memcpy(&prop, cur, 4U); cur += 4U;
        if (prop == kPropParamCodecSupported && cur + 8U <= end) {
            memcpy(&outDecCodecs, cur, 4U);
            memcpy(&outEncCodecs, cur + 4U, 4U);
            cur += 8U;
        } else {
            break;
        }
    }
    return true;
}

inline bool ParseSysImageVersion(const uint8_t* pkt, uint32_t pktBytes, char* outStr, size_t outCap) noexcept {
    if (!pkt || !outStr || outCap < 2U || pktBytes < sizeof(MsgSysPropertyInfoHdr)) return false;
    const auto* hdr = reinterpret_cast<const MsgSysPropertyInfoHdr*>(pkt);
    if (hdr->hdr.pkt_type != kMsgSysPropertyInfo || hdr->property != kPropSysImageVersion) return false;
    const uint32_t avail = pktBytes - static_cast<uint32_t>(sizeof(MsgSysPropertyInfoHdr));
    const char* src = reinterpret_cast<const char*>(pkt + sizeof(MsgSysPropertyInfoHdr));
    size_t n = (avail < outCap - 1U) ? avail : (outCap - 1U);
    size_t w = 0U;
    for (size_t i = 0U; i < n; ++i) {
        if (src[i] == '\0') break;
        outStr[w++] = (src[i] >= 0x20 && src[i] < 0x7F) ? src[i] : ' ';
    }
    outStr[w] = '\0';
    return true;
}

struct ParsedBufReqs {
    uint32_t count = 0U;
    BufferRequirements items[10]{};
};

// Exact Venus v6 (IRIS2_1 / SC7280 / SM7325) host-side decoder buffer requirements
// from Linux drivers/media/platform/qcom/venus/hfi_plat_bufs_v6.c.
// Venus v6 firmware does NOT support HFI_CMD_SESSION_GET_PROPERTY(BUFFER_REQUIREMENTS).
constexpr uint32_t MinimumOutputCount(uint32_t codec) noexcept {
    return codec == kCodecVp9 ? 11U : (codec == kCodecVp8 || codec == kCodecMpeg2) ? 6U : 18U;
}

inline uint32_t DecoderWorkMode(uint32_t codec, uint32_t w, uint32_t h, bool interlaced) noexcept {
    return codec == kCodecMpeg2 || interlaced || AlignUp(w,16U) * AlignUp(h,16U) <= 1280U * 736U ? 1U : 2U;
}

inline void CalcVenusV6DecBufReqs(uint32_t codec, uint32_t width, uint32_t height,
                                  uint32_t minDpbCount, bool splitMode, uint32_t numVppPipes,
                                  ParsedBufReqs& out) noexcept {
    memset(&out, 0, sizeof(out));
    constexpr uint32_t kDmaAlign     = 256U;
    constexpr uint32_t kBinThresh    = 1280U * 736U;
    constexpr uint32_t kNumHwPicBuf  = 32U;
    constexpr uint32_t kVppCmdMax    = 1U << 20;
    constexpr uint32_t kHdr10Hist    = 4096U;
    auto max2 = [](uint32_t a, uint32_t b) noexcept { return (a > b) ? a : b; };
    auto min2 = [](uint32_t a, uint32_t b) noexcept { return (a < b) ? a : b; };
    auto max3 = [](uint32_t a, uint32_t b, uint32_t c) noexcept {
        uint32_t m = (a > b) ? a : b;
        return (m > c) ? m : c;
    };

    const uint32_t w = (width >= 128U) ? width : 128U;
    const uint32_t h = (height >= 96U) ? height : 96U;
    const uint32_t pipes = (numVppPipes > 0U) ? numVppPipes : 1U;
    const uint32_t aw = AlignUp(w, 16U);
    const uint32_t ah = AlignUp(h, 16U);
    const uint32_t prod = aw * ah;
    const uint32_t yuvBin = (prod <= kBinThresh) ? ((kBinThresh * 3U) >> 1) : ((prod * 3U) >> 1);

    const uint32_t defaultMinOut = MinimumOutputCount(codec);
    const uint32_t outMinCnt = max2(defaultMinOut, minDpbCount);

    // VPSS line buffer for split-mode (DPB UBWC + OPB linear NV12)
    uint32_t vpssLb = 0U;
    if (splitMode) {
        uint32_t topLuma = (AlignUp(w, 32U) / 32U) * 256U;
        topLuma = AlignUp(topLuma, kDmaAlign) + 31U * 256U;
        topLuma = max2(topLuma, 32U * AlignUp(h, 16U));
        const uint32_t llbY = AlignUp((AlignUp(h, 16U) / 2U) * 64U, 32U);
        vpssLb = topLuma * 2U + llbY * 2U;
    }

    uint32_t scratchSz = 0U;
    uint32_t scratch1Sz = 0U;
    uint32_t persist1Sz = 0U;

    if (codec == kCodecH264) {
        scratchSz = AlignUp(yuvBin * 1U, kDmaAlign) + AlignUp(yuvBin * 3U, kDmaAlign);
        const uint32_t mbW = (w + 15U) >> 4;
        const uint32_t mbH = (h + 15U) >> 4;
        const uint32_t colMvW = AlignUp(mbW << 7, 16U);
        const uint32_t colZeroW = AlignUp(mbW << 2, 16U);
        uint32_t colZero = AlignUp(AlignUp(colZeroW * ((mbH + 1U) >> 1), 64U) << 1, 512U);
        uint32_t colloc  = AlignUp(AlignUp(colMvW   * ((mbH + 1U) >> 1), 64U) << 1, 512U);
        colloc += colZero + 256U * 2U;
        const uint32_t comv = colloc * 32U + 512U;

        const uint32_t slices = min2(((AlignUp(h, 32U) + 15U) >> 4) * 12U, 1800U);
        const uint32_t bse = slices * 128U;
        const uint32_t vpp = min2(slices * 512U, kVppCmdMax);
        const uint32_t nonComv = AlignUp(
            AlignUp(bse, kDmaAlign) + AlignUp(vpp, kDmaAlign) +
            AlignUp(kNumHwPicBuf * 2048U, kDmaAlign) +
            AlignUp(640U * AlignUp(w, 16U) * 3U, kDmaAlign) +
            AlignUp(64U * mbW, kDmaAlign) +
            AlignUp(64U * mbH, kDmaAlign) * pipes +
            AlignUp(16U * mbW, kDmaAlign) +
            AlignUp(16U * mbH, kDmaAlign) * pipes +
            AlignUp(384U * mbW, kDmaAlign) +
            AlignUp(mbW << 7, kDmaAlign) +
            AlignUp(AlignUp(h, 16U) * 32U, kDmaAlign) * 2U +
            AlignUp(((w + 63U) >> 6) * ((h + 63U) >> 6) * 128U, kDmaAlign),
            kDmaAlign);
        scratch1Sz = comv + nonComv + vpssLb;
        persist1Sz = AlignUp(512U * (256U + 32U) + kNumHwPicBuf * 4096U, kDmaAlign);
    } else if (codec == kCodecHevc) {
        scratchSz = AlignUp(yuvBin * 2U, kDmaAlign) + AlignUp(yuvBin * 2U, kDmaAlign);
        const uint32_t comv = AlignUp((((w + 15U) >> 4) * ((h + 15U) >> 4)) << 8, 512U) * 32U + 512U;
        const uint32_t lcuGrid = (AlignUp(w, 64U) / 16U) * (AlignUp(h, 64U) / 16U);
        const uint32_t slBase = min2(lcuGrid * kNumHwPicBuf, 3601U);
        const uint32_t bse = AlignUp(2U * slBase * 64U, kDmaAlign);
        const uint32_t vpp = min2(AlignUp(2U * AlignUp(slBase, 4U) * 256U, kDmaAlign), kVppCmdMax);
        const uint32_t seLeft = max3(((h + 15U) / 8U) * 16U, ((h + 31U) / 8U) * 16U, ((h + 63U) / 8U) * 16U);
        const uint32_t nonComv = AlignUp(
            AlignUp(bse, kDmaAlign) + AlignUp(vpp, kDmaAlign) +
            AlignUp(kNumHwPicBuf * 20U * 22U * 4U, kDmaAlign) +
            AlignUp(4U * lcuGrid, kDmaAlign) +
            AlignUp(kNumHwPicBuf * 2048U, kDmaAlign) +
            AlignUp(640U * (AlignUp(w, 64U) + 8U) * 2U, kDmaAlign) +
            AlignUp(64U * (AlignUp(w, 64U) / 16U), kDmaAlign) +
            AlignUp(64U * (AlignUp(h, 64U) / 16U), kDmaAlign) * pipes +
            AlignUp(seLeft, kDmaAlign) * pipes +
            AlignUp(128U * ((w + 15U) >> 4), kDmaAlign) +
            AlignUp(384U * (AlignUp(w, 16U) / 16U), kDmaAlign) +
            AlignUp(((w + 63U) >> 6) * 128U, kDmaAlign) +
            AlignUp(((h + 63U) >> 6) * 128U, kDmaAlign) * pipes +
            AlignUp(AlignUp(h, 16U) * 32U, kDmaAlign) * 4U +
            AlignUp(((w + 63U) >> 6) * ((h + 63U) >> 6) * 128U, kDmaAlign),
            kDmaAlign);
        scratch1Sz = comv + nonComv + vpssLb + kHdr10Hist;
        persist1Sz = AlignUp(1024U * 100U + (128U * 32U + 1U) * 4U + kNumHwPicBuf * 4096U, kDmaAlign);
    } else if (codec == kCodecVp9 || codec == kCodecVp8) {
        const uint32_t yuvVpx = max2((aw * ah * 3U) / 2U, (kBinThresh * 3U) >> 1);
        scratchSz = AlignUp(yuvVpx + yuvVpx * 3U, kDmaAlign);
        const uint32_t feLeft = max3(((h + 15U) >> 4) * 64U, ((h + 31U) >> 5) * 64U, ((h + 63U) >> 6) * 64U);
        const uint32_t seLeft = max3(((h + 15U) >> 4) * 16U, ((h + 31U) >> 5) * 16U, ((h + 63U) >> 6) * 16U);
        const uint32_t feTopCtrl = (AlignUp(w, 64U) + 8U) * 20U;
        const uint32_t seTopCtrl = ((w + 15U) >> 4) * 64U;
        const uint32_t reconMeta = AlignUp((AlignUp(h, 16U) / 2U) * 64U, 32U);
        if (codec == kCodecVp9) {
            const uint32_t w64 = AlignUp(aw, 64U);
            scratch1Sz =
                AlignUp(feLeft, kDmaAlign) * pipes +
                AlignUp(seLeft, kDmaAlign) * pipes +
                AlignUp((w64 >> 6) * 512U + 256U, kDmaAlign) +
                AlignUp(feTopCtrl, kDmaAlign) +
                2U * AlignUp(reconMeta, kDmaAlign) +
                AlignUp(seTopCtrl, kDmaAlign) +
                AlignUp((w64 >> 6) * 176U, kDmaAlign) +
                AlignUp((w64 + 8U) * 20U, kDmaAlign) +
                vpssLb + kHdr10Hist;
            constexpr uint32_t kVp9Comv = ((8192U + 63U) >> 6) * ((4320U + 63U) >> 6) * 1024U;
            persist1Sz =
                AlignUp(36U * 3840U, kDmaAlign) +
                AlignUp(kVp9Comv, kDmaAlign) +
                AlignUp(34U, kDmaAlign) +
                AlignUp(384U, kDmaAlign) +
                AlignUp(32U * AlignUp(32U * 16U, 32U), kDmaAlign);
        } else {
            const uint32_t comv = ((w + 15U) >> 4) * ((h + 15U) >> 4) * 16U;
            scratch1Sz = comv +
                AlignUp(feLeft, kDmaAlign) * pipes +
                AlignUp(seLeft, kDmaAlign) * pipes +
                AlignUp((aw >> 4) * 32U + 256U, kDmaAlign) +
                AlignUp(feTopCtrl, kDmaAlign) +
                2U * AlignUp(reconMeta, kDmaAlign) +
                AlignUp(seTopCtrl, kDmaAlign) +
                AlignUp((aw >> 4) * 64U, kDmaAlign) +
                AlignUp((aw + 8U) * 20U, kDmaAlign) +
                vpssLb;
            persist1Sz = AlignUp(6U * 3840U, kDmaAlign);
        }
    } else {
        // MPEG-2
        const uint32_t feLeft = max3(((h + 15U) >> 4) * 64U, ((h + 31U) >> 5) * 64U, ((h + 63U) >> 6) * 64U);
        const uint32_t seLeft = max3(((h + 15U) >> 4) * 16U, ((h + 31U) >> 5) * 16U, ((h + 63U) >> 6) * 16U);
        scratch1Sz =
            AlignUp(feLeft, kDmaAlign) * pipes +
            AlignUp(seLeft, kDmaAlign) * pipes +
            AlignUp((aw >> 4) * 32U + 256U, kDmaAlign) +
            AlignUp((AlignUp(w, 64U) + 8U) * 20U, kDmaAlign) +
            2U * AlignUp(AlignUp((AlignUp(h, 16U) / 2U) * 64U, 32U), kDmaAlign) +
            AlignUp(((w + 15U) >> 4) * 64U, kDmaAlign) +
            AlignUp((aw >> 4) * 64U, kDmaAlign) +
            AlignUp((aw + 8U) * 20U, kDmaAlign) +
            vpssLb;
        persist1Sz = 128U * 4U + 256U + 115200U;
    }

    auto push = [&](uint32_t type, uint32_t sz, uint32_t cnt) noexcept {
        if (sz == 0U || out.count >= 10U) return;
        BufferRequirements& br = out.items[out.count++];
        br.type         = type;
        br.size         = sz; // VCM allocation rounds separately
        br.count_min    = cnt;
        br.count_actual = 1U;
        br.hold_count   = 1U;
        br.contiguous   = 1U;
        br.alignment    = 256U;
    };

    push(kBufOutput, CalcNv12UbwcSize(w, h), outMinCnt);
    push(kBufOutput2, CalcNv12Linear(w, h).totalBytes, outMinCnt);
    push(kBufInternalScratch, scratchSz, 1U);
    push(kBufInternalScratch1, scratch1Sz, 1U);
    push(kBufInternalPersist1, persist1Sz, 1U);
}

// Exact Venus v6 (IRIS2_1 / SC7280 / SM7325) host-side encoder buffer requirements
// from Linux drivers/media/platform/qcom/venus/hfi_plat_bufs_v6.c & helpers.c.
inline uint32_t CalcEncInputFrameSize(uint32_t width, uint32_t height) noexcept {
    const Nv12Geometry g = CalcNv12Linear(width, height);
    return AlignUp(g.yPlaneBytes + g.uvPlaneBytes + 4096U + 8192U, 4096U);
}

inline uint32_t CalcEncOutputFrameSize(uint32_t width, uint32_t height, uint32_t rcType = kRateControlOff) noexcept {
    constexpr uint32_t kNumMbs720p = 3600U;
    constexpr uint32_t kNumMbs4k   = 36864U;
    const uint32_t aw = AlignUp(width, 32U);
    const uint32_t ah = AlignUp(height, 32U);
    const uint32_t mbs = (AlignUp(ah, 16U) * AlignUp(aw, 16U)) / 256U;
    uint32_t frameSize = width * height * 3U;
    if (mbs < kNumMbs720p) frameSize <<= 1;
    else if (mbs <= kNumMbs4k) frameSize >>= 2;
    else frameSize >>= 3;
    if (rcType == kRateControlOff || rcType == kRateControlCq) frameSize <<= 1;
    frameSize = (frameSize * 5U) / 4U;
    return AlignUp(frameSize, 4096U);
}

inline void CalcVenusV6EncBufReqs(uint32_t codec, uint32_t width, uint32_t height,
                                  uint32_t workMode, uint32_t numBFrames, bool tenBit,
                                  uint32_t numVppPipes, uint32_t rcType,
                                  ParsedBufReqs& out) noexcept {
    memset(&out, 0, sizeof(out));
    constexpr uint32_t kDmaAlign     = 256U;
    constexpr uint32_t kMaxColFrame  = 6U;
    constexpr uint32_t kVppSgMaxRegs = 2048U;
    constexpr uint32_t kMinEncBufs   = 4U;

    const bool isH265 = (codec == kCodecHevc);
    const uint32_t lcuSize = isH265 ? 32U : 16U;
    const uint32_t pipes = (numVppPipes > 0U && numVppPipes <= 4U) ? numVppPipes : 1U;
    const uint32_t numRef = (numBFrames > 0U) ? (numBFrames + 1U) : 1U;

    // 1. SCRATCH (0x6)
    const uint32_t awS = AlignUp(width, lcuSize);
    const uint32_t ahS = AlignUp(height, lcuSize);
    uint32_t bsSz = AlignUp(CalcEncOutputFrameSize(width, height, rcType), kDmaAlign);
    uint32_t totalBins = 1U;
    uint32_t bitbinSz = 0U;
    if (workMode == 2U) {
        totalBins = 3U;
        bitbinSz = AlignUp((bsSz * 17U) / 10U, kDmaAlign);
    } else {
        totalBins = 1U;
        bsSz = awS * ahS * 3U;
        bitbinSz = AlignUp(bsSz, kDmaAlign);
    }
    uint32_t singlePipe = (pipes > 2U) ? (bitbinSz / 2U) : bitbinSz;
    singlePipe = AlignUp(singlePipe, kDmaAlign);
    const uint32_t saoBin = (64U * (((width + 32U) * (height + 32U)) >> 10)) + 384U;
    singlePipe = AlignUp(saoBin + AlignUp(singlePipe, kDmaAlign), kDmaAlign);
    const uint32_t scratchSz = AlignUp(singlePipe * pipes, kDmaAlign) * totalBins + 512U;

    // 2. SCRATCH_1 (0x7)
    const uint32_t wLcu = (width + lcuSize - 1U) / lcuSize;
    const uint32_t hLcu = (height + lcuSize - 1U) / lcuSize;
    const uint32_t frameNumLcu = wLcu * hLcu;
    const uint32_t wCoded = wLcu * lcuSize;
    const uint32_t hCoded = hLcu * lcuSize;
    const uint32_t numLcuMb = (hCoded / lcuSize) * ((wCoded + lcuSize * 8U) / lcuSize);
    const uint32_t sliceInfo = AlignUp(256U + (frameNumLcu << 4), kDmaAlign);
    const uint32_t lineBufCtrl = AlignUp(wCoded, kDmaAlign);
    const uint32_t lineBufCtrl2 = AlignUp(wCoded, kDmaAlign);
    const uint32_t bitDepth = tenBit ? 10U : 8U;
    const uint32_t lineBufData =
        AlignUp(bitDepth * wCoded + 1024U, kDmaAlign) +
        AlignUp((bitDepth * wCoded + 1024U) >> 1, kDmaAlign) * 2U;

    uint32_t leftLineCtrl = isH265 ? (((hCoded + 32U) / 32U) * 4U * 16U)
                                   : (((hCoded + 15U) / 16U) * 5U * 16U);
    if (pipes > 1U) leftLineCtrl = AlignUp(leftLineCtrl + 512U, 512U) * pipes;
    leftLineCtrl = AlignUp(leftLineCtrl, kDmaAlign);

    const uint32_t pipeAlign = kDmaAlign << (pipes - 1U);
    const uint32_t leftLineRecon =
        (((tenBit ? 2U : 1U) * 2U * hCoded + kDmaAlign) + pipeAlign - 1U) & ~(pipeAlign - 1U);
    const uint32_t topLineFe =
        AlignUp(isH265 ? (64U * (wCoded >> 5)) : (kDmaAlign + 16U * (wCoded >> 4)), kDmaAlign);
    const uint32_t leftLineFe =
        (((kDmaAlign + 64U * (hCoded >> 4)) + pipeAlign - 1U) & ~(pipeAlign - 1U)) * pipes;
    const uint32_t leftMetaY =
        AlignUp(kDmaAlign + 64U * (hCoded / (8U * (tenBit ? 4U : 8U))), kDmaAlign) * pipes;
    const uint32_t leftMetaUv =
        AlignUp(kDmaAlign + 64U * (hCoded / (4U * (tenBit ? 4U : 8U))), kDmaAlign) * pipes;
    const uint32_t lineReconPix = AlignUp((tenBit ? 3U : 2U) * wCoded, kDmaAlign);
    const uint32_t sliceCmd = AlignUp(20480U, kDmaAlign);
    const uint32_t spsPps = 2048U + 4096U;
    uint32_t colMv = isH265 ? (16U * ((frameNumLcu << 2) + 32U))
                            : (3U * 16U * (frameNumLcu + 32U));
    colMv = AlignUp(colMv, kDmaAlign) * (numRef + 1U);

    // Yupik msm_vidc_buffer_calculations.c uses 16x16 MBs here, even for HEVC.
    // The v6 upstream LCU count underallocates this component for 32x32 CTUs.
    uint32_t colRc = ((DivRoundUp(width, 16U) + 7U) >> 3) * 16U * 2U * DivRoundUp(height, 16U);
    if (pipes > 1U) colRc = AlignUp(colRc, kDmaAlign) * pipes;
    colRc = AlignUp(colRc, kDmaAlign) * kMaxColFrame;

    uint32_t frameRc = isH265
        ? (256U + 16U * (14U + (((hCoded >> 5) + 7U) >> 3)))
        : (256U + 16U * (14U + (((hCoded >> 4) + 7U) >> 3)));
    frameRc *= 6U;
    if (pipes > 1U) frameRc = AlignUp(frameRc, kDmaAlign) * pipes;
    frameRc = AlignUp(frameRc, 512U) * kMaxColFrame;

    const uint32_t lcuBitCnt = AlignUp(256U + 4U * frameNumLcu, kDmaAlign);
    const uint32_t lcuBitmap = AlignUp(256U + (frameNumLcu >> 3), kDmaAlign);
    const uint32_t lineSde = AlignUp(256U + 16U * (wCoded >> 4), kDmaAlign);
    uint32_t seStats = 0U;
    if (wCoded * hCoded > 4096U * 2160U) seStats = 0U;
    else if (wCoded * hCoded > 1920U * 1088U) seStats = 40U * 4U * frameNumLcu + 512U;
    else seStats = 1024U * frameNumLcu + 512U;
    seStats = AlignUp(seStats, kDmaAlign) * 2U;

    const uint32_t bseSliceCmd = (((8192U << 2) + 7U) & ~7U) * 6U;
    const uint32_t bseReg = (((512U << 3) + 7U) & ~7U) * 4U;
    const uint32_t vppReg = (((kVppSgMaxRegs << 3) + 31U) & ~31U) * 10U;
    const uint32_t lambdaLut = 256U * 11U;
    const uint32_t overrideBuf = AlignUp(16U * ((numLcuMb + 7U) >> 3), kDmaAlign) * 2U;
    const uint32_t irBuf = (((frameNumLcu << 1) + 7U) & ~7U) * 3U;
    const uint32_t vpss1 = (((8192U >> 2) << 5) * pipes) + 64U;
    const uint32_t maxDim = (wCoded > hCoded) ? wCoded : hCoded;
    const uint32_t vpssLb = (((((maxDim + 3U) >> 2) << 5) + 256U) * 16U) + vpss1;
    const uint32_t topFeSao = AlignUp(16U * (wCoded >> 5), kDmaAlign);

    const uint32_t scratch1Sz =
        lineBufCtrl + lineBufData + lineBufCtrl2 + leftLineCtrl +
        vpssLb + colMv + topLineFe + leftLineFe + lineReconPix +
        leftLineRecon + leftMetaY + leftMetaUv +
        colRc + frameRc + lcuBitCnt + lcuBitmap + lineSde +
        topFeSao + overrideBuf + bseReg + vppReg + spsPps +
        sliceCmd + bseSliceCmd + irBuf + sliceInfo + lambdaLut +
        seStats + 1024U;

    // 3. SCRATCH_2 (0x8) - reconstructed reference UBWC frames
    uint32_t scratch2Sz = 0U;
    if (!tenBit) {
        const uint32_t ah2 = AlignUp(height, 32U);
        const uint32_t ch2 = AlignUp(height >> 1, 32U);
        const uint32_t aw2 = AlignUp(width, 128U);
        const uint32_t metaStride = AlignUp(DivRoundUp(width, 32U), 64U);
        const uint32_t metaHeight = AlignUp(DivRoundUp(height, 8U), 16U);
        const uint32_t metaY = AlignUp(metaStride * metaHeight, 4096U);
        const uint32_t metaC = metaY;
        scratch2Sz = (((ah2 + ch2) * aw2 + metaY + metaC) * (numRef + 3U)) + 4096U;
    } else {
        const uint32_t refBufH = AlignUp(height, 32U);
        const uint32_t refLumaStride = DivRoundUp(width, 192U) * 192U;
        const uint32_t refStride = AlignUp(4U * (refLumaStride / 3U), 128U);
        const uint32_t lumaSz = AlignUp(refBufH * refStride, 4096U);
        const uint32_t chromaSz = AlignUp(refStride * AlignUp((height + 1U) >> 1, 32U), 4096U);
        const uint32_t metaStride = AlignUp(DivRoundUp(width, 48U), 64U);
        const uint32_t metaHeight = AlignUp(DivRoundUp(height, 4U), 16U);
        const uint32_t metaY = AlignUp(metaStride * metaHeight, 4096U);
        scratch2Sz = ((lumaSz + chromaSz + metaY + metaY) * (numRef + 3U)) + 4096U;
    }

    auto push = [&](uint32_t type, uint32_t sz, uint32_t cnt) noexcept {
        if (sz == 0U || out.count >= 10U) return;
        BufferRequirements& br = out.items[out.count++];
        br.type         = type;
        br.size         = sz;
        br.count_min    = cnt;
        br.count_actual = 1U;
        br.hold_count   = 1U;
        br.contiguous   = 1U;
        br.alignment    = kDmaAlign;
    };

    push(kBufInput, CalcEncInputFrameSize(width, height), kMinEncBufs);
    push(kBufOutput, CalcEncOutputFrameSize(width, height, rcType), kMinEncBufs);
    push(kBufInternalScratch, scratchSz, 1U);
    push(kBufInternalScratch1, scratch1Sz, 1U);
    push(kBufInternalScratch2, scratch2Sz, 1U);
    push(kBufInternalPersist, kIris2EncPersistSize, 1U);
}

inline bool ParseSessionBufferReqs(const uint8_t* pkt, uint32_t pktBytes, ParsedBufReqs& out) noexcept {
    memset(&out, 0, sizeof(out));
    if (!pkt || pktBytes < sizeof(MsgSessionPropertyInfoHdr)) return false;
    const auto* hdr = reinterpret_cast<const MsgSessionPropertyInfoHdr*>(pkt);
    if (hdr->shdr.hdr.pkt_type != kMsgSessionPropertyInfo || hdr->property != kPropConfigBufferRequirements) return false;
    const uint8_t* cur = pkt + sizeof(MsgSessionPropertyInfoHdr);
    const uint8_t* end = pkt + pktBytes;
    while (cur + sizeof(BufferRequirements) <= end && out.count < 10U) {
        memcpy(&out.items[out.count], cur, sizeof(BufferRequirements));
        cur += sizeof(BufferRequirements);
        ++out.count;
    }
    return out.count > 0U;
}

struct ParsedSeqChange {
    bool     insufficient = false;
    bool     interlaced = false;
    uint32_t bitDepth = 0U;
    uint32_t width        = 0U;
    uint32_t height       = 0U;
    uint32_t minBufCount  = 0U;
    uint32_t cropX        = 0U;
    uint32_t cropY        = 0U;
    uint32_t cropW        = 0U;
    uint32_t cropH        = 0U;
};

inline bool ParseEventSeqChanged(const uint8_t* pkt, uint32_t pktBytes, ParsedSeqChange& out) noexcept {
    memset(&out, 0, sizeof(out));
    if (!pkt || pktBytes < sizeof(MsgEventNotifyHdr)) return false;
    const auto* hdr = reinterpret_cast<const MsgEventNotifyHdr*>(pkt);
    if (hdr->shdr.hdr.pkt_type != kMsgEventNotify) return false;
    if (hdr->event_id != kEventSessionSeqChanged || hdr->shdr.hdr.size != pktBytes) return false;
    if (hdr->event_data1 != kEventSeqChangedSufficient && hdr->event_data1 != kEventSeqChangedInsufficient) return false;
    out.insufficient = (hdr->event_data1 == kEventSeqChangedInsufficient);

    const uint8_t* cur = pkt + sizeof(MsgEventNotifyHdr);
    const uint8_t* end = pkt + pktBytes;
    for (uint32_t i = 0U; i < hdr->event_data2; ++i) {
        if (end - cur < 4) return false;
        uint32_t ptype = 0U;
        memcpy(&ptype, cur, 4U); cur += 4U;
        switch (ptype) {
        case kPropParamFrameSize:
            if (static_cast<size_t>(end - cur) < 12U) return false;
            memcpy(&out.width, cur + 4U, 4U);
            memcpy(&out.height, cur + 8U, 4U);
            cur += 12U;
            break;
        case kPropParamProfileLevelCurrent:
        case kPropParamVdecPixelBitDepth:
            if (static_cast<size_t>(end - cur) < 8U) return false;
            if (ptype == kPropParamVdecPixelBitDepth) memcpy(&out.bitDepth, cur + 4U, 4U);
            cur += 8U;
            break;
        case kPropParamVdecPicStruct:
        case kPropParamVdecColourSpace:
        case kPropConfigVdecEntropy:
            if (static_cast<size_t>(end - cur) < 4U) return false;
            if (ptype == kPropParamVdecPicStruct) {
                uint32_t progressive = 0U;
                memcpy(&progressive, cur, 4U);
                out.interlaced = progressive != 1U;
            }
            cur += 4U;
            break;
        case kPropConfigBufferRequirements:
            if (static_cast<size_t>(end - cur) < sizeof(BufferRequirements)) return false;
            {
                BufferRequirements br{};
                memcpy(&br, cur, sizeof(br));
                if (br.count_min > out.minBufCount) out.minBufCount = br.count_min;
            }
            cur += sizeof(BufferRequirements);
            break;
        case kPropParamVdecDpbCounts:
            if (static_cast<size_t>(end - cur) < 20U) return false;
            {
                uint32_t fwMin = 0U;
                memcpy(&fwMin, cur + 16U, 4U);
                if (fwMin > out.minBufCount) out.minBufCount = fwMin;
            }
            cur += 20U;
            break;
        case kPropParamCropOffsets:
            if (end - cur < 28) return false;
            memcpy(&out.cropX, cur + 12U, 4U);
            memcpy(&out.cropY, cur + 16U, 4U);
            memcpy(&out.cropW, cur + 20U, 4U);
            memcpy(&out.cropH, cur + 24U, 4U);
            cur += 28U;
            break;
        default:
            return false;
        }
    }
    return true;
}

} // namespace epi::venus::hfi
