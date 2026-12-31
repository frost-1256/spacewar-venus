#pragma once
#include <vector>
#include <stdint.h>
#include <string.h>
namespace epi::video {
struct FrameSlice {
    size_t   offset;
    size_t   length;
    uint64_t ptsUs;
};

// Splits Annex-B H.264 or HEVC elementary stream into Access Units (each starting at SPS/AUD or VCL boundary)
inline std::vector<FrameSlice> SplitAnnexB(const std::vector<uint8_t>& data, bool hevc) {
    struct Nalu { size_t start; size_t len; uint8_t type; };
    std::vector<Nalu> nalus;
    const size_t n = data.size();
    size_t i = 0;
    while (i + 3 < n) {
        size_t scLen = 0;
        if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1) scLen = 3;
        else if (i + 4 < n && data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 0 && data[i + 3] == 1) scLen = 4;
        if (scLen == 0) { ++i; continue; }
        size_t j = i + scLen;
        while (j + 3 < n) {
            if (data[j] == 0 && data[j + 1] == 0 &&
                (data[j + 2] == 1 || (j + 4 < n && data[j + 2] == 0 && data[j + 3] == 1))) break;
            ++j;
        }
        if (j + 3 >= n) j = n;
        uint8_t b = (i + scLen < j) ? data[i + scLen] : 0;
        uint8_t ntype = (hevc) ? ((b >> 1) & 0x3F) : (b & 0x1F);
        nalus.push_back({ i, j - i, ntype });
        i = j;
    }

    std::vector<FrameSlice> aus;
    if (nalus.empty()) return aus;

    auto isVcl = [hevc](uint8_t t) -> bool {
        if (hevc) return t <= 31;
        return (t >= 1 && t <= 5);
    };

    size_t auStart = nalus[0].start;
    bool hasVcl = false;
    uint64_t pts = 0;
    for (size_t k = 0; k < nalus.size(); ++k) {
        const bool vcl = isVcl(nalus[k].type);
        const bool nonVclHdr = (hevc)
            ? (nalus[k].type == 32 || nalus[k].type == 33 || nalus[k].type == 34 || nalus[k].type == 35)
            : (nalus[k].type == 7 || nalus[k].type == 8 || nalus[k].type == 9);
        // H.264 first_mb_in_slice == 0 starts with Exp-Golomb bit 1.
        // HEVC first_slice_segment_in_pic_flag follows its two-byte header.
        const auto pos = nalus[k].start;
        const auto payload = pos + (data[pos + 2] == 1 ? 3U : 4U) +
                             (hevc ? 2U : 1U);
        const bool firstSlice = vcl && payload < n && (data[payload] & 0x80U);
        if (hasVcl && (firstSlice || nonVclHdr)) {
            aus.push_back({ auStart, nalus[k].start - auStart, pts });
            pts += 33333ULL;
            auStart = nalus[k].start;
            hasVcl = false;
        }
        if (vcl) hasVcl = true;
    }
    if (hasVcl || aus.empty()) {
        aus.push_back({ auStart, n - auStart, pts });
    }
    return aus;
}

// Splits IVF container (VP9 / VP8) into frame slices
inline std::vector<FrameSlice> SplitIvf(const std::vector<uint8_t>& data) {
    std::vector<FrameSlice> frames;
    if (data.size() < 32 || memcmp(data.data(), "DKIF", 4) != 0) return frames;
    if (data[4] || data[5] || data[6] != 32 || data[7]) return {};
    uint32_t rate = 0, scale = 0;
    memcpy(&rate, data.data()+16, 4);
    memcpy(&scale, data.data()+20, 4);
    if (!rate || !scale) return {};
    size_t off = 32;
    while (off + 12 <= data.size()) {
        uint32_t fsz = 0;
        uint64_t pts = 0;
        memcpy(&fsz, data.data() + off, 4);
        memcpy(&pts, data.data() + off + 4, 8);
        off += 12;
        // One IVF record is one access unit, including any VP9 superframe index.
        if (!fsz || fsz > data.size()-off || pts > UINT64_MAX / 1000000ULL / scale) return {};
        frames.push_back({ off, fsz, pts * 1000000ULL * scale / rate });
        off += fsz;
    }
    if (off != data.size()) return {};
    return frames;
}

}
