// SPDX-License-Identifier: MIT
#pragma once
#include <cstdint>
#include <cstring>
#include <vector>
#include <deque>
#include <algorithm>
#include <limits>

namespace epi::mft {
using Bytes = std::vector<uint8_t>;
enum class Codec { H264, HEVC, VP9 };
constexpr size_t maxAU = 2U << 20;

struct Geometry {
    uint32_t w=0,h=0,x=0,y=0,cw=0,ch=0;
    bool valid() const noexcept {
        return w>=2 && h>=2 && w<=4096 && h<=2176 && !((w|h)&1) &&
            cw && ch && cw<=w && ch<=h && x<=w-cw && y<=h-ch;
    }
    uint32_t bytes() const noexcept { return valid()?w*h*3/2:0; }
    uint32_t bytesForStride(uint32_t stride) const noexcept {
        if (!valid() || stride < w || stride > 8192U) return 0U;
        const uint64_t rows = uint64_t(h) + uint64_t(h / 2U);
        const uint64_t total = uint64_t(stride) * rows;
        return total <= 0xFFFFFFFFULL ? static_cast<uint32_t>(total) : 0U;
    }
    bool operator==(const Geometry& b) const noexcept {
        return w==b.w && h==b.h && x==b.x && y==b.y && cw==b.cw && ch==b.ch;
    }
};

inline bool CopyNv12Strided(const uint8_t* src, uint32_t w, uint32_t h,
                            uint8_t* dst, uint32_t dstStride, uint32_t dstCap) noexcept {
    if (!src || !dst || w < 2U || h < 2U || ((w | h) & 1U) || dstStride < w) return false;
    const uint32_t uvH = h >> 1;
    const uint64_t need = uint64_t(dstStride) * (uint64_t(h) + uvH);
    if (need > dstCap) return false;
    if (dstStride == w) {
        memcpy(dst, src, static_cast<size_t>(need));
        return true;
    }
    for (uint32_t r = 0U; r < h; ++r) {
        memcpy(dst + static_cast<size_t>(r) * dstStride, src + static_cast<size_t>(r) * w, w);
    }
    const uint8_t* srcUv = src + static_cast<size_t>(w) * h;
    uint8_t* dstUv = dst + static_cast<size_t>(dstStride) * h;
    for (uint32_t r = 0U; r < uvH; ++r) {
        memcpy(dstUv + static_cast<size_t>(r) * dstStride, srcUv + static_cast<size_t>(r) * w, w);
    }
    return true;
}

inline const Bytes& SelectExtradataBlob(const Bytes& seqHdr, const Bytes& userData) noexcept {
    return !seqHdr.empty() ? seqHdr : userData;
}

inline size_t Prefix(const Bytes& b,size_t i) {
    if (i>=b.size() || b.size()-i<3 || b[i] || b[i+1]) return 0;
    if (b[i+2]==1) return 3;
    return b.size()-i>=4 && !b[i+2] && b[i+3]==1 ? 4:0;
}

struct Converter {
    Codec codec=Codec::H264;
    Bytes header;
    unsigned length=0;
    bool pending=true;

    static bool appendNal(const Bytes& b,size_t& pos,unsigned n,Bytes& result) {
        if (!n || n>4 || pos>b.size() || b.size()-pos<n) return false;
        size_t len=0;
        while (n--) len=(len<<8)|b[pos++];
        if (!len || len>b.size()-pos || len+4+result.size()>maxAU) return false;
        result.insert(result.end(),{0,0,0,1});
        result.insert(result.end(),b.data()+pos,b.data()+pos+len);
        pos+=len;
        return true;
    }
    bool configure(Codec c,const Bytes& extra) {
        codec=c; length=0; header.clear(); pending=true;
        if (extra.empty() || c==Codec::VP9) return true;
        if (extra.size()>maxAU) return false;
        if (Prefix(extra,0)) { header=extra; return true; }
        if (extra[0]!=1) return false;
        const bool hevc=c==Codec::HEVC;
        if (extra.size()<(hevc?23U:7U)) return false;
        length=1+(extra[hevc?21:4]&3U);
        size_t pos=hevc?23:6;
        unsigned arrays=hevc?extra[22]:2;
        for (unsigned a=0;a<arrays;++a) {
            unsigned count;
            if (hevc) {
                if (extra.size()-pos<3) return false;
                ++pos; // completeness and NAL type
                count=(unsigned(extra[pos])<<8)|extra[pos+1]; pos+=2;
            } else if (!a) count=extra[5]&31;
            else {
                if (pos==extra.size()) return false;
                count=extra[pos++];
            }
            while (count--) if (!appendNal(extra,pos,2,header)) return false;
        }
        return true;
    }

    bool convert(const Bytes& b,bool clean,Bytes& out) {
        if (b.empty() || b.size()>maxAU) return false;
        if (codec==Codec::VP9) { out=b; return true; }
        out.clear();
        // Prefer the configuration record when 00 00 01 xx is a valid length.
        if (length || !Prefix(b,0)) {
            size_t pos=0;
            while (pos<b.size()) {
                if (!appendNal(b,pos,length?length:4,out)) {
                    if (!Prefix(b,0)) return false;
                    out=b; break;
                }
            }
        } else out=b;
        if (pending && !header.empty()) {
            bool key=clean;
            unsigned sets=0;
            for (size_t i=0;i<out.size();) {
                size_t n=Prefix(out,i);
                if (!n) { ++i; continue; }
                i+=n;
                if (i>=out.size()) return false;
                if (codec==Codec::HEVC) {
                    unsigned t=(out[i]>>1)&63;
                    if (t>=16 && t<=23) key=true;
                    if (t>=32 && t<=34) sets|=1U<<(t-32);
                } else {
                    unsigned t=out[i]&31;
                    if (t==5) key=true;
                    if (t==7 || t==8) sets|=1U<<(t-7);
                }
            }
            if (key) {
                if (sets!=(codec==Codec::HEVC?7U:3U)) {
                    if (header.size()+out.size()>maxAU) return false;
                    out.insert(out.begin(),header.begin(),header.end());
                }
                pending=false;
            }
        }
        return !out.empty();
    }
};

struct Timing { int64_t pts=0,duration=0; };
struct Tracker {
    // Opaque round-trip tags preserve signed 100 ns timestamps through the
    // unsigned microsecond ABI, including out-of-order B pictures.
    struct Entry { uint64_t tag; Timing time; };
    std::deque<Entry> entries;
    uint64_t next=1;
    uint64_t add(Timing t) {
        if (entries.size()>=128) entries.pop_front(); // bound invisible VP9 frames
        entries.push_back({next++,t});
        return entries.back().tag;
    }
    Timing take(uint64_t tag,Timing fallback) {
        for (auto i=entries.begin();i!=entries.end();++i) if (i->tag==tag) {
            auto t=i->time; entries.erase(i); return t;
        }
        return fallback;
    }
};

constexpr size_t kMaxInFlightInputs = 8U;
constexpr size_t kMaxQueuedOutputs  = 4U;

enum class Signal { Need,Have,Change,Drained };
// Pipelined async MFT credit/backpressure state machine:
// keeps at most 1 outstanding METransformNeedInput event in the MF event queue
// (safe for flush/drain), while allowing up to maxInFlight inputs and maxOutputs
// queued samples concurrently.
struct Flow {
    bool running=false,draining=false,change=false;
    size_t inputCredits=0,inFlightInputs=0,queuedOutputs=0;
    size_t maxInFlight=kMaxInFlightInputs;
    size_t maxOutputs=kMaxQueuedOutputs;
    std::deque<Signal> events;

    bool hasCredit() const noexcept { return inputCredits>0; }
    bool hasOutput() const noexcept { return queuedOutputs>0; }
    void reset() {
        events.clear();
        running=draining=change=false;
        inputCredits=inFlightInputs=queuedOutputs=0;
    }
    void need() {
        if (running && !inputCredits && !draining && !change &&
            inFlightInputs < maxInFlight && queuedOutputs < maxOutputs) {
            events.push_back(Signal::Need);
            inputCredits=1;
        }
    }
    bool accept() {
        if (!inputCredits || !running || draining) return false;
        inputCredits=0;
        ++inFlightInputs;
        need();
        return true;
    }
    void inputDone() {
        if (inFlightInputs) --inFlightInputs;
        need();
    }
    void end() { running=false; inputCredits=0; }
    void drain() { end(); draining=true; }
    void publish() {
        ++queuedOutputs;
        events.push_back(Signal::Have);
    }
    void beginChange() {
        change=true;
        events.push_back(Signal::Change);
    }
    void renegotiated() {
        if (change) {
            change=false;
            if (queuedOutputs) events.push_back(Signal::Have);
            need();
        }
    }
    void outputTaken() {
        if (queuedOutputs) --queuedOutputs;
        need();
    }
    void complete() { draining=false; events.push_back(Signal::Drained); }
};
} // namespace epi::mft
