// SPDX-License-Identifier: MIT
#pragma once
#define NOMINMAX
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mftransform.h>
#include <mferror.h>
#include <d3d11.h>
#include <dxgi1_2.h>
#include <wrl/client.h>
#include <utility>
#include "../common/epivenus_ioctl.h"
#include "mft_core.hxx"

namespace epi::mft {
using Microsoft::WRL::ComPtr;
inline constexpr GUID CLSID_EpiVenusVideoDecoder =
    {0x37e89df6,0x2d84,0x4720,{0x95,0x24,0x45,0x69,0xd4,0xf0,0x2f,0x8a}};
inline constexpr wchar_t name[]=L"Spacewar Venus Hardware Video Decoder";
inline const GUID subtypes[]={MFVideoFormat_H264,MFVideoFormat_HEVC,MFVideoFormat_VP90};
inline constexpr uint32_t codecs[]={EPIVENUS_CODEC_H264,EPIVENUS_CODEC_HEVC,EPIVENUS_CODEC_VP9};
inline bool matchInputCodec(REFGUID sub,Codec& out) noexcept {
    if (sub==MFVideoFormat_H264 || sub==MFVideoFormat_H264_ES) { out=Codec::H264; return true; }
    if (sub==MFVideoFormat_HEVC || sub==MFVideoFormat_HEVC_ES) { out=Codec::HEVC; return true; }
    if (sub==MFVideoFormat_VP90) { out=Codec::VP9; return true; }
    return false;
}
inline void check(HRESULT hr) { if (FAILED(hr)) throw hr; }
inline HRESULT winerr() {
    DWORD e=GetLastError();
    return e?HRESULT_FROM_WIN32(e):E_FAIL;
}
template<class F> HRESULT boundary(F&& f) noexcept {
    try { return f(); }
    catch (HRESULT hr) { return hr; }
    catch (const std::bad_alloc&) { return E_OUTOFMEMORY; }
    catch (...) { return E_UNEXPECTED; }
}
struct LockedBuffer {
    ComPtr<IMFMediaBuffer> buffer;
    BYTE* ptr=nullptr;
    DWORD capacity=0,len=0;
    explicit LockedBuffer(IMFMediaBuffer* b):buffer(b) { check(buffer->Lock(&ptr,&capacity,&len)); }
    ~LockedBuffer() { buffer->Unlock(); }
    LockedBuffer(const LockedBuffer&)=delete;
};
inline ComPtr<IMFSample> makeSample(const BYTE* data,DWORD bytes,Timing t) {
    ComPtr<IMFSample> sample;
    ComPtr<IMFMediaBuffer> buffer;
    check(MFCreateSample(&sample));
    check(MFCreateMemoryBuffer(bytes,&buffer));
    { LockedBuffer l(buffer.Get()); memcpy(l.ptr,data,bytes); }
    check(buffer->SetCurrentLength(bytes));
    check(sample->AddBuffer(buffer.Get()));
    check(sample->SetSampleTime(t.pts));
    check(sample->SetSampleDuration(t.duration));
    return sample;
}
inline ComPtr<IMFSample> makeNv12Sample(const BYTE* tightNv12,Geometry g,UINT32 stride,Timing t) {
    const UINT32 useStride=stride?stride:g.w;
    const DWORD bytes=g.bytesForStride(useStride);
    if (!bytes) throw MF_E_INVALIDMEDIATYPE;
    ComPtr<IMFSample> sample;
    ComPtr<IMFMediaBuffer> buffer;
    check(MFCreateSample(&sample));
    check(MFCreateMemoryBuffer(bytes,&buffer));
    {
        LockedBuffer l(buffer.Get());
        if (!CopyNv12Strided(tightNv12,g.w,g.h,l.ptr,useStride,l.capacity)) throw MF_E_BUFFERTOOSMALL;
    }
    check(buffer->SetCurrentLength(bytes));
    check(sample->AddBuffer(buffer.Get()));
    check(sample->SetSampleTime(t.pts));
    check(sample->SetSampleDuration(t.duration));
    return sample;
}
inline ComPtr<IMFMediaType> videoType(REFGUID subtype) {
    ComPtr<IMFMediaType> mt;
    check(MFCreateMediaType(&mt));
    check(mt->SetGUID(MF_MT_MAJOR_TYPE,MFMediaType_Video));
    check(mt->SetGUID(MF_MT_SUBTYPE,subtype));
    return mt;
}
inline ComPtr<IMFMediaType> nv12Type(Geometry g,UINT32 rate,UINT32 den,UINT32 stride=0) {
    const UINT32 useStride=stride?stride:g.w;
    const UINT32 sampleBytes=g.bytesForStride(useStride);
    if (!sampleBytes) throw MF_E_INVALIDMEDIATYPE;
    auto mt=videoType(MFVideoFormat_NV12);
    check(MFSetAttributeSize(mt.Get(),MF_MT_FRAME_SIZE,g.w,g.h));
    check(MFSetAttributeRatio(mt.Get(),MF_MT_FRAME_RATE,rate,den));
    check(MFSetAttributeRatio(mt.Get(),MF_MT_PIXEL_ASPECT_RATIO,1,1));
    check(mt->SetUINT32(MF_MT_DEFAULT_STRIDE,useStride));
    check(mt->SetUINT32(MF_MT_INTERLACE_MODE,MFVideoInterlace_Progressive));
    check(mt->SetUINT32(MF_MT_ALL_SAMPLES_INDEPENDENT,TRUE));
    check(mt->SetUINT32(MF_MT_FIXED_SIZE_SAMPLES,TRUE));
    check(mt->SetUINT32(MF_MT_SAMPLE_SIZE,sampleBytes));
    MFVideoArea area{};
    area.OffsetX.value=static_cast<short>(g.x);
    area.OffsetY.value=static_cast<short>(g.y);
    area.Area={static_cast<LONG>(g.cw),static_cast<LONG>(g.ch)};
    check(mt->SetBlob(MF_MT_MINIMUM_DISPLAY_APERTURE,reinterpret_cast<const BYTE*>(&area),sizeof(area)));
    return mt;
}
struct Runtime {
    Runtime() {
        check(CoInitializeEx(nullptr,COINIT_MULTITHREADED));
        HRESULT hr=MFStartup(MF_VERSION);
        if (FAILED(hr)) { CoUninitialize(); throw hr; }
    }
    ~Runtime() { MFShutdown(); CoUninitialize(); }
};
}
