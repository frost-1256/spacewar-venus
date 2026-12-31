// SPDX-License-Identifier: MIT
#include "mft_win.hxx"
#include "../common/frame_split.hxx"
#include <mfreadwrite.h>
#include <cstdio>
#include <fstream>
#include <chrono>
#include <filesystem>
#include <atomic>

using namespace epi::mft;
namespace fs=std::filesystem;
using Clock=std::chrono::steady_clock;
namespace {
struct Options {
    fs::path input,out;
    unsigned codec=0;
    bool direct=true;
    bool d3d11=false;
    UINT32 width=1280,height=720;
};

struct D3D11TestContext {
    ComPtr<ID3D11Device> dev;
    ComPtr<ID3D11DeviceContext> ctx;
    ComPtr<IMFDXGIDeviceManager> mgr;
    ComPtr<ID3D11Texture2D> staging;
    UINT stagW=0,stagH=0,resetToken=0;
    void init() {
        UINT flags=D3D11_CREATE_DEVICE_VIDEO_SUPPORT|D3D11_CREATE_DEVICE_BGRA_SUPPORT;
        D3D_FEATURE_LEVEL levels[]={D3D_FEATURE_LEVEL_11_1,D3D_FEATURE_LEVEL_11_0};
        D3D_FEATURE_LEVEL got{};
        HRESULT hr=D3D11CreateDevice(nullptr,D3D_DRIVER_TYPE_HARDWARE,nullptr,flags,
                                     levels,2,D3D11_SDK_VERSION,&dev,&got,&ctx);
        if (FAILED(hr)) {
            hr=D3D11CreateDevice(nullptr,D3D_DRIVER_TYPE_HARDWARE,nullptr,D3D11_CREATE_DEVICE_BGRA_SUPPORT,
                                 levels,2,D3D11_SDK_VERSION,&dev,&got,&ctx);
        }
        if (FAILED(hr)) {
            hr=D3D11CreateDevice(nullptr,D3D_DRIVER_TYPE_WARP,nullptr,D3D11_CREATE_DEVICE_BGRA_SUPPORT,
                                 levels,2,D3D11_SDK_VERSION,&dev,&got,&ctx);
        }
        check(hr);
        ComPtr<ID3D10Multithread> mt;
        if (SUCCEEDED(dev.As(&mt))) (void)mt->SetMultithreadProtected(TRUE);
        check(MFCreateDXGIDeviceManager(&resetToken,&mgr));
        check(mgr->ResetDevice(dev.Get(),resetToken));
    }
    void readNv12(ID3D11Texture2D* tex,UINT32 w,UINT32 h,std::vector<BYTE>& out) {
        if (!staging || stagW!=w || stagH!=h) {
            staging.Reset();
            D3D11_TEXTURE2D_DESC d{};
            d.Width=w; d.Height=h; d.MipLevels=1; d.ArraySize=1;
            d.Format=DXGI_FORMAT_NV12; d.SampleDesc.Count=1;
            d.Usage=D3D11_USAGE_STAGING; d.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
            check(dev->CreateTexture2D(&d,nullptr,&staging));
            stagW=w; stagH=h;
        }
        ctx->CopyResource(staging.Get(),tex);
        D3D11_MAPPED_SUBRESOURCE map{};
        check(ctx->Map(staging.Get(),0,D3D11_MAP_READ,0,&map));
        out.resize(size_t(w)*(h+h/2));
        for (UINT32 y=0;y<h;++y)
            memcpy(out.data()+size_t(y)*w,static_cast<const BYTE*>(map.pData)+size_t(y)*map.RowPitch,w);
        const BYTE* uvSrc=static_cast<const BYTE*>(map.pData)+size_t(h)*map.RowPitch;
        BYTE* uvDst=out.data()+size_t(h)*w;
        for (UINT32 y=0;y<h/2;++y)
            memcpy(uvDst+size_t(y)*w,uvSrc+size_t(y)*map.RowPitch,w);
        ctx->Unmap(staging.Get(),0);
    }
};

struct Result {
    uint64_t hash=14695981039346656037ULL,bytes=0;
    unsigned count=0;
    std::ofstream file;
    Clock::time_point start=Clock::now();
    explicit Result(const Options& args) {
        if (!args.out.empty()) {
            if (fs::exists(args.out) && fs::equivalent(args.input,args.out)) throw E_INVALIDARG;
            file.exceptions(std::ios::badbit|std::ios::failbit);
            file.open(args.out,std::ios::binary);
        }
    }
    void row(const BYTE* p,size_t n) {
        for (size_t i=0;i<n;++i) { hash^=p[i]; hash*=1099511628211ULL; }
        if (file.is_open()) file.write(reinterpret_cast<const char*>(p),static_cast<std::streamsize>(n));
        bytes+=n;
    }
    void consume(IMFSample* s,IMFMediaType* mt,D3D11TestContext* d3d=nullptr) {
        UINT32 w=0,h=0;
        GUID subtype{};
        check(mt->GetGUID(MF_MT_SUBTYPE,&subtype));
        check(MFGetAttributeSize(mt,MF_MT_FRAME_SIZE,&w,&h));
        Geometry g{w,h,0,0,w,h};
        if (!g.valid() || subtype!=MFVideoFormat_NV12) throw MF_E_INVALIDMEDIATYPE;
        ComPtr<IMFMediaBuffer> b;
        check(s->GetBufferByIndex(0,&b));
        if (d3d) {
            ComPtr<IMFDXGIBuffer> dxgi;
            check(b.As(&dxgi));
            ComPtr<ID3D11Texture2D> tex;
            check(dxgi->GetResource(IID_PPV_ARGS(&tex)));
            std::vector<BYTE> linear;
            d3d->readNv12(tex.Get(),w,h,linear);
            if (!count) {
                const auto center=(h/2)*w+w/2;
                const auto uv=(h+h/4)*w+((w/2)&~1U);
                printf("NV12(D3D11) %ux%u center YUV=(%u,%u,%u)\n",w,h,linear[center],linear[uv],linear[uv+1]);
                fflush(stdout);
            }
            for (UINT32 y=0;y<h+h/2;++y) row(linear.data()+size_t(y)*w,w);
            ++count;
            return;
        }
        b.Reset();
        check(s->ConvertToContiguousBuffer(&b));
        LockedBuffer l(b.Get());
        UINT32 pitch=MFGetAttributeUINT32(mt,MF_MT_DEFAULT_STRIDE,w);
        if (l.len==g.bytes()) pitch=w;
        if (pitch<w || uint64_t(pitch)*(h+h/2)>l.len) throw MF_E_BUFFERTOOSMALL;
        if (!count) {
            const auto center=(h/2)*pitch+w/2;
            const auto uv=(h+h/4)*pitch+((w/2)&~1U);
            printf("NV12 %ux%u center YUV=(%u,%u,%u)\n",w,h,l.ptr[center],l.ptr[uv],l.ptr[uv+1]);
            fflush(stdout);
        }
        for (UINT32 y=0;y<h+h/2;++y) row(l.ptr+size_t(y)*pitch,w);
        ++count;
    }
    void finish() {
        if (file.is_open()) file.close();
        double elapsed=std::chrono::duration<double>(Clock::now()-start).count();
        printf("frames=%u bytes=%llu FPS=%.2f FNV1a64=0x%016llX\n",count,bytes,
               elapsed>0?count/elapsed:0.,hash);
        if (!count) throw MF_E_INVALID_STREAM_DATA;
    }
};

ComPtr<IMFActivate> findDecoder(unsigned codec) {
    MFT_REGISTER_TYPE_INFO in{MFMediaType_Video,subtypes[codec]},out{MFMediaType_Video,MFVideoFormat_NV12};
    IMFActivate** list=nullptr; UINT32 count=0;
    check(MFTEnumEx(MFT_CATEGORY_VIDEO_DECODER,MFT_ENUM_FLAG_ASYNCMFT,
                    &in,&out,&list,&count));
    ComPtr<IMFActivate> found;
    for (UINT32 i=0;i<count;++i) {
        GUID cls{};
        if (SUCCEEDED(list[i]->GetGUID(MFT_TRANSFORM_CLSID_Attribute,&cls)) && cls==CLSID_EpiVenusVideoDecoder)
            found=list[i];
        list[i]->Release();
    }
    CoTaskMemFree(list);
    printf("%s -> NV12: %s\n",codec==0?"H264":codec==1?"HEVC":"VP90",found?"EpiVenus found":"EpiVenus missing");
    return found;
}

struct Instance {
    HMODULE dll=nullptr;
    ComPtr<IMFActivate> activation;
    ComPtr<IMFTransform> mft;
    void create(const Options& o) {
        if (!o.direct) {
            activation=findDecoder(o.codec);
            if (!activation) throw REGDB_E_CLASSNOTREG;
            check(activation->ActivateObject(IID_PPV_ARGS(&mft)));
        } else {
            wchar_t exe[32768]{};
            auto n=GetModuleFileNameW(nullptr,exe,32768);
            if (!n || n>=32768) throw winerr();
            auto path=fs::path(exe).parent_path()/L"EpiVenusMft.dll";
            dll=LoadLibraryExW(path.c_str(),nullptr,LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR|LOAD_LIBRARY_SEARCH_SYSTEM32);
            if (!dll) throw winerr();
            FARPROC entry=GetProcAddress(dll,"DllGetClassObject");
            if (!entry) throw winerr();
            using GetClass=HRESULT(WINAPI*)(REFCLSID,REFIID,void**);
            GetClass get=nullptr;
            static_assert(sizeof(get)==sizeof(entry));
            memcpy(&get,&entry,sizeof(get));
            ComPtr<IClassFactory> f;
            check(get(CLSID_EpiVenusVideoDecoder,IID_PPV_ARGS(&f)));
            check(f->CreateInstance(nullptr,IID_PPV_ARGS(&mft)));
        }
        ComPtr<IMFAttributes> a;
        check(mft->GetAttributes(&a));
        if (!MFGetAttributeUINT32(a.Get(),MF_TRANSFORM_ASYNC,0)) throw E_UNEXPECTED;
        if (!MFGetAttributeUINT32(a.Get(),MF_SA_D3D11_AWARE,0)) throw E_UNEXPECTED;
        ComPtr<IMFAttributes> oa;
        check(mft->GetOutputStreamAttributes(0,&oa));
        if (!(MFGetAttributeUINT32(oa.Get(),MF_SA_D3D11_BINDFLAGS,0)&D3D11_BIND_SHADER_RESOURCE)) throw E_UNEXPECTED;
        if (mft->ProcessMessage(MFT_MESSAGE_NOTIFY_BEGIN_STREAMING,0)!=MF_E_TRANSFORM_ASYNC_LOCKED)
            throw E_UNEXPECTED;
        check(a->SetUINT32(MF_TRANSFORM_ASYNC_UNLOCK,TRUE));
    }
    ~Instance() {
        ComPtr<IMFShutdown> shutdown;
        if (mft && SUCCEEDED(mft.As(&shutdown))) shutdown->Shutdown();
        shutdown.Reset(); mft.Reset();
        if (activation) activation->ShutdownObject();
        if (dll) FreeLibrary(dll);
    }
};

// A bounded asynchronous event wait avoids timer-polling overhead in FPS measurements.
class EventWait final : public IMFAsyncCallback {
    std::atomic<ULONG> refs{1};
    HANDLE signal=CreateEventW(nullptr,FALSE,FALSE,nullptr);
    ComPtr<IMFAsyncResult> result;
    ~EventWait() { if (signal) CloseHandle(signal); }
public:
    STDMETHODIMP QueryInterface(REFIID id,void** pp) override {
        if (!pp) return E_POINTER;
        *pp=nullptr;
        if (id!=IID_IUnknown && id!=__uuidof(IMFAsyncCallback)) return E_NOINTERFACE;
        *pp=static_cast<IMFAsyncCallback*>(this); AddRef(); return S_OK;
    }
    STDMETHODIMP_(ULONG) AddRef() override { return ++refs; }
    STDMETHODIMP_(ULONG) Release() override { auto n=--refs; if (!n) delete this; return n; }
    STDMETHODIMP GetParameters(DWORD*,DWORD*) override { return E_NOTIMPL; }
    STDMETHODIMP Invoke(IMFAsyncResult* r) override {
        result=r; SetEvent(signal); return S_OK;
    }
    MediaEventType next(IMFMediaEventGenerator* gen) {
        if (!signal) throw E_OUTOFMEMORY;
        check(gen->BeginGetEvent(this,nullptr));
        if (WaitForSingleObject(signal,30000)!=WAIT_OBJECT_0) throw HRESULT_FROM_WIN32(ERROR_TIMEOUT);
        ComPtr<IMFMediaEvent> e;
        check(gen->EndGetEvent(result.Get(),&e)); result.Reset();
        MediaEventType type=MEUnknown; HRESULT status=S_OK;
        check(e->GetType(&type)); check(e->GetStatus(&status)); check(status);
        if (type==MEError) throw E_FAIL;
        return type;
    }
};

// No device or registration needed. Exercise activation and asynchronous control paths.
void smoke() {
    Instance instance;
    instance.create(Options{});
    auto* m=instance.mft.Get();
    ComPtr<IMFMediaEventGenerator> gen;
    check(instance.mft.As(&gen));
    ComPtr<EventWait> waiter; waiter.Attach(new EventWait);
    check(m->ProcessMessage(MFT_MESSAGE_SET_D3D_MANAGER,0));
    {
        auto es=videoType(MFVideoFormat_H264_ES);
        check(MFSetAttributeSize(es.Get(),MF_MT_FRAME_SIZE,1280,720));
        const BYTE spsPps[]={0,0,0,1,0x67,1,0,0,0,1,0x68,2};
        check(es->SetBlob(MF_MT_USER_DATA,spsPps,sizeof(spsPps)));
        check(m->SetInputType(0,es.Get(),MFT_SET_TYPE_TEST_ONLY));
    }
    for (DWORD i=0;i<3;++i) {
        ComPtr<IMFMediaType> in,out;
        check(m->GetInputAvailableType(0,i,&in));
        check(MFSetAttributeSize(in.Get(),MF_MT_FRAME_SIZE,1280,720));
        check(m->SetInputType(0,in.Get(),MFT_SET_TYPE_TEST_ONLY));
        check(m->SetInputType(0,in.Get(),0));
        check(m->GetOutputAvailableType(0,0,&out));
        if (MFGetAttributeUINT32(out.Get(),MF_MT_SAMPLE_SIZE,0)!=1382400) throw E_UNEXPECTED;
        {
            auto padded=videoType(MFVideoFormat_NV12);
            check(MFSetAttributeSize(padded.Get(),MF_MT_FRAME_SIZE,1280,720));
            check(padded->SetUINT32(MF_MT_DEFAULT_STRIDE,1408));
            check(m->SetOutputType(0,padded.Get(),MFT_SET_TYPE_TEST_ONLY));
        }
        check(m->SetOutputType(0,out.Get(),0));
        check(m->ProcessMessage(MFT_MESSAGE_NOTIFY_BEGIN_STREAMING,0));
        check(m->ProcessMessage(MFT_MESSAGE_NOTIFY_START_OF_STREAM,0));
        if (waiter->next(gen.Get())!=METransformNeedInput) throw E_UNEXPECTED;
        check(m->ProcessMessage(MFT_MESSAGE_COMMAND_FLUSH,0));
        DWORD status=1;
        check(m->GetInputStatus(0,&status));
        if (status) throw E_UNEXPECTED;
        check(m->ProcessMessage(MFT_MESSAGE_NOTIFY_START_OF_STREAM,0));
        if (waiter->next(gen.Get())!=METransformNeedInput) throw E_UNEXPECTED;
        check(m->ProcessMessage(MFT_MESSAGE_NOTIFY_END_OF_STREAM,0));
        check(m->ProcessMessage(MFT_MESSAGE_COMMAND_DRAIN,0));
        if (waiter->next(gen.Get())!=METransformDrainComplete) throw E_UNEXPECTED;
        check(m->ProcessMessage(MFT_MESSAGE_NOTIFY_END_STREAMING,0));
    }
    puts("MFT_SMOKE_OK");
}

void decode(Options o) {
    std::ifstream f(o.input,std::ios::binary);
    if (!f) throw HRESULT_FROM_WIN32(ERROR_FILE_NOT_FOUND);
    Bytes data((std::istreambuf_iterator<char>(f)),std::istreambuf_iterator<char>());
    if (f.bad()) throw E_FAIL;
    bool vp9=o.codec==2;
    auto frames=vp9?epi::video::SplitIvf(data):epi::video::SplitAnnexB(data,o.codec==1);
    if (frames.empty()) throw MF_E_INVALID_STREAM_DATA;
    UINT32 rate=30,den=1;
    if (vp9) {
        if (memcmp(data.data()+8,"VP90",4)) throw MF_E_INVALIDMEDIATYPE;
        o.width=UINT32(data[12])+(UINT32(data[13])<<8);
        o.height=UINT32(data[14])+(UINT32(data[15])<<8);
        memcpy(&rate,data.data()+16,4); memcpy(&den,data.data()+20,4);
    }
    Instance instance;
    instance.create(o);
    auto* m=instance.mft.Get();
    D3D11TestContext d3d;
    if (o.d3d11) {
        d3d.init();
        check(m->ProcessMessage(MFT_MESSAGE_SET_D3D_MANAGER,reinterpret_cast<ULONG_PTR>(d3d.mgr.Get())));
        puts("D3D11 manager attached (MF_SA_D3D11_AWARE=1)");
        fflush(stdout);
    }
    ComPtr<IMFMediaEventGenerator> gen;
    check(instance.mft.As(&gen));
    ComPtr<EventWait> waiter; waiter.Attach(new EventWait);
    auto in=videoType(subtypes[o.codec]);
    check(MFSetAttributeSize(in.Get(),MF_MT_FRAME_SIZE,o.width,o.height));
    check(MFSetAttributeRatio(in.Get(),MF_MT_FRAME_RATE,rate,den));
    check(m->SetInputType(0,in.Get(),0));
    ComPtr<IMFMediaType> out;
    auto negotiate=[&] {
        out.Reset();
        check(m->GetOutputAvailableType(0,0,&out));
        check(m->SetOutputType(0,out.Get(),0));
    };
    negotiate();
    check(m->ProcessMessage(MFT_MESSAGE_NOTIFY_BEGIN_STREAMING,0));
    check(m->ProcessMessage(MFT_MESSAGE_NOTIFY_START_OF_STREAM,0));
    Result stats(o);
    size_t i=0; bool draining=false;
    for (;;) {
        auto type=waiter->next(gen.Get());
        if (type==METransformNeedInput && !draining) {
            if (i==frames.size()) {
                check(m->ProcessMessage(MFT_MESSAGE_NOTIFY_END_OF_STREAM,0));
                check(m->ProcessMessage(MFT_MESSAGE_COMMAND_DRAIN,0)); draining=true;
            } else {
                const auto& u=frames[i++];
                if (u.length>maxAU || u.ptsUs>INT64_MAX/10ULL) throw MF_E_INVALID_STREAM_DATA;
                auto s=makeSample(data.data()+u.offset,static_cast<DWORD>(u.length),
                                  {static_cast<int64_t>(10*u.ptsUs),10000000LL*den/rate});
                check(m->ProcessInput(0,s.Get(),0));
            }
        } else if (type==METransformHaveOutput) {
            MFT_OUTPUT_DATA_BUFFER b{}; DWORD status=0;
            auto hr=m->ProcessOutput(0,1,&b,&status);
            ComPtr<IMFSample> s; s.Attach(b.pSample);
            if (b.pEvents) b.pEvents->Release();
            if (hr==MF_E_TRANSFORM_STREAM_CHANGE) { negotiate(); continue; }
            check(hr);
            if (!s) throw E_UNEXPECTED;
            stats.consume(s.Get(),out.Get(),o.d3d11?&d3d:nullptr);
        } else if (type==METransformDrainComplete) {
            if (!draining) throw E_UNEXPECTED;
            break;
        }
    }
    check(m->ProcessMessage(MFT_MESSAGE_NOTIFY_END_STREAMING,0));
    if (o.d3d11) check(m->ProcessMessage(MFT_MESSAGE_SET_D3D_MANAGER,0));
    printf("Submitted %zu access units. ",i);
    stats.finish();
}

void reader(const Options& o) {
    ComPtr<IMFAttributes> a; check(MFCreateAttributes(&a,2));
    check(a->SetUINT32(MF_READWRITE_ENABLE_HARDWARE_TRANSFORMS,TRUE));
    ComPtr<IMFSourceReader> r;
    check(MFCreateSourceReaderFromURL(o.input.c_str(),a.Get(),&r));
    constexpr DWORD video=static_cast<DWORD>(MF_SOURCE_READER_FIRST_VIDEO_STREAM);
    check(r->SetStreamSelection(static_cast<DWORD>(MF_SOURCE_READER_ALL_STREAMS),FALSE));
    check(r->SetStreamSelection(video,TRUE));
    auto type=videoType(MFVideoFormat_NV12);
    check(r->SetCurrentMediaType(video,nullptr,type.Get()));
    type.Reset(); check(r->GetCurrentMediaType(video,&type));
    bool selected=false;
    ComPtr<IMFSourceReaderEx> ex;
    if (SUCCEEDED(r.As(&ex))) for (DWORD i=0;i<32;++i) {
        ComPtr<IMFTransform> transform;
        GUID cat{},cls{};
        if (FAILED(ex->GetTransformForStream(video,i,&cat,&transform))) break;
        ComPtr<IMFAttributes> attrs;
        if (transform && SUCCEEDED(transform->GetAttributes(&attrs)) &&
            SUCCEEDED(attrs->GetGUID(MFT_TRANSFORM_CLSID_Attribute,&cls)) && cls==CLSID_EpiVenusVideoDecoder)
            selected=true;
    }
    printf("Source Reader EpiVenus selection: %s\n",selected?"confirmed":"unconfirmed (another decoder may be active)");
    Result stats(o);
    for (;;) {
        DWORD flags=0;
        ComPtr<IMFSample> sample;
        check(r->ReadSample(video,0,nullptr,&flags,nullptr,&sample));
        if (flags&MF_SOURCE_READERF_ERROR) throw E_FAIL;
        if (flags&MF_SOURCE_READERF_CURRENTMEDIATYPECHANGED) {
            type.Reset(); check(r->GetCurrentMediaType(video,&type));
        }
        if (sample) stats.consume(sample.Get(),type.Get());
        if (flags&MF_SOURCE_READERF_ENDOFSTREAM) break;
    }
    stats.finish();
}
void runRegEntry(const char* entryName) {
    wchar_t exe[32768]{};
    auto n=GetModuleFileNameW(nullptr,exe,32768);
    if (!n || n>=32768) throw winerr();
    auto path=fs::path(exe).parent_path()/L"EpiVenusMft.dll";
    HMODULE dll=LoadLibraryExW(path.c_str(),nullptr,LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR|LOAD_LIBRARY_SEARCH_SYSTEM32);
    if (!dll) throw winerr();
    FARPROC proc=GetProcAddress(dll,entryName);
    if (!proc) { HRESULT hr=winerr(); FreeLibrary(dll); throw hr; }
    using FnReg=HRESULT(WINAPI*)();
    FnReg fn=nullptr;
    static_assert(sizeof(fn)==sizeof(proc));
    memcpy(&fn,&proc,sizeof(fn));
    HRESULT hr=fn();
    FreeLibrary(dll);
    printf("%s HRESULT=0x%08lX\n",entryName,static_cast<unsigned long>(hr));
    check(hr);
}
}

int wmain(int argc,wchar_t** argv) {
    auto hr=boundary([&]() -> HRESULT {
        Runtime runtime;
        if (argc==2 && !wcscmp(argv[1],L"smoke")) { smoke(); return S_OK; }
        if (argc==2 && !wcscmp(argv[1],L"register")) { runRegEntry("DllRegisterServer"); return S_OK; }
        if (argc==2 && !wcscmp(argv[1],L"unregister")) { runRegEntry("DllUnregisterServer"); return S_OK; }
        if (argc==2 && !wcscmp(argv[1],L"enum")) {
            bool ok=true;
            for (unsigned i=0;i<3;++i) if (!findDecoder(i)) ok=false;
            return ok?S_OK:REGDB_E_CLASSNOTREG;
        }
        if (argc<3) return E_INVALIDARG;
        Options o; o.input=argv[2];
        for (int i=3;i<argc;++i) {
            if (!wcscmp(argv[i],L"--out") && i+1<argc) o.out=argv[++i];
            else if (!wcscmp(argv[i],L"--direct")) o.direct=true;
            else if (!wcscmp(argv[i],L"--enum")) o.direct=false;
            else if (!wcscmp(argv[i],L"--d3d11")) o.d3d11=true;
            else if (!wcscmp(argv[i],L"--codec") && i+1<argc) {
                ++i;
                if (!_wcsicmp(argv[i],L"h264")) o.codec=0;
                else if (!_wcsicmp(argv[i],L"hevc")) o.codec=1;
                else if (!_wcsicmp(argv[i],L"vp9")) o.codec=2;
                else return E_INVALIDARG;
            } else if (!wcscmp(argv[i],L"--size") && i+1<argc) {
                if (swscanf_s(argv[++i],L"%ux%u",&o.width,&o.height)!=2) return E_INVALIDARG;
            } else return E_INVALIDARG;
        }
        if (!wcscmp(argv[1],L"decode")) decode(o);
        else if (!wcscmp(argv[1],L"source-reader")) reader(o);
        else return E_INVALIDARG;
        return S_OK;
    });
    if (FAILED(hr)) {
        fprintf(stderr,"epivenusmft_test failed HRESULT=0x%08lX\n",static_cast<unsigned long>(hr));
        if (hr==E_INVALIDARG) fprintf(stderr,"enum | decode FILE --codec h264|hevc|vp9 [--size WxH] [--direct|--enum] [--d3d11] [--out FILE] | source-reader FILE [--out FILE]\n");
        return 1;
    }
    return 0;
}
