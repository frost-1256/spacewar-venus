// SPDX-License-Identifier: MIT
#include "mft_win.hxx"
#include <atomic>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <string>

using namespace epi::mft;
namespace {
HMODULE module;
std::atomic<long> live{0};
struct Lifetime {
    Lifetime() { ++live; }
    ~Lifetime() { --live; }
};

// Only the worker touches this object. No lock spans a kernel request.
class Device {
    HANDLE file=INVALID_HANDLE_VALUE;
    uint32_t sid=0;
    Bytes rx;
    DWORD ioctl(DWORD op,void* src,DWORD size,void* dst=nullptr,DWORD cap=0) {
        DWORD got=0;
        if (!DeviceIoControl(file,op,src,size,dst,cap,&got,nullptr)) throw winerr();
        return got;
    }
public:
    ~Device() { close(); }
    bool opened() const { return sid!=0; }
    HRESULT close() noexcept {
        HRESULT result=S_OK;
        if (sid) {
            EPIVENUS_DEC_SESSION_ID_IN id{sid,0};
            result=boundary([&]{ ioctl(IOCTL_EPIVENUS_DEC_CLOSE,&id,sizeof(id)); return S_OK; });
            sid=0;
        }
        if (file!=INVALID_HANDLE_VALUE) { CloseHandle(file); file=INVALID_HANDLE_VALUE; }
        return result;
    }
    void open(Codec c,Geometry g) {
        if (opened()) return;
        file=CreateFileW(L"\\\\.\\EpiVenus",GENERIC_READ|GENERIC_WRITE,0,nullptr,OPEN_EXISTING,0,nullptr);
        if (file==INVALID_HANDLE_VALUE) throw winerr();
        EPIVENUS_DIAG_OUT diag{};
        if (ioctl(IOCTL_EPIVENUS_GET_DIAG,nullptr,0,&diag,sizeof(diag))<sizeof(diag) ||
            diag.abiVersion!=EPIVENUS_ABI_VERSION) throw HRESULT_FROM_WIN32(ERROR_REVISION_MISMATCH);
        for (uint32_t opp : {1U,0U}) {
            EPIVENUS_DEC_OPEN_IN in{EPIVENUS_ABI_VERSION,codecs[static_cast<unsigned>(c)],g.w,g.h,opp,0};
            EPIVENUS_DEC_OPEN_OUT out{};
            DWORD got=0;
            HRESULT hr=boundary([&] {
                got=ioctl(IOCTL_EPIVENUS_DEC_OPEN,&in,sizeof(in),&out,sizeof(out));
                return S_OK;
            });
            if (SUCCEEDED(hr) && got==sizeof(out) && !out.ntStatus && out.sessionId) {
                sid=out.sessionId;
                break;
            }
            if (!opp) {
                check(hr);
                throw out.ntStatus?HRESULT_FROM_NT(out.ntStatus):E_FAIL;
            }
        }
        rx.clear();
    }
    void flush() {
        if (!sid) return;
        EPIVENUS_DEC_SESSION_ID_IN id{sid,0};
        ioctl(IOCTL_EPIVENUS_DEC_FLUSH,&id,sizeof(id));
    }
    uint32_t submit(const Bytes& au,uint64_t tag,bool eos) {
        EPIVENUS_DEC_SUBMIT_IN in{sid,eos?EPIVENUS_FRAME_EOS:0U,tag,static_cast<uint32_t>(au.size()),2000};
        Bytes packet(sizeof(in)+au.size());
        memcpy(packet.data(),&in,sizeof(in));
        if (!au.empty()) memcpy(packet.data()+sizeof(in),au.data(),au.size());
        EPIVENUS_DEC_SUBMIT_OUT out{};
        if (ioctl(IOCTL_EPIVENUS_DEC_SUBMIT,packet.data(),static_cast<DWORD>(packet.size()),&out,sizeof(out))!=sizeof(out)) throw E_FAIL;
        if (out.ntStatus) throw HRESULT_FROM_NT(out.ntStatus);
        // METHOD_BUFFERED allocates the requested output size in the kernel.
        // Size it to the current surface, including the sequence-change result.
        if (!out.nv12Size || out.nv12Size>16U*1024U*1024U) throw MF_E_INVALIDMEDIATYPE;
        rx.resize(sizeof(EPIVENUS_DEC_DEQUEUE_OUT)+out.nv12Size);
        return out.readyFrames;
    }
    EPIVENUS_DEC_DEQUEUE_OUT dequeue(uint32_t timeoutMs) {
        EPIVENUS_DEC_DEQUEUE_IN in{sid,timeoutMs,1,0};
        EPIVENUS_DEC_DEQUEUE_OUT out{};
        DWORD got=ioctl(IOCTL_EPIVENUS_DEC_DEQUEUE,&in,sizeof(in),rx.data(),static_cast<DWORD>(rx.size()));
        if (got<sizeof(out)) throw E_FAIL;
        memcpy(&out,rx.data(),sizeof(out));
        if (out.ntStatus) throw HRESULT_FROM_NT(out.ntStatus);
        if (out.payloadBytes>got-sizeof(out)) throw E_UNEXPECTED;
        return out;
    }
    const BYTE* data() const { return rx.data()+sizeof(EPIVENUS_DEC_DEQUEUE_OUT); }
};

enum class Op { Input,Drain,Flush,Close,Marker };
struct Job {
    Op op;
    Bytes bytes;
    Timing time{};
    ULONG_PTR marker=0;
    explicit Job(Op kind):op(kind) {}
};

class Decoder final : public IMFTransform, public IMFMediaEventGenerator, public IMFShutdown {
    Lifetime lifetime;
    std::atomic<ULONG> refs{1};
    ComPtr<IMFAttributes> attrs;
    ComPtr<IMFMediaEventQueue> queue;
    ComPtr<IMFMediaType> input,output;
    ComPtr<IMFSample> sample;
    Geometry geometry{};
    UINT32 rate=30,den=1;
    int64_t nextPTS=0,duration=333333;
    Converter converter;
    Flow flow;
    std::mutex mutex,control;
    std::condition_variable cv;
    std::deque<Job> jobs;
    std::thread thread;
    bool stop=false,busy=false,resetting=false,discontinuity=true;
    Timing fallback{}; // worker only
    HRESULT resetResult=S_OK,failed=S_OK;
    uint64_t generation=0;
    using Lock=std::unique_lock<std::mutex>;

    HRESULT unlocked() const {
        return MFGetAttributeUINT32(attrs.Get(),MF_TRANSFORM_ASYNC_UNLOCK,0)?S_OK:MF_E_TRANSFORM_ASYNC_LOCKED;
    }
    void post(MediaEventType type,ULONG_PTR context=0) {
        ComPtr<IMFMediaEvent> event;
        check(MFCreateMediaEvent(type,GUID_NULL,S_OK,nullptr,&event));
        if (type==METransformNeedInput) check(event->SetUINT32(MF_EVENT_MFT_INPUT_STREAM_ID,0));
        if (type==METransformMarker || type==METransformDrainComplete)
            check(event->SetUINT64(MF_EVENT_MFT_CONTEXT,context));
        check(queue->QueueEvent(event.Get()));
    }
    void dispatch() {
        while (!flow.events.empty()) {
            auto e=flow.events.front();
            // The SDK announces a format change through HaveOutput and ProcessOutput.
            post(e==Signal::Need?METransformNeedInput:e==Signal::Drained?METransformDrainComplete:METransformHaveOutput);
            flow.events.pop_front();
        }
    }
    bool cancelled(uint64_t id) const { return stop || id!=generation; }
    bool deliver(Device& dev,const EPIVENUS_DEC_DEQUEUE_OUT& f,Timing t,uint64_t id) {
        Geometry g{f.width,f.height,f.cropX,f.cropY,f.cropW?f.cropW:f.width,f.cropH?f.cropH:f.height};
        if (!g.valid() || f.payloadBytes!=g.bytes()) throw MF_E_INVALIDMEDIATYPE;
        auto frame=makeSample(dev.data(),f.payloadBytes,t);
        Lock l(mutex);
        if (cancelled(id)) return false;
        bool changed=!(g==geometry);
        if (changed) { geometry=g; output.Reset(); discontinuity=true; }
        if (discontinuity) { check(frame->SetUINT32(MFSampleExtension_Discontinuity,TRUE)); discontinuity=false; }
        sample=std::move(frame);
        flow.publish(changed);
        dispatch();
        // Single output credit bounds RAM and preserves format and drain ordering.
        cv.wait(l,[&]{return cancelled(id) || !flow.output;});
        return !cancelled(id);
    }
    void work(Device& dev,Tracker& tracker,const Job& job,uint64_t id,Codec codec,Geometry g) {
        if (job.op==Op::Close || job.op==Op::Flush) {
            tracker.entries.clear(); fallback={};
            if (job.op==Op::Close) check(dev.close());
            else dev.flush();
            return;
        }
        if (job.op==Op::Marker) {
            Lock l(mutex);
            if (!cancelled(id)) post(METransformMarker,job.marker);
            return;
        }
        bool drain=job.op==Op::Drain;
        if (!drain) dev.open(codec,g);
        if (!dev.opened()) return;
        if (!drain && !fallback.duration) fallback=job.time;
        const auto ready=dev.submit(job.bytes,drain?0:tracker.add(job.time),drain);
        // Match epivenusctl: skip the full-surface buffered IOCTL on an empty submit.
        if (!drain && !ready) return;
        uint32_t timeoutMs=0;
        ULONGLONG emptySince=0;
        for (;;) {
            { Lock l(mutex); if (cancelled(id)) return; }
            auto f=dev.dequeue(timeoutMs);
            if (f.hasFrame) {
                timeoutMs=0;
                auto time=tracker.take(f.timestampUs,fallback);
                fallback=time;
                if (time.pts<=INT64_MAX-time.duration) fallback.pts+=time.duration;
                if (!deliver(dev,f,time,id)) return;
            }
            if (f.eosReached || (!drain && (!f.hasFrame || !f.readyRemaining))) break;
            if (!f.hasFrame) {
                // Only an empty EOS poll can enter a timed wait. Exclude client
                // backpressure from the five-second firmware inactivity limit.
                const auto now=GetTickCount64();
                if (!timeoutMs) emptySince=now;
                if (now-emptySince>=5000) throw HRESULT_FROM_WIN32(ERROR_TIMEOUT);
                timeoutMs=10;
            }
        }
        if (drain) { tracker.entries.clear(); fallback={}; check(dev.close()); }
    }
    void run() {
        const auto co=CoInitializeEx(nullptr,COINIT_MULTITHREADED);
        Device dev;
        Tracker tracker;
        Lock l(mutex);
        for (;;) {
            cv.wait(l,[&]{ return stop || !jobs.empty(); });
            if (stop) break;
            auto job=std::move(jobs.front()); jobs.pop_front();
            const auto id=generation;
            const auto codec=converter.codec;
            const auto g=geometry;
            busy=true;
            l.unlock();
            auto hr=boundary([&]{ check(co); work(dev,tracker,job,id,codec,g); return S_OK; });
            if (FAILED(hr)) dev.close();
            l.lock();
            busy=false;
            if (cancelled(id)) continue;
            if (job.op==Op::Flush || job.op==Op::Close) {
                resetting=false; resetResult=hr; failed=hr; cv.notify_all(); continue;
            }
            if (SUCCEEDED(hr)) hr=boundary([&] {
                if (job.op==Op::Drain) flow.complete();
                else if (jobs.empty()) flow.need();
                dispatch(); return S_OK;
            });
            if (FAILED(hr)) {
                failed=hr; jobs.clear(); flow.reset(); sample.Reset();
                queue->QueueEventParamVar(MEError,GUID_NULL,hr,nullptr);
            }
        }
        l.unlock();
        dev.close();
        if (SUCCEEDED(co)) CoUninitialize();
    }
    HRESULT reset(Lock& l,Op op) {
        ++generation; jobs.clear(); flow.reset(); sample.Reset();
        converter.pending=true; nextPTS=0; discontinuity=true;
        jobs.emplace_back(op);
        resetting=true; cv.notify_all();
        cv.wait(l,[&]{return !resetting || stop;});
        return stop?MF_E_SHUTDOWN:resetResult;
    }
    ~Decoder() { Shutdown(); }
public:
    Decoder() {
        check(MFCreateAttributes(&attrs,6));
        check(attrs->SetUINT32(MF_TRANSFORM_ASYNC,TRUE));
        check(attrs->SetUINT32(MFT_SUPPORT_DYNAMIC_FORMAT_CHANGE,TRUE));
        check(attrs->SetString(MFT_ENUM_HARDWARE_URL_Attribute,L"EpiVenus"));
        check(attrs->SetString(MFT_FRIENDLY_NAME_Attribute,name));
        check(attrs->SetGUID(MFT_TRANSFORM_CLSID_Attribute,CLSID_EpiVenusVideoDecoder));
        check(MFCreateEventQueue(&queue));
        thread=std::thread([this] {
            const HRESULT hr=boundary([&] { run(); return S_OK; });
            if (FAILED(hr)) {
                Lock l(mutex);
                failed=hr; stop=true; cv.notify_all();
                queue->QueueEventParamVar(MEError,GUID_NULL,hr,nullptr);
            }
        });
    }
    STDMETHODIMP QueryInterface(REFIID iid,void** pp) override {
        if (!pp) return E_POINTER;
        *pp=nullptr;
        if (iid==IID_IUnknown || iid==__uuidof(IMFTransform)) *pp=static_cast<IMFTransform*>(this);
        else if (iid==__uuidof(IMFMediaEventGenerator)) *pp=static_cast<IMFMediaEventGenerator*>(this);
        else if (iid==__uuidof(IMFShutdown)) *pp=static_cast<IMFShutdown*>(this);
        else return E_NOINTERFACE;
        AddRef(); return S_OK;
    }
    STDMETHODIMP_(ULONG) AddRef() override { return ++refs; }
    STDMETHODIMP_(ULONG) Release() override { auto n=--refs; if (!n) delete this; return n; }
    STDMETHODIMP Shutdown() override {
        std::lock_guard<std::mutex> guard(control);
        { Lock l(mutex); if (!thread.joinable()) return S_OK; stop=true; jobs.clear(); sample.Reset(); cv.notify_all(); }
        if (thread.joinable()) thread.join();
        return queue->Shutdown();
    }
    STDMETHODIMP GetShutdownStatus(MFSHUTDOWN_STATUS* p) override {
        if (!p) return E_POINTER;
        std::lock_guard<std::mutex> guard(control);
        if (!stop) return MF_E_INVALIDREQUEST;
        *p=MFSHUTDOWN_COMPLETED; return S_OK;
    }
    STDMETHODIMP BeginGetEvent(IMFAsyncCallback* cb,IUnknown* state) override { return queue->BeginGetEvent(cb,state); }
    STDMETHODIMP EndGetEvent(IMFAsyncResult* r,IMFMediaEvent** e) override { return queue->EndGetEvent(r,e); }
    STDMETHODIMP GetEvent(DWORD flags,IMFMediaEvent** e) override { return queue->GetEvent(flags,e); }
    STDMETHODIMP QueueEvent(MediaEventType t,REFGUID g,HRESULT hr,const PROPVARIANT* v) override {
        return queue->QueueEventParamVar(t,g,hr,v);
    }
    STDMETHODIMP GetStreamLimits(DWORD* a,DWORD* b,DWORD* c,DWORD* d) override {
        if (!a||!b||!c||!d) return E_POINTER;
        *a=*b=*c=*d=1; return S_OK;
    }
    STDMETHODIMP GetStreamCount(DWORD* a,DWORD* b) override {
        if (!a||!b) return E_POINTER;
        *a=*b=1; return S_OK;
    }
    STDMETHODIMP GetStreamIDs(DWORD,DWORD*,DWORD,DWORD*) override { return E_NOTIMPL; }
    STDMETHODIMP GetAttributes(IMFAttributes** p) override { return p?attrs.CopyTo(p):E_POINTER; }
    STDMETHODIMP GetInputStreamAttributes(DWORD,IMFAttributes**) override { return E_NOTIMPL; }
    STDMETHODIMP GetOutputStreamAttributes(DWORD,IMFAttributes**) override { return E_NOTIMPL; }
    STDMETHODIMP DeleteInputStream(DWORD) override { return E_NOTIMPL; }
    STDMETHODIMP AddInputStreams(DWORD,DWORD*) override { return E_NOTIMPL; }
    STDMETHODIMP SetOutputBounds(LONGLONG,LONGLONG) override { return E_NOTIMPL; }
    STDMETHODIMP ProcessEvent(DWORD,IMFMediaEvent*) override { return E_NOTIMPL; }
    STDMETHODIMP GetInputStreamInfo(DWORD id,MFT_INPUT_STREAM_INFO* p) override {
        if (id) return MF_E_INVALIDSTREAMNUMBER;
        if (!p) return E_POINTER;
        *p={}; p->dwFlags=MFT_INPUT_STREAM_WHOLE_SAMPLES|MFT_INPUT_STREAM_SINGLE_SAMPLE_PER_BUFFER|MFT_INPUT_STREAM_DOES_NOT_ADDREF;
        return S_OK;
    }
    STDMETHODIMP GetOutputStreamInfo(DWORD id,MFT_OUTPUT_STREAM_INFO* p) override {
        if (id) return MF_E_INVALIDSTREAMNUMBER;
        if (!p) return E_POINTER;
        Lock l(mutex);
        *p={}; p->dwFlags=MFT_OUTPUT_STREAM_WHOLE_SAMPLES|MFT_OUTPUT_STREAM_SINGLE_SAMPLE_PER_BUFFER|
            MFT_OUTPUT_STREAM_FIXED_SAMPLE_SIZE|MFT_OUTPUT_STREAM_PROVIDES_SAMPLES;
        p->cbSize=geometry.bytes(); return S_OK;
    }
    STDMETHODIMP GetInputAvailableType(DWORD id,DWORD index,IMFMediaType** p) override {
        if (id) return MF_E_INVALIDSTREAMNUMBER;
        if (!p) return E_POINTER;
        *p=nullptr;
        if (index>=3) return MF_E_NO_MORE_TYPES;
        return boundary([&]{ *p=videoType(subtypes[index]).Detach(); return S_OK; });
    }
    STDMETHODIMP GetOutputAvailableType(DWORD id,DWORD index,IMFMediaType** p) override {
        if (id) return MF_E_INVALIDSTREAMNUMBER;
        if (!p) return E_POINTER;
        *p=nullptr;
        if (index) return MF_E_NO_MORE_TYPES;
        Lock l(mutex);
        if (!input) return MF_E_TRANSFORM_TYPE_NOT_SET;
        return boundary([&]{ *p=nv12Type(geometry,rate,den).Detach(); return S_OK; });
    }
    HRESULT current(DWORD id,IMFMediaType** p,const ComPtr<IMFMediaType>& type) {
        if (id) return MF_E_INVALIDSTREAMNUMBER;
        if (!p) return E_POINTER;
        *p=nullptr;
        Lock l(mutex);
        if (!type) return MF_E_TRANSFORM_TYPE_NOT_SET;
        ComPtr<IMFMediaType> copy;
        auto hr=MFCreateMediaType(&copy);
        if (SUCCEEDED(hr)) hr=type->CopyAllItems(copy.Get());
        if (SUCCEEDED(hr)) *p=copy.Detach();
        return hr;
    }
    STDMETHODIMP GetInputCurrentType(DWORD id,IMFMediaType** p) override { return current(id,p,input); }
    STDMETHODIMP GetOutputCurrentType(DWORD id,IMFMediaType** p) override { return current(id,p,output); }
    STDMETHODIMP SetInputType(DWORD id,IMFMediaType* mt,DWORD flags) override {
        if (id) return MF_E_INVALIDSTREAMNUMBER;
        if (flags & ~DWORD(MFT_SET_TYPE_TEST_ONLY)) return E_INVALIDARG;
        return boundary([&]() -> HRESULT {
            std::lock_guard<std::mutex> guard(control);
            Lock l(mutex);
            if (stop) return MF_E_SHUTDOWN;
            if (busy || !jobs.empty() || flow.output || flow.draining) return MF_E_TRANSFORM_CANNOT_CHANGE_MEDIATYPE_WHILE_PROCESSING;
            Converter config;
            Geometry g{};
            ComPtr<IMFMediaType> copy;
            UINT32 num=30,div=1;
            if (mt) {
                GUID major{},sub{};
                UINT32 size=0;
                if (FAILED(mt->GetGUID(MF_MT_MAJOR_TYPE,&major)) || major!=MFMediaType_Video ||
                    FAILED(mt->GetGUID(MF_MT_SUBTYPE,&sub)) ||
                    FAILED(MFGetAttributeSize(mt,MF_MT_FRAME_SIZE,&g.w,&g.h))) return MF_E_INVALIDMEDIATYPE;
                g.cw=g.w; g.ch=g.h;
                if (!g.valid() || g.w<128 || g.h<96) return MF_E_INVALIDMEDIATYPE;
                unsigned i=0;
                while (i<3 && sub!=subtypes[i]) ++i;
                if (i==3) return MF_E_INVALIDMEDIATYPE;
                Bytes extra;
                if (SUCCEEDED(mt->GetBlobSize(MF_MT_MPEG_SEQUENCE_HEADER,&size)) && size) {
                    if (size>maxAU) return MF_E_INVALIDMEDIATYPE;
                    extra.resize(size);
                    check(mt->GetBlob(MF_MT_MPEG_SEQUENCE_HEADER,extra.data(),size,nullptr));
                }
                if (!config.configure(static_cast<Codec>(i),extra)) return MF_E_INVALIDMEDIATYPE;
                if (FAILED(MFGetAttributeRatio(mt,MF_MT_FRAME_RATE,&num,&div)) || !num || !div) { num=30; div=1; }
                check(MFCreateMediaType(&copy));
                check(mt->CopyAllItems(copy.Get()));
            }
            if (flags) return S_OK;
            if (input) check(reset(l,Op::Close));
            input=std::move(copy); output.Reset(); converter=std::move(config);
            geometry=g; rate=num; den=div; duration=std::max<int64_t>(1,10000000LL*div/num);
            return S_OK;
        });
    }
    STDMETHODIMP SetOutputType(DWORD id,IMFMediaType* mt,DWORD flags) override {
        if (id) return MF_E_INVALIDSTREAMNUMBER;
        if (flags & ~DWORD(MFT_SET_TYPE_TEST_ONLY)) return E_INVALIDARG;
        return boundary([&]() -> HRESULT {
            Lock l(mutex);
            if (stop) return MF_E_SHUTDOWN;
            if (!mt) { if (!flags) output.Reset(); return S_OK; }
            if (!input) return MF_E_TRANSFORM_TYPE_NOT_SET;
            GUID major{},sub{};
            UINT32 w=0,h=0;
            if (FAILED(mt->GetGUID(MF_MT_MAJOR_TYPE,&major)) || major!=MFMediaType_Video ||
                FAILED(mt->GetGUID(MF_MT_SUBTYPE,&sub)) || sub!=MFVideoFormat_NV12 ||
                FAILED(MFGetAttributeSize(mt,MF_MT_FRAME_SIZE,&w,&h)) || w!=geometry.w || h!=geometry.h ||
                MFGetAttributeUINT32(mt,MF_MT_DEFAULT_STRIDE,w)!=w ||
                MFGetAttributeUINT32(mt,MF_MT_SAMPLE_SIZE,geometry.bytes())!=geometry.bytes())
                return MF_E_INVALIDMEDIATYPE;
            if (!flags) {
                output=nv12Type(geometry,rate,den);
                flow.renegotiated(); dispatch();
            }
            return S_OK;
        });
    }
    STDMETHODIMP GetInputStatus(DWORD id,DWORD* p) override {
        if (id) return MF_E_INVALIDSTREAMNUMBER;
        if (!p) return E_POINTER;
        Lock l(mutex); *p=flow.credit?MFT_INPUT_STATUS_ACCEPT_DATA:0; return S_OK;
    }
    STDMETHODIMP GetOutputStatus(DWORD* p) override {
        if (!p) return E_POINTER;
        Lock l(mutex); *p=flow.output?MFT_OUTPUT_STATUS_SAMPLE_READY:0; return S_OK;
    }
    STDMETHODIMP ProcessMessage(MFT_MESSAGE_TYPE msg,ULONG_PTR param) override {
        return boundary([&]() -> HRESULT {
            check(unlocked());
            std::lock_guard<std::mutex> guard(control);
            Lock l(mutex);
            if (stop) return MF_E_SHUTDOWN;
            switch (msg) {
            case MFT_MESSAGE_NOTIFY_BEGIN_STREAMING: return S_OK;
            case MFT_MESSAGE_NOTIFY_START_OF_STREAM:
                if (!input || !output) return MF_E_TRANSFORM_TYPE_NOT_SET;
                if (flow.draining) return MF_E_INVALIDREQUEST;
                check(failed);
                flow.running=true; converter.pending=true; discontinuity=true;
                if (!busy && jobs.empty()) flow.need();
                dispatch(); return S_OK;
            case MFT_MESSAGE_NOTIFY_END_OF_STREAM: flow.end(); return S_OK;
            case MFT_MESSAGE_COMMAND_DRAIN:
                check(failed);
                if (flow.draining) return MF_E_INVALIDREQUEST;
                jobs.emplace_back(Op::Drain); flow.drain(); cv.notify_all(); return S_OK;
            case MFT_MESSAGE_COMMAND_FLUSH: return reset(l,Op::Flush);
            case MFT_MESSAGE_NOTIFY_END_STREAMING:
            case MFT_MESSAGE_NOTIFY_RELEASE_RESOURCES: return reset(l,Op::Close);
            case MFT_MESSAGE_COMMAND_MARKER:
                jobs.emplace_back(Op::Marker); jobs.back().marker=param; cv.notify_all(); return S_OK;
            case MFT_MESSAGE_SET_D3D_MANAGER: return E_NOTIMPL;
            default: return S_OK;
            }
        });
    }
    STDMETHODIMP ProcessInput(DWORD id,IMFSample* src,DWORD flags) override {
        return boundary([&]() -> HRESULT {
            check(unlocked());
            if (id) return MF_E_INVALIDSTREAMNUMBER;
            if (flags) return E_INVALIDARG;
            if (!src) return E_POINTER;
            Lock l(mutex);
            if (stop) return MF_E_SHUTDOWN;
            if (!input || !output) return MF_E_TRANSFORM_TYPE_NOT_SET;
            check(failed);
            if (resetting || !flow.credit) return MF_E_NOTACCEPTING;
            Job j(Op::Input);
            if (FAILED(src->GetSampleTime(&j.time.pts))) j.time.pts=nextPTS;
            if (FAILED(src->GetSampleDuration(&j.time.duration)) || j.time.duration<=0) j.time.duration=duration;
            if (j.time.pts>INT64_MAX-j.time.duration) return E_INVALIDARG;
            ComPtr<IMFMediaBuffer> b;
            check(src->ConvertToContiguousBuffer(&b));
            LockedBuffer r(b.Get());
            if (!r.len || r.len>maxAU) return MF_E_INVALID_STREAM_DATA;
            if (MFGetAttributeUINT32(src,MFSampleExtension_Discontinuity,0)) {
                converter.pending=true; discontinuity=true;
            }
            if (!converter.convert(Bytes(r.ptr,r.ptr+r.len),MFGetAttributeUINT32(src,MFSampleExtension_CleanPoint,0)!=0,j.bytes))
                return MF_E_INVALID_STREAM_DATA;
            nextPTS=j.time.pts+j.time.duration;
            jobs.push_back(std::move(j));
            flow.accept(); cv.notify_all(); return S_OK;
        });
    }
    STDMETHODIMP ProcessOutput(DWORD flags,DWORD count,MFT_OUTPUT_DATA_BUFFER* b,DWORD* status) override {
        if (FAILED(unlocked())) return MF_E_TRANSFORM_ASYNC_LOCKED;
        if (!b || !status) return E_POINTER;
        if (flags || count!=1 || b->pSample) return E_INVALIDARG;
        Lock l(mutex);
        if (stop) return MF_E_SHUTDOWN;
        *status=0; b->dwStatus=0; b->dwStreamID=0; b->pEvents=nullptr;
        if (flow.change) {
            b->dwStatus=MFT_OUTPUT_DATA_BUFFER_FORMAT_CHANGE;
            return MF_E_TRANSFORM_STREAM_CHANGE;
        }
        if (!output) return MF_E_TRANSFORM_TYPE_NOT_SET;
        if (!flow.output || !sample) return E_UNEXPECTED;
        b->pSample=sample.Detach(); flow.output=false; cv.notify_all(); return S_OK;
    }
};

class Factory final : public IClassFactory {
    Lifetime lifetime;
    std::atomic<ULONG> refs{1};
public:
    STDMETHODIMP QueryInterface(REFIID iid,void** pp) override {
        if (!pp) return E_POINTER;
        *pp=nullptr;
        if (iid!=IID_IUnknown && iid!=IID_IClassFactory) return E_NOINTERFACE;
        *pp=static_cast<IClassFactory*>(this); AddRef(); return S_OK;
    }
    STDMETHODIMP_(ULONG) AddRef() override { return ++refs; }
    STDMETHODIMP_(ULONG) Release() override { auto n=--refs; if (!n) delete this; return n; }
    STDMETHODIMP LockServer(BOOL lock) override { if (lock) ++live; else --live; return S_OK; }
    STDMETHODIMP CreateInstance(IUnknown* outer,REFIID iid,void** pp) override {
        if (!pp) return E_POINTER;
        *pp=nullptr;
        if (outer) return CLASS_E_NOAGGREGATION;
        return boundary([&] {
            auto* d=new Decoder;
            auto hr=d->QueryInterface(iid,pp);
            d->Release();
            return hr;
        });
    }
};
std::wstring classKey() {
    wchar_t id[40]{};
    if (!StringFromGUID2(CLSID_EpiVenusVideoDecoder,id,40)) throw E_FAIL;
    return std::wstring(L"Software\\Classes\\CLSID\\")+id;
}
struct MFSession {
    MFSession() { check(MFStartup(MF_VERSION)); }
    ~MFSession() { MFShutdown(); }
};
}
BOOL WINAPI DllMain(HINSTANCE h,DWORD reason,LPVOID) {
    if (reason==DLL_PROCESS_ATTACH) module=h;
    return TRUE;
}
extern "C" HRESULT WINAPI DllGetClassObject(REFCLSID cls,REFIID iid,void** pp) {
    if (!pp) return E_POINTER;
    *pp=nullptr;
    if (cls!=CLSID_EpiVenusVideoDecoder) return CLASS_E_CLASSNOTAVAILABLE;
    return boundary([&] {
        auto* f=new Factory;
        HRESULT hr=f->QueryInterface(iid,pp);
        f->Release(); return hr;
    });
}
extern "C" HRESULT WINAPI DllCanUnloadNow() { return live.load()?S_FALSE:S_OK; }
extern "C" HRESULT WINAPI DllRegisterServer() {
    return boundary([]() -> HRESULT {
        MFSession runtime;
        wchar_t path[32768];
        DWORD n=GetModuleFileNameW(module,path,32768);
        if (!n || n>=32768) return winerr();
        const auto key=classKey(), server=key+L"\\InprocServer32";
        ComPtr<IMFAttributes> a;
        check(MFCreateAttributes(&a,2));
        check(a->SetString(MFT_ENUM_HARDWARE_URL_Attribute,L"EpiVenus"));
        check(a->SetString(MFT_FRIENDLY_NAME_Attribute,name));
        MFT_REGISTER_TYPE_INFO in[3]{};
        for (unsigned i=0;i<3;++i) in[i]={MFMediaType_Video,subtypes[i]};
        MFT_REGISTER_TYPE_INFO out{MFMediaType_Video,MFVideoFormat_NV12};
        DWORD disposition=0;
        HKEY h=nullptr;
        LONG err=RegCreateKeyExW(HKEY_LOCAL_MACHINE,key.c_str(),0,nullptr,0,KEY_WRITE,nullptr,&h,&disposition);
        if (err) return HRESULT_FROM_WIN32(err);
        err=RegSetValueExW(h,nullptr,0,REG_SZ,reinterpret_cast<const BYTE*>(name),sizeof(name));
        RegCloseKey(h);
        if (!err) err=RegSetKeyValueW(HKEY_LOCAL_MACHINE,server.c_str(),nullptr,REG_SZ,path,(n+1)*sizeof(wchar_t));
        if (!err) err=RegSetKeyValueW(HKEY_LOCAL_MACHINE,server.c_str(),L"ThreadingModel",REG_SZ,L"Both",sizeof(L"Both"));
        // Windows filters hardware registrations without a KS decoder interface.
        // This async COM transform drives Venus through a separate KMDF device.
        HRESULT hr=err?HRESULT_FROM_WIN32(err):MFTRegister(CLSID_EpiVenusVideoDecoder,MFT_CATEGORY_VIDEO_DECODER,
            const_cast<LPWSTR>(name),MFT_ENUM_FLAG_ASYNCMFT,3,in,1,&out,a.Get());
        if (FAILED(hr) && disposition==REG_CREATED_NEW_KEY) RegDeleteTreeW(HKEY_LOCAL_MACHINE,key.c_str());
        return hr;
    });
}
extern "C" HRESULT WINAPI DllUnregisterServer() {
    return boundary([]() -> HRESULT {
        MFSession runtime;
        auto hr=MFTUnregister(CLSID_EpiVenusVideoDecoder);
        LONG err=RegDeleteTreeW(HKEY_LOCAL_MACHINE,classKey().c_str());
        if (err && err!=ERROR_FILE_NOT_FOUND) return HRESULT_FROM_WIN32(err);
        return hr;
    });
}
