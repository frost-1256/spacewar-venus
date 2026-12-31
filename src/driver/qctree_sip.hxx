// SPDX-License-Identifier: MIT
// Kernel-mode ABI for SM7325 QcTrEE.sys PassThroughService (IOCTL_TR_EXECUTE_FUNCTION = 0x00568004).
// Proven live on SM7325 in spacewar-modem (EpiIpa / EpiRmtfsMem).
#pragma once

#include <ntddk.h>
#include <wdf.h>
#include <stdint.h>
#include "../core/venus_elf.hxx"

namespace epi::venus::drv {

#ifndef FILE_DEVICE_TRUST_ENV
#define FILE_DEVICE_TRUST_ENV 0x00000056U
#endif

#ifndef IOCTL_TR_QUERY_SERVICE_INFO
#define IOCTL_TR_QUERY_SERVICE_INFO \
    CTL_CODE(FILE_DEVICE_TRUST_ENV, 0x000U, METHOD_BUFFERED, FILE_ANY_ACCESS)
#endif

#ifndef IOCTL_TR_EXECUTE_FUNCTION
#define IOCTL_TR_EXECUTE_FUNCTION \
    CTL_CODE(FILE_DEVICE_TRUST_ENV, 0x001U, METHOD_BUFFERED, FILE_WRITE_ACCESS)
#endif

// {AE865C08-4A07-404D-BE51-D9A0465E23E5} — QcTrEE PassThroughService (KM-only)
static const GUID kGuidQcTreePassThrough = {
    0xAE865C08U, 0x4A07U, 0x404DU, {0xBEU, 0x51U, 0xD9U, 0xA0U, 0x46U, 0x5EU, 0x23U, 0xE5U}};

#pragma pack(push, 8)
struct QCTREE_SERVICE_INFO {
    ULONG InterfaceVersion;
    ULONG ServiceMajorVersion;
    ULONG ServiceMinorVersion;
};

struct QCTREE_TR_SERVICE_REQUEST {
    ULONG     InterfaceVersion;
    ULONG     ServiceMajorVersion;
    ULONG     ServiceMinorVersion;
    ULONG     FunctionCode;
    PVOID     InputBuffer;
    ULONG64   InputBufferSize;
    PVOID     OutputBuffer;
    ULONG64   OutputBufferSize;
};

struct QCTREE_TR_SERVICE_RESPONSE {
    ULONG     InterfaceVersion;
    ULONG     Reserved;
    ULONG64   BytesWritten;
};
#pragma pack(pop)

#pragma pack(push, 1)
struct QCTREE_SIP_OUT {
    uint64_t Results[4];
};
#pragma pack(pop)

static_assert(sizeof(QCTREE_SERVICE_INFO) == 0x0C, "QCTREE_SERVICE_INFO size");
static_assert(sizeof(QCTREE_TR_SERVICE_REQUEST) == 0x30, "QCTREE_TR_SERVICE_REQUEST size");
static_assert(sizeof(QCTREE_TR_SERVICE_RESPONSE) == 0x10, "QCTREE_TR_SERVICE_RESPONSE size");
static_assert(sizeof(QCTREE_SIP_OUT) == 0x20, "QCTREE_SIP_OUT size");

class QcTreeClient {
public:
    void Init(WDFDEVICE dev) noexcept {
        m_dev = dev;
        m_target = nullptr;
        m_ifaceVer = 1U;
        m_majVer = 1U;
        m_minVer = 0U;
        m_open = false;
    }

    bool IsOpen() const noexcept { return m_open; }

    NTSTATUS Open() noexcept {
        if (m_open && m_target) return STATUS_SUCCESS;
        if (!m_dev) return STATUS_INVALID_DEVICE_STATE;

        PZZWSTR links = nullptr;
        NTSTATUS st = IoGetDeviceInterfaces(&kGuidQcTreePassThrough, nullptr, 0U, &links);
        if (!NT_SUCCESS(st)) return st;
        if (!links || links[0] == L'\0') {
            if (links) ExFreePool(links);
            return STATUS_DEVICE_NOT_READY;
        }

        UNICODE_STRING sym{};
        RtlInitUnicodeString(&sym, links);
        WDFIOTARGET target = nullptr;
        st = WdfIoTargetCreate(m_dev, WDF_NO_OBJECT_ATTRIBUTES, &target);
        if (NT_SUCCESS(st)) {
            WDF_IO_TARGET_OPEN_PARAMS op{};
            WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(&op, &sym, GENERIC_READ | GENERIC_WRITE);
            st = WdfIoTargetOpen(target, &op);
            if (NT_SUCCESS(st)) {
                m_target = target;
                m_open = true;
                QueryVersion();
            } else {
                WdfObjectDelete(target);
            }
        }
        ExFreePool(links);
        return st;
    }

    void Close() noexcept {
        if (m_target) {
            WdfIoTargetClose(m_target);
            WdfObjectDelete(m_target);
            m_target = nullptr;
        }
        m_open = false;
    }

    NTSTATUS InvokeSip(VenusSmcCall& smc, uint32_t& outRawErr, uint64_t* outRes1 = nullptr) noexcept {
        outRawErr = 0U;
        if (!m_open || !m_target) {
            outRawErr = static_cast<uint32_t>(STATUS_DEVICE_NOT_READY);
            return STATUS_DEVICE_NOT_READY;
        }
        QCTREE_SIP_OUT sipOut{};
        QCTREE_TR_SERVICE_REQUEST req{};
        QCTREE_TR_SERVICE_RESPONSE rsp{};
        req.InterfaceVersion    = m_ifaceVer;
        req.ServiceMajorVersion = m_majVer;
        req.ServiceMinorVersion = m_minVer;
        req.FunctionCode        = 0U; // kQcTreePassThroughSipSyscall
        req.InputBuffer         = &smc;
        req.InputBufferSize     = sizeof(smc);
        req.OutputBuffer        = &sipOut;
        req.OutputBufferSize    = sizeof(sipOut);

        WDF_MEMORY_DESCRIPTOR inDesc{}, outDesc{};
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &req, sizeof(req));
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, &rsp, sizeof(rsp));

        ULONG_PTR retBytes = 0;
        const NTSTATUS st = WdfIoTargetSendIoctlSynchronously(
            m_target, nullptr, IOCTL_TR_EXECUTE_FUNCTION, &inDesc, &outDesc, nullptr, &retBytes);
        if (!NT_SUCCESS(st)) {
            outRawErr = static_cast<uint32_t>(st);
            return st;
        }
        if (outRes1) *outRes1 = sipOut.Results[1];
        if (rsp.BytesWritten == 0ULL || sipOut.Results[0] != 1ULL) {
            outRawErr = (sipOut.Results[1] != 0ULL)
                ? static_cast<uint32_t>(sipOut.Results[1])
                : (sipOut.Results[0] != 0ULL)
                    ? static_cast<uint32_t>(sipOut.Results[0])
                    : static_cast<uint32_t>(STATUS_TRUST_FAILURE);
            return STATUS_TRUST_FAILURE;
        }
        return STATUS_SUCCESS;
    }

private:
    void QueryVersion() noexcept {
        QCTREE_SERVICE_INFO info{};
        WDF_MEMORY_DESCRIPTOR outDesc{};
        WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, &info, sizeof(info));
        ULONG_PTR retBytes = 0;
        if (NT_SUCCESS(WdfIoTargetSendIoctlSynchronously(
                m_target, nullptr, IOCTL_TR_QUERY_SERVICE_INFO, nullptr, &outDesc, nullptr, &retBytes)) &&
            retBytes >= sizeof(info)) {
            m_ifaceVer = info.InterfaceVersion;
            m_majVer   = info.ServiceMajorVersion;
            m_minVer   = info.ServiceMinorVersion;
        }
    }

    WDFDEVICE   m_dev      = nullptr;
    WDFIOTARGET m_target   = nullptr;
    ULONG       m_ifaceVer = 1U;
    ULONG       m_majVer   = 1U;
    ULONG       m_minVer   = 0U;
    bool        m_open     = false;
};

} // namespace epi::venus::drv
