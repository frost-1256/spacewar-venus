// SPDX-License-Identifier: MIT
// Client of qcsmmu7325.sys for SM7325 Venus VPU CB10 (S1_VIDEO_HLOS, Client 0x04, Bank 0x0A).
// Exact kernel interface ABI proven live on SM7325 in spacewar-camera (smmu_client.hxx).
#pragma once

#include <ntddk.h>
#include <stdint.h>
#include <stddef.h>
#include "../core/venus_elf.hxx"
#include "../core/venus_regs.hxx"

namespace epi::venus::smmu {

constexpr GUID kClassGuid = {0x36079AE4, 0x78E8, 0x452D, {0xAF, 0x50, 0x0C, 0xFF, 0x78, 0xB2, 0xF1, 0xCA}};
constexpr GUID kIfaceGuid = {0xB7DDB2A6, 0x7C10, 0x4129, {0x81, 0xCC, 0x4B, 0xC5, 0x2B, 0x48, 0xED, 0x95}};

constexpr USHORT  kIfaceSize     = 0x190U;
constexpr USHORT  kIfaceVersion  = 0U;
constexpr ULONG   kIfaceTag      = 0x49554D4DU; // 'MMUI'
constexpr ULONG   kVideoClientId = kActiveSocProfile.smmuClientId; // qcsmmu7325.inf 0\S2CB\0x04 (VIDEO)
constexpr UCHAR   kVideoBankCb10 = kActiveSocProfile.smmuCbIndex;  // CB10 = S1_VIDEO_HLOS (SID 0x2180 / MASK 0x0020)
constexpr UCHAR   kVideoBankCb11 = 0x0BU;                          // CB11 = S1_VIDEO_HLOS_P (SID 0x2187 / MASK 0x0000, VM=0x04)
constexpr UCHAR   kVideoBankCb14 = 0x0EU;                          // CB14 = S1_VIDEO_INT (SID 0x2184 / MASK 0x0020, VM=0x40 CP_NP)
constexpr ULONG   kMaxExtraBanks = 4U;
constexpr ULONG   kMaxRecords    = 12U;
constexpr ULONG64 kNoAddress     = 1ULL;
constexpr ULONG64 kReserveUnit   = 0x4000ULL;
constexpr ULONG   kReserveFlags  = 0x1E1U;      // RW, non-cached

struct BankRecord {
    UCHAR Bank;
    void* Handle;
    ULONG Flags;
};

struct BankList {
    ULONG64    Count;
    BankRecord Record[kMaxRecords];
};
static_assert(sizeof(BankRecord) == 0x18U && sizeof(BankList) == 0x128U, "qcsmmu7325 BankList ABI");

struct Interface {
    USHORT Size, Version;
    void*  Context;
    void     (*Reference)(void* context);
    void     (*Dereference)(void* context);
    ULONG  Tag;
    NTSTATUS (*SetState)(void* context, BOOLEAN on);
    NTSTATUS (*GetContextBankConfig)(void* context, ULONG client, BankList* out);
    void*  Unused38[3];
    void*    (*VcmCreate)(ULONG64 start, ULONG64 size, ULONG flags);
    NTSTATUS (*VcmFree)(void* vcm);
    void*    (*VcmReserve)(void* vcm, ULONG64 size, ULONG flags);
    void*  Unused68[2];
    NTSTATUS (*VcmUnreserve)(void* reservation);
    void*  Unused80[2];
    NTSTATUS (*VcmBack)(void* reservation, PMDL mdl);
    NTSTATUS (*VcmUnBack)(void* reservation);
    void*    (*VcmAssoc)(void* vcm, void* bank, ULONG flags);
    NTSTATUS (*VcmDisassoc)(void* association);
    NTSTATUS (*VcmActivate)(void* association);
    NTSTATUS (*VcmDeactivate)(void* association);
    ULONG64  (*VcmGetDevAddr)(void* reservation);
    void*  UnusedC8[23];
    BOOLEAN  (*IsIommu)(void);
    void*  Unused188;
};
static_assert(sizeof(Interface) == kIfaceSize, "qcsmmu7325 Interface ABI");

struct Mapping {
    bool     NeedsReclaim = false; // Includes indeterminate MP_ASSIGN completion.
    void*    Reservation = nullptr;
    PMDL     Mdl         = nullptr;
    uint8_t* Va          = nullptr;
    uint32_t Size        = 0U;
    uint32_t Iova        = 0U;
    bool     Backed      = false;
    bool     Cached      = false;
};

// ARM64 non-coherent DMA cache hygiene for MmCached mappings (e.g. OPB output buffers).
inline void InvalidateCachedMapping(const Mapping& m) noexcept {
    if (m.Cached && m.Mdl) {
        KeMemoryBarrier();
        KeFlushIoBuffers(m.Mdl, TRUE, TRUE);
        KeMemoryBarrier();
    }
}

class Cb10Client {
public:
    bool IsOpen() const noexcept { return m_queried && m_bank != nullptr; }
    bool IsActive() const noexcept { return m_active; }
    uint32_t BankCount() const noexcept { return m_bankCount; }
    uint32_t ActiveBankMask() const noexcept { return m_activeBankMask; }
    uint32_t PresentBankMask() const noexcept { return m_presentBankMask; }

    NTSTATUS OpenAndActivate() noexcept {
        if (m_active) return STATUS_SUCCESS;

        if (!m_queried) {
            NTSTATUS st = OpenProvider();
            if (!NT_SUCCESS(st)) return st;
        }
        if (!m_vcm) {
            m_vcm = m_i.VcmCreate(kVenusIovaBase, kVenusIovaSize, 0U);
            if (!m_vcm) return STATUS_INSUFFICIENT_RESOURCES;
        }
        if (!m_assoc) {
            m_assoc = m_i.VcmAssoc(m_vcm, m_bank, 0U);
            if (!m_assoc) return STATUS_UNSUCCESSFUL;
        }
        // Only the other HLOS bank (CB11) can share this VCM.
        for (ULONG n = 0; n < m_extraCount; ++n) {
            if (!m_extra[n].Assoc && m_extra[n].Handle) {
                m_extra[n].Assoc = m_i.VcmAssoc(m_vcm, m_extra[n].Handle, 0U);
            }
        }
        if (!m_powered) {
            NTSTATUS st = m_i.SetState(m_i.Context, TRUE);
            if (!NT_SUCCESS(st)) return st;
            m_powered = true;
        }
        if (!m_active) {
            NTSTATUS st = m_i.VcmActivate(m_assoc);
            if (!NT_SUCCESS(st)) return st;
            m_active = true;
            m_activeBankMask |= (1U << kVideoBankCb10);
        }
        for (ULONG n = 0; n < m_extraCount; ++n) {
            if (m_extra[n].Assoc && !m_extra[n].Active) {
                if (NT_SUCCESS(m_i.VcmActivate(m_extra[n].Assoc))) {
                    m_extra[n].Active = true;
                    if (m_extra[n].Bank < 32U) m_activeBankMask |= (1U << m_extra[n].Bank);
                } else {
                    (void)m_i.VcmDisassoc(m_extra[n].Assoc);
                    m_extra[n].Assoc = nullptr;
                }
            }
        }
        return STATUS_SUCCESS;
    }

    // Allocates < 4 GiB pages (write-combined by default, or MmCached with explicit DMA cache hygiene)
    // and maps them into CB10 [0x25800000..0xE0000000).
    NTSTATUS AllocAndMap(uint32_t sizeBytes, Mapping& out, MEMORY_CACHING_TYPE cacheType = MmWriteCombined) noexcept {
        out = {};
        if (!m_active || !m_vcm || sizeBytes == 0U || sizeBytes > kVenusIovaSize) return STATUS_INVALID_DEVICE_STATE;
        const uint32_t aligned = (sizeBytes + static_cast<uint32_t>(kReserveUnit - 1ULL))
                               & ~static_cast<uint32_t>(kReserveUnit - 1ULL);

        PHYSICAL_ADDRESS low{}, high{}, skip{};
        high.QuadPart = static_cast<LONGLONG>(kMaxPhysAddr32);
        PMDL mdl = MmAllocatePagesForMdlEx(
            low, high, skip, aligned, cacheType,
            MM_ALLOCATE_FULLY_REQUIRED | MM_ALLOCATE_PREFER_CONTIGUOUS);
        if (!mdl) {
            mdl = MmAllocatePagesForMdlEx(low, high, skip, aligned, cacheType, MM_ALLOCATE_FULLY_REQUIRED);
        }
        if (!mdl) return STATUS_INSUFFICIENT_RESOURCES;

        PVOID va = MmGetSystemAddressForMdlSafe(mdl, NormalPagePriority | MdlMappingNoExecute);
        if (!va) {
            MmFreePagesFromMdl(mdl);
            ExFreePool(mdl);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        RtlZeroMemory(va, aligned);
        KeMemoryBarrier();
        if (cacheType == MmCached) {
            // Clean dirty CPU lines from RtlZeroMemory to PoC, then invalidate before Venus DMA writes.
            KeFlushIoBuffers(mdl, FALSE, TRUE);
            KeFlushIoBuffers(mdl, TRUE, TRUE);
            KeMemoryBarrier();
        }

        void* res = m_i.VcmReserve(m_vcm, aligned, kReserveFlags);
        if (!res) {
            MmFreePagesFromMdl(mdl);
            ExFreePool(mdl);
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        NTSTATUS st = m_i.VcmBack(res, mdl);
        if (!NT_SUCCESS(st)) {
            (void)m_i.VcmUnreserve(res);
            MmFreePagesFromMdl(mdl);
            ExFreePool(mdl);
            return st;
        }

        const ULONG64 da = m_i.VcmGetDevAddr(res);
        if (da == kNoAddress || !ValidCb10Range(da, aligned)) {
            // Never free physical pages still reachable through the IOMMU.
            if (NT_SUCCESS(m_i.VcmUnBack(res))) {
                (void)m_i.VcmUnreserve(res);
                MmFreePagesFromMdl(mdl);
                ExFreePool(mdl);
            }
            return STATUS_INVALID_ADDRESS;
        }

        out.Reservation = res;
        out.Mdl         = mdl;
        out.Va          = static_cast<uint8_t*>(va);
        out.Size        = aligned;
        out.Iova        = static_cast<uint32_t>(da);
        out.Backed      = true;
        out.Cached      = (cacheType == MmCached);
        return STATUS_SUCCESS;
    }

    // Lazy, separate address space. Never mirror HLOS mappings into CP_NP.
    NTSTATUS ActivateNonPixel() noexcept {
        if (!m_active || !m_npBank) return STATUS_NOT_SUPPORTED;
        if (m_npActive) return STATUS_SUCCESS;
        if (!m_npVcm) m_npVcm = m_i.VcmCreate(kVenusCpNonPixStart, kVenusCpNonPixSize, kCpNpVcmFlag);
        if (!m_npVcm) return STATUS_INSUFFICIENT_RESOURCES;
        if (!m_npAssoc) m_npAssoc = m_i.VcmAssoc(m_npVcm, m_npBank, 0U);
        if (!m_npAssoc) return STATUS_DEVICE_CONFIGURATION_ERROR;
        const NTSTATUS st = m_i.VcmActivate(m_npAssoc);
        if (NT_SUCCESS(st)) {
            m_npActive = true;
            m_activeBankMask |= 1U << kVideoBankCb14;
        }
        return st;
    }

    // Caller tracks the slot even on failure. A single contiguous extent lets
    // SCM transfer the complete payload atomically with one region descriptor.
    NTSTATUS MapArpPages(uint32_t bytes, Mapping& m) noexcept {
        if (!m_npActive || m.Mdl || !bytes || bytes > kVenusCpNonPixSize) return STATUS_INVALID_PARAMETER;
        m.Size = static_cast<uint32_t>((bytes + kReserveUnit - 1ULL) & ~(kReserveUnit - 1ULL));
        PHYSICAL_ADDRESS low{}, high{}, skip{};
        high.QuadPart = kMaxPhysAddr32;
        m.Mdl = MmAllocatePagesForMdlEx(low, high, skip, m.Size, MmWriteCombined,
            MM_ALLOCATE_FULLY_REQUIRED | MM_ALLOCATE_REQUIRE_CONTIGUOUS_CHUNKS);
        if (!m.Mdl) return STATUS_INSUFFICIENT_RESOURCES;
        if (MmGetMdlByteCount(m.Mdl) != m.Size || MmGetMdlByteOffset(m.Mdl)) return STATUS_INVALID_ADDRESS;
        const auto* pfns = MmGetMdlPfnArray(m.Mdl);
        for (ULONG i = 0; i < (m.Size >> PAGE_SHIFT); ++i) {
            if (pfns[i] != pfns[0] + i || pfns[i] > (kMaxPhysAddr32 >> PAGE_SHIFT)) return STATUS_INVALID_ADDRESS;
        }
        // Finish initialization and drop the temporary VA before HLOS loses access.
        void* va = MmMapLockedPagesSpecifyCache(m.Mdl, KernelMode, MmWriteCombined, nullptr,
                                                 FALSE, NormalPagePriority | MdlMappingNoExecute);
        if (!va) return STATUS_INSUFFICIENT_RESOURCES;
        RtlZeroMemory(va, m.Size);
        KeMemoryBarrier();
        KeFlushIoBuffers(m.Mdl, FALSE, TRUE);
        KeFlushIoBuffers(m.Mdl, TRUE, TRUE);
        KeMemoryBarrier();
        MmUnmapLockedPages(va, m.Mdl);
        m.Reservation = m_i.VcmReserve(m_npVcm, m.Size, kReserveFlags);
        if (!m.Reservation) return STATUS_INSUFFICIENT_RESOURCES;
        const NTSTATUS st = m_i.VcmBack(m.Reservation, m.Mdl);
        if (!NT_SUCCESS(st)) return st;
        m.Backed = true;
        const ULONG64 da = m_i.VcmGetDevAddr(m.Reservation);
        if (!ValidCpNpRange(da, m.Size)) return STATUS_INVALID_ADDRESS;
        m.Iova = static_cast<uint32_t>(da);
        return STATUS_SUCCESS;
    }

    bool Unback(Mapping& m) noexcept {
        if (!m.Backed) return true;
        if (!m.Reservation || !NT_SUCCESS(m_i.VcmUnBack(m.Reservation))) return false;
        m.Backed = false;
        return true;
    }

    bool UnmapAndFree(Mapping& m) noexcept {
        if (m.NeedsReclaim || !Unback(m)) return false;
        if (!m.Reservation && !m.Mdl) return true;
        bool ok = true;
        if (ok && m.Reservation && m_i.VcmUnreserve) {
            if (!NT_SUCCESS(m_i.VcmUnreserve(m.Reservation))) ok = false;
            else m.Reservation = nullptr;
        }
        if (ok && m.Mdl) {
            MmFreePagesFromMdl(m.Mdl);
            ExFreePool(m.Mdl);
            m.Mdl = nullptr;
            m.Va = nullptr;
            m.Iova = 0U;
            m.Size = 0U;
            m.Cached = false;
        }
        return ok;
    }

    bool DeactivateAndClose() noexcept {
        if (m_npActive) {
            if (!NT_SUCCESS(m_i.VcmDeactivate(m_npAssoc))) return false;
            m_activeBankMask &= ~(1U << kVideoBankCb14);
            m_npActive = false;
        }
        if (m_npAssoc) {
            if (!NT_SUCCESS(m_i.VcmDisassoc(m_npAssoc))) return false;
            m_npAssoc = nullptr;
        }
        if (m_npVcm) {
            if (!NT_SUCCESS(m_i.VcmFree(m_npVcm))) return false;
            m_npVcm = nullptr;
        }
        m_npBank = nullptr;
        for (ULONG n = m_extraCount; n > 0U; --n) {
            auto& ex = m_extra[n - 1U];
            if (ex.Active && ex.Assoc && m_i.VcmDeactivate) {
                (void)m_i.VcmDeactivate(ex.Assoc);
                ex.Active = false;
            }
        }
        if (m_active && m_assoc && m_i.VcmDeactivate) {
            (void)m_i.VcmDeactivate(m_assoc);
            m_active = false;
        }
        if (m_powered && m_i.SetState) {
            (void)m_i.SetState(m_i.Context, FALSE);
            m_powered = false;
        }
        for (ULONG n = m_extraCount; n > 0U; --n) {
            auto& ex = m_extra[n - 1U];
            if (ex.Assoc && m_i.VcmDisassoc) {
                (void)m_i.VcmDisassoc(ex.Assoc);
                ex.Assoc = nullptr;
            }
        }
        if (m_assoc && m_i.VcmDisassoc) {
            (void)m_i.VcmDisassoc(m_assoc);
            m_assoc = nullptr;
        }
        if (m_vcm && m_i.VcmFree) {
            (void)m_i.VcmFree(m_vcm);
            m_vcm = nullptr;
        }
        if (m_queried && m_i.Dereference) {
            m_i.Dereference(m_i.Context);
            m_queried = false;
        }
        if (m_file) {
            ObDereferenceObject(m_file);
            m_file = nullptr;
        }
        m_bank = nullptr;
        m_bankCount = 0U;
        m_extraCount = 0U;
        m_activeBankMask = 0U;
        m_presentBankMask = 0U;
        RtlZeroMemory(m_extra, sizeof(m_extra));
        RtlZeroMemory(&m_i, sizeof(m_i));
        return true;
    }

private:
    NTSTATUS OpenProvider() noexcept {
        PWSTR list = nullptr;
        NTSTATUS st = IoGetDeviceInterfaces(&kClassGuid, nullptr, 0U, &list);
        if (!NT_SUCCESS(st)) return st;
        if (!list || list[0] == L'\0') {
            if (list) ExFreePool(list);
            return STATUS_NOT_FOUND;
        }
        UNICODE_STRING name{};
        RtlInitUnicodeString(&name, list);
        PDEVICE_OBJECT dev = nullptr;
        st = IoGetDeviceObjectPointer(&name, FILE_ALL_ACCESS, &m_file, &dev);
        ExFreePool(list);
        if (!NT_SUCCESS(st)) {
            m_file = nullptr;
            return st;
        }

        KEVENT done{};
        IO_STATUS_BLOCK iosb{};
        KeInitializeEvent(&done, NotificationEvent, FALSE);
        PIRP irp = IoBuildSynchronousFsdRequest(IRP_MJ_PNP, dev, nullptr, 0, nullptr, &done, &iosb);
        if (!irp) {
            ObDereferenceObject(m_file);
            m_file = nullptr;
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        irp->IoStatus.Status = STATUS_NOT_SUPPORTED;
        PIO_STACK_LOCATION sp = IoGetNextIrpStackLocation(irp);
        sp->MajorFunction = IRP_MJ_PNP;
        sp->MinorFunction = IRP_MN_QUERY_INTERFACE;
        sp->Parameters.QueryInterface.InterfaceType         = &kIfaceGuid;
        sp->Parameters.QueryInterface.Size                  = kIfaceSize;
        sp->Parameters.QueryInterface.Version               = kIfaceVersion;
        sp->Parameters.QueryInterface.Interface             = reinterpret_cast<PINTERFACE>(&m_i);
        sp->Parameters.QueryInterface.InterfaceSpecificData = nullptr;

        st = IoCallDriver(dev, irp);
        if (st == STATUS_PENDING) {
            (void)KeWaitForSingleObject(&done, Executive, KernelMode, FALSE, nullptr);
            st = iosb.Status;
        }
        if (!NT_SUCCESS(st)) {
            ObDereferenceObject(m_file);
            m_file = nullptr;
            return st;
        }
        m_queried = true;

        if (m_i.Size != kIfaceSize || m_i.Version != kIfaceVersion || m_i.Tag != kIfaceTag ||
            !m_i.Dereference || !m_i.GetContextBankConfig || !m_i.VcmCreate || !m_i.VcmAssoc || !m_i.VcmActivate ||
            !m_i.VcmUnBack || !m_i.VcmUnreserve || !m_i.VcmDeactivate || !m_i.VcmDisassoc || !m_i.VcmFree ||
            !m_i.VcmReserve || !m_i.VcmBack || !m_i.VcmGetDevAddr || !m_i.SetState || !m_i.IsIommu ||
            m_i.IsIommu() != 0) {
            DeactivateAndClose();
            return STATUS_REVISION_MISMATCH;
        }

        BankList banks{};
        st = m_i.GetContextBankConfig(m_i.Context, kVideoClientId, &banks);
        if (!NT_SUCCESS(st)) {
            DeactivateAndClose();
            return st;
        }
        m_bankCount = static_cast<uint32_t>(banks.Count);
        m_extraCount = 0U;
        m_presentBankMask = 0U;
        m_activeBankMask = 0U;
        RtlZeroMemory(m_extra, sizeof(m_extra));
        for (ULONG n = 0; n < m_bankCount && n < kMaxRecords; ++n) {
            const auto& r = banks.Record[n];
            if (r.Handle && r.Bank < 32U) m_presentBankMask |= (1U << r.Bank);
            if (r.Bank == kVideoBankCb10 && r.Handle && !m_bank) {
                m_bank = r.Handle;
            } else if (r.Bank == kVideoBankCb14 && r.Handle) {
                m_npBank = r.Handle;
            } else if (r.Bank == kVideoBankCb11 &&
                       r.Handle && m_extraCount < kMaxExtraBanks) {
                m_extra[m_extraCount].Bank = r.Bank;
                m_extra[m_extraCount].Handle = r.Handle;
                ++m_extraCount;
            }
        }
        if (!m_bank) {
            DeactivateAndClose();
            return STATUS_NOT_FOUND;
        }
        return STATUS_SUCCESS;
    }

    struct ExtraBank {
        UCHAR Bank;
        void* Handle;
        void* Assoc;
        bool  Active;
    };

    PFILE_OBJECT m_file            = nullptr;
    Interface    m_i               = {};
    bool         m_queried         = false;
    void*        m_npBank          = nullptr;
    void*        m_npVcm           = nullptr;
    void*        m_npAssoc         = nullptr;
    bool         m_npActive        = false;
    void*        m_bank            = nullptr;
    uint32_t     m_bankCount       = 0U;
    ExtraBank    m_extra[kMaxExtraBanks] = {};
    ULONG        m_extraCount      = 0U;
    uint32_t     m_presentBankMask = 0U;
    uint32_t     m_activeBankMask  = 0U;
    void*        m_vcm             = nullptr;
    void*        m_assoc           = nullptr;
    bool         m_powered         = false;
    bool         m_active          = false;
};

} // namespace epi::venus::smmu
