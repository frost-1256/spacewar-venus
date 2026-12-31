// SPDX-License-Identifier: MIT
// Stage 3A Multi-Session Concurrent VPU Slot Table & Owner/Refcount Helpers.
// Pure C++17 (no WDK headers) so x64 ASan host unit tests verify the exact kernel logic.
#pragma once

#include <stdint.h>
#include <string.h>

#include "decode_session.hxx"
#include "encode_session.hxx"

namespace epi::venus::drv {

constexpr uint32_t kMaxSessions    = 4U;
constexpr uint32_t kMaxSessionId   = 0xFFFFU;

struct SessionSlot {
    bool          inUse      = false;
    bool          zombie     = false; // Failed STOP/END; mappings stay pinned until PAS shutdown
    bool          isEncode   = false;
    void*         owner      = nullptr; // WDFFILEOBJECT cast to void*
    uint32_t      sessionId  = 0U;      // Unique non-zero 1..0xFFFF across active/zombie slots
    DecodeSession dec{};
    EncodeSession enc{};
};

struct SessionTable {
    SessionSlot slots[kMaxSessions]{};
    uint32_t    nextSessionId = 0U;
    bool        sysError      = false;
};

inline void ResetSessionTable(SessionTable& tbl) noexcept {
    memset(&tbl, 0, sizeof(tbl));
}

inline uint32_t LiveSessionCount(const SessionTable& tbl) noexcept {
    uint32_t n = 0U;
    for (uint32_t i = 0U; i < kMaxSessions; ++i) {
        if (tbl.slots[i].inUse && !tbl.slots[i].zombie) ++n;
    }
    return n;
}

inline uint32_t OccupiedSlotCount(const SessionTable& tbl) noexcept {
    uint32_t n = 0U;
    for (uint32_t i = 0U; i < kMaxSessions; ++i) {
        if (tbl.slots[i].inUse) ++n;
    }
    return n;
}

inline SessionSlot* FindSlotById(SessionTable& tbl, uint32_t sessionId) noexcept {
    if (sessionId == 0U || sessionId > kMaxSessionId) return nullptr;
    for (uint32_t i = 0U; i < kMaxSessions; ++i) {
        auto& s = tbl.slots[i];
        if (s.inUse && s.sessionId == sessionId) return &s;
    }
    return nullptr;
}

inline SessionSlot* FindOwnedSlot(SessionTable& tbl, uint32_t sessionId,
                                  void* owner, bool isEncode) noexcept {
    SessionSlot* s = FindSlotById(tbl, sessionId);
    if (!s || s->zombie || s->isEncode != isEncode || s->owner != owner) return nullptr;
    return s;
}

inline uint32_t AllocateSessionId(SessionTable& tbl) noexcept {
    for (uint32_t tries = 0U; tries < kMaxSessionId; ++tries) {
        uint32_t next = (tbl.nextSessionId & kMaxSessionId) + 1U;
        if (next == 0U || next > kMaxSessionId) next = 1U;
        tbl.nextSessionId = next;
        if (!FindSlotById(tbl, next)) return next;
    }
    return 0U;
}

inline SessionSlot* AllocSessionSlot(SessionTable& tbl, void* owner, bool isEncode) noexcept {
    for (uint32_t i = 0U; i < kMaxSessions; ++i) {
        auto& s = tbl.slots[i];
        if (!s.inUse) {
            const uint32_t sid = AllocateSessionId(tbl);
            if (sid == 0U) return nullptr;
            memset(&s, 0, sizeof(s));
            s.inUse     = true;
            s.zombie    = false;
            s.isEncode  = isEncode;
            s.owner     = owner;
            s.sessionId = sid;
            return &s;
        }
    }
    return nullptr;
}

inline void BroadcastSysError(SessionTable& tbl, uint32_t errCode) noexcept {
    tbl.sysError = true;
    for (uint32_t i = 0U; i < kMaxSessions; ++i) {
        auto& s = tbl.slots[i];
        if (!s.inUse || s.zombie) continue;
        if (s.isEncode) {
            s.enc.sessionError = true;
            s.enc.lastError    = errCode;
        } else {
            s.dec.sessionError = true;
            s.dec.lastError    = errCode;
        }
    }
}

constexpr bool CanReleaseSessionMappings(bool pasBooted, bool endConfirmed) noexcept {
    return !pasBooted || endConfirmed;
}

inline bool SessionHasError(const SessionSlot& s) noexcept {
    return s.isEncode ? s.enc.sessionError : s.dec.sessionError;
}

inline bool IsProbingOptionalProp(const SessionSlot& s) noexcept {
    return s.isEncode ? s.enc.probingOptionalProp : s.dec.probingOptionalProp;
}

inline void ReleaseSlotRecord(SessionSlot& s) noexcept {
    memset(&s, 0, sizeof(s));
}

inline void MarkSlotZombie(SessionSlot& s) noexcept {
    s.zombie = true;
    s.owner  = nullptr;
    if (s.isEncode) s.enc.active = false;
    else s.dec.active = false;
}

// Host-testable helper: closes all live slots owned by `owner` using caller's callback.
// Returns true if at least one slot owned by `owner` was closed.
template <typename CloseFn>
inline bool CloseSessionsForOwner(SessionTable& tbl, void* owner, CloseFn&& closeFn) noexcept {
    bool closedAny = false;
    for (uint32_t i = 0U; i < kMaxSessions; ++i) {
        auto& s = tbl.slots[i];
        if (s.inUse && !s.zombie && s.owner == owner) {
            closedAny = true;
            closeFn(s);
        }
    }
    return closedAny;
}

} // namespace epi::venus::drv
