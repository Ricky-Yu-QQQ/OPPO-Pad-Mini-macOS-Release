// SPDX-License-Identifier: BSD-2-Clause-Patent
// Bounded, boot-local evidence for the gap between display blanking and
// platform sleep. No kernel dependencies, allocation, polling or timers.
#pragma once
#include <stdint.h>

namespace opd2515_history {

enum Kind : uint32_t { kOff, kOn, kPlan, kWake, kCancel, kGap };

inline Kind outcome(uint32_t before, uint32_t after) {
    const uint32_t entered = after - before;
    return entered == 1u ? kWake : entered ? kGap : kCancel;
}

// Only comeUp() touches this cursor, under wakingTake(). Log and consume
// the same snapshot even if the platform sleeps while recording a cancel.
// The original wake policy is free to sample the counter again afterwards.
struct EntryCursor {
    uint32_t reported;

    template<typename Record>
    void finish(uint32_t before, uint32_t snapshot, Record record) {
        record(outcome(before, snapshot));
        reported = snapshot;
    }
    template<typename Record>
    void reconcile(uint32_t snapshot, Record record) {
        if (reported != snapshot) record(kGap);
        reported = snapshot;
    }
};

inline int64_t residencyMs(bool valid, uint64_t before, uint64_t after, uint64_t slept) {
    if (!valid || !slept || after < before) return -1;
    const uint64_t ms = (after - before) / 19200u; // AOP 19.2 MHz
    return ms <= slept ? static_cast<int64_t>(ms) : -1;
}

inline bool movingDischarge(uint32_t n, int32_t low, int32_t high) {
    return n > 1u && low > 0 && high > low;
}
inline int32_t plugSeen(int armed, int seen) {
    return armed == 1 ? seen : -1;
}

// Command installation and the platform notifier are independent. Record
// a clipped prefix if an edge preceded either one, without sampling the
// battery or the clock. The first missed edge races readiness on one word.
struct Capture {
    enum : uint32_t { Command = 1u, Platform = 2u, Missed = 4u, Both = Command | Platform };
    uint32_t flags;
    void registered() { __atomic_fetch_or(&flags, Command, __ATOMIC_ACQ_REL); }
    void platformReady() { __atomic_fetch_or(&flags, Platform, __ATOMIC_ACQ_REL); }
    bool active() const { return (__atomic_load_n(&flags, __ATOMIC_ACQUIRE) & Both) == Both; }
    bool partial() const { return (__atomic_load_n(&flags, __ATOMIC_ACQUIRE) & Missed) != 0; }
    bool observe() {
        uint32_t state = __atomic_load_n(&flags, __ATOMIC_ACQUIRE);
        if ((state & Both) != Both && !(state & Missed))
            state = __atomic_fetch_or(&flags, Missed, __ATOMIC_ACQ_REL);
        return (state & Both) == Both;
    }
};

// Require all available cached supply indicators to agree on battery use.
inline int32_t externalPower(bool up, bool plug, bool usbOnline, bool pumps, bool fastSession) {
    return !up ? -1 : (plug || usbOnline || pumps || fastSession ? 1 : 0);
}

struct Event {
    uint64_t at, slept;
    int64_t aosd, ddr;
    const char *reason; // only literals returned by wokeBy()
    Kind kind;
    uint32_t depth, cut, waits, refused, samples, changes, varied, uv;
    int32_t steps100, rc, plug, panel;
    int32_t soc, external; // cached hints only, -1 if unavailable
    uint32_t age;
};

constexpr uint32_t kCapacity = 64;
struct Range {
    uint64_t first, next;
    uint32_t lost;
};

// The screen worker, the root-domain wake path and a diagnostic reader can
// overlap. Take a single nonblocking claim for one fixed-size copy. The
// reader checks the requested sequence is still resident, then prints unlocked.
struct Journal {
    Event rows[kCapacity];
    uint64_t next, validFrom;
    uint32_t busy, lost;

    bool tryTake() {
        uint32_t free = 0;
        return __atomic_compare_exchange_n(&busy, &free, 1u, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
    }
    void give() { __atomic_store_n(&busy, 0u, __ATOMIC_RELEASE); }

    void push(const Event &event) { push(event, [&] { return event.at; }); }
    // Sample the architectural clock after claiming the row, so a preempted
    // producer cannot publish an older timestamp behind a newer observation.
    template<typename Clock>
    void push(const Event &event, Clock stamp, bool partial = false) {
        if (!tryTake()) {
            __atomic_fetch_add(&lost, 1u, __ATOMIC_RELAXED);
            return;
        }
        // Reserve a missing sequence if capture started partway through
        // a panel interval or sleep cycle. No synthetic timestamp or edge.
        if (!next && partial) next = validFrom = 1u;
        // After a dropped event, never stitch a new screen transition
        // onto the previous interval. The next write starts a fresh range.
        // Consume the missing sequence numbers too. Even a lost first
        // event must mark the following range as a truncated prefix.
        const uint32_t missed = __atomic_exchange_n(&lost, 0u, __ATOMIC_RELAXED);
        if (missed) {
            next += missed;
            validFrom = next;
        }
        Event &row = rows[next % kCapacity];
        row = event;
        row.at = stamp();
        ++next;
        give();
    }
    bool snapshot(Range &r) {
        if (!tryTake()) return false;
        r.first = next > kCapacity ? next - kCapacity : 0u;
        if (r.first < validFrom) r.first = validFrom;
        r.next = next;
        r.lost = __atomic_load_n(&lost, __ATOMIC_RELAXED);
        give();
        return true;
    }
    bool read(uint64_t id, Event &e) {
        if (!tryTake()) return false;
        const bool present = id >= validFrom && id < next && next - id <= kCapacity;
        if (present) e = rows[id % kCapacity];
        give();
        return present;
    }
};
static_assert(sizeof(Journal) <= 8192, "sleep history must stay within the prelink budget");

} // namespace opd2515_history
