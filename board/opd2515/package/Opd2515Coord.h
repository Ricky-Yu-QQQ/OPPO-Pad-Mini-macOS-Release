// SPDX-License-Identifier: BSD-2-Clause-Patent
// Optional OPD2515 policy. Independent implementation of the load, work-window and
// bandwidth timing rules in onepluspad-2pro-macos v1.0.1. See docs/COORD.md.
#pragma once
#include <stdint.h>

namespace opd2515_coord {

// The caller still applies the Mini's burst, slew, UI and thermal constraints.
inline uint32_t cpuKhz(uint32_t current, uint32_t busyPm, uint32_t ceiling) {
    if (busyPm >= 900u) return ceiling;
    const uint64_t demand = static_cast<uint64_t>(current) * busyPm / 800u;
    return demand < ceiling ? static_cast<uint32_t>(demand) : ceiling;
}

// Retained share in Q16, rounded from 2^(-ms/32). Integer arithmetic only.
// The five factors are for 1, 2, 4, 8 and 16 ms. Full half-lives are shifts.
inline uint32_t retention(uint64_t ms) {
    if (ms >= 32u * 17u) return 0;
    constexpr uint32_t factors[] = {64132, 62757, 60097, 55109, 46341};
    uint64_t f = 65536;
    for (uint32_t bit = 0; bit < 5; ++bit)
        if (ms & (1u << bit)) f = (f * factors[bit] + 32768u) >> 16;
    return static_cast<uint32_t>(f >> (ms / 32u));
}

inline uint32_t mix(uint32_t old, uint32_t target, uint32_t keep) {
    return static_cast<uint32_t>((static_cast<uint64_t>(old) * keep +
        static_cast<uint64_t>(target) * (65536u - keep) + 32768u) >> 16);
}

// Sample each core separately on the existing OPD governor tick. A wall-time
// estimate alone can underestimate demand just after a clock drop. Preserve
// work (kHz at 100% busy) separately. No XNU context-switch hook or thread IDs.
struct CpuWindow {
    struct Core { uint32_t wall, work; };
    Core cores[6]; // OPD Perf domain has six cores, Prime has two
    uint64_t epoch, lastMs;
    uint32_t count, idleMs;

    uint32_t recent(uint64_t session, uint64_t ms, uint32_t khz, const uint16_t *busy, uint32_t n) {
        if (!session || !khz || !busy || !n || n > 6) {
            *this = {};
            return 0;
        }
        if (session != epoch || n != count || ms <= lastMs || ms - lastMs > 128u) {
            *this = {};
            epoch = session;
            lastMs = ms;
            count = n;
            return 0;
        }
        const uint32_t dt = static_cast<uint32_t>(ms - lastMs);
        lastMs = ms;
        const uint32_t keep = retention(dt);
        uint64_t peak = 0;
        bool active = false;
        for (uint32_t i = 0; i < n; ++i) {
            Core &core = cores[i];
            const uint32_t pm = busy[i] > 1000u ? 1000u : busy[i];
            active |= pm != 0u;
            core.wall = mix(core.wall, pm * 1024u, keep);
            core.work = mix(core.work, static_cast<uint64_t>(khz) * pm / 1000u, keep);
            const uint64_t wall = core.wall >= 900u * 1024u ? UINT32_MAX :
                static_cast<uint64_t>(core.wall) * khz / (800u * 1024u);
            const uint64_t work = static_cast<uint64_t>(core.work) * 5u / 4u;
            if (wall > peak) peak = wall;
            if (work > peak) peak = work;
        }
        idleMs = active ? 0u : idleMs + dt;
        if (idleMs >= 80u) *this = {};
        if (!active) return 0;
        return peak > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(peak);
    }
};

// Single GPU worker. Retain work, not % busy: the same work occupies less
// of a window after an upshift. Unknown time and cross-session spans drop history.
struct GpuWindow {
    uint64_t epoch, idleNs;
    uint32_t cursor, mhz[6];

    uint32_t tick(uint64_t session, uint32_t currentMhz, uint64_t busyNs, uint64_t spanNs) {
        if (session != epoch) {
            // Do not charge the span that straddled the transition to the new session.
            *this = {};
            epoch = session;
            return 0;
        }
        return session ? sample(session, currentMhz, busyNs, spanNs) : 0u;
    }

    uint32_t sample(uint64_t session, uint32_t currentMhz, uint64_t busyNs, uint64_t spanNs) {
        if (!session || !spanNs || spanNs >= 80000000ULL || !currentMhz) {
            *this = {};
            return 0;
        }
        if (session != epoch) {
            *this = {};
            epoch = session;
        }
        const uint64_t busy = busyNs > spanNs ? spanNs : busyNs;
        idleNs = busy ? 0u : idleNs + spanNs;
        if (idleNs >= 80000000ULL) {
            *this = {};
            epoch = session;
            return 0;
        }
        const uint64_t pm = busy * 1000u / spanNs;
        const uint64_t work = pm >= 900u ? 2ULL * currentMhz : busy * currentMhz * 4u / (spanNs * 3u);
        mhz[cursor] = work > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(work);
        cursor = (cursor + 1u) % 6u;
        uint32_t peak = 0;
        for (uint32_t v : mhz) if (v > peak) peak = v;
        return peak;
    }
};

// Each rise has to last 8 ms in the same client. A 1->3 change does not
// inherit time at 1 for tiers 2 and 3. Timestamps may legitimately be zero.
struct Rise {
    uint64_t since[3];
    uint32_t tracking;

    uint32_t step(uint64_t ms, uint32_t demand) {
        uint32_t accepted = 0;
        for (uint32_t i = 0; i < 3; ++i) {
            const uint32_t bit = 1u << i;
            if (demand <= i) {
                tracking &= ~bit;
            } else if (!(tracking & bit)) {
                tracking |= bit;
                since[i] = ms;
            } else if (ms - since[i] >= 8u) {
                accepted = i + 1;
            }
        }
        return accepted;
    }
};

inline uint32_t higher(uint32_t a, uint32_t b) { return a > b ? a : b; }

// Host votes are peak tiers, not additive bandwidth. GMU already owns GPU
// traffic. "current" comes from the last successful hardware write, including
// pre-read UFS boosts. No optimistic commit on failure. One governor writer.
struct MemoryWindow {
    Rise perf, prime, load;
    uint64_t lastMs, lowerSince, lastIdle;
    uint64_t epoch;
    uint32_t high, heldFrom, idleFrom;
    bool lowering;

    uint32_t sample(uint64_t session, uint64_t ms, uint32_t current, uint32_t perfTier,
                    uint32_t primeTier, uint32_t loadTier, uint32_t immediate) {
        if (!session || session != epoch || ms < lastMs) {
            *this = {};
            epoch = session;
        } else if (ms - lastMs > 128u) {
            // A stalled worker discards stale load, not the time of its
            // last attempted idle vote. Firmware replies can block here.
            perf = prime = load = {};
            lowering = false;
        }
        lastMs = ms;
        if (!session) return current;
        if (idleFrom != current) idleFrom = 0;
        const uint32_t accepted = higher(higher(perf.step(ms, perfTier), prime.step(ms, primeTier)),
                                         higher(load.step(ms, loadTier), immediate));
        if (accepted >= current) {
            lowering = false;
            return accepted;
        }
        // Hold the highest lower request seen in a 64 ms window. A new
        // storage floor applies immediately and is also fenced at vote time.
        if (!lowering || current != heldFrom) {
            heldFrom = current;
            lowering = true;
            lowerSince = ms;
            high = accepted;
        }
        high = higher(high, accepted);
        if (ms - lowerSince < 64u) return current;
        if (!high) {
            // Both repair writes can restore the original confirmed tier.
            // Limit repeated idle requests to Mini's stock 40 x 12 ms.
            // Zero is never the source of a downshift. Non-idle demands
            // and actual tier or session changes bypass this limiter.
            if (idleFrom && ms - lastIdle < 480u) return current;
            idleFrom = current;
            lastIdle = ms;
        }
        lowering = false;
        return high;
    }
};

// Reserve the only writer before kernel_thread_start. A stop ticket is taken
// before testing demand. A racing enable refreshes the ticket even if a writer
// is already running, so an out-of-date stop cannot cancel that demand.
struct GovernorOwner {
    enum Phase : uint32_t { Idle, Starting, Running, Closing };
    enum Action { Launch, Wait, Ready };
    uint32_t word, reservations;

    bool reserved() const { return __atomic_load_n(&reservations, __ATOMIC_ACQUIRE) != 0; }
    // Keep the worker wanted until its new client is visible. Failed launches
    // and a closing worker that misses the deadline publish no enable bit.
    template<typename Start, typename Commit>
    bool activate(Start start, Commit commit) {
        __atomic_fetch_add(&reservations, 1u, __ATOMIC_ACQ_REL);
        const bool ready = start() && live();
        if (ready) commit();
        __atomic_fetch_sub(&reservations, 1u, __ATOMIC_ACQ_REL);
        return ready;
    }
    template<typename Spawn, typename Pause>
    bool ensure(Spawn spawn, Pause pause) {
        for (unsigned i = 0; i < 50; ++i) {
            const Action action = request();
            if (action == Ready) return true;
            if (action == Launch && !spawn()) {
                release();
                return false;
            }
            pause();
        }
        return live();
    }

    uint32_t snapshot() const { return __atomic_load_n(&word, __ATOMIC_ACQUIRE); }
    bool occupied() const { return (snapshot() & 3u) != Idle; }
    bool live() const { return (snapshot() & 3u) == Running; }
    bool swap(uint32_t old, uint32_t next) {
        return __atomic_compare_exchange_n(&word, &old, next, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    }
    Action request() {
        const uint32_t ticket = snapshot();
        switch (ticket & 3u) {
        case Idle: return swap(ticket, ticket + 1u) ? Launch : Wait;
        case Running: return swap(ticket, ticket + 4u) ? Ready : Wait;
        default: return Wait;
        }
    }
    bool publish() {
        const uint32_t ticket = snapshot();
        return (ticket & 3u) == Starting && swap(ticket, ticket + 1u);
    }
    bool stop(uint32_t ticket) {
        const uint32_t phase = ticket & 3u;
        return (phase == Starting || phase == Running) && swap(ticket, (ticket & ~3u) | Closing);
    }
    // Only the creator on failure, otherwise the exiting worker, releases.
    // During release only a stop can race, which preserves the upper bits.
    void release() { __atomic_store_n(&word, (snapshot() & ~3u) + 4u, __ATOMIC_RELEASE); }
};

// The CPUCP thermal wall is independent of the CPU frequency worker.
// Additional power clients may only start once the worker is ready.
template<typename Wall, typename Cpu, typename Devices>
inline bool startStage7(Wall wall, Cpu cpu, Devices devices) {
    wall();
    if (!cpu()) return false;
    devices();
    return true;
}

// The mailbox polls firmware. Clock writes, including the emergency clamp,
// use a separate short section. Only mailbox -> fast nesting is permitted.
template<typename Lock>
struct ClockLocks {
    Lock *mailbox, *fast;
    bool ready() const { return mailbox && fast && mailbox != fast; }
};

// Only commit a slow readback when no faster write intervened. Both kinds
// of publication hold the fast lock, the mailbox transaction never does.
struct ClockReading {
    uint64_t pair;
    uint32_t serial;
    uint32_t ticket() const { return __atomic_load_n(&serial, __ATOMIC_ACQUIRE); }
    uint32_t level() const { return static_cast<uint32_t>(__atomic_load_n(&pair, __ATOMIC_ACQUIRE) >> 32); }
    uint32_t khz() const { return static_cast<uint32_t>(__atomic_load_n(&pair, __ATOMIC_ACQUIRE)); }
    void write(uint32_t id, uint32_t rate) {
        __atomic_store_n(&pair, (static_cast<uint64_t>(id) << 32) | rate, __ATOMIC_RELEASE);
        __atomic_fetch_add(&serial, 1u, __ATOMIC_RELEASE);
    }
    bool refresh(uint32_t sampled, uint32_t id, uint32_t rate) {
        if (sampled != ticket()) return false;
        write(id, rate);
        return true;
    }
};

// Sample before measuring load. Retire on start/stop and both edges of
// diagnostic sleep. Retire, accept and the actual clock writes share one
// mutex, so a preempted tick cannot overwrite the restored frequencies.
struct CpuGate {
    uint32_t serial;
    uint32_t terminal; // one-way shutdown, also observed by the DDR and GPU workers
    uint32_t read() const { return __atomic_load_n(&serial, __ATOMIC_ACQUIRE); }
    void retire() { __atomic_fetch_add(&serial, 1u, __ATOMIC_ACQ_REL); }
    bool stopped() const { return __atomic_load_n(&terminal, __ATOMIC_ACQUIRE) != 0u; }
    void halt() { __atomic_store_n(&terminal, 1u, __ATOMIC_RELEASE); retire(); }
    bool accept(uint32_t sampled, bool enabled, bool sleeping) const {
        return !stopped() && enabled && !sleeping && sampled == read();
    }
};

// ACV uses four bits. A missing acknowledgement is neither "off" nor a
// confirmed boost. Keep this sentinel internal, never send it to RPMh.
constexpr uint32_t kAcvUnknown = 0x10u;
inline uint32_t acvReceipt(uint32_t requested, int status) {
    return status ? kAcvUnknown : requested & 0xfu;
}
inline bool acvCovers(uint32_t receipt, uint32_t requested) {
    return receipt < kAcvUnknown && (!requested || receipt == requested);
}

// Even when auto control is already disabled, a repeated release can
// repair an unknown pair. No new read may bypass that in-progress write.
inline bool ufsMayBypass(bool enabled, bool releasing, uint32_t floor, uint32_t receipt,
                         uint32_t mask, bool canBoost = true) {
    return !releasing && (!enabled || !canBoost || (floor >= 9600000u && acvCovers(receipt, mask)));
}

struct VoteResult { uint32_t confirmed; int error, repairError; };

// Held under the existing vote lock. A timeout can leave either half changed.
// Never advertise a high UFS floor without two successful acknowledgements.
template<typename Send>
inline VoteResult votePair(uint32_t previous, uint32_t mc, uint32_t sh, Send send) {
    auto pair = [&](uint32_t m, uint32_t s) {
        const int first = send(true, s);
        const int second = send(false, m);
        return first ? first : second;
    };
    const int rc = pair(mc, sh);
    const uint32_t floor = mc < sh ? mc : sh;
    if (!rc) return {floor, 0, 0};
    if (previous >= 9600000u && floor < 9600000u) {
        // One recovery attempt while downshift is still fenced. The original
        // failure remains visible and does not commit the requested tier.
        const int repair = pair(previous, previous);
        return {repair ? 0u : previous, rc, repair};
    }
    return {0u, rc, 0};
}

// The initial unvoted state is lazy. After an ambiguous pair, however,
// re-establish an acknowledged base even at idle. Back off on a stuck bus.
// Load-driven upgrades and the synchronous UFS path are never delayed here.
struct DdrRecovery {
    uint32_t gap, left;
    uint32_t request(bool unknown, uint32_t target, bool storage, bool multiTier) {
        if (!unknown) {
            *this = {};
            return target;
        }
        if (storage) return higher(target, multiTier ? 9600000u : 16500000u);
        if (target) return target;
        if (left) { --left; return 0; }
        gap = gap >= 32u ? 64u : gap ? gap * 2u : 1u;
        left = gap;
        return 4800000u;
    }
};

// Executed with the same vote lock and UFS fence as a governor downshift.
// A busy transfer or failed hardware write leaves auto mode enabled. There
// is no release job that can be stranded by a starting or stopping thread.
template<typename Lower, typename Clear>
inline int releaseAuto(uint32_t current, bool unknown, bool acv, bool busy, Lower lower, Clear clear,
                       bool enabled = true) {
    // Manual commands can leave votes behind while automatic control is
    // already disabled. Only a known, clean state is an idempotent no-op.
    if (!enabled && !unknown && !acv && current <= 4800000u) return 0;
    if (busy) return -16;
    if (unknown || current > 4800000u) {
        const int rc = lower();
        if (rc) return rc;
    }
    return acv ? clear() : 0;
}

// The low bit enables the experiment. A change, including an off/on between
// two samples, invalidates old window contents. Screen transitions are tracked
// by the existing buttons driver even when a parked governor misses both edges.
struct Control {
    uint32_t generation;
    uint32_t read() const { return __atomic_load_n(&generation, __ATOMIC_ACQUIRE); }
    void set(bool enabled) {
        uint32_t old = read();
        while (static_cast<bool>(old & 1u) != enabled) {
            if (__atomic_compare_exchange_n(&generation, &old, old + 1u, false,
                                            __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return;
        }
    }
    void restart() { __atomic_fetch_add(&generation, 2u, __ATOMIC_ACQ_REL); }
    void update(volatile uint32_t &field, uint32_t value) {
        if (__atomic_exchange_n(&field, value, __ATOMIC_ACQ_REL) != value) restart();
    }
};

inline uint64_t sameSession(uint64_t sampled, uint64_t current) {
    return sampled == current ? sampled : 0;
}

enum class Submission { Applied, Cancelled, Failed, ThermalFailed };

// The submitter holds its queue lock. Both wake operations can block while
// the independent battery thread closes admission. Fast IFPC skips only
// the explicit core wake, never a pending memory bandwidth restoration.
template<typename Stopped, typename Wake, typename Restore>
inline bool gpuReadyForWork(bool fastIfpc, Stopped stopped, Wake wake, Restore restore) {
    if (stopped()) return false;
    if (!fastIfpc && (!wake() || stopped())) return false;
    return restore() && !stopped();
}

// A zero session means stock only when it was already zero at sampling.
// Keep the original ticket through CPU validation, policy choice and the
// vote lock. Losing permission at any one stage retires this sample.
enum class DdrPolicy { Stock, Coordinated, Expired };
struct DdrSample {
    uint64_t measured;
    bool expired;
    static DdrSample fromCpu(uint64_t before, uint64_t accepted) {
        return {before, before != accepted};
    }
    DdrPolicy select(bool multiTier, uint64_t current) {
        if (measured != current || (measured && !multiTier)) expired = true;
        if (expired) return DdrPolicy::Expired;
        return measured ? DdrPolicy::Coordinated : DdrPolicy::Stock;
    }
};

struct DdrCommit { bool apply; uint32_t kbps; bool preserveRise = false; };
struct DdrGuard {
    uint32_t sampled, current;
    bool enabled, sleeping, sampledMultiTier, multiTier;
    bool halted = false;
};

inline bool ddrSampleValid(const DdrGuard &gate, DdrSample sample, uint64_t current) {
    return !gate.halted && gate.sampled == gate.current && gate.sampledMultiTier == gate.multiTier &&
           sample.select(gate.multiTier, current) != DdrPolicy::Expired;
}

// SH0 and MC0 acknowledgements can block. ACV is a separate write and
// needs fresh permission. Only two-tier storage requires an ACV boost.
inline bool ddrAcvAllowed(const DdrGuard &gate, DdrSample sample, uint64_t current,
                          uint32_t mask, bool busy, bool inflight) {
    if (!gate.enabled || gate.sleeping) return false;
    if (!mask) return !busy;
    return (!gate.multiTier && inflight) || ddrSampleValid(gate, sample, current);
}

// The lock holder rechecks both the policy generation and the screen
// session. Performance samples expire. Independent safety votes use the
// live storage state and mode, never a previous generation's high tier.
inline DdrCommit ddrCommit(const DdrGuard &gate, DdrSample sample, uint64_t current,
                           uint32_t target, uint32_t floor, bool storage, bool unknown) {
    if (!gate.enabled || gate.sleeping) return {false, 0u};
    const bool valid = ddrSampleValid(gate, sample, current);
    if (storage && (unknown || floor < 9600000u)) {
        const uint32_t minimum = gate.multiTier ? 9600000u : 16500000u;
        return {true, valid ? higher(target, minimum) : minimum};
    }
    if (valid) return {true, target, unknown && !storage && target == 4800000u};
    // Zero means the retry interval has not elapsed. Only repair an
    // unconfirmed pair, never reduce an acknowledged storage vote.
    return {!storage && unknown && target != 0u, 4800000u};
}

inline uint64_t session(uint32_t control, uint32_t screen, bool permitted) {
    return permitted && (control & 1u) ? (static_cast<uint64_t>(screen) << 32 | control) : 0;
}

} // namespace opd2515_coord
