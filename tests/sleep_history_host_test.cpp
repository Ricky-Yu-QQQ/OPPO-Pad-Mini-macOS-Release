// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include "../board/opd2515/package/Opd2515SleepHistory.h"

using namespace opd2515_history;

int main() {
    // Boot without the platform sleep service or command allocation
    // must not consult the battery cache or the clock on screen events.
    Capture capture{};
    unsigned reads = 0;
    const auto edge = [&] { if (capture.active()) ++reads; };
    edge();
    assert(reads == 0);
    capture.registered();
    // No thread, failed ArmCpu init or failed priority subscription all
    // leave the command installed without publishing platform readiness.
    edge();
    assert(!reads && !capture.observe() && capture.partial());
    capture.platformReady();
    edge();
    assert(reads == 1 && capture.observe() && capture.partial());
    Capture noCommand{};
    noCommand.platformReady();
    assert(!noCommand.active() && !noCommand.observe());
    Capture ready{};
    ready.registered();
    ready.platformReady();
    assert(ready.active() && ready.observe() && !ready.partial());
    // First ON arrived after a missed OFF. Publish a clipped prefix once.
    Journal partial{};
    Event late{};
    late.kind = kOn;
    partial.push(late, [] { return 3u; }, capture.partial());
    late.kind = kOff;
    partial.push(late, [] { return 4u; }, capture.partial());
    Range prefix{};
    assert(partial.snapshot(prefix) && prefix.first == 1 && prefix.next == 3 && !prefix.lost);
    assert(!partial.read(0, late) && partial.read(1, late) && late.kind == kOn);
    assert(externalPower(false,false,false,false,false) == -1);
    assert(externalPower(true,false,false,false,false) == 0);
    for (unsigned v=1; v<16; ++v) {
        assert(externalPower(true,v&1,v&2,v&4,v&8) != 0);
        assert(externalPower(false,v&1,v&2,v&4,v&8) != 0);
    }
    Journal j{};
    Range r{};
    Event e{};
    assert(j.snapshot(r) && !r.next && !r.first && !r.lost);
    assert(!j.read(0, e));
    {
        // A reader wins the very first claim. The lost off edge must
        // leave a visible prefix gap even though no event preceded it.
        Journal early{};
        Event edge{};
        edge.kind=kOff;
        assert(early.tryTake());
        early.push(edge);
        early.give();
        assert(early.snapshot(r) && r.lost==1 && !r.next);
        edge.kind=kOn; early.push(edge);
        edge.kind=kOff; early.push(edge);
        edge.kind=kOn; early.push(edge);
        assert(early.snapshot(r) && !r.lost && r.first==1 && r.next==4);
        assert(!early.read(0,e) && early.read(1,e) && e.kind==kOn);
        assert(early.read(2,e) && e.kind==kOff && early.read(3,e) && e.kind==kOn);
    }
    {
        // A producer can be descheduled between preparing a row and
        // claiming the journal. Stamp in publication order under the claim.
        Journal delayed{};
        Event late{};
        late.at=4;
        Event prompt{};
        prompt.at=8;
        delayed.push(prompt);
        delayed.push(late,[&]{assert(!delayed.tryTake());return 12u;});
        assert(delayed.read(1,e) && e.at==12);
    }
    for (unsigned i=0; i<kCapacity; ++i) {
        Event row{};
        row.kind = kWake;
        row.at = i;
        row.samples = 102;
        row.steps100 = 5615;
        row.slept = 1021720;
        j.push(row);
    }
    assert(j.snapshot(r) && !r.first && r.next == kCapacity);
    for (uint64_t i=0; i<kCapacity; ++i) {
        assert(j.read(i,e) && e.kind == kWake && e.at == i);
        assert(e.samples == 102 && e.steps100 == 5615 && e.slept == 1021720);
    }
    Event cancel{};
    cancel.kind = kCancel;
    j.push(cancel);
    assert(!j.read(0,e));  // an old snapshot must not read a newer occupant
    assert(j.snapshot(r) && r.first == 1 && r.next == kCapacity+1);
    assert(j.read(kCapacity,e) && e.kind == kCancel && !e.samples && !e.slept);
    assert(!j.read(r.next,e));
    for (unsigned i=0; i<2*kCapacity; ++i) {
        Event row{};
        row.kind = i%2 ? kOn : kOff;
        row.at = i;
        j.push(row);
    }
    assert(j.snapshot(r) && r.first == 2*kCapacity + 1);
    for (uint64_t i=r.first; i<r.next; ++i) {
        assert(j.read(i,e) && e.at == i-kCapacity-1);
        assert(e.kind == (e.at%2 ? kOn : kOff));
    }
    // The suspend instrumentation must never wait on a reader.
    assert(j.tryTake());
    j.push(cancel);
    assert(!j.snapshot(r) && !j.read(kCapacity,e));
    j.give();
    assert(j.snapshot(r) && r.lost == 1 && r.next == 3*kCapacity+1);
    // A missed event invalidates continuity, but not all future nights.
    const uint64_t next = r.next;
    j.push(cancel);
    assert(j.snapshot(r) && !r.lost && r.first == next+1 && r.next == next+2);
    assert(!j.read(next-1, e) && !j.read(next, e) && j.read(next+1, e));
    assert(!movingDischarge(1, 2, 12));
    assert(!movingDischarge(2, 10, 10));
    assert(!movingDischarge(10, -1, 120));
    assert(movingDischarge(10, 1, 2));
    assert(plugSeen(0, 0) == -1 && plugSeen(1, 0) == 0 && plugSeen(1, 1) == 1);
    assert(residencyMs(false,0,19200,2) == -1);
    assert(residencyMs(true,19200,0,2) == -1);
    assert(residencyMs(true,0,57600,2) == -1);
    assert(residencyMs(true,0,19200,2) == 1);
    assert(residencyMs(true,0,19200ULL*1020404,1021720) == 1020404);
    assert(residencyMs(true,100,100+19200ULL*1020543,1021720) == 1020543);
    assert(residencyMs(true,110,110,1) == 0);
    assert(residencyMs(true,110,110,0) == -1);
    // lateCheck can log a cancellation, then be suspended before the
    // platform wake logic consumes its own (later) entry counter.
    for (uint32_t start : {12u, UINT32_MAX}) {
        EntryCursor cursor{};
        uint32_t platform = start;
        Kind kinds[4]{};
        unsigned count = 0;
        const auto note = [&](Kind kind) {
            assert(count < 4);
            kinds[count++] = kind;
            if (kind == kCancel) ++platform;
        };
        cursor.finish(start, platform, note);
        assert(count == 1 && kinds[0] == kCancel);
        cursor.reconcile(platform, note);
        cursor.reconcile(platform, note); // duplicate wake notification
        assert(count == 2 && kinds[1] == kGap);
        cursor.finish(platform, platform + 1u, note);
        cursor.reconcile(platform + 1u, note);
        assert(count == 3 && kinds[2] == kWake);
        cursor.reconcile(platform + 2u, note); // an entry after the wake
        assert(count == 4 && kinds[3] == kGap);
    }
    assert(outcome(0,0) == kCancel && outcome(4,5) == kWake);
    assert(outcome(UINT32_MAX,0) == kWake && outcome(4,6) == kGap);
    std::puts("sleep_history_host_test: FIFO, wrap, contention, missed cycles, AOP validity passed");
}
