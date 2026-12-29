// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for the same policy used on OPD2515. No clocks, IOKit or device required.
#include <atomic>
#include <cassert>
#include <thread>
#include <mutex>
#include <cstdio>
#include <cstdint>
#include "../board/opd2515/package/Opd2515PowerProto.h"
#include "../board/opd2515/package/Opd2515Coord.h"

using namespace opd2515_power;
namespace co = opd2515_coord;

static void testCpu() {
    // OnePlus Governor.h, loadLevel. 80% holds the current rate, 90% saturates.
    assert(co::cpuKhz(1600000, 400, 3000000) == 800000);
    assert(co::cpuKhz(1600000, 800, 3000000) == 1600000);
    assert(co::cpuKhz(1600000, 899, 3000000) == 1798000);
    assert(co::cpuKhz(1600000, 900, 3000000) == 3000000);
    assert(co::cpuKhz(1600000, 1000, 900000) == 900000);
    assert(co::cpuKhz(384000, 0, 2700000) == 0);
    constexpr ScmiPerfLevel levels[] = {{0,400000},{1,800000},{2,1600000},{3,2400000},{4,3000000}};
    CpuGovConfig cfg = {};
    cfg.headroomPct = 145;
    cfg.topSustainedIdx = 4;
    auto tick = [&](bool on, uint32_t busy, uint32_t therm, uint32_t shell, bool stopped=false) {
        CpuGovDomainState s = {};
        s.curIdx = 1;
        return cpuGovStep(levels,5,cfg,s,busy,500,therm,shell,0,false,stopped,false,950,on);
    };
    assert(tick(false,800,4,4) == 2);       // untouched Mini doubling
    assert(tick(true,800,4,4) == 1);
    assert(tick(true,900,4,4) == 4);
    assert(tick(true,1000,2,4) == 2);
    assert(tick(true,1000,4,1) == 1);
    assert(tick(true,1000,4,4,true) == 0);
    cfg.uiFloorIdx = 3;
    CpuGovDomainState s = {};
    assert(cpuGovStep(levels,5,cfg,s,100,500,4,4,0,true,false,false,950,true) == 3);
}

static void testCpuHistory() {
    // Two independent integrals. In 32 ms half the old work remains.
    // Starting at 1.6 GHz saturated, then 400 MHz 20% busy gives
    // (800000+80000)/2 kHz of work, i.e. a 550 MHz request at 80%.
    assert(co::retention(0) == 65536 && co::retention(32) == 32768);
    assert(co::retention(64) == 16384 && co::retention(128) == 4096);
    assert(co::retention(UINT64_MAX) == 0);
    for (uint32_t i=1; i<128; ++i) assert(co::retention(i) < co::retention(i-1));
    co::CpuWindow w{};
    uint16_t x[] = {1000,0};
    assert(w.recent(1,0,1600000,x,2) == 0);    // discard the span straddling enable
    assert(w.recent(1,32,1600000,x,2) == 1000000);
    x[0]=200;
    assert(w.recent(1,64,400000,x,2) == 550000);
    // Wall demand dominates after raising the clock.
    assert(w.recent(1,96,2400000,x,2) == 825000);
    x[0]=0;
    assert(!w.recent(1,108,2400000,x,2));        // never boost a wholly idle domain
    x[1]=200;
    assert(!w.recent(3,120,2400000,x,2));        // off and on between ticks
    assert(w.recent(3,152,2400000,x,2) == 300000);
    x[0]=200; x[1]=0;
    assert(w.recent(3,184,2400000,x,2) == 300000); // parallel per-core peaks, no addition
    assert(!w.recent(3,500,2400000,x,2));         // stale time
    assert(!w.recent(3,30,2400000,x,2));          // time reversal
    assert(!w.recent(3,30,2400000,x,2));          // duplicate
    assert(!w.recent(3,62,0,x,2));
    assert(!w.recent(3,94,2400000,x,2));          // lost rate invalidates history
    assert(!w.recent(3,126,2400000,nullptr,2));
    assert(!w.recent(3,158,2400000,x,7));
    assert(!w.recent(0,190,2400000,x,2));
    constexpr ScmiPerfLevel levels[] = {{0,400000},{1,800000},{2,1600000},{3,2400000}};
    CpuGovConfig cfg{}; cfg.headroomPct = 145; cfg.topSustainedIdx = 3;
    auto apply = [&](bool on, unsigned cap, bool stop) {
        CpuGovDomainState s{};
        return cpuGovStep(levels,4,cfg,s,50,400,cap,3,0,false,stop,false,950,on,2000000);
    };
    assert(apply(false,3,false) == 0);
    assert(apply(true,3,false) == 3);
    assert(apply(true,1,false) == 1);
    assert(apply(true,3,true) == 0);
    cfg.nonTouchSmooth = true;
    assert(apply(true,3,false) == 0);
}

static void testSwitch() {
    co::Control ctl{};
    assert(ctl.read() == 0);
    ctl.set(false);
    assert(ctl.read() == 0);
    ctl.set(true);
    const uint32_t first = ctl.read();
    assert(first & 1);
    ctl.set(true);
    assert(ctl.read() == first);
    ctl.restart();
    assert((ctl.read() & 1) && ctl.read() != first);
    ctl.set(false);
    ctl.restart();
    assert(!(ctl.read() & 1));
    ctl.set(true);
    assert(ctl.read() != first && (ctl.read() & 1));
    co::GpuWindow g{};
    const uint64_t sid = co::session(ctl.read(),7,true);
    constexpr uint64_t span = 16000000;
    assert(!g.tick(sid,400,span,span)); // span straddles enable
    assert(g.tick(sid,400,span,span) == 800);
    ctl.set(false);
    ctl.set(true);
    const uint64_t fresh = co::session(ctl.read(),7,true);
    assert(!g.tick(fresh,400,span,span));
    assert(g.tick(fresh,400,span/4,span) == 133);
    assert(!g.tick(0,400,span,span));   // thermal or screen guard
    assert(!g.tick(fresh,400,span,span));
    assert(g.tick(fresh,400,span/4,span) == 133);
    assert(!g.tick(co::session(ctl.read(),9,true),400,span,span));
    assert(!g.tick(fresh,400,0,0));
    assert(!g.tick(fresh,400,0,80000000));
    assert(!g.tick(fresh,400,span,span));
    assert(g.tick(fresh,400,span,span) == 800);
    // No old high-frequency work on the first active tick after sustained silence.
    co::CpuWindow w{};
    uint16_t x[] = {1000,0};
    w.recent(fresh,0,3800000,x,2);
    assert(w.recent(fresh,32,3800000,x,2));
    x[0]=0;
    assert(!w.recent(fresh,72,3800000,x,2));
    assert(!w.recent(fresh,112,3800000,x,2));
    x[0]=10;
    assert(!w.recent(fresh,124,384000,x,2));
}

static void testWorkerAndSwitches() {
    using Owner = co::GovernorOwner;
    Owner owner{};
    assert(!owner.occupied());
    assert(owner.request() == Owner::Launch);
    assert(owner.request() == Owner::Wait);  // competing auto and manual starts
    owner.release();                        // kernel_thread_start failed
    assert(!owner.occupied());
    assert(owner.request() == Owner::Launch);
    assert(owner.stop(owner.snapshot()));    // stop during launch
    assert(!owner.publish());
    assert(!owner.live() && owner.occupied());
    assert(owner.request() == Owner::Wait);
    owner.release();
    assert(owner.request() == Owner::Launch);
    assert(owner.publish() && owner.live());
    uint32_t ticket = owner.snapshot();
    assert(owner.request() == Owner::Ready);
    assert(!owner.stop(ticket));             // new demand during stop check wins
    assert(owner.live());
    assert(owner.stop(owner.snapshot()));
    assert(owner.request() == Owner::Wait);  // no new writer during teardown
    owner.release();
    assert(owner.request() == Owner::Launch);
    assert(owner.publish() && !owner.stop(ticket));
    assert(owner.stop(owner.snapshot()));
    owner.release();

    // Only one launcher can win, even before kernel thread entry publishes.
    std::atomic<unsigned> launchers{0};
    std::thread contenders[8];
    for (auto &t : contenders) t=std::thread([&]{
        if (owner.request()==Owner::Launch) ++launchers;
    });
    for (auto &t : contenders) t.join();
    assert(launchers==1 && owner.occupied() && !owner.live());
    assert(owner.publish() && owner.stop(owner.snapshot()));
    owner.release();

    co::Control ctl{};
    ctl.set(true);
    volatile uint32_t power = kPowerStock, multi = 1;
    auto before = ctl.read();
    ctl.update(power,kPowerStock);
    assert(ctl.read() == before);
    ctl.update(power,kPowerNone);   // stock and none can share a thermal profile
    assert(ctl.read() != before);
    before = ctl.read();
    ctl.update(power,kPowerSaver);
    ctl.update(power,kPowerNone);
    assert(ctl.read() != before && (ctl.read() & 1));
    before = ctl.read();
    ctl.update(multi,0);
    ctl.update(multi,1);
    assert(ctl.read() != before);
    co::MemoryWindow w{};
    assert(w.sample(before,1,0,3,0,0,0) == 0);
    assert(w.sample(ctl.read(),13,0,3,0,0,0) == 0);
    assert(w.sample(ctl.read(),25,0,3,0,0,0) == 3);
    co::GpuWindow gpu{};
    gpu.tick(1,400,16000000,16000000);
    assert(gpu.tick(1,400,16000000,16000000) == 800);
    assert(!gpu.tick(1,400,0,0));
    assert(!gpu.tick(1,400,4000000,16000000));
    assert(gpu.tick(1,400,4000000,16000000) == 133);
}

static void testCpuPrecision() {
    constexpr ScmiPerfLevel levels[] = {{0,1651200},{1,2361600},{2,2496000}};
    assert(coordRateKhz(levels,3,1,2362) == 2361600u);
    assert(!coordRateKhz(levels,3,1,1651)); // requested OPP not acknowledged
    assert(!coordRateKhz(levels,3,3,2496));
    assert(!coordRateKhz(nullptr,0,0,0));
    uint16_t loads[] = {800,0};
    CpuGovConfig cfg{}; cfg.headroomPct=145; cfg.topSustainedIdx=2;
    CpuGovDomainState state{}; state.curIdx=1;
    co::CpuWindow tracker{};
    for (uint32_t i=0;i<2000;++i) {
        uint32_t rec=tracker.recent(1,i*12u,coordRateKhz(levels,3,1,2362),loads,2);
        assert(rec <= 2361600u);
        assert(cpuGovStep(levels,3,cfg,state,800,400,2,2,0,false,false,false,950,true,rec)==1);
    }
    assert(coordCpuAllowed(1,0,cfg));
    assert(!coordCpuAllowed(1,145,cfg)); // explicit tune cpu.ramp
    cfg.headroomPct=160;
    assert(!coordCpuAllowed(1,0,cfg));   // freq headroom from the console
    assert(cpuGovStep(levels,3,cfg,state,800,400,2,2,0,false,false,false,950,
                      coordCpuAllowed(1,0,cfg))==2);
    cfg.headroomPct=145;
    cfg.nonTouchSmooth=true;
    assert(!coordCpuAllowed(1,0,cfg));
}

static void testVoteFailure() {
    // The two resources can complete independently. Do not publish a stale
    // high pair to UFS when either the downgrade or its recovery is partial.
    for (unsigned mask=0;mask<16;++mask) {
        unsigned n=0;
        uint32_t sh=16500000,mc=16500000;
        auto send=[&](bool isSh, uint32_t rate) {
            assert(n<4 && isSh==(n%2==0));
            assert(rate==(n<2?4800000u:16500000u));
            if (mask & (1u<<n++)) return -60;
            (isSh?sh:mc)=rate;
            return 0;
        };
        auto result=co::votePair(16500000u,4800000u,4800000u,send);
        if (!(mask&3u)) {
            assert(n==2 && result.confirmed==4800000 && !result.error);
        } else if (!(mask&12u)) {
            assert(n==4 && result.confirmed==16500000 && result.error && !result.repairError);
        } else {
            assert(n==4 && !result.confirmed && result.error && result.repairError);
        }
        assert(result.confirmed<=mc && result.confirmed<=sh);
        if (result.confirmed<9600000u) {
            unsigned retry=0;
            auto boost=co::votePair(result.confirmed,9600000u,9600000u,[&](bool isSh,uint32_t rate){
                (isSh?sh:mc)=rate; ++retry; return 0;
            });
            assert(retry==2 && !boost.error && boost.confirmed==9600000u);
            assert(sh>=9600000u && mc>=9600000u);
        }
    }
    unsigned writes=0;
    auto bad=co::votePair(4800000u,9600000u,9600000u,[&](bool sh,uint32_t){
        ++writes; return sh?-2:-60;
    });
    assert(!bad.confirmed && bad.error==-2 && writes==2);
}

static void testGovernorStartupAndDdrStop() {
    co::GovernorOwner owner{};
    bool enabled=false;
    unsigned launches=0, waits=0;
    auto fail=[&]{++launches; return false;};
    auto wait=[&]{++waits;};
    auto commit=[&]{assert(owner.live()); enabled=true;};
    assert(!owner.activate([&]{return owner.ensure(fail,wait);},commit));
    assert(launches==1 && !owner.occupied() && !enabled && !owner.reserved());
    assert(owner.request()==co::GovernorOwner::Launch);
    // A reserved launch is not enough to let the UFS callback start voting.
    assert(!owner.activate([&]{return owner.ensure(fail,wait);},commit));
    assert(!enabled && launches==1 && waits==50);
    assert(owner.stop(owner.snapshot()) && !owner.publish());
    waits=0;
    assert(!owner.activate([&]{return owner.ensure(fail,wait);},commit));
    assert(!enabled && launches==1 && waits==50 && !owner.reserved());
    owner.release();
    auto start=[&]{assert(owner.reserved() && !enabled); ++launches; return true;};
    assert(owner.activate([&]{
        return owner.ensure(start,[&]{assert(!enabled && owner.publish());});
    },commit));
    assert(enabled && owner.live() && !owner.reserved() && launches==2);

    unsigned low=0,acv=0;
    auto lower=[&]{++low;return 0;};
    auto clear=[&]{++acv;return 0;};
    // An unacknowledged release never disables the old owner.
    int rc=co::releaseAuto(9600000,false,true,true,lower,clear);
    assert(rc && !low && !acv);
    rc=co::releaseAuto(9600000,false,true,false,[]{return -60;},clear);
    assert(rc==-60 && !acv);
    rc=co::releaseAuto(0,true,true,false,lower,[]{return -60;});
    assert(rc==-60 && low==1);
    rc=co::releaseAuto(4800000,false,true,false,lower,clear);
    assert(!rc && low==1 && acv==1);
    rc=co::releaseAuto(16500000,false,false,false,lower,clear);
    assert(!rc && low==2 && acv==1);
    assert(owner.stop(owner.snapshot()));
    owner.release();
}

static void testUnknownVoteRecovery() {
    const DdrMultiTierConfig mt{};
    const DdrCpuAutoConfig cpu{};
    for (bool multi : {true,false}) {
        DdrAutoState st{0,0,0};
        co::DdrRecovery recover{};
        const uint32_t high=multi?12800000u:16500000u;
        auto load=[&]{
            return multi?ddrAutoStepMultiTier(mt,st,800u,950u,3600u,0u):
                         ddrAutoStepCpuOnly(cpu,st,800u,950u,3600u,0u);
        };
        assert(!recover.request(false,0,false,multi)); // fresh boot remains lazy
        for (int i=0;i<4;++i) assert(!load());
        assert(load()==high);
        // Fail the upgrade. Even if all floor retries time out, the normal
        // five-sample heavy streak can still issue the next high request.
        auto lost=co::votePair(4800000u,high,high,[](bool sh,uint32_t){return sh?0:-60;});
        assert(lost.error && !lost.confirmed);
        for (int i=0;i<5;++i) {
            ddrPairUnconfirmed(st);
            const uint32_t request=recover.request(true,load(),false,multi);
            // CPU-only keeps a saturated streak and retries immediately.
            // The multi-tier policy restarts its five-sample streak.
            if (!multi || i==4) assert(request==high);
            else assert(!request || request==4800000u);
        }
        assert(recover.request(true,0,true,multi)==(multi?9600000u:16500000u));
        assert(!recover.request(false,0,false,multi)); // confirmed
        st={3,0,0};
        lost=co::votePair(16500000u,12800000u,12800000u,[](bool sh,uint32_t){return sh?-60:0;});
        assert(!lost.confirmed);
        ddrPairUnconfirmed(st);
        assert(ddrMultiTierAcvMask(st.state,4u)==0 && ddrAcvDesiredMask(st.state,4u)==0);
        assert(recover.request(true,0,false,multi)==4800000u);
        assert(recover.request(true,0,false,multi)==0u); // backoff when idle
        auto restored=co::votePair(0u,4800000u,4800000u,[](bool,uint32_t){return 0;});
        assert(restored.confirmed==4800000u);
        if (multi) ddrMultiTierSyncState(mt,st,restored.confirmed);
        else ddrAutoSyncState(cpu,st,restored.confirmed);
        assert(st.state==0);
    }
}

static void testRepairDuringLoad() {
    for (bool multi : {true,false}) {
        DdrAutoState st{};
        co::DdrRecovery recover{};
        const auto gate = co::DdrGuard{2,2,true,false,multi,multi};
        const co::DdrSample stock{0,false};
        for (uint32_t i=1; i<=5; ++i) {
            const bool unknown = i<=3;
            ddrSyncAuto(st,multi,unknown?0u:4800000u,unknown,false);
            const auto target = multi ? ddrAutoStepMultiTier({},st,800,950,3600,0)
                                      : ddrAutoStepCpuOnly({},st,800,950,3600,0);
            const auto retry = recover.request(unknown,target,false,multi);
            const auto vote = co::ddrCommit(gate,stock,0,retry,unknown?0u:4800000u,false,unknown);
            if (i<5) {
                assert(vote.apply && vote.kbps == (i==1 || i==3 ? 4800000u : 0u));
                if (vote.kbps) {
                    assert(vote.preserveRise);
                    ddrSyncAuto(st,multi,i==3?4800000u:0u,i!=3,vote.preserveRise);
                }
                assert(st.upStreak==i);
            } else {
                assert(vote.apply && !vote.preserveRise && vote.kbps==(multi?12800000u:16500000u));
            }
        }
        // Ordinary transitions or a stale policy cannot inherit the count.
        st = {-1,3,1};
        ddrSyncAuto(st,multi,4800000u,false,false);
        assert(st.state==0 && !st.upStreak && !st.downStreak);
        auto stale=gate;
        ++stale.current;
        assert(!co::ddrCommit(stale,stock,0,4800000,0,false,true).preserveRise);
    }
}

static void testPressureDuringShutdown() {
    using Result = co::Submission;
    constexpr uint32_t rates[] = {0,195,301,403,510,589,795,900};
    constexpr uint32_t zeroPressureLimit[] = {510,510,403,301};
    for (unsigned mode=0;mode<4;++mode) {
        const auto *table=mode==0 ? nullptr : mode==1 ? kBlindGpuMhz :
                          mode==2 ? kSaverGpuMhz : zeroPressureLimit;
        const uint8_t pressure=mode==3 ? 0u : 3u;
        const uint32_t wanted=mode==1 ? 1u : mode==3 ? 4u : 3u;
        for (int i=0;i<5;++i) {
            GpuDcvsState st{};
            st.init(7,7,2);
            const auto next=gpuDcvsStep(rates,st,16000000,16000000,true,true,500,true,
                                       pressure,16,50,1050,1000,table);
            assert(next==wanted && st.thermalCapOpp==7);
            const uint32_t confirmed=i==1?1:i==2?wanted:7;
            const bool running=i!=3;
            const uint64_t sampled=i==4?co::session(1,2,true):0;
            unsigned writes=0;
            const auto status=gpuSubmitVote(st,7,next,confirmed,sampled,0,false,running,i!=4,
                [&](bool thermalOnly,uint32_t level){
                    assert(thermalOnly && level==wanted); ++writes; return true;
                });
            const bool protect=running && confirmed>wanted;
            assert(status==(protect?Result::Applied:Result::Cancelled));
            assert(writes==unsigned(protect) && st.curOpp==(protect?wanted:confirmed));
        }
    }
}

static void testLivePressure() {
    using Result = co::Submission;
    // A hotter table is published while the HFI worker waits. Even when
    // the prediction was a boost, commit only the new, lower safety limit.
    for (bool stop : {false,true}) {
        for (bool ack : {false,true}) {
            GpuDcvsState st{};
            st.init(5,7,2);st.curOpp=7;st.changes=1;
            unsigned writes=0;
            auto result=gpuSubmitVote(st,5,7,5,0,0,false,true,stop,
                [&](bool safe,uint32_t level){assert(safe && level==1);++writes;return ack;},1);
            assert(writes==1 && result==(ack?Result::Applied:Result::ThermalFailed));
            assert(st.curOpp==(ack?1u:5u) && st.changes==unsigned(ack));
        }
    }
}

static void testGpuBandwidthFailure() {
    using Result = co::Submission;
    constexpr uint32_t mhz[] = {0,195,301,403,510,589,795,900};
    for (auto epoch : {uint64_t{0},co::session(1,2,true)}) for (bool secondAck : {false,true}) {
        GpuDcvsState st{};
        st.init(2,7,5);
        co::GpuWindow window{};
        for (unsigned tick=1;tick<=2;++tick) {
            const auto demand=window.sample(epoch,301,800000,16000000);
            const auto next=gpuDcvsStep(mhz,st,800000,16000000,false,false,500,true,
                                        0,16*tick,85,1050,1000,nullptr,7,0,demand);
            // Two consecutive 5% windows qualify. A refused AB adjustment
            // on the first one must not defer the second window's drop.
            assert(next==(tick==1?2u:1u));
            const auto status=gpuSubmitVote(st,2,next,2,epoch,epoch,true,true,false,
                [&](bool thermal,uint32_t level) {
                    assert(!thermal && level==next);
                    return tick==2 && secondAck;
                },7);
            if (tick==1) {
                assert(status==Result::Failed && !gpuNeedsRecovery(status,2,next));
                assert(st.curOpp==2 && st.downStreak==1 && !st.changes);
            } else {
                assert(status==(secondAck?Result::Applied:Result::Failed));
                assert(gpuNeedsRecovery(status,2,next)==!secondAck);
                assert(st.curOpp==(secondAck?1u:2u) && st.changes==unsigned(secondAck));
            }
        }
        st.init(2,7,5);
        st.holdTicks=1;
        st.downStreak=3;
        const auto refuse=[](bool,uint32_t){return false;};
        for (int i=0;i<5;++i) {
            assert(gpuSubmitVote(st,2,2,2,epoch,epoch,true,true,false,refuse,7)==Result::Failed);
            assert(st.holdTicks==1 && st.downStreak==3);
        }
        assert(gpuSubmitVote(st,2,2,2,epoch,epoch,true,true,false,refuse,1)==Result::ThermalFailed);
        assert(!st.holdTicks && !st.downStreak);
    }
}

static void testGpuRecovery() {
    using Result = co::Submission;
    constexpr uint32_t mhz[] = {0,195,301,403,510,589,795,900};
    const auto epoch = co::session(1,2,true);
    // 76% at 301 MHz requests OPP3 only with the 75% estimator. Pressure
    // can change while queued, before an ordinary or bandwidth-only send.
    co::GpuWindow window{};
    const auto demand=window.sample(epoch,301,12160000,16000000);
    GpuDcvsState initial{};
    initial.init(2,7,5);
    assert(gpuDcvsStep(mhz,initial,12160000,16000000,false,false,500,true,0,16,85)==2);
    for (int mode=0;mode<4;++mode) for (bool ack : {false,true}) {
        GpuDcvsState st{};
        st.init(2,7,5);
        const bool sampledHot=mode==2, lateHot=mode==3;
        const auto next=gpuDcvsStep(mhz,st,12160000,16000000,false,false,500,true,
            sampledHot?3:0,16,85,1050,1000,sampledHot?kBlindGpuMhz:nullptr,7,0,mode==1?0:demand);
        assert(next==(mode==1?2u:sampledHot?1u:3u));
        unsigned writes=0;
        const auto status=gpuSubmitVote(st,2,next,2,epoch,epoch,true,true,false,
            [&](bool safe,uint32_t level){
                assert(safe==(!sampledHot&&!lateHot) && level==(lateHot?3u:1u));
                ++writes;return false;
            },lateHot?7:1);
        assert(status==(lateHot?Result::Failed:Result::ThermalFailed));
        assert(gpuNeedsRecovery(status,2,next) && writes==1 && st.curOpp==2 && !st.changes);
        // An unacknowledged safety drop remains a safety drop even if the
        // live cap relaxes before the retry. Never replay the fixed OPP5.
        const auto recovery=gpuRecoverVote(st,&status,2,5,lateHot?1:7,true,false,
            [&](uint32_t level){assert(level==1);++writes;return ack;});
        assert(writes==2 && recovery.ok==ack && recovery.keepAuto==ack);
        assert(st.curOpp==(ack?1u:2u) && st.changes==unsigned(ack) && !st.holdTicks && !st.downStreak);
    }
    assert(!gpuNeedsRecovery(Result::Failed,2,2) && !gpuNeedsRecovery(Result::Cancelled,2,3));
    for (int i=0;i<7;i++) {
        GpuDcvsState st{};
        st.init(2,7,5);
        unsigned requested=0;
        const auto status=i==3||i==4?Result::ThermalFailed:Result::Failed;
        const auto result=gpuRecoverVote(st,i>=5?nullptr:&status,i==4?1:2,5,i==5?3:7,i!=1,i>=2&&i!=5,
            [&](uint32_t level){assert(!requested);requested=level;return true;});
        // Ordinary fault, stopped, shutdown, thermal shutdown, already safe,
        // clean capped stop, and clean stop after the terminal gate.
        constexpr uint32_t expected[]={2,0,0,1,0,3,0};
        assert(requested==expected[i] && result.ok==(requested!=0) && result.keepAuto==(i==3));
    }
}

static void testGpuWakeSync() {
    using Result = co::Submission;
    const auto epoch=co::session(1,2,true);
    for (uint64_t sampled : {uint64_t{0},epoch}) {
        GpuDcvsState st{};
        st.init(2,7,5);
        st.idleMs=180;
        st.downStreak=3;
        // Wake has restored the bus but retained the same clock. An old
        // MINBW decision must not undo that restore, even in stock mode.
        unsigned sends=0;
        const auto result=gpuSubmitVote(st,2,2,2,sampled,sampled,true,true,false,
            [&](bool,uint32_t){++sends;return true;},7,true);
        assert(result==Result::Cancelled && !sends);
        // A real thermal ceiling takes precedence over invalidation.
        const auto safe=gpuSubmitVote(st,2,2,2,sampled,sampled,true,true,false,
            [&](bool thermal,uint32_t level){assert(thermal && level==1);++sends;return true;},1,true);
        assert(safe==Result::Applied && sends==1 && st.curOpp==1);
        gpuSyncWake(st,3);
        assert(st.curOpp==3 && !st.idleMs && !st.downStreak && !st.holdTicks);
        gpuSyncWake(st,8);
        assert(st.curOpp==3);
    }
    assert(gpuCanDropBandwidth(0,0,0));
    assert(!gpuCanDropBandwidth(UINT32_MAX,0,0)); // another job, already retired
    assert(!gpuCanDropBandwidth(2,2,1)); // in flight
}

static void testGpuAdmission() {
    // Exercise both IFPC modes. Either OOB or the HFI bandwidth restore
    // can fail, or a battery shutdown can arrive while either is blocked.
    for (bool fast : {false,true}) for (bool held : {false,true})
    for (bool minBw : {false,true}) for (unsigned fault=0;fault<6;++fault) {
        bool stopped=fault==1;
        unsigned oob=0, requests=0;
        const auto ready=co::gpuReadyForWork(fast,[&]{return stopped;},
            [&]{
                assert(!fast && !stopped);
                if (held) return true;
                ++oob;
                if (fault==2) stopped=true;
                return fault!=3;
            },[&]{
                assert(!stopped);
                if (!minBw) return true;
                ++requests;
                if (fault==4) stopped=true;
                return fault!=5;
            });
        const bool waking=!fast && !held && fault!=1;
        const bool awake=fault!=1 && !(waking && (fault==2 || fault==3));
        assert(oob==unsigned(waking) && requests==unsigned(awake && minBw));
        assert(ready==(awake && !(minBw && fault>=4)));
    }
}

static void testTerminalGate() {
    co::CpuGate cpu{};
    const auto measured = co::session(1,2,true);
    std::thread battery([&]{cpu.halt();});
    while(!cpu.stopped()) std::this_thread::yield();
    battery.join();
    assert(!cpu.accept(cpu.read(),true,false));
    const co::DdrGuard gate{1,1,true,false,true,true,cpu.stopped()};
    for (auto sampled : {measured,uint64_t{0}}) {
        // Pre-existing request or new tick in the terminal delay.
        co::DdrSample sample{sampled,false};
        auto vote = co::ddrCommit(gate,sample,sampled,16500000,4800000,false,false);
        assert(!vote.apply);
        vote = co::ddrCommit(gate,sample,sampled,16500000,4800000,true,false);
        assert(vote.apply && vote.kbps==9600000u);
        GpuDcvsState st{};
        st.init(3,7,2); st.curOpp=7; st.changes=1;
        auto status = gpuSubmitVote(st,3,7,3,sampled,sampled,true,true,cpu.stopped(),
                                    [](bool,uint32_t){return true;});
        assert(status==co::Submission::Cancelled && st.curOpp==3 && !st.changes);
        st.curOpp=st.thermalCapOpp=1;
        status=gpuSubmitVote(st,3,1,3,sampled,0,false,true,cpu.stopped(),
                             [](bool thermalOnly,uint32_t){return thermalOnly;});
        assert(status==co::Submission::Applied && st.curOpp==1);
    }
    GpuDcvsState manual{};
    manual.init(1,7,2);
    assert(gpuSubmitVote(manual,0,6,1,0,0,false,false,true,[](bool,uint32_t){return true;})
           == co::Submission::Cancelled);
}

static void testStage7Transitions() {
    unsigned walls=0, devices=0;
    for (bool ready : {false,true}) {
        const bool started=co::startStage7([&]{++walls;},[&]{assert(walls);return ready;},[&]{++devices;});
        assert(started==ready && walls==(ready?2u:1u) && devices==(ready?1u:0u));
    }
    // A worker may have sampled a load before a stop, a short diagnostic
    // sleep or even a complete stop/restart. Let it reach the lock last.
    for (uint32_t safe : {384u,1651u}) {
        std::mutex writes;
        co::CpuGate gate{};
        uint32_t clock=3800;
        std::atomic<bool> sampled{false};
        writes.lock();
        std::thread late([&]{
            const auto ticket=gate.read();
            sampled.store(true);
            std::lock_guard<std::mutex> guard(writes);
            if (gate.accept(ticket,true,false)) clock=3000;
        });
        while(!sampled.load()) std::this_thread::yield();
        gate.retire();
        clock=safe;
        writes.unlock();
        late.join();
        assert(clock==safe);
        assert(!gate.accept(gate.read(),false,false));
        assert(!gate.accept(gate.read(),true,true));
        assert(gate.accept(gate.read(),true,false));
        // A battery-triggered terminal shutdown need not originate on the
        // frequency worker. A fresh sample must not raise the clocks again.
        gate.halt();
        assert(!gate.accept(gate.read(),true,false));
        gate.retire();
        assert(gate.stopped() && !gate.accept(gate.read(),true,false));
    }
}

static void testDdrReleaseFence() {
    // A failed manual boost can leave an unconfirmed pair while auto is
    // already off. Pin the next read to the interval between the last
    // inflight check and the actual repair. Do not rely on thread timing.
    assert(co::ufsMayBypass(false,false,0,0,0));
    assert(co::ufsMayBypass(true,false,9600000,4,4));
    assert(!co::ufsMayBypass(true,false,9600000,co::kAcvUnknown,4));
    assert(!co::ufsMayBypass(true,false,4800000,0,0));
    assert(!co::ufsMayBypass(true,true,16500000,4,4));
    // Sleep inhibits independent boosts but never cancels the fence.
    assert(co::ufsMayBypass(true,false,0,0,0,false));
    assert(!co::ufsMayBypass(false,true,0,0,0,false));
    assert(!co::ufsMayBypass(true,true,16500000,4,4,false));
    std::mutex vote;
    std::atomic<bool> releasing{false}, enter{false}, waiting{false}, sent{false};
    std::atomic<unsigned> inflight{0};
    const auto unknown=co::votePair(4800000,16500000,16500000,[](bool sh,uint32_t){return sh?0:-60;});
    assert(unknown.error && !unknown.confirmed);
    std::thread read([&]{
        while (!enter.load()) std::this_thread::yield();
        ++inflight;
        if (!co::ufsMayBypass(false,releasing.load(),unknown.confirmed,0,0)) {
            waiting=true;
            std::lock_guard<std::mutex> hold(vote);
            assert(!releasing.load());
        }
        sent=true;
        --inflight;
    });
    {
        std::lock_guard<std::mutex> hold(vote);
        releasing=true;
        const int result=co::releaseAuto(unknown.confirmed,true,false,inflight.load()!=0,[&]{
            enter=true;
            while (!waiting.load() && !sent.load()) std::this_thread::yield();
            assert(waiting.load() && !sent.load());
            return 0;
        },[]{return 0;},false);
        assert(result==0);
        releasing=false;
    }
    read.join();
    assert(sent.load() && !inflight.load());
}

static void testLateAcv() {
    const auto session=co::session(1,4,true);
    for (unsigned i=0;i<8;++i) {
        const bool multi=i!=3;
        const bool storage=i==2 || i==3;
        const auto sample=co::DdrSample::fromCpu(multi?session:0,multi?session:0);
        co::DdrGuard guard{1,1,true,false,multi,multi,false};
        uint64_t live=multi?session:0;
        const auto vote=co::ddrCommit(guard,sample,live,16500000,4800000,storage,false);
        assert(vote.apply && vote.kbps==16500000);
        const auto pair=co::votePair(4800000,vote.kbps,vote.kbps,[&](bool sh,uint32_t){
            if (!sh) {
                if (i>=1 && i<=3) guard.halted=true;
                if (i==4) live=0;
                if (i==5) guard.current=3;
                if (i==6) guard.sleeping=true;
                if (i==7) guard.multiTier=false;
            }
            return 0;
        });
        assert(pair.confirmed==16500000 && !pair.error);
        unsigned writes=0;
        if (co::ddrAcvAllowed(guard,sample,live,4,false,storage)) ++writes;
        assert(writes==unsigned(i==0 || i==3));
        assert(!co::ddrAcvAllowed(guard,sample,live,0,true,true));
        assert(co::ddrAcvAllowed(guard,sample,live,0,false,false)==(i!=6));
    }
}

static void testAcvAndDdrRestart() {
    // Firmware accepted the command but lost its acknowledgement. Neither
    // direction of a timed-out write can prove the old mask is still active.
    for (uint32_t requested : {0u,4u}) {
        const uint32_t acv=co::acvReceipt(requested,-60);
        assert(acv && !co::acvCovers(acv,4u) && !co::acvCovers(acv,0u));
        unsigned clears=0;
        assert(!co::releaseAuto(4800000,false,acv!=0,false,[]{assert(false);return -1;},
                               [&]{++clears;return 0;}));
        assert(clears==1 && co::acvReceipt(0,0)==0);
    }
    assert(co::acvCovers(co::acvReceipt(4,0),4));
    assert(!co::acvCovers(co::acvReceipt(4,0),8));
    assert(co::acvCovers(co::acvReceipt(0,0),0));
    // Both sides run with coordination off. There is no tick between
    // disabling DDR as the last client and launching a new owner.
    DdrAutoState st{};
    DdrLoop loop{};
    DdrMultiTierConfig cfg{};
    auto tick=[&](uint32_t generation){
        assert(loop.begin(generation,generation,0,st));
        ddrMultiTierSyncState(cfg,st,4800000);
        return ddrAutoStepMultiTier(cfg,st,800,950,3600,0);
    };
    for(int i=0;i<4;++i) assert(!tick(2));
    assert(st.upStreak==4);
    loop.recovery.request(true,0,false,true);
    // This sample was already measured when DDR was stopped and re-enabled.
    // It must not count as the first heavy sample under the new generation.
    assert(!loop.begin(2,6,0,st));
    for(int i=0;i<4;++i) assert(!tick(6));
    assert(!loop.recovery.left && st.upStreak==4);
    assert(tick(6)==12800000u);
}

static void testLateCpuAndRepeatedOff() {
    co::Control ctrl{};
    ctrl.set(true);
    const auto old=co::session(ctrl.read(),7,true);
    assert(co::sameSession(old,old)==old);
    assert(!co::sameSession(old,co::session(ctrl.read(),8,true)));
    // The worker waited for SCMI. A complete off/on while waiting must
    // invalidate the old decision even with unchanged CPU enable flags.
    ctrl.set(false);
    assert(!co::sameSession(old,co::session(ctrl.read(),7,true)));
    ctrl.set(true);
    assert(!co::sameSession(old,co::session(ctrl.read(),7,true)));
    assert(!co::sameSession(0,co::session(ctrl.read(),7,true)));

    // The manual vote commands work while auto is already off.
    unsigned lows=0,clears=0;
    auto low=[&]{++lows;return 0;};
    auto clear=[&]{++clears;return 0;};
    assert(!co::releaseAuto(0,false,false,true,low,clear,false));
    assert(co::releaseAuto(16500000,false,true,true,low,clear,false)==-16);
    assert(!lows && !clears);
    assert(!co::releaseAuto(16500000,false,true,false,low,clear,false));
    assert(lows==1 && clears==1);
    assert(!co::releaseAuto(0,true,true,false,low,clear,false));
    assert(lows==2 && clears==2);
}

static void testWorkerOverrides() {
    constexpr ScmiPerfLevel levels[]={{0,384000},{1,1651200},{2,3033600}};
    for (uint32_t d=0;d<2;++d) {
        CpuGovConfig cfg{};
        cpuGovInitControls(cfg,0);
        assert(coordCpuAllowed(1,0,cfg));
        cfg.headroomPct=160;
        cfg.nonTouchSmooth=true;
        for(int restart=0;restart<3;++restart){
            cpuGovBindDomain(cfg,levels,3,d,1,750);
            assert(cfg.topSustainedIdx==1 && cfg.maxBoostIdx==2);
            assert(cfg.allowBoost==(d==1) && cfg.boostMaxTempDeciC==750);
            assert(cfg.headroomPct==160 && cfg.nonTouchSmooth && !coordCpuAllowed(1,0,cfg));
        }
        cfg.headroomPct=145;
        assert(!coordCpuAllowed(1,0,cfg));
        cfg.nonTouchSmooth=false;
        assert(coordCpuAllowed(1,0,cfg));
        cpuGovInitControls(cfg,115);
        assert(cfg.headroomPct==115 && !coordCpuAllowed(1,115,cfg));
    }
}

static void testDdrSampleLifetime() {
    using Path = co::DdrPolicy;
    const auto bright = co::session(1,2,true);
    const auto next = co::session(1,4,true);
    const co::DdrGuard guard{1,1,true,false,true,true};
    // Screen changes before the CPU check, before policy choice, or at the
    // vote lock. Once expired, a request cannot fall back to stock or revive.
    for (uint64_t edge : {uint64_t{0}, next}) {
        for (unsigned stage=0; stage<3; ++stage) {
            auto sample = co::DdrSample::fromCpu(bright,stage==0 ? edge : bright);
            const auto path = sample.select(true,stage==1 ? edge : bright);
            assert(path == (stage==2 ? Path::Coordinated : Path::Expired));
            const auto live = stage==2 ? edge : bright;
            auto vote = co::ddrCommit(guard,sample,live,16500000,9600000,true,false);
            assert(!vote.apply);
            vote = co::ddrCommit(guard,sample,live,16500000,4800000,true,false);
            assert(vote.apply && vote.kbps==9600000);
            assert(!co::ddrCommit(guard,sample,live,16500000,4800000,false,false).apply);
            vote = co::ddrCommit(guard,sample,live,4800000,0,false,true);
            assert(vote.apply && vote.kbps==4800000);
        }
    }
    auto stock = co::DdrSample::fromCpu(0,0);
    assert(stock.select(false,0)==Path::Stock);
    assert(stock.select(true,0)==Path::Stock);
    assert(stock.select(true,bright)==Path::Expired); // a dark sample cannot enter a new session
    auto mt = co::DdrSample::fromCpu(bright,bright);
    assert(mt.select(false,bright)==Path::Expired);
    assert(mt.select(true,bright)==Path::Expired);
}

static void testCommitTimeGuards() {
    // A blocked mailbox must not own the FastChannel write lock. A late
    // GET reply must not turn a terminal 384 MHz clamp into a stale value.
    std::mutex slow,fast;
    co::ClockLocks<std::mutex> locks{&slow,&fast};
    assert(locks.ready());
    co::ClockLocks<std::mutex> aliased{&slow,&slow};
    assert(!aliased.ready());
    co::ClockReading reading{};
    co::CpuGate cpu{};
    reading.write(13,3000000);
    const auto before=reading.ticket();
    locks.mailbox->lock();
    std::thread emergency([&]{
        assert(locks.fast->try_lock());
        cpu.halt();
        reading.write(0,384000);
        locks.fast->unlock();
    });
    emergency.join();
    locks.mailbox->unlock();
    assert(!reading.refresh(before,13,3000000) && !cpu.accept(cpu.read(),true,false));
    assert(reading.khz()==384000 && reading.level()==0);
    assert(reading.refresh(reading.ticket(),0,384000));

    const auto sampled=co::session(1,7,true);
    const auto relit=co::session(1,9,true);
    const co::DdrGuard live{1,1,true,false,true,true};
    for (const auto now : {uint64_t{0},relit,co::session(3,7,true)}) {
        auto gate = live;
        if (now) gate.current = static_cast<uint32_t>(now);
        // A queued bright-screen request loses authority while waiting.
        auto vote=co::ddrCommit(gate,co::DdrSample{sampled,false},now,16500000,4800000,false,false);
        assert(!vote.apply);
        vote=co::ddrCommit(gate,co::DdrSample{sampled,false},now,16500000,4800000,true,false);
        assert(vote.apply && vote.kbps==9600000u);
        vote=co::ddrCommit(gate,co::DdrSample{sampled,false},now,16500000,12800000,true,false);
        assert(!vote.apply);
        vote=co::ddrCommit(gate,co::DdrSample{sampled,false},now,4800000,0,false,true);
        assert(vote.apply && vote.kbps==4800000u);
    }
    assert(co::ddrCommit(live,co::DdrSample{0,false},0,16500000,4800000,false,false).kbps==16500000);
    assert(co::ddrCommit(live,co::DdrSample{sampled,false},sampled,16500000,4800000,false,false).apply);
    for (unsigned v=0; v<16; ++v) {
        const co::DdrGuard gate{1,3,bool(v&1),bool(v&2),true,bool(v&4)};
        const bool allowed = gate.enabled && !gate.sleeping;
        const uint64_t old = v&8 ? sampled : 0;
        // A short UFS boost timed out while the policy changed.
        auto vote=co::ddrCommit(gate,co::DdrSample{old,false},0,16500000,0,true,true);
        assert(vote.apply == allowed);
        if (allowed) assert(vote.kbps == (gate.multiTier ? 9600000u : 16500000u));
        vote=co::ddrCommit(gate,co::DdrSample{old,false},0,4800000,0,false,true);
        assert(vote.apply == allowed && (!allowed || vote.kbps == 4800000));
        assert(!co::ddrCommit(gate,co::DdrSample{old,false},0,16500000,4800000,false,false).apply);
        assert(!co::ddrCommit(gate,co::DdrSample{old,false},0,0,0,false,true).apply); // preserve idle backoff
    }
    // Even a current low sample cannot cancel a late UFS floor.
    auto floor=co::ddrCommit(live,co::DdrSample{sampled,false},sampled,4800000,0,true,true);
    assert(floor.apply && floor.kbps == 9600000);
    auto switched=live;
    switched.multiTier=false;
    assert(!co::ddrCommit(switched,co::DdrSample{0,false},0,12800000,4800000,false,false).apply);

    // A stale request is not an HFI failure and must not disable DCVS.
    for(unsigned i=0;i<4;++i){
        GpuDcvsState gpu{};
        gpu.init(3,7,2);
        gpu.curOpp=5;gpu.changes=13;gpu.holdTicks=1;
        const uint32_t ack=i==3?4:3;
        const auto now=i==0?0:i==1?relit:sampled;
        bool dcvs=true;
        unsigned sends=0;
        auto status=gpuSubmitVote(gpu,3,5,ack,sampled,now,i!=2,true,false,[&](bool,uint32_t){++sends;return true;});
        if(status==co::Submission::Failed)dcvs=false;
        assert(dcvs && !sends && status==co::Submission::Cancelled);
        assert(gpu.curOpp==ack && gpu.changes==12 && !gpu.holdTicks && !gpu.downStreak);
    }
    // A policy edge while HFI is busy must not cancel a thermal clamp.
    constexpr uint32_t mhz[] = {0,195,301,403,510,589,795,900};
    for (uint32_t ack : {7u, 4u, 1u}) {
        GpuDcvsState hot{};
        hot.init(7,7,2);
        const auto next = gpuDcvsStep(mhz,hot,16000000,16000000,true,true,1150,true,0,
                                      100,50,1050,1000,nullptr,7,0,900);
        assert(next == 1 && hot.thermalCapOpp == 1);
        unsigned sends = 0;
        const auto status = gpuSubmitVote(hot,7,next,ack,sampled,0,false,true,false,
                                          [&](bool thermalOnly,uint32_t){assert(thermalOnly); ++sends; return true;});
        assert(status == (ack > 1 ? co::Submission::Applied : co::Submission::Cancelled));
        assert(sends == unsigned(ack > 1) && hot.curOpp == 1);
    }
    GpuDcvsState gpu{};
    gpu.init(3,7,2);
    assert(gpuSubmitVote(gpu,3,3,3,sampled,sampled,true,true,false,[](bool,uint32_t){return false;})==co::Submission::Failed);
    assert(gpuSubmitVote(gpu,3,3,3,0,0,false,false,false,[](bool safe,uint32_t){return !safe;})==co::Submission::Applied);
    gpu.thermalCapOpp = gpu.curOpp = 2;
    assert(gpuSubmitVote(gpu,3,2,3,sampled,0,false,false,false,[](bool,uint32_t){return true;})==co::Submission::Cancelled);
    assert(gpu.curOpp == 3); // the stopped worker never writes to HFI
    gpu.curOpp = 2;
    assert(gpuSubmitVote(gpu,3,2,1,sampled,0,false,true,false,[](bool,uint32_t){return true;})==co::Submission::Cancelled);
    assert(gpu.curOpp == 1); // a thermal clamp never raises an already lower clock
    assert(gpuSubmitVote(gpu,3,2,3,sampled,0,false,true,false,[](bool safe,uint32_t){return !safe;})==co::Submission::ThermalFailed);
}

static void testGpu() {
    // A830Governor.h BusyTarget/BusyFull/Windows, normalized to MHz. Equal work at two clocks.
    co::GpuWindow w{};
    constexpr uint64_t span = 16000000;
    assert(w.sample(1,400,12000000,span) == 400);
    assert(w.sample(1,800,6000000,span) == 400);
    assert(w.sample(1,400,14400000,span) == 800);
    for (int i=0; i<5; ++i) assert(w.sample(1,400,3000000,span) == 800);
    assert(w.sample(1,400,3000000,span) == 100);
    assert(w.sample(1,400,span+1,span) == 800);
    assert(w.sample(3,400,3000000,span) == 100);  // off/on while the GPU was parked
    assert(w.sample(3,400,span,span) == 800);
    assert(w.sample(3,400,0,0) == 0);
    assert(w.sample(3,400,3000000,span) == 100);
    assert(w.sample(3,400,span,span) == 800);
    assert(w.sample(0,400,span,span) == 0);     // disabled or dark
    assert(w.sample(3,400,3000000,span) == 100);
    assert(w.sample(3,400,span,1000000000) == 0); // stale
    assert(w.sample(3,400,0,span) == 0);
    assert(w.sample(3,400,span,span) == 800);
    (void)w.sample(3,400,0,40000000);
    (void)w.sample(3,400,0,40000000);
    assert(w.sample(3,400,3000000,span) == 100); // no stale boost after Mini's 80 ms idle limit
    constexpr uint32_t mhz[] = {0,195,301,403,510,589,795};
    GpuDcvsState s{};
    s.init(2,6,5);
    assert(gpuDcvsStep(mhz,s,8000000,span,true,false,500,false,0,16,85,1050,1000,nullptr,3,0,795) == 3);
    s.thermalCapOpp = 2;
    assert(gpuDcvsStep(mhz,s,8000000,span,true,true,500,false,0,32,50,1050,1000,nullptr,6,0,795) == 2);
    s.thermalCapOpp = 6;
    assert(gpuDcvsStep(mhz,s,8000000,span,true,true,500,false,3,48,50,1050,1000,nullptr,6,0,795) <= 3);
    s.init(3,6,5);
    for (int i=0; i<5; ++i)
        gpuDcvsStep(mhz,s,0,span,false,false,500,false,0,64+16*i,85,1050,1000,nullptr,6,0,795);
    assert(s.curOpp == 1); // old demand must never override idle
}

static void testDelayedDdrRepair() {
    const DdrMultiTierConfig cfg{};
    const uint64_t cooldown = cfg.downStreakTicks * 12u;
    for (uint32_t level : {1u,2u,3u}) {
        const uint32_t kbps = cfg.tierKbps[level];
        co::MemoryWindow first{};
        for (unsigned t=0; t<72; t+=12)
            assert(first.sample(1,t,level,0,0,0,0) == level);
        assert(!first.sample(1,72,level,0,0,0,0));
        const auto vote = co::votePair(kbps,4800000,4800000,[](bool sh,uint32_t rate){
            return sh && rate==4800000u ? -60 : 0;
        });
        assert(vote.error && !vote.repairError && vote.confirmed == kbps);
        // Every possible short stall, including both sides of the 128 ms
        // expiry boundary. The workload history and vote timer are independent.
        for (unsigned gap=1; gap<=600; ++gap) {
            auto idle = first;
            // Idle observation restarts after expiry. Neither a late sample
            // nor several stale spans give permission to retry early.
            const uint64_t resume = 72 + gap;
            const uint64_t earliest = resume+64 > 72+cooldown ? resume+64 : 72+cooldown;
            for (uint64_t t=resume; t<earliest; t+=12)
                assert(idle.sample(1,t,level,0,0,0,0) == level);
            assert(!idle.sample(1,earliest,level,0,0,0,0));
            auto hot = first, storage = first;
            assert(hot.sample(1,resume,level,0,0,3,0) == level);
            assert(hot.sample(1,resume+8,level,0,0,3,0) == 3);
            assert(storage.sample(1,resume,0,0,0,0,1) == 1);
            auto manual = first;
            assert(manual.sample(1,resume,level,0,0,0,3) == 3);
        }
        auto stalled = first;
        for (uint64_t t : {216u,288u,420u,551u})
            assert(stalled.sample(1,t,level,0,0,0,0) == level);
        // At 551 ms the demand history has expired again, so the 64 ms
        // quiet window starts over even though the retry timer ends at 552.
        assert(stalled.sample(1,552,level,0,0,0,0) == level);
        assert(!stalled.sample(1,615,level,0,0,0,0));
        auto changed = first, restarted = first;
        const unsigned other = level == 1 ? 2u : 1u;
        assert(changed.sample(1,216,other,0,0,0,0) == other);
        assert(!changed.sample(1,280,other,0,0,0,0));
        assert(restarted.sample(3,216,level,0,0,0,0) == level);
        assert(!restarted.sample(3,280,level,0,0,0,0));
    }
    co::MemoryWindow busy{};
    assert(!busy.sample(1,0,0,2,0,0,0));
    assert(!busy.sample(1,129,0,2,0,0,0)); // expired rise
    assert(busy.sample(1,137,0,2,0,0,0) == 2);
}

static void testRestoredDownshift() {
    // Mini's stock multi-tier cooldown is 40 ticks at 12 ms. Each rejected
    // idle pair below the storage floor also sends a full repair pair.
    const DdrMultiTierConfig cfg{};
    const uint64_t tick = 12, cooldown = cfg.downStreakTicks * tick;
    for (unsigned tier : {1u,2u,3u}) for (bool rejectSh : {false,true}) {
        DdrLoop loop{};
        DdrAutoState state{};
        const uint32_t old = cfg.tierKbps[tier];
        uint32_t actual = old, attempts = 0, writes = 0;
        Opd2515GpuTelemetry gpu{};
        auto request = [&](uint64_t ms, uint32_t sum, bool ufs) {
            assert(loop.begin(1,1,1,state));
            const uint32_t target = ddrCoordinated(cfg,loop.window,1,ms,actual,
                800,384,0,0,sum,gpu,false,ufs,false,false);
            return loop.recovery.request(false,target,ufs,true);
        };
        uint64_t last = 0;
        for (uint64_t ms = 0; ms <= 2400; ms += tick) {
            const uint32_t target = request(ms,0,false);
            if (!target) continue;
            assert(target == 4800000 && actual == old);
            auto vote = co::votePair(actual,target,target,[&](bool sh,uint32_t rate) {
                ++writes;
                return sh == rejectSh && rate == 4800000 ? -60 : 0;
            });
            assert(vote.error && !vote.repairError && vote.confirmed == old);
            actual = vote.confirmed;
            ddrSyncAuto(state,true,actual,false,false);
            assert(attempts ? ms - last >= cooldown : ms == 72);
            last = ms;
            ++attempts;
        }
        assert(attempts == 5 && writes == 20);
        // Retry after a transient failure and allow a successful downshift.
        auto recovered = loop;
        assert(!request(2412,0,false));
        for (uint64_t ms = 2424; ms < last + cooldown; ms += tick)
            assert(!request(ms,0,false));
        assert(request(last+cooldown,0,false) == 4800000);
        assert(!co::votePair(old,4800000,4800000,[](bool,uint32_t){return 0;}).error);
        // A busy CPU/GPU load or storage pre-read bypasses the idle cooldown.
        loop = recovered;
        assert(!request(2412,6000,false));
        assert(request(2424,6000,false) == (tier == 3 ? 0u : 16500000u));
        loop = recovered;
        actual = 4800000;
        assert(request(2412,0,true) == 9600000);
        assert(!request(2424,0,false));
        actual = old;
        assert(!request(2436,0,false));
        assert(request(2508,0,false) == 4800000);
    }
}

static void testBandwidth() {
    // A rise belongs to one client. The aggregate is the max, not the sum of peak levels.
    co::MemoryWindow w{};
    assert(w.sample(1,0,0,2,0,0,0) == 0);
    assert(w.sample(1,7,0,2,0,0,0) == 0);
    assert(w.sample(1,8,0,2,0,0,0) == 2);
    assert(w.sample(1,9,0,2,0,0,0) == 2);  // failed vote, actual tier still 0, retry
    assert(w.sample(1,10,2,0,0,0,0) == 2);
    assert(w.sample(1,73,2,0,0,0,0) == 2);
    assert(w.sample(1,74,2,0,0,0,0) == 0);
    assert(w.sample(1,75,2,0,0,0,0) == 2); // already tried, same high tier
    assert(w.sample(1,76,0,0,0,0,1) == 1); // UFS immediate
    assert(w.sample(1,77,1,0,0,0,3) == 3); // explicit high
    assert(w.sample(1,78,3,0,0,0,0) == 3);
    assert(w.sample(1,100,3,0,0,0,1) == 3);
    assert(w.sample(1,142,3,0,0,0,0) == 1); // keep the highest lower request
    assert(w.sample(1,150,1,0,0,0,0) == 1);
    assert(w.sample(1,214,1,0,0,0,0) == 0);
    assert(w.sample(1,220,0,2,0,0,0) == 0);
    assert(w.sample(1,226,0,0,2,0,0) == 0);
    assert(w.sample(1,228,0,0,2,0,0) == 0);
    assert(w.sample(1,234,0,0,2,0,0) == 2);
    assert(w.sample(1,235,2,0,2,3,0) == 2);
    assert(w.sample(1,243,2,0,2,3,0) == 3);
    assert(w.sample(3,250,0,2,2,3,0) == 0);
    assert(w.sample(3,249,0,2,2,3,0) == 0); // nonmonotonic input
    assert(w.sample(3,10000,0,2,2,3,0) == 0);
    assert(w.sample(3,10008,0,2,2,3,0) == 3);
    assert(w.sample(3,10009,3,0,0,0,0) == 3);
    assert(w.sample(3,10073,3,0,0,0,1) == 1); // never cross a fresh storage request
    assert(w.sample(3,10074,1,0,0,0,0) == 1);
    assert(w.sample(3,10138,1,0,0,0,3) == 3);

    // OnePlus bandwidth-votes.cpp moreOnceItLasts: only the demand
    // lasting a whole rise window is retained through a downshift.
    w = {};
    assert(w.sample(1,0,3,0,0,0,0) == 3);
    assert(w.sample(1,32,3,1,0,0,0) == 3);
    assert(w.sample(1,40,3,1,0,0,0) == 3);
    assert(w.sample(1,41,3,2,0,0,0) == 3);
    assert(w.sample(1,42,3,0,0,0,0) == 3);
    assert(w.sample(1,64,3,0,0,0,0) == 1);
    assert(w.sample(1,65,1,0,0,0,0) == 1);
    assert(w.sample(1,129,1,0,0,0,0) == 0);
}

static void testDeviceFloors() {
    assert(!co::session(0,1,true));
    assert(!co::session(1,1,false));
    assert(co::session(1,1,true) != co::session(3,1,true));
    assert(co::session(1,1,true) != co::session(1,2,true));
    assert(clusterDdrTier(0,1651,1000) == 0);
    assert(clusterDdrTier(0,2300,300) == 1);
    assert(clusterDdrTier(1,2300,300) == 2);
    assert(clusterDdrTier(0,2362,300) == 1);
    assert(clusterDdrTier(0,2363,300) == 2);
    assert(!clusterDdrTier(0,3500,0));
    assert(!clusterDdrTier(2,3500,1000));
    DdrMultiTierConfig cfg{};
    Opd2515GpuTelemetry gpu{};
    gpu.up = gpu.gxOn = gpu.dcvsOn = 1;
    gpu.busyPct = 98;
    co::MemoryWindow w{};
    auto request = [&](uint64_t t, uint32_t kbps, uint32_t sum, bool ufs=false, bool high=false) {
        return ddrCoordinated(cfg,w,1,t,kbps,800,384,sum ? 800u : 0u,0,sum,gpu,false,ufs,false,high);
    };
    assert(!request(0,4800000,0));
    assert(!request(12,4800000,0)); // GPU alone never adds a CPU vote
    assert(!request(24,4800000,3400));
    assert(request(36,4800000,3400) == 9600000);
    gpu.gxOn = 0; // stale IFPC busy is not a valid GMU contribution
    assert(!request(48,9600000,3400));
    assert(request(60,9600000,3400) == 12800000);
    assert(request(72,4800000,0,true) == 9600000);
    assert(request(84,4800000,0,false,true) == 16500000);
    assert(!request(96,16500000,0));
    assert(request(168,16500000,0) == 4800000); // first 12 ms poll after the hold
    assert(!request(180,4800000,6000));
    assert(request(192,4800000,6000) == 16500000);
    assert(!request(204,16500000,0));
    assert(request(276,16500000,0,true) == 9600000);
    // An isolated UFS operation only exempts the storage floor from the
    // confirmation interval. A coincident aggregate peak still needs 8 ms.
    w = {};
    assert(request(0,4800000,6000,true) == 9600000);
    assert(!request(7,9600000,6000,true));
    assert(request(8,9600000,6000,true) == 16500000);
    w = {};
    assert(request(0,4800000,6000,true) == 9600000);
    assert(!request(12,9600000,0,true));
    assert(request(24,9600000,0,true,true) == 16500000);
    // With UFS in flight, every requested target stays at or above the established floor.
    for (uint32_t actual : cfg.tierKbps) {
        for (uint32_t i=0; i<130; ++i) {
            const uint32_t target = request(300 + 12u*i,actual,0,true);
            assert(target ? target >= 9600000 : actual >= 9600000);
        }
    }
}

int main() {
    testCpu();
    testCpuHistory();
    testSwitch();
    testWorkerAndSwitches();
    testCpuPrecision();
    testVoteFailure();
    testGovernorStartupAndDdrStop();
    testUnknownVoteRecovery();
    testLivePressure();
    testGpuRecovery();
    testGpuBandwidthFailure();
    testGpuAdmission();
    testGpuWakeSync();
    testPressureDuringShutdown();
    testTerminalGate();
    testRepairDuringLoad();
    testStage7Transitions();
    testAcvAndDdrRestart();
    testDdrReleaseFence();
    testLateAcv();
    testWorkerOverrides();
    testDdrSampleLifetime();
    testCommitTimeGuards();
    testLateCpuAndRepeatedOff();
    testGpu();
    testDelayedDdrRepair();
    testRestoredDownshift();
    testBandwidth();
    testDeviceFloors();
    std::puts("coord_host_test: CPU + GPU + DDR policy passed");
}
