// test_kinetic2.cpp -- Kinetic² native suite. Every kinematic assertion samples
// the rendered trajectory on a 1 ms grid: ceilings and knots are verified as
// sampled reality, never trusted from the planner.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest/doctest.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <vector>

// Constraint: the cost counters (engine_piece.hpp) are compiled in for the
// garbage fuzz's render bound; they only count.
#define KINETIC2_STATS
#include "kinetic2/engine.hpp"

#ifndef KINETIC2_FINGERPRINT
#define KINETIC2_FINGERPRINT 0x407e61e0916f001full   // 2026-10-30 (kin-1h7q): the render fits a piece against the ceilings its corner ramps' room tightens; was 0xb43b8ddce5ab576b (accepted 2026-10-22, kin-f0yr change 3)
#endif

using namespace kinetic2;

namespace {

constexpr uint64_t kMs = 1000;

Knot knotAt(uint64_t t_us, float p, bool has_v = false, float v = 0.0f) {
    Knot k; k.t_us = t_us; k.p = p; k.has_v = has_v; k.v = v;
    return k;
}

// Samples every 1 ms from t0 to t1 inclusive.
std::vector<State> sweep(Engine<>& e, uint64_t t0, uint64_t t1) {
    std::vector<State> out;
    for (uint64_t t = t0; t <= t1; t += kMs) out.push_back(e.stateAt(0, t));
    return out;
}

}  // namespace

TEST_CASE("timeline orders knots and refuses a step backwards") {
    Timeline<4> tl;
    CHECK(tl.push(knotAt(100, 0.1f)));
    CHECK(tl.push(knotAt(200, 0.2f)));
    CHECK_FALSE(tl.push(knotAt(200, 0.3f)));   // not strictly after
    CHECK_FALSE(tl.push(knotAt(150, 0.3f)));
    CHECK(tl.push(knotAt(300, 0.3f)));
    CHECK(tl.push(knotAt(400, 0.4f)));
    CHECK(tl.full());
    CHECK_FALSE(tl.push(knotAt(500, 0.5f)));
    CHECK(tl.firstAfter(250) == 2);
    CHECK(tl.firstAfter(400) == 4);
    tl.popFront();
    CHECK(tl.at(0).t_us == 200);
}

TEST_CASE("a fresh engine holds its seed") {
    Engine<> e(Config{}, 0.3f);
    for (uint64_t t = 0; t < 50 * kMs; t += kMs) {
        const State s = e.stateAt(0, t);
        CHECK(s.p == doctest::Approx(0.3f));
        CHECK(s.v == 0.0f);
    }
    CHECK_FALSE(e.isBusy(10 * kMs));
}

TEST_CASE("knots are hit at their times and the curve is continuous") {
    Config cfg; cfg.limits = {10.0f, 400.0f, 50000.0f};
    Engine<> e(cfg, 0.2f);
    const uint64_t now = 1000 * kMs;
    REQUIRE(e.submit(knotAt(now + 200 * kMs, 0.8f), now));
    REQUIRE(e.submit(knotAt(now + 400 * kMs, 0.3f), now));
    REQUIRE(e.submit(knotAt(now + 600 * kMs, 0.6f, true, 0.0f), now));
    CHECK(e.pending() == 3);
    CHECK(e.isBusy(now));

    const auto s = sweep(e, now, now + 700 * kMs);
    CHECK(s[200].p == doctest::Approx(0.8f).epsilon(1e-4));
    CHECK(s[400].p == doctest::Approx(0.3f).epsilon(1e-4));
    CHECK(s[600].p == doctest::Approx(0.6f).epsilon(1e-4));
    CHECK(s[600].v == doctest::Approx(0.0f).epsilon(1e-3));
    // Past the last knot: a hold at its position (an authored knot keeps the
    // author's acceleration into it, and the brake from there settles within
    // a hundred-thousandth of the window).
    CHECK(s[700].p == doctest::Approx(0.6f).epsilon(1e-4));
    CHECK(s[700].v == 0.0f);
    CHECK_FALSE(e.isBusy(now + 700 * kMs));
    // Continuity: no sample moves farther than its own velocity could carry
    // it in 1 ms plus a small tolerance, and velocity never jumps.
    for (size_t i = 1; i < s.size(); ++i) {
        const float dp = std::fabs(s[i].p - s[i - 1].p);
        const float vmax_local = std::max(std::fabs(s[i].v), std::fabs(s[i - 1].v));
        CHECK(dp <= vmax_local * 1e-3f + 1e-4f);
        CHECK(std::fabs(s[i].v - s[i - 1].v) < 0.5f);
    }
}

TEST_CASE("a knot in the past or behind the newest is refused and counted") {
    Engine<> e(Config{}, 0.5f);
    const uint64_t now = 10 * kMs;
    CHECK_FALSE(e.submit(knotAt(now, 0.6f), now));
    REQUIRE(e.submit(knotAt(now + 100 * kMs, 0.6f), now));
    CHECK_FALSE(e.submit(knotAt(now + 50 * kMs, 0.7f), now));
    CHECK_FALSE(e.submit(knotAt(now + 200 * kMs, NAN), now));
    Anomaly an;
    int refused = 0;
    while (e.popAnomaly(an)) if (an.kind == uint8_t(AnomalyKind::KnotRefused)) ++refused;
    CHECK(refused == 3);
}

TEST_CASE("brake drops the future and stops as fast as the ceilings allow") {
    Config cfg; cfg.limits = {10.0f, 20.0f, 500.0f};
    Engine<> e(cfg, 0.1f);
    const uint64_t now = 0;
    REQUIRE(e.submit(knotAt(500 * kMs, 0.9f), now));
    REQUIRE(e.submit(knotAt(1000 * kMs, 0.1f), now));
    const State mid = e.stateAt(0, 250 * kMs);
    CHECK(mid.v > 0.0f);
    e.brake(250 * kMs);
    CHECK(e.pending() == 0);
    CHECK(e.isBusy(260 * kMs));
    const auto s = sweep(e, 250 * kMs, 1000 * kMs);
    CHECK(std::fabs(s.back().v) <= 1e-5f);
    CHECK(s.back().p > mid.p);        // it stopped ahead of where it was
    CHECK(s.back().p < 0.9f);         // and short of the dropped knot
    // Peaks: the decel ceiling is reached (a real brake, not a glide) and
    // nothing is exceeded. Jerk by finite difference over 1 ms.
    float a_min = 0.0f, j_max = 0.0f;
    for (size_t i = 1; i < s.size(); ++i) { a_min = std::min(a_min, s[i].a); j_max = std::max(j_max, std::fabs(s[i].a - s[i - 1].a) / 1e-3f); }
    CHECK(a_min <= -cfg.limits.amax * 0.99f);
    CHECK(a_min >= -cfg.limits.amax * 1.001f);
    CHECK(j_max <= cfg.limits.jmax * 1.05f);
    // Continuous into the brake: no jump at 250 ms.
    CHECK(s[0].p == doctest::Approx(mid.p));
    CHECK(s[0].v == doctest::Approx(mid.v));
    Anomaly an; bool settled = false;
    while (e.popAnomaly(an)) settled |= an.kind == uint8_t(AnomalyKind::SettleEngaged);
    CHECK(settled);
    // A knot before the brake's end is past; one after it chains from rest.
    CHECK_FALSE(e.submit(knotAt(300 * kMs, 0.5f), 260 * kMs));
    CHECK(e.submit(knotAt(1500 * kMs, 0.5f), 260 * kMs));
}

TEST_CASE("the brake profile stops exactly, from any entry state") {
    const Limits L{5.0f, 40.0f, 800.0f};
    const State entries[] = {{0.5f, 2.0f, 0.0f}, {0.5f, -3.0f, 10.0f}, {0.5f, 1.0f, -40.0f}, {0.5f, 0.1f, -30.0f}, {0.5f, 0.0f, 20.0f}, {0.5f, 4.0f, 35.0f}};
    for (const State& s0 : entries) {
        const Profile pr = Profile::brake(s0, 0, L);
        const State end = pr.atSeconds(pr.duration());
        CHECK(end.v == doctest::Approx(0.0f).epsilon(1e-3).scale(1.0));
        CHECK(end.a == doctest::Approx(0.0f).epsilon(1e-3).scale(1.0));
        CHECK(pr.worstRatio(L, -10.0f, 10.0f) <= 1.001f);
        for (int i = 0; i < pr.n; ++i) CHECK(pr.dt[i] >= 0.0f);
    }
}

TEST_CASE("a brake under a lower amax than the deceleration in flight never reverses (Nucleus val-9z5)") {
    // The arbiter rig on a 268 mm rail: a jog at 200 mm/s decelerating at
    // 200 mm/s^2 is paused, and the pause brake is planned under the input
    // amax of 20 mm/s^2 and the input jerk of 5e6 mm/s^3.
    const float rail = 268.0f;
    const Limits L{1000.0f / rail, 20.0f / rail, 5.0e6f / rail};
    const State s0{0.5f, 0.75f, -0.75f};
    const Profile pr = Profile::brake(s0, 0, L);
    // The deceleration past amax is held to it where the brake starts (kin-554).
    CHECK(pr.s0.a == -L.amax);
    for (int i = 0; i < pr.n; ++i) CHECK(pr.dt[i] >= 0.0f);
    float min_v = s0.v;
    for (float t = 0.0f; t <= pr.duration(); t += 1e-4f) min_v = std::fmin(min_v, pr.atSeconds(t).v);
    CHECK(min_v >= -1e-6f);
    // The end by the phases in closed form: a ten second brake read through
    // atSeconds() resolves its 4 us ramp-out only to float time at 10 s.
    State end = pr.s0;
    for (int i = 0; i < pr.n; ++i) end = Profile::step(end, pr.jerk[i], pr.dt[i]);
    CHECK(end.v == doctest::Approx(0.0f).epsilon(1e-3).scale(1.0));
    CHECK(end.a == doctest::Approx(0.0f).epsilon(1e-3).scale(1.0));
    // Ahead of the entry by no more than the stop from v under the ceilings
    // plus the travel while the deceleration ramps down to amax.
    const float v = s0.v, A = L.amax, J = L.jmax;
    const float ramp_in = v * (-s0.a - A) / J;
    CHECK(end.p > s0.p);
    CHECK(end.p - s0.p <= v * v / (2.0f * A) + v * A / (2.0f * J) + ramp_in + 1e-5f);
    // After the ramp the deceleration never exceeds amax.
    float peak_a = 0.0f;
    for (float t = (-s0.a - A) / J; t <= pr.duration(); t += 1e-4f) peak_a = std::fmax(peak_a, std::fabs(pr.atSeconds(t).a));
    CHECK(peak_a <= A * 1.001f);
}

TEST_CASE("a knot submitted while the starvation brake ends inside the reaction horizon: the brake renders to its end (kin-icew)") {
    // Dropped there, the samples before the brake's end read its end state:
    // a step in v and a, up to 4.3 jmax on the 1 ms grid.
    Config cfg; cfg.limits = {3.0f, 30.0f, 500.0f};
    const Knot k = knotAt(200 * kMs, 0.7f);
    uint64_t end = 0;
    {
        Engine<> probe(cfg, 0.5f);
        probe.expect(1000 * kMs);
        REQUIRE(probe.submit(k, 0));
        for (uint64_t t = 200 * kMs; t < 2000 * kMs && !end; t += 100) { const State s = probe.stateAt(0, t); if (s.v == 0.0f && s.a == 0.0f) end = t; }
    }
    REQUIRE(end > 200 * kMs);
    for (const uint64_t before : {1 * kMs, 2 * kMs, 3 * kMs}) {
        Engine<> e(cfg, 0.5f);
        e.expect(1000 * kMs);
        REQUIRE(e.submit(k, 0));
        const uint64_t at = (end - before) / kMs * kMs;
        auto s = sweep(e, 0, at);
        REQUIRE(e.submit(knotAt(end + 300 * kMs, 0.4f), at));
        const auto rest = sweep(e, at + kMs, end + 600 * kMs);
        s.insert(s.end(), rest.begin(), rest.end());
        float j = 0.0f;
        for (size_t i = 1; i < s.size(); ++i) j = std::fmax(j, std::fabs(s[i].a - s[i - 1].a) / 1e-3f);
        CAPTURE(before);
        CHECK(j <= cfg.limits.jmax * (1.0f + handles::kTol));
    }
}

TEST_CASE("reset forgets everything and holds the new position") {
    Engine<> e(Config{}, 0.5f);
    REQUIRE(e.submit(knotAt(300 * kMs, 0.9f), 0));
    e.resetAt(0.2f, 100 * kMs);
    CHECK(e.pending() == 0);
    CHECK(e.stateAt(0, 150 * kMs).p == doctest::Approx(0.2f));
    CHECK_FALSE(e.isBusy(150 * kMs));
}

TEST_CASE("same calls in, same bits out") {
    auto run = [] {
        Config cfg; cfg.limits = {10.0f, 400.0f, 50000.0f};
        Engine<> e(cfg, 0.25f);
        e.submit(knotAt(150 * kMs, 0.75f), 0);
        e.submit(knotAt(333 * kMs, 0.4f, true, -0.3f), 0);
        e.submit(knotAt(777 * kMs, 0.6f), 0);
        std::vector<State> s;
        for (uint64_t t = 0; t <= 800 * kMs; t += 7 * kMs) s.push_back(e.stateAt(0, t));
        return s;
    };
    const auto a = run(), b = run();
    REQUIRE(a.size() == b.size());
    CHECK(std::memcmp(a.data(), b.data(), a.size() * sizeof(State)) == 0);
}

TEST_CASE("two axes are independent") {
    Config cfg; cfg.limits = {10.0f, 400.0f, 50000.0f};
    Engine<2> e(cfg, 0.5f);
    // Authored rests: a free last knot continues at its secant and brakes past it.
    REQUIRE(e.submit(0, knotAt(200 * kMs, 0.9f, true, 0.0f), 0));
    REQUIRE(e.submit(1, knotAt(300 * kMs, 0.1f, true, 0.0f), 0));
    CHECK(e.stateAt(0, 200 * kMs).p == doctest::Approx(0.9f).epsilon(1e-4));
    CHECK(e.stateAt(1, 200 * kMs).p != doctest::Approx(0.9f));
    CHECK(e.stateAt(1, 300 * kMs).p == doctest::Approx(0.1f).epsilon(1e-4));
    CHECK(e.stateAt(0, 300 * kMs).p == doctest::Approx(0.9f));
}

// ---- the solver (kin-ahl) ---------------------------------------------------

namespace {

struct Peaks { float v = 0, a = 0, j = 0, lo = 1e9f, hi = -1e9f; };

// Peaks of the sampled trajectory on a 1 ms grid; jerk by finite difference of a.
Peaks peaksOf(const std::vector<State>& s) {
    Peaks pk;
    for (size_t i = 0; i < s.size(); ++i) {
        pk.v = std::max(pk.v, std::fabs(s[i].v));
        pk.a = std::max(pk.a, std::fabs(s[i].a));
        pk.lo = std::min(pk.lo, s[i].p); pk.hi = std::max(pk.hi, s[i].p);
        if (i) pk.j = std::max(pk.j, std::fabs(s[i].a - s[i - 1].a) / 1e-3f);
    }
    return pk;
}

std::vector<Anomaly> drain(Engine<>& e) {
    std::vector<Anomaly> out; Anomaly an;
    while (e.popAnomaly(an)) out.push_back(an);
    return out;
}
int countKind(const std::vector<Anomaly>& v, AnomalyKind k, float* last_detail = nullptr) {
    int n = 0;
    for (const Anomaly& an : v) if (an.kind == uint8_t(k)) { ++n; if (last_detail) *last_detail = an.detail; }
    return n;
}

// Time never gives (kin-y6e): a knot is passed at its authored time. A
// corner's solved t_us is its ramp's end; the knot lies on the ramp.
bool onTime(const Solved& o) {
    return o.corner ? o.head_us <= o.base_us && o.base_us <= o.t_us : o.t_us == o.base_us;
}
// Where the curve passes the knot: its authored or trimmed position, as the
// renderer placed it (never read back from the curve that is under test).
float knotP(const Solved& o) { return o.knot_p; }

}  // namespace

TEST_CASE("a legal script keeps every ceiling in sampled reality") {
    Config cfg; cfg.limits = {3.0f, 30.0f, 500.0f};
    Engine<> e(cfg, 0.2f);
    // A gentle stroke chain: 0.6 of travel per 500 ms (rest-to-rest peaks:
    // v 2.25, a 13.9, j 288), under every ceiling.
    for (int i = 1; i <= 6; ++i) REQUIRE(e.submit(knotAt(uint64_t(i) * 500 * kMs, (i % 2) ? 0.8f : 0.2f), 0));
    const auto s = sweep(e, 0, 3200 * kMs);
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= cfg.limits.vmax * 1.001f);
    CHECK(pk.a <= cfg.limits.amax * 1.001f);
    CHECK(pk.j <= cfg.limits.jmax * 1.05f);    // finite difference over 1 ms
    CHECK(pk.lo >= -1e-4f); CHECK(pk.hi <= 1.0f + 1e-4f);
    for (int i = 1; i <= 6; ++i) CHECK(s[size_t(i) * 500].p == doctest::Approx((i % 2) ? 0.8f : 0.2f).epsilon(1e-4));
    const auto an = drain(e);
    CHECK(countKind(an, AnomalyKind::KnotTrimmed) == 0);
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling) == 0);
}

TEST_CASE("free knots ring by less than 0.2 percent of the window at a kink") {
    Config cfg; cfg.limits = {10.0f, 400.0f, 50000.0f};
    Engine<> e(cfg, 0.1f);
    // A staircase: monotone rising steps then a plateau. The minimum-jerk
    // junctions may dip a hair at the kink; never more than this, never a bulge.
    const float ps[] = {0.3f, 0.5f, 0.52f, 0.9f, 0.9f, 0.9f};
    for (int i = 0; i < 6; ++i) REQUIRE(e.submit(knotAt(uint64_t(i + 1) * 100 * kMs, ps[i]), 0));
    const auto s = sweep(e, 0, 600 * kMs);
    float worst_dip = 0.0f, run_max = s[0].p;
    for (size_t i = 1; i < s.size(); ++i) { run_max = std::max(run_max, s[i].p); worst_dip = std::max(worst_dip, run_max - s[i].p); }
    CHECK(worst_dip <= 2e-3f);
    CHECK(peaksOf(s).hi <= 0.9f + 2e-3f);
    for (int i = 0; i < 6; ++i) CHECK(s[size_t(i + 1) * 100].p == doctest::Approx(ps[i]).epsilon(2e-3));
}

TEST_CASE("a stroke whose chords slow down slows down: no speed dip between its through points (kin-mauo)") {
    // A funscript cycle: a hold, up through 0.7, a hold at the top, then down
    // through 0.5 and 0.1 on chords of 2.73, 1.26 and 0.85 per s into a hold.
    // The G2 angle at 0.5 alone was 3.10 per s: the next piece braked to 0.64
    // and sped back up to 1.03 at 0.1. A dip of 15% of its chord speed is the
    // most handles.hpp kDipSlack lets through.
    const int ts[] = {83, 167, 267, 317, 500, 817, 934, 1017, 1101, 1201, 1251};
    const float ps[] = {0.0f, 0.7f, 1.0f, 1.0f, 0.5f, 0.1f, 0.0f, 0.0f, 0.7f, 1.0f, 1.0f};
    const Limits lims[] = {{1000.0f, 1e6f, 1e9f}, {6.0f, 500.0f, 1e5f}};   // free, and a 200 mm stroke
    for (const Limits& lim : lims) {
        CAPTURE(lim.vmax);
        Config cfg; cfg.limits = lim;
        Engine<> e(cfg, 0.0f);
        for (int i = 0; i < 11; ++i) REQUIRE(e.submit(knotAt(uint64_t(ts[i]) * kMs, ps[i]), 0));
        const auto s = sweep(e, 0, 934 * kMs);
        float slowest = std::fabs(s[500].v), rise = 0.0f;
        for (size_t t = 501; t <= 817; ++t) {
            slowest = std::min(slowest, std::fabs(s[t].v));
            rise = std::max(rise, std::fabs(s[t].v) - slowest);
        }
        CHECK(rise <= 1.5f * handles::kDipSlack * 1.26f);
        CHECK(s[500].p == doctest::Approx(0.5f).epsilon(1e-3));
        CHECK(s[817].p == doctest::Approx(0.1f).epsilon(1e-3));
    }
}

TEST_CASE("a piece slower than both its neighbors keeps its speed dip: the script asks for it (kin-mauo)") {
    Config cfg; cfg.limits = {1000.0f, 1e6f, 1e9f};
    Engine<> e(cfg, 0.0f);
    // Chords 3, 0.5, 3 per s between holds.
    const int ts[] = {100, 200, 500, 600, 700};
    const float ps[] = {0.0f, 0.3f, 0.45f, 0.75f, 0.75f};
    for (int i = 0; i < 5; ++i) REQUIRE(e.submit(knotAt(uint64_t(ts[i]) * kMs, ps[i]), 0));
    const auto s = sweep(e, 0, 700 * kMs);
    float slowest = 1e9f;
    for (size_t t = 210; t <= 490; ++t) slowest = std::min(slowest, std::fabs(s[t].v));
    CHECK(slowest < 0.9f * std::min(std::fabs(s[200].v), std::fabs(s[500].v)));
}

TEST_CASE("amplitude gives: an impossible stroke is trimmed on time to the ceilings and reports the share") {
    Config cfg; cfg.limits = {2.0f, 50.0f, 5000.0f};
    Engine<> e(cfg, 0.0f);
    // Full travel in 120 ms: the accel ceiling allows about 0.125 of it.
    REQUIRE(e.submit(knotAt(120 * kMs, 1.0f, true, 0.0f), 0));
    const Solved o = e.solved(0, 0);
    CHECK(onTime(o));
    const auto s = sweep(e, 0, 200 * kMs);
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= cfg.limits.vmax * 1.001f);
    CHECK(pk.a <= cfg.limits.amax * 1.001f);
    CHECK(pk.j <= cfg.limits.jmax * 1.001f);
    CHECK(s[120].p < 1.0f);                 // amplitude spent
    CHECK(s[120].p > 0.0f);                 // toward the previous knot, never past it
    CHECK(s[120].p == doctest::Approx(knotP(o)).epsilon(1e-4));
    CHECK(s[120].v == doctest::Approx(0.0f).epsilon(1e-3));   // deadline and the stop kept
    for (size_t k = 120; k < s.size(); ++k) CHECK(s[k].p == doctest::Approx(s[120].p).epsilon(1e-4));   // the hold is flat
    float share = 0.0f;
    const auto an = drain(e);
    CHECK(countKind(an, AnomalyKind::KnotTrimmed, &share) == 1);
    CHECK(share == doctest::Approx(s[120].p).epsilon(1e-3));
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling) == 0);
    // A solver kind carries the knot's solved time, not the clock (kin-7p7).
    for (const Anomaly& x : an) if (x.kind == uint8_t(AnomalyKind::KnotTrimmed)) CHECK(x.t_us == o.t_us);
}

TEST_CASE("a stroke past the ceilings is trimmed on time and the next knot keeps its own time") {
    Config cfg; cfg.limits = {2.0f, 50.0f, 5000.0f};
    Engine<> e(cfg, 0.0f);
    REQUIRE(e.submit(knotAt(120 * kMs, 1.0f, true, 0.0f), 0));
    REQUIRE(e.submit(knotAt(620 * kMs, 0.5f, true, 0.0f), 0));
    const Solved top = e.solved(0, 0), end = e.solved(0, 1);
    CHECK(onTime(top)); CHECK(onTime(end));
    CHECK(!e.isBusy(700 * kMs));            // nothing moved past its time
    const auto s = sweep(e, 0, 800 * kMs);
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= cfg.limits.vmax * 1.001f);
    CHECK(pk.a <= cfg.limits.amax * 1.001f);
    CHECK(pk.j <= cfg.limits.jmax * 1.001f);
    CHECK(pk.hi < 1.0f);                    // the top gave amplitude
    CHECK(s[120].p == doctest::Approx(knotP(top)).epsilon(1e-4));
    // 0.5 is reachable from the trimmed top in 500 ms: it never moves.
    CHECK(s[620].p == doctest::Approx(0.5f).epsilon(1e-4));
    CHECK(std::fabs(s[620].v) <= 1e-3f);
    const auto an = drain(e);
    CHECK(countKind(an, AnomalyKind::KnotTrimmed) == 1);
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling) == 0);
}

TEST_CASE("the rail is a wall: a reversal that would bulge past it is spent on time") {
    Config cfg; cfg.limits = {10.0f, 400.0f, 50000.0f};
    Engine<> e(cfg, 0.5f);
    // Arrive at the top rail fast and leave fast: the authored velocities would
    // carry the curve past 1.0 between the knots.
    REQUIRE(e.submit(knotAt(100 * kMs, 1.0f, true, 4.0f), 0));
    REQUIRE(e.submit(knotAt(200 * kMs, 0.5f, true, 0.0f), 0));
    const Solved top = e.solved(0, 0), end = e.solved(0, 1);
    CHECK(onTime(top)); CHECK(onTime(end));
    const auto s = sweep(e, 0, 250 * kMs);
    const Peaks pk = peaksOf(s);
    CHECK(pk.hi <= 1.0f + 1e-4f);
    CHECK(pk.v <= cfg.limits.vmax * 1.001f);
    CHECK(pk.a <= cfg.limits.amax * 1.001f);
    CHECK(pk.j <= cfg.limits.jmax * 1.001f);
    // The authored angle at the rail cannot be stopped inside the window: it
    // is held to the rail stop and reported, and the curve is then legal.
    const auto an = drain(e);
    CHECK(countKind(an, AnomalyKind::EndVelClamped) >= 1);
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling) == 0);
}

TEST_CASE("a hard stop keeps its speed longer than a smooth stop and lands at rest") {
    Config cfg; cfg.limits = {4.0f, 40.0f, 1000.0f};
    auto run = [&](bool jog) {
        Engine<> e(cfg, 0.0f);
        Knot k = knotAt(500 * kMs, 0.8f, true, 0.0f);
        k.sample = jog;   // Hard is a live jog: a sample at rest
        REQUIRE(e.submit(k, 0));
        return sweep(e, 0, 600 * kMs);
    };
    const auto hard = run(true), smooth = run(false);
    for (const auto* s : {&hard, &smooth}) {
        CHECK((*s)[500].p == doctest::Approx(0.8f).epsilon(1e-3));
        CHECK(std::fabs((*s)[500].v) < 1e-2f);
        const Peaks pk = peaksOf(*s);
        CHECK(pk.v <= cfg.limits.vmax * 1.001f);
        CHECK(pk.a <= cfg.limits.amax * 1.001f);
        CHECK(pk.j <= cfg.limits.jmax * 1.05f);
    }
    // Time at which each has fallen to half its own peak speed, on the way in.
    auto halfTime = [](const std::vector<State>& s) {
        float vpk = 0.0f; size_t ipk = 0;
        for (size_t i = 0; i < 500; ++i) if (s[i].v > vpk) { vpk = s[i].v; ipk = i; }
        for (size_t i = ipk; i < 500; ++i) if (s[i].v < 0.5f * vpk) return i;
        return size_t(500);
    };
    CHECK(halfTime(hard) > halfTime(smooth));
    // The hard stop reaches the decel ceiling; the smooth one need not.
    float a_hard = 0.0f;
    for (const State& x : hard) a_hard = std::min(a_hard, x.a);
    CHECK(a_hard <= -cfg.limits.amax * 0.98f);
}

// ---- sources: one sample behind (kin-ob3) ------------------------------------
#include "kinetic2/sources.hpp"

TEST_CASE("a sample stream renders one behind and never overshoots a dead stop") {
    // The scrub that overshot on the bench (Phosphor ph-ffsk, Nucleus val-1bf):
    // 60 Hz samples racing across the window, then the pointer stops dead.
    Config cfg; cfg.limits = {10.0f, 400.0f, 50000.0f};
    const uint32_t latency = 40 * kMs;   // the grant's schedule_latency_us
    Engine<> e(cfg, 0.1f);
    const uint64_t dt = 16667;           // 60 Hz
    uint64_t t = 0;
    float p = 0.1f;
    std::vector<State> s;
    auto sampleUntil = [&](uint64_t until) { for (; t < until; t += kMs) s.push_back(e.stateAt(0, t)); };
    // 20 samples moving fast (0.03 per sample = 1.8 units/s), then 30 samples parked at the stop.
    for (int i = 0; i < 50; ++i) {
        if (i < 20) p += 0.03f;
        REQUIRE(e.submit(knotFromSample(p, t, latency), t));
        sampleUntil(t + dt);
    }
    sampleUntil(t + 200 * kMs);
    const float stop = p;
    float hi = -1.0f;
    for (const State& x : s) hi = std::max(hi, x.p);
    CHECK(hi <= stop + 1e-4f);                    // no overshoot past the last sample
    CHECK(s.back().p == doctest::Approx(stop).epsilon(1e-4));
    CHECK(std::fabs(s.back().v) <= 1e-5f);
    // One behind: the curve passes each moving sample `latency` after it arrived.
    const State at_k10 = e.stateAt(0, 10 * dt + latency);
    (void)at_k10;   // the engine's clock has moved on; the sweep is the record
    const size_t idx = size_t((10 * dt + latency) / kMs);
    CHECK(s[idx].p == doctest::Approx(0.1f + 11 * 0.03f).epsilon(2e-2));
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= cfg.limits.vmax * 1.001f);
    CHECK(pk.a <= cfg.limits.amax * 1.001f);
}

TEST_CASE("a sample stream renders paced to its cadence, near the sender's speed (kin-41e)") {
    // The bench measurement: a 0.8 Hz, 35 mm sine as 50 Hz samples at the
    // grant's 61 ms latency, input set 1200 mm/s, 1e5 mm/s^2, 2e7 mm/s^3 on a
    // 200 mm window. The trap: chased as the fastest move to rest per sample
    // it peaks at 395 mm/s here (529 on the bench) against the sine's 176, a
    // burst and a rest every 20 ms.
    const float mm = 1.0f / 200.0f, amp = 35.0f * mm, w = 2.0f * 3.14159265f * 0.8f;
    Config cfg; cfg.limits = {1200.0f * mm, 1e5f * mm, 2e7f * mm};
    Engine<> e(cfg, 0.5f);
    const uint64_t dt = 20 * kMs;
    float v_peak = 0.0f, a_peak = 0.0f, lo = 1.0f, hi = 0.0f, dips = 0.0f, lag_ms = 0.0f;
    State prev{};
    for (uint64_t t = 0; t < 4000 * kMs; t += kMs) {
        if (t % dt == 0) REQUIRE(e.submit(knotFromSample(0.5f + amp * std::sin(w * float(t) * 1e-6f), t, 61 * kMs), t));
        const State s = e.stateAt(0, t);
        // The sine rises through the middle at 2500 ms.
        if (t > 2400 * kMs && t < 2700 * kMs && prev.p < 0.5f && s.p >= 0.5f)
            lag_ms = float(t / kMs) - (s.p - 0.5f) / (s.p - prev.p) - 2500.0f;
        prev = s;
        if (t >= 1000 * kMs) {
            v_peak = std::fmax(v_peak, std::fabs(s.v));
            a_peak = std::fmax(a_peak, std::fabs(s.a));
            lo = std::fmin(lo, s.p); hi = std::fmax(hi, s.p);
            // Slow in the middle half of the swing, where the sine runs at
            // 0.87 of its peak or more: the rest of the sawtooth.
            if (std::fabs(s.p - 0.5f) < 0.5f * amp && std::fabs(s.v) < 0.25f * amp * w) dips += 1.0f;
        }
    }
    MESSAGE("peak ", v_peak / mm, " mm/s against ", amp * w / mm, " mm/s, accel ", a_peak / mm, " against ", amp * w * w / mm, " mm/s^2, swing ", (hi - lo) / mm, " mm, dips ", dips, ", lag ", lag_ms, " ms");
    CHECK(v_peak <= 1.3f * amp * w);
    CHECK(dips == 0.0f);
    CHECK((hi - lo) >= 0.95f * 2.0f * amp);
    CHECK(lag_ms < 61.0f);   // never later than the newest sample's time
}

TEST_CASE("segments become knots at anchor plus duration with the authored end velocity") {
    const Knot k = knotFromSegment(0.7f, 250 * kMs, true, -1.5f, 1000 * kMs);
    CHECK(k.t_us == 1250 * kMs);
    CHECK(k.p == 0.7f);
    CHECK(k.has_v); CHECK(k.v == -1.5f);
    CHECK(junctionOf(k) == Junction::Authored);
    // An authored segment at rest is a reversal or a hold, never Hard; a
    // sample at rest (a live jog) is.
    CHECK(junctionOf(knotFromSegment(0.7f, 250 * kMs, true, 0.0f, 0)) == Junction::Authored);
    Knot jog = knotFromSample(0.7f, 0, 250 * kMs); jog.has_v = true;
    CHECK(junctionOf(jog) == Junction::Hard);
    CHECK(junctionOf(knotFromSegment(0.7f, 250 * kMs, false, 0.0f, 0)) == Junction::Smooth);
}

// ---- the property suite (kin-vcr) --------------------------------------------

namespace {

// A small deterministic PRNG (xorshift32): the same sequences on every host.
struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed) : s(seed ? seed : 1u) {}
    uint32_t next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
    float uni(float lo, float hi) { return lo + (hi - lo) * float(next() % 10000u) / 9999.0f; }
    int pick(int n) { return int(next() % uint32_t(n)); }
};

// FNV-1a over the sampled states: a run's fingerprint.
uint64_t fingerprint(const std::vector<State>& s) {
    uint64_t h = 1469598103934665603ull;
    for (const State& x : s) {
        const unsigned char* b = reinterpret_cast<const unsigned char*>(&x);
        for (size_t i = 0; i < sizeof(State); ++i) { h ^= b[i]; h *= 1099511628211ull; }
    }
    return h;
}

struct Score { int knots = 0, hit = 0, missed = 0, off = 0, spent = 0, violations = 0, failed = 0, junction = 0; int why[6] = {}; };

// Random knot sequences: free, authored and hard knots, legal and not, over a
// random ceilings. Returns the sampled score.
Score randomRun(uint32_t seed, float smoothness) {
    Rng r(seed);
    Config cfg;
    cfg.limits = {r.uni(1.0f, 8.0f), r.uni(10.0f, 200.0f), r.uni(200.0f, 20000.0f)};
    cfg.smoothness = smoothness;
    (void)r.uni(0.05f, 0.4f);   // the seeds' sequences stay as accepted
    const float p0 = r.uni(0.0f, 1.0f);
    Engine<> e(cfg, p0);
    const int n = 3 + r.pick(20);
    std::vector<Knot> ks;
    uint64_t t = 0;
    for (int i = 0; i < n; ++i) {
        t += uint64_t(r.uni(20.0f, 600.0f) * 1000.0f);
        Knot k; k.t_us = t; k.p = r.uni(0.0f, 1.0f);
        const int kind = r.pick(3);
        if (kind == 1) { k.has_v = true; k.v = r.uni(-cfg.limits.vmax, cfg.limits.vmax); }
        if (kind == 2) { k.has_v = true; k.v = 0.0f; }
        ks.push_back(k);
    }
    // Submit everything up front (a scheduled bundle), then sample through.
    for (const Knot& k : ks) REQUIRE(e.submit(k, 0));
    Score sc; sc.knots = n;
    // Time never gives (kin-y6e): every knot but a HARD one (a live jog may land
    // after its time) is solved at its own time; amplitude is what moves.
    std::vector<Solved> sol;
    for (size_t i = 0; i < ks.size(); ++i) {
        sol.push_back(e.solved(0, i));
        if (!sol.back().hard && !onTime(sol.back())) { ++sc.violations; ++sc.why[5]; }
        // The state the next piece and a starvation brake start from (kin-554).
        if (std::fabs(sol.back().v) > cfg.limits.vmax * (1.0f + handles::kTol) || std::fabs(sol.back().a) > cfg.limits.amax * (1.0f + handles::kTol)) ++sc.junction;
    }
    // Drained before sampling too: the ring keeps 16 and a solve reports at once.
    auto an = drain(e);
    std::vector<State> s;
    const uint64_t end = t + 300 * kMs;
    // Sample past the sender's end until the engine is idle (a HARD knot's
    // profile may end past its time; a 30 s cap guards the loop).
    for (uint64_t x = 0;; x += kMs) {
        s.push_back(e.stateAt(0, x));
        if ((x >= end && !e.isBusy(x)) || x > 30000 * kMs) break;
    }
    const Peaks pk = peaksOf(s);
    if (pk.v > cfg.limits.vmax * 1.001f) { ++sc.violations; ++sc.why[0]; }
    if (pk.a > cfg.limits.amax * 1.001f) { ++sc.violations; ++sc.why[1]; }
    if (pk.j > cfg.limits.jmax * 1.001f) { ++sc.violations; ++sc.why[2]; }   // finite difference over 1 ms
    if (pk.lo < -1e-3f || pk.hi > 1.0f + 1e-3f) { ++sc.violations; ++sc.why[3]; }
    for (const Anomaly& x : drain(e)) an.push_back(x);
    // A piece over a ceiling counts by the solver's own flag: one solve of a long
    // bundle can report more than the anomaly ring keeps (kin-a7n9), and a
    // report overwritten before this drain is not a silent run (kin-jsw1).
    sc.failed = countKind(an, AnomalyKind::PieceOverCeiling);
    int flagged = 0;
    for (const Solved& o : sol) flagged += o.infeasible;
    if (flagged > sc.failed) sc.failed = flagged;
    sc.spent = countKind(an, AnomalyKind::KnotTrimmed);
    // Every knot is passed at its own time, at its solved (trimmed) position.
    for (size_t i = 0; i < sol.size(); ++i) {
        const Solved& o = sol[i];
        if (o.hard) continue;
        // The sample before the knot carried to its exact time.
        const size_t idx = size_t(o.base_us / kMs);
        if (idx >= s.size()) continue;
        const float dt = float(o.base_us - idx * kMs) * 1e-6f;
        const float p = s[idx].p + s[idx].v * dt + 0.5f * s[idx].a * dt * dt;
        if (std::fabs(p - knotP(o)) < 2e-3f) ++sc.hit;
        else if (!o.infeasible) ++sc.missed;
        // A feasible knot the render did not trim (and not a hold, which
        // moves with a trim before it) is passed at its authored position:
        // a corner ramp lands on a reachable knot (kin-1ir).
        const float prev = i ? ks[i - 1].p : p0;
        if (!o.infeasible && o.share == 1.0f && std::fabs(ks[i].p - prev) > kHoldEps && std::fabs(p - ks[i].p) >= 2e-3f) ++sc.off;
    }
    // The curve ends at rest.
    if (std::fabs(s.back().v) > 1e-3f) { ++sc.violations; ++sc.why[4]; }
    return sc;
}

}  // namespace

TEST_CASE("property: random knot sequences never exceed a ceiling or the window and are never late") {
    // Every set at smoothness 0, 0.25, 0.5, 0.75, 1 and a random value per run
    // (kin-rfw7): the smooth path is held to the bars pchip is. 4000 seeds per
    // set (kin-jsw1): 2000 held while 2001 to 4000 put speed and acceleration
    // over and a solved knot past vmax. About 25 s on the host.
    for (const float set : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f, -1.0f}) {
        int runs = 0, violations = 0, spent = 0, hits = 0, missed = 0, off = 0, knots = 0, failed = 0, junction = 0, why[6] = {}, withFail = 0, withoutFail = 0;
        for (uint32_t seed = 1; seed <= 4000; ++seed) {
            // The random set draws from its own sequence: the knots stay the seed's.
            const float sm = set >= 0.0f ? set : Rng(seed * 2654435761u).uni(0.0f, 1.0f);
            const Score sc = randomRun(seed, sm);
            ++runs; violations += sc.violations; spent += sc.spent; hits += sc.hit; missed += sc.missed; off += sc.off; knots += sc.knots; failed += sc.failed; junction += sc.junction;
            for (int w = 0; w < 6; ++w) why[w] += sc.why[w];
            if (sc.violations) { if (sc.failed) ++withFail; else ++withoutFail; }
            if ((sc.violations && (sc.why[0] || sc.why[1] || sc.why[3] || !sc.failed)) || sc.junction || sc.missed || sc.off) MESSAGE("smoothness " << sm << " seed " << seed << ": v" << sc.why[0] << " a" << sc.why[1] << " j" << sc.why[2] << " win" << sc.why[3] << " rest" << sc.why[4] << " late" << sc.why[5] << " failed " << sc.failed << " junction " << sc.junction << " missed " << sc.missed << " off " << sc.off);
        }
        CAPTURE(set);
        MESSAGE("smoothness " << (set >= 0.0f ? std::to_string(set) : std::string("random per run")) << ": " << runs << " runs, " << knots << " knots, " << hits << " hit at their time, " << missed << " feasible missed, " << off << " untrimmed off their position, " << spent << " trimmed, " << failed << " PieceOverCeiling, " << violations
                << " violations (v " << why[0] << ", a " << why[1] << ", j " << why[2] << ", window " << why[3] << ", rest " << why[4] << ", late " << why[5] << "); runs with violations: " << withFail << " reported, " << withoutFail << " silent; " << junction << " solved knots past vmax or amax");
        // Speed, acceleration and the window hold on every run: the angles are
        // bounded by what their spans stop and a trimmed knot's angle by its
        // trimmed chord, so the whole trim is legal (kin-88m).
        CHECK(why[0] == 0);
        CHECK(why[1] == 0);
        CHECK(why[3] == 0);
        // No knot hands the next piece or a brake a state past vmax or amax, even
        // after a piece over a ceiling (kin-554).
        CHECK(junction == 0);
        // Jerk holds too: a G1 knot whose corner ramp has no room in its spans
        // is passed by the fastest legal move toward it (kin-icew; was a 1 ms
        // jerk spike in up to 79 of 4000 runs per set, reported).
        CHECK(withoutFail == 0);
        CHECK(why[2] == 0);
        CHECK(why[5] == 0);
        CHECK(why[4] == 0);
        // A corner ramp passes a reachable knot: its walk-back settles, or keeps
        // a planned ramp that passes it (kin-1ir).
        CHECK(missed == 0);
        CHECK(off == 0);
        CHECK(hits > 0);
    }
}

TEST_CASE("fingerprint: the canonical run has not changed bits") {
    // A fixed scenario covering every junction kind and a trim. The
    // constant below is the hash of the accepted output; a change here is a
    // change in rendered motion and must be deliberate (update the constant
    // in the same commit, say why).
    Config cfg; cfg.limits = {4.0f, 60.0f, 3000.0f};
    Engine<> e(cfg, 0.3f);
    REQUIRE(e.submit(knotAt(150 * kMs, 0.9f), 0));
    REQUIRE(e.submit(knotAt(260 * kMs, 0.1f, true, -1.0f), 0));
    REQUIRE(e.submit(knotAt(500 * kMs, 0.7f, true, 0.0f), 0));
    REQUIRE(e.submit(knotAt(520 * kMs, 0.95f), 0));
    REQUIRE(e.submit(knotAt(900 * kMs, 0.4f), 0));
    std::vector<State> s;
    for (uint64_t t = 0; t <= 1000 * kMs; t += kMs) s.push_back(e.stateAt(0, t));
    e.brake(1000 * kMs);
    for (uint64_t t = 1000 * kMs; t <= 1200 * kMs; t += kMs) s.push_back(e.stateAt(0, t));
    const uint64_t fp = fingerprint(s);
    MESSAGE("fingerprint 0x" << std::hex << fp);
    CHECK(fp == KINETIC2_FINGERPRINT);
}

// ---- peek (kin-4jb, Nucleus val-8rt: the planner's strip) --------------------

TEST_CASE("peek: the plan ahead is what stateAt returns later, bit for bit, and changes nothing") {
    // Free, authored and HARD knots, samples streamed while sampling (the
    // committed curve), a last knot left moving (the starvation brake) and an
    // explicit brake mid-move.
    Config cfg; cfg.limits = {4.0f, 60.0f, 3000.0f};
    Engine<> e(cfg, 0.3f);
    constexpr size_t kAhead = 16;
    constexpr uint64_t kEndMs = 1600;
    auto bits = [](float x) { uint32_t b; std::memcpy(&b, &x, sizeof b); return b; };
    auto act = [&](uint64_t ms) {
        const uint64_t t = ms * kMs;
        if (ms == 0) {
            REQUIRE(e.submit(knotAt(150 * kMs, 0.9f), t));
            REQUIRE(e.submit(knotAt(260 * kMs, 0.1f, true, -1.0f), t));
            REQUIRE(e.submit(knotAt(400 * kMs, 0.6f, true, 0.0f), t));
        } else if (ms == 420) {
            Knot jog = knotFromSample(0.25f, t, 1000);
            jog.has_v = true;
            REQUIRE(e.submit(jog, t));
        } else if (ms >= 700 && ms <= 860 && (ms - 700) % 16 == 0) {
            REQUIRE(e.submit(knotFromSample(0.25f + 0.02f * float((ms - 700) / 16 + 1), t, 40 * kMs), t));
        } else if (ms == 900) {
            REQUIRE(e.submit(knotAt(1000 * kMs, 0.5f, true, 1.5f), t));
        } else if (ms == 1150) {
            REQUIRE(e.submit(knotAt(1400 * kMs, 0.2f), t));
        } else if (ms == 1250) {
            e.brake(t);
        } else {
            return false;
        }
        return true;
    };
    std::vector<uint32_t> epoch, sampled;
    std::vector<std::array<float, kAhead>> ahead;
    uint32_t ep = 0, first_off = 0;
    for (uint64_t ms = 0; ms <= kEndMs; ++ms) {
        if (act(ms)) ++ep;
        std::array<float, kAhead> out{};
        e.peek(0, ms * kMs, uint32_t(kMs), kAhead, out.data());
        const float p = e.stateAt(0, ms * kMs).p;
        if (bits(out[0]) != bits(p)) ++first_off;
        epoch.push_back(ep);
        sampled.push_back(bits(p));
        ahead.push_back(out);
    }
    CHECK(first_off == 0);
    // Each strip against the samples taken after it, up to the next action.
    size_t compared = 0, off = 0;
    for (size_t m = 0; m < ahead.size(); ++m)
        for (size_t i = 1; i < kAhead && m + i < ahead.size() && epoch[m + i] == epoch[m]; ++i) {
            ++compared;
            if (bits(ahead[m][i]) != sampled[m + i]) ++off;
        }
    MESSAGE("compared ", compared, " predictions, ", off, " off");
    CHECK(off == 0);
    CHECK(compared > 20000);

    // The canonical run with a peek before every sample keeps its fingerprint.
    Config fc; fc.limits = {4.0f, 60.0f, 3000.0f};
    Engine<> f(fc, 0.3f);
    REQUIRE(f.submit(knotAt(150 * kMs, 0.9f), 0));
    REQUIRE(f.submit(knotAt(260 * kMs, 0.1f, true, -1.0f), 0));
    REQUIRE(f.submit(knotAt(500 * kMs, 0.7f, true, 0.0f), 0));
    REQUIRE(f.submit(knotAt(520 * kMs, 0.95f), 0));
    REQUIRE(f.submit(knotAt(900 * kMs, 0.4f), 0));
    std::vector<State> s;
    float scratch[kAhead];
    for (uint64_t t = 0; t <= 1000 * kMs; t += kMs) { f.peek(0, t, uint32_t(kMs), kAhead, scratch); s.push_back(f.stateAt(0, t)); }
    f.brake(1000 * kMs);
    for (uint64_t t = 1000 * kMs; t <= 1200 * kMs; t += kMs) { f.peek(0, t, uint32_t(kMs), kAhead, scratch); s.push_back(f.stateAt(0, t)); }
    CHECK(fingerprint(s) == KINETIC2_FINGERPRINT);
}

// ---- a G1 knot: the corner ramp (kin-jub) --------------------------------------

TEST_CASE("corner: a G1 knot keeps the author's acceleration step as a jerk-limited ramp, on time") {
    // A rising corner: fast in, slow out, authored with nonzero velocity.
    auto run = []() {
        Config cfg; cfg.limits = {6.0f, 80.0f, 2000.0f};
        Engine<> e(cfg, 0.1f);
        REQUIRE(e.submit(knotAt(300 * kMs, 0.6f, true, 2.5f), 0));
        REQUIRE(e.submit(knotAt(700 * kMs, 0.9f, true, 0.3f), 0));
        REQUIRE(e.submit(knotAt(1000 * kMs, 0.9f, true, 0.0f), 0));
        return sweep(e, 0, 1100 * kMs);
    };
    const auto cubic = run();
    for (const auto* s : {&cubic}) {
        // The knot is hit at its time with its velocity, under every ceiling.
        CHECK((*s)[300].p == doctest::Approx(0.6f).epsilon(2e-3));
        CHECK((*s)[300].v == doctest::Approx(2.5f).epsilon(5e-2));
        CHECK((*s)[700].p == doctest::Approx(0.9f).epsilon(2e-3));
        const Peaks pk = peaksOf(*s);
        CHECK(pk.v <= 6.0f * 1.001f);
        CHECK(pk.a <= 80.0f * 1.001f);
        CHECK(pk.j <= 2000.0f * 1.001f);
    }
    // Cubic: each side of the knot carries the author's cubic acceleration
    // (left: the span from rest at 0.1 over 300 ms; right: the span to 0.9 at
    // 0.3 over 400 ms), joined by a ramp at the jerk ceiling. The ramp is
    // |a_r - a_l| / jmax long, centered on the knot.
    const float a_l = (6.0f * (0.1f - 0.6f) + 0.3f * (2.0f * 0.0f + 4.0f * 2.5f)) / (0.3f * 0.3f);
    const float a_r = (6.0f * (0.9f - 0.6f) - 0.4f * (4.0f * 2.5f + 2.0f * 0.3f)) / (0.4f * 0.4f);
    const float h_ms = 0.5f * std::fabs(a_r - a_l) / 2000.0f * 1000.0f;
    const size_t before = 300 - size_t(h_ms + 2.0f), after = 300 + size_t(h_ms + 2.0f);
    CHECK(cubic[before].a == doctest::Approx(a_l).epsilon(0.2).scale(10.0));
    CHECK(cubic[after].a == doctest::Approx(a_r).epsilon(0.2).scale(10.0));
    float jpk = 0.0f;
    for (size_t i = 281; i <= 320; ++i) jpk = std::max(jpk, std::fabs(cubic[i].a - cubic[i - 1].a) / 1e-3f);
    CHECK(jpk == doctest::Approx(2000.0f).epsilon(0.05));
}

// ---- the oscillator stage (kin-b5g, kin-4d0; Valence RFC-103, SPEC 9.7) --------
#include "kinetic2/oscillator.hpp"

namespace {
using Osc = Oscillator<128, 150>;
// The plan on the 1 ms grid. Nothing is submitted while the oscillator
// renders over it, so its look-ahead is the plan that runs.
std::vector<float> planOf(Engine<>& e, size_t n) {
    std::vector<float> p(n);
    for (size_t i = 0; i < n; ++i) p[i] = e.stateAt(0, i * kMs).p;
    return p;
}
std::vector<float> restPlan(float p, size_t n) { return std::vector<float>(n, p); }
// render()'s plan at tick i: it reads n + lookahead + 2 * kPlanEdge positions
// from here, so a short plan fails the test and is never read past its end.
const float* planAt(const std::vector<float>& plan, size_t i, size_t n = 128) {
    if (i - Osc::kPlanEdge + n + Osc::lookahead(1000) + 2 * Osc::kPlanEdge > plan.size())
        FAIL("the plan ends before render() at tick " << i << " reads it");
    return &plan[i - Osc::kPlanEdge];
}
// One render per tick as the hub's strip does, `strip` outputs a call; the
// head (out[0]) is what executes. Holds from tick `hold_from`.
struct OscRun { std::vector<float> sum, osc, eff; };
OscRun oscRun(Osc& o, const Limits& L, const std::vector<float>& plan, size_t ticks, float lo = 0.0f,
              float hi = 1.0f, size_t strip = 128, size_t hold_from = SIZE_MAX) {
    OscRun r;
    std::array<float, 128> out{};
    for (size_t i = Osc::kPlanEdge; i < ticks; ++i) {
        o.render(i * kMs, 1000, planAt(plan, i, strip), strip, L, lo, hi, i >= hold_from, out.data());
        r.sum.push_back(plan[i] + out[0]);
        r.osc.push_back(out[0]);
        r.eff.push_back(o.amplitudeEffective());
    }
    return r;
}
// Peaks of executed positions by the grid's own differences: what the steer
// renders and the drive sees, the envelope's derivatives included.
Peaks fdPeaks(const std::vector<float>& s) {
    Peaks pk;
    for (size_t i = 0; i < s.size(); ++i) {
        pk.lo = std::min(pk.lo, s[i]); pk.hi = std::max(pk.hi, s[i]);
        if (i > 0) pk.v = std::max(pk.v, float(std::fabs(double(s[i]) - s[i - 1]) / 1e-3));
        if (i > 1) pk.a = std::max(pk.a, float(std::fabs(double(s[i]) - 2.0 * s[i - 1] + s[i - 2]) / 1e-6));
        if (i > 2) pk.j = std::max(pk.j, float(std::fabs(double(s[i]) - 3.0 * s[i - 1] + 3.0 * s[i - 2] - s[i - 3]) / 1e-9));
    }
    return pk;
}
// Ticks between successive rising zero crossings of the oscillation.
std::vector<size_t> periodsOf(const std::vector<float>& osc, size_t from) {
    std::vector<size_t> up, d;
    for (size_t i = from + 1; i < osc.size(); ++i) if (osc[i - 1] < 0.0f && osc[i] >= 0.0f) up.push_back(i);
    for (size_t k = 1; k < up.size(); ++k) d.push_back(up[k] - up[k - 1]);
    return d;
}
OscParams oscAt(float f, float a, float crest = 0.0f, float trough = 0.0f) {
    OscParams p; p.enabled = true; p.frequency = f; p.amplitude = a; p.dwell_crest = crest; p.dwell_trough = trough;
    return p;
}
// The hub's input set on a 500 mm window: 1200 mm/s, 1e5 mm/s2, 2e7 mm/s3.
constexpr Limits kHubSet{2.4f, 200.0f, 40000.0f};
// What float rounding of positions under 1 adds to a grid difference: half an
// ulp per term, 2, 4 and 8 terms for v, a and j.
constexpr float kUlp = 5.96e-8f;
constexpr float kFdV = 1.0f * kUlp / 1e-3f, kFdA = 2.0f * kUlp / 1e-6f, kFdJ = 4.0f * kUlp / 1e-9f;
}  // namespace

TEST_CASE("oscillator: a sine at rest swings the asked amplitude at the asked period, inside the ceilings") {
    const Limits L{5.0f, 200.0f, 20000.0f};
    Osc o; o.set(oscAt(10.0f, 0.02f));
    const auto r = oscRun(o, L, restPlan(0.5f, 2500), 2200);
    const Peaks s = fdPeaks(std::vector<float>(r.sum.begin() + 400, r.sum.end()));
    CHECK(s.hi == doctest::Approx(0.52f).epsilon(1e-3));
    CHECK(s.lo == doctest::Approx(0.48f).epsilon(1e-3));
    CHECK(o.amplitudeEffective() == doctest::Approx(0.02f));
    CHECK_FALSE(o.shaped());
    for (const size_t d : periodsOf(r.osc, 400)) CHECK(d == doctest::Approx(100).epsilon(0.011));
    const Peaks pk = fdPeaks(r.sum);
    CHECK(pk.v <= L.vmax); CHECK(pk.a <= L.amax); CHECK(pk.j <= L.jmax);
    CHECK(pk.a > 70.0f);   // 10 Hz at 0.02: a peak 79, nothing shed
    // The fade in from rest starts at the trough, rising.
    CHECK(r.osc[1] < 0.0f);
}

TEST_CASE("oscillator: yields first; a full-speed cruise sheds it to nothing, a half-speed one keeps part") {
    const Limits L{4.0f, 60.0f, 2000.0f};
    auto cruise = [](float v) { std::vector<float> p(1600); for (size_t i = 0; i < p.size(); ++i) p[i] = v * float(i) * 1e-3f; return p; };
    Osc full; full.set(oscAt(5.0f, 0.05f));
    const auto f = oscRun(full, L, cruise(4.0f), 1200, -100.0f, 100.0f);
    CHECK(full.amplitudeEffective() == 0.0f);
    CHECK_FALSE(full.active());
    CHECK(full.shaped());
    for (const float x : f.osc) CHECK(x == 0.0f);
    Osc half; half.set(oscAt(5.0f, 0.05f));
    const auto h = oscRun(half, L, cruise(2.0f), 1200, -100.0f, 100.0f);
    CHECK(half.amplitudeEffective() > 0.0f);
    CHECK(half.amplitudeEffective() < 0.05f);
    CHECK(half.shaped());
    const Peaks pk = fdPeaks(h.sum);
    CHECK(pk.v <= L.vmax * 1.0005f); CHECK(pk.a <= L.amax); CHECK(pk.j <= L.jmax);
}

TEST_CASE("oscillator over planned strokes: the executed sum keeps every ceiling and the window") {
    Config cfg; cfg.limits = kHubSet;
    for (const uint64_t stroke : {100, 250, 400, 800}) {
        Engine<> e(cfg, 0.1f);
        int k = 0;
        for (uint64_t t = stroke * kMs; t <= 2000 * kMs; t += stroke * kMs, ++k) REQUIRE(e.submit(knotAt(t, k % 2 ? 0.1f : 0.9f), 0));
        const auto plan = planOf(e, 2800);
        const Peaks own = fdPeaks(std::vector<float>(plan.begin() + 2, plan.begin() + 2400));
        for (const float f : {2.0f, 5.0f, 10.0f, 20.0f, 50.0f, 100.0f}) {
            CAPTURE(stroke); CAPTURE(f);
            Osc o; o.set(oscAt(f, 0.03f));
            const auto r = oscRun(o, kHubSet, plan, 2400);
            const Peaks pk = fdPeaks(r.sum);
            CHECK(pk.v <= std::max(kHubSet.vmax, own.v) + kFdV);
            CHECK(pk.a <= std::max(kHubSet.amax, own.a) + kFdA);
            CHECK(pk.j <= std::max(kHubSet.jmax, own.j) + kFdJ);
            CHECK(pk.lo >= 0.0f); CHECK(pk.hi <= 1.0f);
            // It rides the slow strokes, and the rest after them.
            if (stroke == 800) CHECK(*std::max_element(r.eff.begin(), r.eff.end()) > 0.0f);
        }
    }
}

TEST_CASE("oscillator: never leaves the window; the edge bounds the amplitude and never cuts the wave") {
    const Limits L{5.0f, 3000.0f, 3e7f};   // ceilings far off: the window binds
    Osc o; o.set(oscAt(3.0f, 0.2f));
    const auto r = oscRun(o, L, restPlan(0.05f, 1700), 1400);   // 0.05 from the low edge
    const Peaks pk = fdPeaks(r.sum);
    CHECK(pk.lo >= 0.0f);
    CHECK(o.amplitudeEffective() <= 0.05f);
    CHECK(o.amplitudeEffective() > 0.04f);
    CHECK(o.shaped());
    // Bounded, not cut: the swing is the effective amplitude both ways.
    const Peaks late = fdPeaks(std::vector<float>(r.sum.begin() + 600, r.sum.end()));
    CHECK(late.hi - 0.05f == doctest::Approx(0.05f - late.lo).epsilon(0.02));
}

TEST_CASE("oscillator: dwells stretch the period and hold the extremes") {
    const Limits L{5.0f, 300.0f, 300000.0f};
    Osc o; o.set(oscAt(4.0f, 0.02f, 0.3f));
    const auto r = oscRun(o, L, restPlan(0.5f, 3100), 2800);
    // (1 + 0.3) / 4 Hz = 325 ms.
    for (const size_t d : periodsOf(r.osc, 600)) CHECK(d == doctest::Approx(325).epsilon(0.01));
    const float e = o.amplitudeEffective();
    size_t at = 0;
    for (size_t i = 650; i < 650 + 4 * 325; ++i) if (r.osc[i] > e * 0.999f) ++at;
    CHECK(float(at) / (4.0f * 325.0f) >= 0.3f / 1.3f * 0.95f);
}

TEST_CASE("oscillator: a new frequency fades out, latches at rest and fades in from the trough") {
    const Limits L{5.0f, 300.0f, 300000.0f};
    const auto plan = restPlan(0.5f, 2700);
    Osc o; o.set(oscAt(10.0f, 0.02f));
    std::array<float, 128> out{};
    std::vector<float> osc, eff, sum;
    constexpr size_t kE = Osc::kPlanEdge, kSet = 800 - kE;   // the tick of the change, as an index
    for (size_t i = kE; i < 2400; ++i) {
        if (i == 800) o.set(oscAt(20.0f, 0.005f));
        o.render(i * kMs, 1000, planAt(plan, i), 128, L, 0.0f, 1.0f, false, out.data());
        osc.push_back(out[0]); eff.push_back(o.amplitudeEffective()); sum.push_back(plan[i] + out[0]);
    }
    size_t rest = 0;
    for (size_t i = kSet; i < eff.size(); ++i) if (eff[i] == 0.0f) { rest = i; break; }
    REQUIRE(rest > kSet);
    CHECK(rest < kSet + 160);   // one fade
    size_t first = rest;
    while (first < osc.size() && osc[first] == 0.0f) ++first;
    REQUIRE(first < osc.size());
    CHECK(osc[first] < 0.0f);   // the trough
    for (const size_t d : periodsOf(osc, first + 200)) CHECK(d == doctest::Approx(50).epsilon(0.03));
    const Peaks pk = fdPeaks(sum);
    CHECK(pk.v <= L.vmax); CHECK(pk.a <= L.amax); CHECK(pk.j <= L.jmax);
}

TEST_CASE("oscillator: hold sheds it and restarts the phase at the trough; disabled it goes idle") {
    const Limits L{5.0f, 300.0f, 300000.0f};
    const auto plan = restPlan(0.5f, 2600);
    Osc o; o.set(oscAt(7.0f, 0.02f));
    std::array<float, 128> out{};
    std::vector<float> osc, eff;
    constexpr size_t kE = Osc::kPlanEdge, kOn = 600 - kE, kOff = 1000 - kE;   // the hold, as indexes
    for (size_t i = kE; i < 2000; ++i) {
        o.render(i * kMs, 1000, planAt(plan, i), 128, L, 0.0f, 1.0f, i >= 600 && i < 1000, out.data());
        osc.push_back(out[0]); eff.push_back(o.amplitudeEffective());
    }
    CHECK(eff[kOn - 1] > 0.0f);
    for (size_t i = kOn + 160; i < kOff; ++i) CHECK(osc[i] == 0.0f);
    CHECK(eff[kOff - 1] == 0.0f);
    size_t first = kOff;
    while (first < osc.size() && osc[first] == 0.0f) ++first;
    REQUIRE(first < osc.size());
    CHECK(first <= kOff + 2);
    CHECK(osc[first] < 0.0f);
    OscParams off = o.params(); off.enabled = false; o.set(off);
    for (size_t i = 2000; i < 2300 && !o.idle(); ++i) o.render(i * kMs, 1000, planAt(plan, i), 128, L, 0.0f, 1.0f, false, out.data());
    CHECK(o.idle());
    CHECK(o.amplitudeEffective() == 0.0f);
}

TEST_CASE("oscillator: the strip predicts the head it later renders, and a run is bit-exact") {
    Config cfg; cfg.limits = kHubSet;
    Engine<> e(cfg, 0.2f);
    REQUIRE(e.submit(knotAt(700 * kMs, 0.6f), 0));
    REQUIRE(e.submit(knotAt(1500 * kMs, 0.3f), 0));
    const auto plan = planOf(e, 2200);
    auto run = [&](std::vector<float>* predicted) {
        Osc o; o.set(oscAt(8.0f, 0.02f));
        std::array<float, 128> out{};
        std::vector<float> head;
        for (size_t i = Osc::kPlanEdge; i < 1900; ++i) {
            o.render(i * kMs, 1000, planAt(plan, i), 128, kHubSet, 0.0f, 1.0f, false, out.data());
            head.push_back(out[0]);
            if (predicted && i == 500) predicted->assign(out.begin(), out.end());
        }
        return head;
    };
    std::vector<float> ahead;
    const auto a = run(&ahead), b = run(nullptr);
    CHECK(std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0);
    // Equal to float rounding: the smoothing's running sums start at another
    // sample each tick.
    for (size_t k = 0; k < 128; ++k) CHECK(std::fabs(a[500 - Osc::kPlanEdge + k] - ahead[k]) <= 1e-6f);
}

// ---- the oscillator driven (kin-kzq4; SPEC 9.7 drives, the osc.drive stream) --

namespace {
constexpr uint64_t kLead = Osc::driveLeadUs(1000);
OscParams driven() { OscParams p; p.enabled = true; p.driven = true; return p; }
struct Ask { float hz, amp; };
// The osc.drive stream: a sample every `every` ms stamped on its own time, none
// in [until, again) ms, each arriving `lead_us` before its stamp; one render a
// tick. The strip of tick `at` lands in *ahead.
template <class Drive>
OscRun driveRun(Osc& o, const Limits& L, const std::vector<float>& plan, size_t ticks, Drive ask, uint64_t every,
                uint64_t lead_us, uint64_t until = UINT64_MAX, uint64_t again = UINT64_MAX, size_t at = SIZE_MAX,
                std::vector<float>* ahead = nullptr) {
    OscRun r;
    std::array<float, 128> out{};
    uint64_t next = 0;
    for (size_t i = Osc::kPlanEdge; i < ticks; ++i) {
        for (; next <= i * kMs + lead_us; next += every * kMs) {
            if (next >= until * kMs && next < again * kMs) continue;
            const Ask a = ask(next);
            REQUIRE(o.drive(next, a.hz, a.amp));
        }
        o.render(i * kMs, 1000, planAt(plan, i), 128, L, 0.0f, 1.0f, false, out.data());
        r.sum.push_back(plan[i] + out[0]);
        r.osc.push_back(out[0]);
        r.eff.push_back(o.amplitudeEffective());
        if (i == at && ahead) ahead->assign(out.begin(), out.end());
    }
    return r;
}
}  // namespace

TEST_CASE("oscillator driven: a 5 -> 100 -> 5 Hz sweep and 5 <-> 100 Hz jumps keep every ceiling and the window, the phase never jumping") {
    // The sweep: 5 Hz to 0.25 s, up to 100 Hz by 2.25 s, held to 2.75 s, down to 5 Hz by 4.75 s.
    // The jumps (a funscript V9 in one sample): 5 and 100 Hz in turns of 0.6 s. 0.02 throughout.
    auto sweep = [](uint64_t t_us) {
        const float t = float(t_us) * 1e-6f;
        const float up = std::clamp((t - 0.25f) / 2.0f, 0.0f, 1.0f), down = std::clamp((t - 2.75f) / 2.0f, 0.0f, 1.0f);
        return Ask{5.0f + 95.0f * (up - down), 0.02f};
    };
    auto jumps = [](uint64_t t_us) { return Ask{(t_us / 600000) % 2 ? 100.0f : 5.0f, 0.02f}; };
    constexpr size_t kE = Osc::kPlanEdge, kTicks = 5800;
    Config cfg; cfg.limits = kHubSet;
    std::vector<std::vector<float>> plans{restPlan(0.5f, 6100)};
    for (const uint64_t stroke : {400, 800}) {
        Engine<> e(cfg, 0.1f);
        int k = 0;
        for (uint64_t t = stroke * kMs; t <= 5600 * kMs; t += stroke * kMs, ++k) REQUIRE(e.submit(knotAt(t, k % 2 ? 0.1f : 0.9f), 0));
        plans.push_back(planOf(e, 6100));
    }
    for (size_t pi = 0; pi < plans.size(); ++pi) {
        const Peaks own = fdPeaks(std::vector<float>(plans[pi].begin() + 2, plans[pi].begin() + kTicks));
        for (const bool jump : {false, true}) {
            for (const uint64_t lead : {kLead, uint64_t(0)}) {
                for (const uint64_t every : {8, 50}) {
                    CAPTURE(pi); CAPTURE(jump); CAPTURE(lead); CAPTURE(every);
                    Osc o; o.set(driven());
                    const bool strip = pi == 0 && !jump && lead == kLead && every == 8;
                    std::vector<float> ahead;
                    auto ask = [&](uint64_t t_us) { return jump ? jumps(t_us) : sweep(t_us); };
                    const auto r = driveRun(o, kHubSet, plans[pi], kTicks, ask, every, lead, UINT64_MAX, UINT64_MAX,
                                            strip ? 4000 : SIZE_MAX, &ahead);
                    // Continuous position, velocity and acceleration: every ceiling on the executed sum.
                    const Peaks pk = fdPeaks(r.sum);
                    CHECK(pk.v <= std::max(kHubSet.vmax, own.v) + kFdV);
                    CHECK(pk.a <= std::max(kHubSet.amax, own.a) + kFdA);
                    CHECK(pk.j <= std::max(kHubSet.jmax, own.j) + kFdJ);
                    CHECK(pk.lo >= 0.0f); CHECK(pk.hi <= 1.0f);
                    if (pi != 0 || jump) continue;
                    // At rest: all of 0.02 at 5 Hz, the ceilings' share at 100 Hz (0.95 of the jerk
                    // ceiling over 100 Hz and its fade, 1.4e-4), and the period follows the drive.
                    CHECK(r.eff[240 - kE] == doctest::Approx(0.02f).epsilon(1e-3));
                    CHECK(r.eff[2650 - kE] == doctest::Approx(1.42e-4f).epsilon(0.02));
                    CHECK(r.eff.back() == doctest::Approx(0.02f).epsilon(1e-3));
                    for (const size_t d : periodsOf(std::vector<float>(r.osc.begin() + 2560, r.osc.begin() + 2750), 0))
                        CHECK(d == doctest::Approx(10).epsilon(0.11));
                    for (const size_t d : periodsOf(std::vector<float>(r.osc.begin() + 5100, r.osc.end()), 0))
                        CHECK(d == doctest::Approx(200).epsilon(0.01));
                    if (!strip) continue;
                    // The strip on the way down predicts the heads it later renders: the drive
                    // lands past the strip and, falling, only raises the budget past the lead.
                    REQUIRE(ahead.size() == 128);
                    for (size_t k = 0; k < 128; ++k) CHECK(std::fabs(r.osc[4000 - kE + k] - ahead[k]) <= 1e-6f);
                }
            }
        }
    }
}

TEST_CASE("oscillator driven: an amplitude step slews over one fade; a step down lands by its stamp") {
    const Limits L{5.0f, 300.0f, 300000.0f};
    auto steps = [](uint64_t t_us) { return Ask{12.0f, t_us >= 1000 * kMs && t_us < 2000 * kMs ? 0.02f : 0.004f}; };
    Osc o; o.set(driven());
    const auto r = driveRun(o, L, restPlan(0.5f, 3000), 2700, steps, 20, kLead);
    auto eff = [&](size_t tick) { return r.eff[tick - Osc::kPlanEdge]; };
    CHECK(eff(999) == doctest::Approx(0.004f).epsilon(1e-3));
    CHECK(eff(1075) > 0.006f);
    CHECK(eff(1075) < 0.018f);
    CHECK(eff(1150) == doctest::Approx(0.02f).epsilon(1e-3));
    CHECK(eff(1849) == doctest::Approx(0.02f).epsilon(1e-3));
    CHECK(eff(2000) == doctest::Approx(0.004f).epsilon(1e-3));
    // No jump: no step steeper than the envelope's B-spline over the 0.016 step (0.75 / 50 a tick).
    float step = 0.0f;
    for (size_t i = 1; i < r.eff.size(); ++i) step = std::max(step, std::fabs(r.eff[i] - r.eff[i - 1]));
    CHECK(step <= 0.016f * 0.75f / 50.0f * 1.01f);
    const Peaks pk = fdPeaks(r.sum);
    CHECK(pk.v <= L.vmax); CHECK(pk.a <= L.amax); CHECK(pk.j <= L.jmax);
}

TEST_CASE("oscillator driven: input loss fades it to rest; the drive back fades in from the trough") {
    const Limits L{5.0f, 300.0f, 300000.0f};
    auto ask = [](uint64_t) { return Ask{15.0f, 0.02f}; };
    Osc o; o.set(driven());
    // A sample every 20 ms to 1 s (the last at 980 ms), again from 2.5 s.
    const auto r = driveRun(o, L, restPlan(0.5f, 3400), 3100, ask, 20, kLead, 1000, 2500);
    constexpr size_t kE = Osc::kPlanEdge;
    const size_t quiet = 980 + size_t(Osc::kDriveQuietUs / kMs);   // nothing asked past it
    CHECK(r.eff[1300 - kE] == doctest::Approx(0.02f).epsilon(1e-3));
    CHECK(r.eff[quiet - 75 - kE] > 0.0f);
    CHECK(r.eff[quiet - 75 - kE] < 0.02f);
    for (size_t i = quiet; i < 2300; ++i) { CHECK(r.osc[i - kE] == 0.0f); CHECK(r.eff[i - kE] == 0.0f); }
    size_t first = 2300 - kE;
    while (first < r.osc.size() && std::fabs(r.osc[first]) <= 1e-6f) ++first;
    REQUIRE(first < r.osc.size());
    CHECK(first + kE >= 2500);
    CHECK(first + kE <= 2510);
    CHECK(r.osc[first] < 0.0f);
    CHECK(r.eff.back() == doctest::Approx(0.02f).epsilon(1e-3));
    const Peaks pk = fdPeaks(r.sum);
    CHECK(pk.v <= L.vmax); CHECK(pk.a <= L.amax); CHECK(pk.j <= L.jmax);
}

TEST_CASE("oscillator driven: fixed to driven goes through rest") {
    const Limits L{5.0f, 300.0f, 300000.0f};
    const auto plan = restPlan(0.5f, 1900);
    Osc o; o.set(oscAt(10.0f, 0.02f));
    std::array<float, 128> out{};
    std::vector<float> osc, eff, sum;
    constexpr size_t kE = Osc::kPlanEdge;
    for (size_t i = kE; i < 1600; ++i) {
        if (i == 500) o.set(driven());
        if (i >= 500 && i % 20 == 0) REQUIRE(o.drive(i * kMs + kLead, 20.0f, 0.005f));
        o.render(i * kMs, 1000, planAt(plan, i), 128, L, 0.0f, 1.0f, false, out.data());
        osc.push_back(out[0]); eff.push_back(o.amplitudeEffective()); sum.push_back(plan[i] + out[0]);
    }
    size_t rest = 500 - kE;
    while (rest < eff.size() && eff[rest] != 0.0f) ++rest;
    CHECK(rest + kE < 500 + 160);   // one fade
    CHECK(eff.back() == doctest::Approx(0.005f).epsilon(1e-3));
    for (const size_t d : periodsOf(osc, 1000)) CHECK(d == doctest::Approx(50).epsilon(0.03));
    const Peaks pk = fdPeaks(sum);
    CHECK(pk.v <= L.vmax); CHECK(pk.a <= L.amax); CHECK(pk.j <= L.jmax);
}

// ---- continuity under submits in flight (the arbiter's measured 67 mm jump) ----

TEST_CASE("a knot submitted mid-flight never moves the curve under the carriage") {
    Config cfg; cfg.limits = {4.0f, 60.0f, 2000.0f};
    Engine<> e(cfg, 0.2f);
    std::vector<State> s;
    uint64_t t = 0;
    // 250 ms segments arriving every 250 ms, 125 ms ahead of their start, while sampling.
    auto sampleUntil = [&](uint64_t until) { for (; t < until; t += kMs) s.push_back(e.stateAt(0, t)); };
    float target = 0.8f;
    for (int i = 0; i < 12; ++i) {
        const uint64_t start = (i + 1) * 250 * kMs;
        sampleUntil(start - 125 * kMs);
        REQUIRE(e.submit(knotFromSegment(target, 250 * kMs, true, 0.0f, start), t));
        target = target > 0.5f ? 0.2f : 0.8f;
    }
    sampleUntil(t + 600 * kMs);
    float worst_jump = 0.0f;
    for (size_t i = 1; i < s.size(); ++i) {
        const float allowed = std::max(std::fabs(s[i].v), std::fabs(s[i - 1].v)) * 1e-3f + 2e-4f;
        worst_jump = std::max(worst_jump, std::fabs(s[i].p - s[i - 1].p) - allowed);
    }
    CHECK(worst_jump <= 0.0f);
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= cfg.limits.vmax * 1.001f);
    CHECK(pk.a <= cfg.limits.amax * 1.001f);
    CHECK(pk.j <= cfg.limits.jmax * 1.10f);
}

TEST_CASE("a 60 Hz scrub submitted while sampling stays continuous and one behind") {
    Config cfg; cfg.limits = {10.0f, 400.0f, 50000.0f};
    Engine<> e(cfg, 0.1f);
    std::vector<State> s;
    uint64_t t = 0; float p = 0.1f;
    auto sampleUntil = [&](uint64_t until) { for (; t < until; t += kMs) s.push_back(e.stateAt(0, t)); };
    int refused = 0;
    for (int i = 0; i < 90; ++i) {
        if (i < 40) p += 0.015f;
        if (!e.submit(knotFromSample(p, t, 40 * kMs), t)) ++refused;
        sampleUntil(t + 16667);
    }
    sampleUntil(t + 300 * kMs);
    float worst_jump = 0.0f;
    for (size_t i = 1; i < s.size(); ++i) {
        const float allowed = std::max(std::fabs(s[i].v), std::fabs(s[i - 1].v)) * 1e-3f + 2e-4f;
        worst_jump = std::max(worst_jump, std::fabs(s[i].p - s[i - 1].p) - allowed);
    }
    CHECK(worst_jump <= 0.0f);
    CHECK(refused == 0);
    CHECK(s.back().p == doctest::Approx(p).epsilon(1e-3));
}

// ---- spent streams (val-log) --------------------------------------------------
// The arbiter's scrub on the OSSM window: a 150 mm/s ramp, a hold, a 1.5 Hz
// sweep of 60 mm on 400 mm, under its default ceilings (1000 mm/s, 50000
// mm/s^2, 2e6 mm/s^3 normalized). Every knot here trims or rests.

namespace {

struct StreamRun {
    float worst_jump = 0.0f;   // beyond what the velocity carries per tick
    int   refused = 0;
    float worst_lag_ms = 0.0f; // the newest knot's solved time off its authored time, at any submit
    int   worst_lag_at = -1;
    float end_p = 0.0f;
    Peaks pk{};
    int   over = 0;            // PieceOverCeiling reports
};

StreamRun runArbiterScrub(float* out_last = nullptr) {
    Config cfg; cfg.limits = {2.5f, 125.0f, 5000.0f};
    Engine<> e(cfg, 0.5f);
    StreamRun r;
    std::vector<State> s;
    uint64_t t = 0;
    // Drained as it samples: the ring keeps 16.
    auto drainKinds = [&]() {
        Anomaly a;
        while (e.popAnomaly(a)) {
            if (a.kind == uint8_t(AnomalyKind::PieceOverCeiling)) ++r.over;
        }
    };
    auto sampleUntil = [&](uint64_t until) { for (; t < until; t += kMs) { s.push_back(e.stateAt(0, t)); drainKinds(); } };
    float p = 0.5f;
    for (int i = 0; i < 240; ++i) {
        p = i < 40 ? (200.0f + 2.5f * float(i + 1)) / 400.0f
          : i < 60 ? 0.75f
                   : 0.75f + 0.15f * std::sin(9.424778f * float(i - 60) / 60.0f);
        const Knot k = knotFromSample(p, t, 16667);
        if (!e.submit(k, t)) ++r.refused;
        if (const size_t n = e.pending(0)) {
            const Solved& o = e.solved(0, n - 1);
            const float lag = onTime(o) ? 0.0f : std::fabs(float(int64_t(o.corner ? o.head_us : o.t_us) - int64_t(o.base_us))) * 1e-3f;
            if (lag > r.worst_lag_ms) { r.worst_lag_ms = lag; r.worst_lag_at = i; }
        }
        sampleUntil(t + (i % 3 == 2 ? 16 : 17) * kMs);
    }
    sampleUntil(t + 500 * kMs);
    for (size_t i = 1; i < s.size(); ++i) {
        const float allowed = std::max(std::fabs(s[i].v), std::fabs(s[i - 1].v)) * 1e-3f + 2e-4f;
        r.worst_jump = std::max(r.worst_jump, std::fabs(s[i].p - s[i - 1].p) - allowed);
    }
    drainKinds();
    r.pk = peaksOf(s);
    r.end_p = s.back().p;
    if (out_last) *out_last = p;
    return r;
}

}  // namespace

TEST_CASE("a spent 60 Hz stream stays continuous, refuses nothing, drops nothing and tracks") {
    float last = 0.0f;
    const StreamRun r = runArbiterScrub(&last);
    MESSAGE("jump ", r.worst_jump * 400.0f, " mm, refused ", r.refused,
            ", worst lag ", r.worst_lag_ms, " ms at sample ", r.worst_lag_at, ", end ", r.end_p * 400.0f, " mm vs ", last * 400.0f,
            ", range ", r.pk.lo * 400.0f, "..", r.pk.hi * 400.0f, " mm, peaks v ", r.pk.v, " a ", r.pk.a, " j ", r.pk.j, ", over ", r.over);
    CHECK(r.worst_jump <= 0.0f);
    CHECK(r.refused == 0);
    // Samples carry position only (operator ruling 2026-10-08, kin-j6g):
    // a run of samples renders as the fastest legal move to rest on the
    // newest, re-planned as each lands, never a Bezier, never trimmed.
    // A stream faster than its ceilings lands late by what the physics
    // needs, never short: nothing is over a ceiling and nothing reports.
    CHECK(r.worst_lag_ms <= 250.0f);
    CHECK(r.pk.v <= 2.5f * 1.001f);
    CHECK(r.pk.a <= 125.0f * 1.001f);
    CHECK(r.pk.j <= 5000.0f * 1.001f);
    CHECK(r.pk.lo >= -1e-3f);
    CHECK(r.pk.hi <= 1.0f + 1e-3f);
    CHECK(r.over == 0);
    // The chase lands on the last sample once the stream stops.
    CHECK(r.end_p == doctest::Approx(last).epsilon(1e-2));
}

TEST_CASE("a lone far sample from rest is the fastest legal move to it: late, never trimmed, never dropped") {
    Config cfg; cfg.limits = {2.5f, 125.0f, 5000.0f};
    Engine<> e(cfg, 0.5f);
    REQUIRE(e.submit(knotFromSample(0.75f, 0, 16667), 0));
    const Solved o = e.solved(0, 0);
    // Samples carry position only (operator ruling 2026-10-08, kin-j6g):
    // the sample renders as Profile::point from rest to rest on it, which
    // 0.25 of the window in 16.7 ms cannot be, so it lands when the fastest
    // legal move lands (stretched, like a HARD knot) and is never trimmed.
    CHECK(o.hard);
    CHECK(!onTime(o));
    CHECK(o.stretched_s > 0.0f);
    CHECK(knotP(o) == doctest::Approx(0.75f).epsilon(1e-5));
    const auto s = sweep(e, 0, 2000 * kMs);
    float worst_jump = 0.0f, peak = 0.0f;
    for (size_t i = 1; i < s.size(); ++i) {
        const float allowed = std::max(std::fabs(s[i].v), std::fabs(s[i - 1].v)) * 1e-3f + 2e-4f;
        worst_jump = std::max(worst_jump, std::fabs(s[i].p - s[i - 1].p) - allowed);
        peak = std::max(peak, s[i].p);
    }
    int trimmed = 0; Anomaly a;
    while (e.popAnomaly(a)) {
        if (a.kind == uint8_t(AnomalyKind::KnotTrimmed)) ++trimmed;
    }
    MESSAGE("lands ", o.stretched_s * 1000.0f, " ms late, peak ", peak * 400.0f, " mm, jump ", worst_jump * 400.0f);
    CHECK(trimmed == 0);
    CHECK(worst_jump <= 0.0f);
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= cfg.limits.vmax * 1.001f);
    CHECK(pk.a <= cfg.limits.amax * 1.001f);
    CHECK(pk.j <= cfg.limits.jmax * 1.001f);
    CHECK(peak <= 0.75f + 1e-4f);
    CHECK(s.back().p == doctest::Approx(0.75f).epsilon(1e-4));
    CHECK(s.back().v == 0.0f);
}

TEST_CASE("a staircase of segments without end velocities, authored ahead, stays continuous and rests at the top") {
    Config cfg;   // default ceilings
    Engine<> e(cfg, 0.1f);
    for (int k = 1; k <= 5; ++k)
        REQUIRE(e.submit(knotFromSegment(0.1f + 0.15f * float(k), 300 * kMs, false, 0.0f, uint64_t(k - 1) * 300 * kMs), 0));
    const auto s = sweep(e, 0, 2200 * kMs);
    float worst_jump = 0.0f, lo = 1.0f, hi = 0.0f;
    for (size_t i = 1; i < s.size(); ++i) {
        const float allowed = std::max(std::fabs(s[i].v), std::fabs(s[i - 1].v)) * 1e-3f + 2e-4f;
        worst_jump = std::max(worst_jump, std::fabs(s[i].p - s[i - 1].p) - allowed);
        lo = std::min(lo, s[i].p); hi = std::max(hi, s[i].p);
    }
    CHECK(worst_jump <= 0.0f);
    CHECK(lo >= 0.1f - 1e-4f);
    CHECK(hi <= 0.85f + 1e-4f);
    CHECK(s.back().p == doctest::Approx(0.85f).epsilon(1e-4));
    CHECK(std::fabs(s.back().v) < 1e-4f);
}

TEST_CASE("a lone hard stop from rest holds, launches and lands: it never winds up backward") {
    Config cfg;
    Engine<> e(cfg, 0.1f);
    Knot k = knotAt(1500 * kMs, 0.5f, true, 0.0f);
    k.sample = true;   // a live jog
    REQUIRE(e.submit(k, 0));
    const auto s = sweep(e, 0, 1600 * kMs);
    float worst_jump = 0.0f, lo = 1.0f, hi = 0.0f;
    for (size_t i = 1; i < s.size(); ++i) {
        const float allowed = std::max(std::fabs(s[i].v), std::fabs(s[i - 1].v)) * 1e-3f + 2e-4f;
        worst_jump = std::max(worst_jump, std::fabs(s[i].p - s[i - 1].p) - allowed);
        lo = std::min(lo, s[i].p); hi = std::max(hi, s[i].p);
    }
    CHECK(worst_jump <= 0.0f);
    CHECK(lo >= 0.1f - 1e-4f);
    CHECK(hi <= 0.5f + 1e-4f);
    CHECK(s[1500].p == doctest::Approx(0.5f).epsilon(1e-4));
    CHECK(std::fabs(s[1500].v) < 1e-3f);
    CHECK(s[200].p == doctest::Approx(0.1f).epsilon(1e-4));   // holding, not crawling
}

TEST_CASE("a segment with no end velocity and no successor rests at its target; a successor frees it (SPEC 9.6)") {
    Config cfg; cfg.limits = {2.5f, 125.0f, 5000.0f};
    Engine<> e(cfg, 0.0f);
    // 50 mm of 400 in 500 ms, unspecified end velocity, nothing after it.
    REQUIRE(e.submit(knotFromSegment(0.125f, 500 * kMs, false, 0.0f, 0), 0));
    const auto s = sweep(e, 0, 1200 * kMs);
    float peak = 0.0f;
    for (const State& st : s) peak = std::max(peak, st.p);
    CHECK(peak == doctest::Approx(0.125f).epsilon(1e-4));
    CHECK(s.back().p == doctest::Approx(0.125f).epsilon(1e-4));
    CHECK(std::fabs(s[500].v) < 1e-4f);
    CHECK_FALSE(e.isBusy(600 * kMs));
    // The same segment with a successor queued behind it passes through moving.
    Engine<> e2(cfg, 0.0f);
    REQUIRE(e2.submit(knotFromSegment(0.125f, 500 * kMs, false, 0.0f, 0), 0));
    REQUIRE(e2.submit(knotFromSegment(0.25f, 500 * kMs, false, 0.0f, 500 * kMs), 0));
    CHECK(e2.stateAt(0, 500 * kMs).v > 0.05f);
    CHECK(e2.stateAt(0, 1000 * kMs).p == doctest::Approx(0.25f).epsilon(1e-4));
}

// ---- the segments flush (RFC-087, Nucleus val-dz9) ------------------------------

namespace {

// 250 ms of 50 ms segments climbing 0.2 -> 0.3 from t = 0, the last resting.
void queueRamp(Engine<>& e) {
    for (int k = 0; k < 5; ++k)
        REQUIRE(e.submit(knotFromSegment(0.2f + 0.02f * float(k + 1), 50 * kMs, k < 4, 0.4f, uint64_t(k) * 50 * kMs), 0));
}

float worstJump(const std::vector<State>& s) {
    float worst = 0.0f;
    for (size_t i = 1; i < s.size(); ++i) {
        const float allowed = std::max(std::fabs(s[i].v), std::fabs(s[i - 1].v)) * 1e-3f + 2e-4f;
        worst = std::max(worst, std::fabs(s[i].p - s[i - 1].p) - allowed);
    }
    return worst;
}

}  // namespace

TEST_CASE("a rest end the piece reaches decelerating lands at rest on it: never a brake back past it (kin-6da)") {
    Config cfg; cfg.limits = {4.0f, 60.0f, 2000.0f};
    Engine<> e(cfg, 0.2f);
    queueRamp(e);
    const Solved end = e.solved(0, e.pending() - 1);
    CHECK(end.v == 0.0f);
    CHECK(end.a == 0.0f);
    const auto s = sweep(e, 0, 600 * kMs);
    float top = s[0].p, back = 0.0f;
    for (const State& st : s) { top = std::max(top, st.p); back = std::max(back, top - st.p); }
    MESSAGE("lands at " << s.back().p << ", runs back " << back);
    CHECK(back <= 1e-6f);
    CHECK(s.back().p == doctest::Approx(knotP(end)).epsilon(1e-5));
    CHECK(s.back().v == 0.0f);
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= cfg.limits.vmax * 1.001f);
    CHECK(pk.a <= cfg.limits.amax * 1.001f);
    CHECK(pk.j <= cfg.limits.jmax * 1.10f);
    const auto an = drain(e);
    CHECK(countKind(an, AnomalyKind::SettleEngaged) == 0);
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling) == 0);
}

TEST_CASE("free segments streamed late in the span before them pass every through point moving") {
    // A knot with no successor is a rest end until its successor arrives; the
    // successor re-solves it however late in the span it comes (kin-y6e case 1).
    const Config cfg;
    for (const uint64_t lead : {200 * kMs, 100 * kMs, 60 * kMs}) {
        Engine<> e(cfg, 0.1f);
        std::vector<State> s;
        uint64_t t = 0;
        auto sampleUntil = [&](uint64_t until) { for (; t < until; t += kMs) s.push_back(e.stateAt(0, t)); };
        for (int i = 0; i < 5; ++i) {
            const uint64_t start = 300 * kMs + uint64_t(i) * 250 * kMs;
            sampleUntil(start - lead);
            REQUIRE(e.submit(knotFromSegment(0.1f + 0.17f * float(i + 1), 250 * kMs, false, 0.0f, start), t));
        }
        sampleUntil(2000 * kMs);
        float slowest = 1e9f;
        for (int i = 1; i < 5; ++i) slowest = std::min(slowest, std::fabs(s[300 + i * 250].v));
        const Peaks pk = peaksOf(s);
        MESSAGE("lead " << lead / kMs << " ms: slowest through point " << slowest << ", peaks v " << pk.v << " a " << pk.a
                        << " j " << pk.j << ", end " << s.back().p);
        // 60 ms ahead is too late to bend the piece in flight inside jmax: the
        // knot stays the rest end it was rendered as, inside the ceilings.
        if (lead >= 100 * kMs) CHECK(slowest >= 0.2f);
        CHECK(worstJump(s) <= 0.0f);
        CHECK(pk.v <= cfg.limits.vmax * 1.001f);
        CHECK(pk.a <= cfg.limits.amax * 1.001f);
        CHECK(pk.j <= cfg.limits.jmax * 1.001f);
        CHECK(s.back().p == doctest::Approx(0.95f).epsilon(1e-4));
    }
}

TEST_CASE("truncateAfter: a flush 40 ms out drops the queue from there and hands off continuously") {
    Config cfg; cfg.limits = {4.0f, 60.0f, 2000.0f};
    Engine<> e(cfg, 0.2f), twin(cfg, 0.2f);
    queueRamp(e); queueRamp(twin);
    std::vector<State> s = sweep(e, 0, 110 * kMs);
    (void)sweep(twin, 0, 110 * kMs);
    // The seek at 110 ms: every segment starting at or after 150 ms is replaced
    // by one segment back down; the knot AT 150 ms ends the segment that
    // started at 100 ms and stays (RFC-087): it is the hand-off.
    const uint64_t now = 110 * kMs, t_base = 150 * kMs;
    CHECK(e.truncateAfter(t_base, now) == 2);                   // the knots at 200 and 250 ms
    CHECK(e.newest().t_us == t_base);                           // the author's knot at 150 ms
    const float v_base = e.solved(0, e.pending() - 1).v;        // its solved junction velocity
    const size_t kept = e.pending();
    REQUIRE(e.submit(knotFromSegment(0.15f, 300 * kMs, false, 0.0f, t_base), now));
    REQUIRE(e.pending() == kept + 1);
    for (size_t i = 0; i < e.pending(); ++i) {
        const uint64_t t = e.solved(0, i).t_us;
        CHECK(t != 200 * kMs); CHECK(t != 250 * kMs);
    }
    for (uint64_t t = now + kMs; t <= 900 * kMs; t += kMs) s.push_back(e.stateAt(0, t));
    // The curve in flight runs to the new first start: there it is where
    // the queued plan would have been.
    const State old_at_base = twin.stateAt(0, t_base);
    MESSAGE("hand-off p " << s[150].p << " vs queued " << old_at_base.p << ", v " << s[150].v
                      << " vs " << old_at_base.v << ", worst jump " << worstJump(s) << ", end " << s.back().p);
    CHECK(s[150].p == doctest::Approx(old_at_base.p).epsilon(1e-4));
    // Constraint: the knot is a G1 corner; the ramp that rounds its
    // acceleration step runs on the rendered curve around the knot, so the
    // velocity at the knot's instant differs from its angle by the rounding
    // (order |da| * r / 4, r = |da| / jmax), inside the band to the twin.
    CHECK(s[150].v == doctest::Approx(v_base).epsilon(2e-2));
    CHECK(s[150].v == doctest::Approx(old_at_base.v).epsilon(2e-2));
    CHECK(worstJump(s) <= 0.0f);
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= cfg.limits.vmax * 1.001f);
    CHECK(pk.a <= cfg.limits.amax * 1.001f);
    CHECK(pk.j <= cfg.limits.jmax * 1.10f);
    CHECK(s.back().p == doctest::Approx(0.15f).epsilon(1e-4));
    CHECK(std::fabs(s.back().v) < 1e-4f);
    const auto an = drain(e);
    CHECK(countKind(an, AnomalyKind::KnotRefused) == 0);
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling) == 0);
}

TEST_CASE("truncateAfter: a flush at now drops the whole window and hands off at the reaction horizon") {
    Config cfg; cfg.limits = {4.0f, 60.0f, 2000.0f};
    Engine<> e(cfg, 0.2f), twin(cfg, 0.2f);
    queueRamp(e); queueRamp(twin);
    std::vector<State> s = sweep(e, 0, 110 * kMs);
    (void)sweep(twin, 0, 110 * kMs);
    const uint64_t now = 110 * kMs;
    CHECK(e.truncateAfter(now, now) == 3);
    CHECK(e.pending() == 0);
    // Constraint: the hand-off is the horizon, or the knot the horizon falls in
    // the later half of, committed whole (a re-plan never starts a piece shorter
    // than half its span; commitHorizon).
    const uint64_t through_us = twin.solved(0, 0).t_us;
    CHECK((e.newest().t_us == now + cfg.react_us || e.newest().t_us == through_us));
    REQUIRE(e.submit(knotFromSegment(0.15f, 300 * kMs, false, 0.0f, now), now));
    for (uint64_t t = now + kMs; t <= 900 * kMs; t += kMs) s.push_back(e.stateAt(0, t));
    // Through the horizon the curve is the one that was rendering.
    for (uint64_t t = now; t <= now + cfg.react_us; t += kMs)
        CHECK(s[t / kMs].p == twin.stateAt(0, t).p);
    CHECK(worstJump(s) <= 0.0f);
    CHECK(s.back().p == doctest::Approx(0.15f).epsilon(1e-4));
    const auto an = drain(e);
    CHECK(countKind(an, AnomalyKind::KnotRefused) == 0);
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling) == 0);
    // Nothing at or after the time: nothing changes.
    Engine<> idle(cfg, 0.2f);
    queueRamp(idle);
    CHECK(idle.truncateAfter(300 * kMs, 0) == 0);
    CHECK(idle.pending() == 5);
}

TEST_CASE("truncateAfter counts a knot its horizon commit took: a window it empties never reads as unchanged (kin-g1f)") {
    Config cfg; cfg.limits = {4.0f, 60.0f, 2000.0f};
    Engine<> e(cfg, 0.2f);
    queueRamp(e);
    (void)sweep(e, 0, 247 * kMs);
    REQUIRE(e.pending() == 1);
    const Solved last = e.solved(0, 0);
    // The last knot is inside the reaction horizon: the flush commits through
    // it and drops nothing, and the caller re-reads newest() on a count.
    CHECK(e.truncateAfter(247 * kMs, 247 * kMs) == 1);
    CHECK(e.pending() == 0);
    CHECK(e.newest().t_us == last.t_us);
    CHECK(e.newest().p == last.p);
    // A knot the caller times at or before the origin is reached one tick
    // after it (the solver's span floor), never before.
    REQUIRE(e.submit(knotFromSegment(0.25f, 1 * kMs, false, 0.0f, 247 * kMs), 247 * kMs));
    CHECK(e.solved(0, 0).t_us >= last.t_us + kMinSpanUs);
}

// Nucleus val-17u: a travel-window change mid-stream. The frame moved, so the
// curve in flight is restated in it; the knots are window shares and stay.
TEST_CASE("reframe: the pending knots stay and re-solve from the restated curve, continuous, inside the ceilings") {
    Config cfg; cfg.limits = {4.0f, 60.0f, 2000.0f};
    // The new frame: the same millimeters, the window shifted by 0.01 of it.
    // A shift the ceilings cannot close before the next knot trims the whole
    // window toward the restated state (time never gives).
    auto restate = [](const State& s) { return State{s.p - 0.01f, s.v, s.a}; };

    SUBCASE("knots pending") {
        Engine<> e(cfg, 0.2f);
        queueRamp(e);
        (void)sweep(e, 0, 110 * kMs);
        const uint64_t now = 110 * kMs;
        const State at = restate(e.stateAt(0, now));
        const size_t kept = e.pending();
        e.reframe(1.0f, -0.01f, now);
        CHECK(e.pending() == kept);
        CHECK(e.isBusy(now));
        const Solved end = e.solved(0, kept - 1);
        std::vector<State> s{at};
        for (uint64_t t = now + kMs; t <= 600 * kMs; t += kMs) s.push_back(e.stateAt(0, t));
        CHECK(s[1].p == doctest::Approx(at.p + at.v * 1e-3f).epsilon(1e-3));
        CHECK(worstJump(s) <= 0.0f);
        const Peaks pk = peaksOf(s);
        MESSAGE("reseed at v " << at.v << ": peaks v " << pk.v << " a " << pk.a << " j " << pk.j << ", end " << s.back().p);
        CHECK(pk.v <= cfg.limits.vmax * 1.001f);
        CHECK(pk.a <= cfg.limits.amax * 1.001f);
        CHECK(pk.j <= cfg.limits.jmax * 1.10f);
        // The last knot is a rest end: the carriage lands on it, trimmed as the
        // ceilings need, and never runs back (kin-6da).
        CHECK(pk.hi == doctest::Approx(knotP(end)).epsilon(1e-4));
        CHECK(s.back().p == pk.hi);
        CHECK(std::fabs(s.back().v) < 1e-4f);
        const auto an = drain(e);
        CHECK(countKind(an, AnomalyKind::KnotRefused) == 0);
        CHECK(countKind(an, AnomalyKind::PieceOverCeiling) == 0);
    }
    SUBCASE("nothing pending, moving: the brake from the restated state") {
        Engine<> e(cfg, 0.2f);
        queueRamp(e);
        (void)sweep(e, 0, 110 * kMs);
        const uint64_t now = 110 * kMs;
        REQUIRE(e.truncateAfter(now, now) > 0);
        while (e.pending() > 0) REQUIRE(e.truncateAfter(now, now) > 0);
        const State at = restate(e.stateAt(0, now));
        REQUIRE(std::fabs(at.v) > 0.1f);
        e.reframe(1.0f, -0.01f, now);
        CHECK(e.pending() == 0);
        std::vector<State> s{at};
        for (uint64_t t = now + kMs; t <= 400 * kMs; t += kMs) s.push_back(e.stateAt(0, t));
        CHECK(worstJump(s) <= 0.0f);
        const Peaks pk = peaksOf(s);
        CHECK(pk.a <= cfg.limits.amax * 1.001f);
        CHECK(std::fabs(s.back().v) < 1e-4f);
        CHECK_FALSE(e.isBusy(400 * kMs));
        CHECK(e.newest().p == doctest::Approx(s.back().p).epsilon(1e-4));
    }
    SUBCASE("an explicit brake stays explicit: a knot before its end is refused") {
        Engine<> e(cfg, 0.2f);
        queueRamp(e);
        (void)sweep(e, 0, 110 * kMs);
        const uint64_t now = 110 * kMs;
        e.brake(now);
        e.reframe(1.0f, -0.01f, now);
        const uint64_t end = e.newest().t_us;
        REQUIRE(end > now + kMs);
        CHECK_FALSE(e.submit(knotAt(end - kMs / 2, 0.5f), now + kMs));
        CHECK(e.submit(knotAt(end + 100 * kMs, 0.5f), now + kMs));
    }
    SUBCASE("at rest, nothing pending: a hold at the restated position") {
        Engine<> e(cfg, 0.2f);
        e.reframe(1.0f, 0.15f, 10 * kMs);
        CHECK_FALSE(e.isBusy(10 * kMs));
        CHECK(e.stateAt(0, 50 * kMs).p == doctest::Approx(0.35f));
        CHECK(e.stateAt(0, 50 * kMs).v == 0.0f);
    }
}

// Nucleus val-4dt / val-83q: the window dragged 80 mm in 2 mm writes mid-sweep
// on a 320 mm window at the factory set. Re-planned from now, a write inside a
// knot's horizon trimmed that knot to rest on the write's state: the plan ran
// out and back (-336 mm/s) or held a tick at the knot (128 -> 0 -> 90 mm/s).
TEST_CASE("reframe inside a knot's horizon: the curve is kept through it, never out and back, never a held tick (kin-n6jy)") {
    constexpr float kSpan = 320.0f;   // mm
    Config cfg; cfg.limits = {1200.0f / kSpan, 1.0e5f / kSpan, 5.0e6f / kSpan};
    for (uint64_t off = 0; off < 10 * kMs; off += kMs) {
        Engine<> e(cfg, 0.1f);
        constexpr int kSegs = 20;
        const uint64_t first = 120 * kMs;
        float lo = 0.0f;   // the window's low edge, mm
        int sent = 0, writes = 0;
        float hi_mm = -1e9f, back_mm = 0.0f, v_min = 0.0f, v_max = 0.0f, a_max = 0.0f;
        int held = 0;
        State prev{}, prev2{};
        for (uint64_t t = 0; t <= first + 2600 * kMs; t += kMs) {
            while (sent < kSegs && t + 120 * kMs >= first + uint64_t(sent) * 100 * kMs) {
                const float p = 0.1f + 0.04f * float(sent + 1);
                REQUIRE(e.submit(knotFromSegment(p, 100 * kMs, true, sent + 1 < kSegs ? 0.4f : 0.0f,
                                                 first + uint64_t(sent) * 100 * kMs), t));
                ++sent;
            }
            // From mid-sweep, a 4 mm move every 10 ms in two writes a tick apart.
            const uint64_t from = first + 1000 * kMs + off;
            if (t >= from && writes < 40 && ((t - from) % (10 * kMs) == 0 || (t - from) % (10 * kMs) == kMs)) {
                e.reframe(1.0f, -2.0f / kSpan, t);
                lo += 2.0f;
                ++writes;
            }
            const State s = e.stateAt(0, t);
            const float mm = lo + s.p * kSpan;
            if (t >= from) {
                hi_mm = std::fmax(hi_mm, mm);
                back_mm = std::fmax(back_mm, hi_mm - mm);
                v_min = std::fmin(v_min, s.v * kSpan);
            }
            v_max = std::fmax(v_max, std::fabs(s.v));
            a_max = std::fmax(a_max, std::fabs(s.a));
            if (t >= first + 2 * kMs && t < first + 2000 * kMs && std::fabs(prev.v) < 1e-4f &&
                std::fabs(prev2.v) > 0.1f && std::fabs(s.v) > 0.1f)
                ++held;
            prev2 = prev;
            prev = s;
        }
        CAPTURE(off);
        MESSAGE("off " << off / kMs << " ms: back " << back_mm << " mm, slowest " << v_min << " mm/s, peak v "
                       << v_max * kSpan << " mm/s, a " << a_max * kSpan << " mm/s^2, held " << held);
        REQUIRE(writes == 40);
        CHECK(back_mm <= 2e-3f * kSpan);   // kin-554's tolerance
        CHECK(held == 0);
        CHECK(v_max <= cfg.limits.vmax * 1.001f);
        CHECK(a_max <= cfg.limits.amax * 1.001f);
        CHECK(lo + e.stateAt(0, first + 2600 * kMs).p * kSpan == doctest::Approx(80.0f + 0.9f * kSpan).epsilon(1e-4));
    }
}

TEST_CASE("one solve reporting 40 times: every report is drained, none overwritten (kin-a7n9)") {
    // A line at vmax authored at 1.5 vmax: every knot's velocity is clamped
    // and its chord trimmed, two reports a knot.
    Config cfg; cfg.limits = {1.0f, 1000.0f, 1.0e6f};
    Engine<> e(cfg, 0.1f);
    for (int i = 0; i < 20; ++i)
        REQUIRE(e.submit(knotAt(uint64_t(i + 1) * 10 * kMs, 0.1f + 0.01f * float(i + 1), true, 1.5f), 0));
    (void)e.stateAt(0, kMs);   // the one solve
    const auto an = drain(e);
    CHECK(an.size() == 40);
    CHECK(countKind(an, AnomalyKind::EndVelClamped) == 20);
    CHECK(countKind(an, AnomalyKind::KnotTrimmed) == 20);
    REQUIRE_FALSE(an.empty());
    CHECK(an.front().seq == 1);
    for (size_t i = 1; i < an.size(); ++i) CHECK(an[i].seq == an[i - 1].seq + 1);
}

// ---- the solve budget (kin-ys0) -------------------------------------------------

TEST_CASE("solve budget: a bundle over the ceilings renders whole, trimmed on time, as the unbounded engine") {
    // An RFC-087 bundle: 32 segments in one submit burst, most past the
    // ceilings, solved at the next sample. A bounded run renders what an
    // unbounded one does, bit for bit (RFC-108 item 8; solve_budget is not
    // read yet), and every knot keeps its time.
    Config cfg; cfg.limits = {2.0f, 100.0f, 10000.0f};
    REQUIRE(cfg.solve_budget > 0);
    Config unb = cfg; unb.solve_budget = 0;
    Engine<> e(cfg, 0.5f), ref(unb, 0.5f);
    uint64_t at = 0;
    for (int i = 0; i < 32; ++i) {
        at += (i % 3 == 0 ? 90 : 140) * kMs;
        const float p = 0.5f + (i % 2 ? -1.0f : 1.0f) * (0.1f + 0.012f * float(i));
        const Knot k = knotFromSegment(p, uint32_t(at), true, 0.0f, 0);
        REQUIRE(e.submit(k, 0));
        REQUIRE(ref.submit(k, 0));
    }
    for (size_t i = 0; i < 32; ++i) CHECK(onTime(e.solved(0, i)));
    std::vector<State> s, r;
    std::vector<Anomaly> an;
    for (uint64_t t = 0; t <= at + 500 * kMs; t += kMs) {
        s.push_back(e.stateAt(0, t));
        r.push_back(ref.stateAt(0, t));
        Anomaly a;
        while (e.popAnomaly(a)) an.push_back(a);
    }
    float last = 0.0f;
    const int failed = countKind(an, AnomalyKind::PieceOverCeiling, &last);
    CHECK(failed == 0);
    CHECK(countKind(an, AnomalyKind::KnotTrimmed) > 0);
    size_t differ = 0;
    for (size_t i = 0; i < s.size(); ++i) if (std::memcmp(&s[i], &r[i], sizeof(State)) != 0) ++differ;
    CHECK(differ == 0);
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= cfg.limits.vmax * 1.001f);
    CHECK(pk.a <= cfg.limits.amax * 1.001f);
    CHECK(pk.j <= cfg.limits.jmax * 1.001f);
}

// ---- the HARD knot as a point-to-point profile (kin-hnp) -------------------------

namespace {

// A live jog on the 84 mm jog window: 200 mm/s, 200 mm/s^2, 5e6 mm/s^3.
const Limits kJog{200.0f / 84.0f, 200.0f / 84.0f, 5.0e6f / 84.0f};

// The profile sampled on the 1 ms grid, its end included exactly.
std::vector<State> sampled(const Profile& pr) {
    std::vector<State> s;
    for (float t = 0.0f; t < pr.duration(); t += 1e-3f) s.push_back(pr.atSeconds(t));
    s.push_back(pr.atSeconds(pr.duration()));
    return s;
}

}  // namespace

TEST_CASE("a HARD knot from a carriage moving away turns at once and lands at rest on it (the live jog)") {
    // Nucleus "jog is live": the carriage runs away at 0.705 and the jog
    // redirects 0.323 behind it.
    const State s0{0.3946f, 0.705f, -1.13f};
    const float target = 0.3946f - 0.323f;
    float fastest = 0.0f;
    const Profile pr = Profile::point(s0, target, 0, kJog, 0.0f, &fastest);
    REQUIRE(pr.n > 0);
    for (int i = 0; i < pr.n; ++i) CHECK(pr.dt[i] >= 0.0f);
    CHECK(pr.duration() == doctest::Approx(fastest).epsilon(1e-4));
    const auto s = sampled(pr);
    // It reverses within the stop from 0.705 at amax plus the jerk ramp, and
    // never turns back away once it has.
    size_t rev = s.size();
    for (size_t i = 0; i < s.size(); ++i) if (s[i].v < 0.0f) { rev = i; break; }
    REQUIRE(rev < s.size());
    CHECK(float(rev) * 1e-3f <= s0.v / kJog.amax + kJog.amax / kJog.jmax + 1e-3f);
    for (size_t i = rev; i < s.size(); ++i) CHECK(s[i].v <= 1e-6f);
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= kJog.vmax * 1.001f);
    CHECK(pk.a <= kJog.amax * 1.001f);
    CHECK(pk.j <= kJog.jmax * 1.10f);
    CHECK(s.back().p == doctest::Approx(target).epsilon(1e-5));
    CHECK(std::fabs(s.back().v) <= 1e-5f);
    CHECK(std::fabs(s.back().a) <= 1e-4f);

    // Through the solver: a jog sample whose estimated deadline is too early
    // takes the profile's end as its time, unreported, rendered as that
    // profile.
    Knot k = knotFromSample(target, 1000000, 400000);
    k.has_v = true;
    Config cfg; cfg.limits = kJog;
    Solved out[1];
    Workspace ws{};
    int reports = 0;
    solveWindow(s0, 1000000, &k, 1, cfg, out, [&](AnomalyKind, size_t, uint64_t, float, float) { ++reports; }, ws);
    CHECK(out[0].hard);
    CHECK_FALSE(out[0].dropped);
    CHECK(out[0].t_us == Profile::point(s0, target, 1000000, kJog).end_us());
    CHECK(out[0].t_us > k.t_us);
    CHECK(reports == 0);
}

TEST_CASE("a HARD knot ahead of a carriage moving toward it never slows before its brake") {
    const State s0{0.2f, 0.786f, 0.0f};
    const float target = 0.2f + 0.56f;
    const Profile pr = Profile::point(s0, target, 0, kJog);
    REQUIRE(pr.n > 0);
    const auto s = sampled(pr);
    // One deceleration, at the end: from the first sample that decelerates,
    // the velocity only falls, and what is left is the stop from the peak.
    size_t dec = s.size();
    for (size_t i = 0; i < s.size(); ++i) if (s[i].a < -1e-3f * kJog.amax) { dec = i; break; }
    REQUIRE(dec < s.size());
    float vpk = 0.0f;
    for (size_t i = 0; i < dec; ++i) { CHECK(s[i].a >= -1e-3f * kJog.amax); vpk = std::fmax(vpk, s[i].v); }
    for (size_t i = dec + 1; i < s.size(); ++i) CHECK(s[i].v <= s[i - 1].v + 1e-6f);
    const float stop = Profile::brake(State{0.0f, vpk, 0.0f}, 0, kJog).duration();
    CHECK(pr.duration() - float(dec) * 1e-3f <= stop + 2e-3f);
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= kJog.vmax * 1.001f);
    CHECK(pk.a <= kJog.amax * 1.001f);
    CHECK(s.back().p == doctest::Approx(target).epsilon(1e-5));
    CHECK(std::fabs(s.back().v) <= 1e-5f);
}

TEST_CASE("a HARD knot with time to spare: from rest it holds then launches, moving it cruises slower, landing on time") {
    const float target = 0.7f;
    // From rest: the hold comes first and the move lands exactly at 1.2 s.
    const Profile still = Profile::point(State{0.3f, 0.0f, 0.0f}, target, 0, kJog, 1.2f);
    REQUIRE(still.n > 1);
    CHECK(still.jerk[0] == 0.0f);
    CHECK(still.duration() == doctest::Approx(1.2f).epsilon(1e-4));
    CHECK(still.atSeconds(still.dt[0]).p == 0.3f);
    // Moving toward it: never faster than it is going, on time, at rest.
    const State s0{0.3f, 0.4f, 0.0f};
    const Profile moving = Profile::point(s0, target, 0, kJog, 1.2f);
    REQUIRE(moving.n > 0);
    CHECK(moving.duration() == doctest::Approx(1.2f).epsilon(1e-3));
    const auto s = sampled(moving);
    for (const State& x : s) CHECK(x.v <= s0.v + 1e-5f);
    CHECK(s.back().p == doctest::Approx(target).epsilon(1e-5));
    // Past it: it stops beyond it, then comes back.
    const Profile past = Profile::point(State{0.69f, 2.0f, 0.0f}, target, 0, kJog);
    REQUIRE(past.n > 0);
    const auto sp = sampled(past);
    float pmax = 0.0f;
    for (const State& x : sp) pmax = std::fmax(pmax, x.p);
    CHECK(pmax > target);
    CHECK(sp.back().p == doctest::Approx(target).epsilon(1e-5));
    CHECK(peaksOf(sp).a <= kJog.amax * 1.001f);
}

TEST_CASE("a live jog redirected mid-move replaces the move in flight and turns at once") {
    // As Nucleus sends a jog: flush at now (the hand-off is the reaction
    // horizon), then a HARD sample due as soon as possible.
    Config cfg; cfg.limits = kJog;
    Engine<> e(cfg, 0.5f);
    auto jog = [&](float target, uint64_t now) {
        (void)e.truncateAfter(now, now);
        const Knot h = e.newest();
        Knot k = knotFromSample(target, h.t_us > now ? h.t_us : now, 1000);
        k.has_v = true;
        REQUIRE(e.submit(k, now));
    };
    std::vector<State> s;
    jog(0.95f, 0);
    for (uint64_t t = 0; t < 300 * kMs; t += kMs) s.push_back(e.stateAt(0, t));
    const float v_turn = s.back().v;
    REQUIRE(v_turn > 0.25f * kJog.vmax);   // still accelerating away
    jog(0.3f, 300 * kMs);
    CHECK(e.pending() == 1);   // the move in flight was replaced, never queued behind
    for (uint64_t t = 300 * kMs; t <= 2000 * kMs; t += kMs) s.push_back(e.stateAt(0, t));
    size_t rev = s.size();
    for (size_t i = 300; i < s.size(); ++i) if (s[i].v < 0.0f) { rev = i; break; }
    REQUIRE(rev < s.size());
    // The curve runs on, still accelerating, through the reaction horizon;
    // from there the stop at amax after the jerk ramp from +amax to -amax,
    // to the 1 ms grid.
    const float react = float(cfg.react_us) * 1e-6f, v_h = v_turn + kJog.amax * react;
    const float bound = react + v_h / kJog.amax + 2.0f * kJog.amax / kJog.jmax + 3e-3f;
    CHECK(float(rev - 300) * 1e-3f <= bound);
    CHECK(worstJump(s) <= 0.0f);
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= kJog.vmax * 1.001f);
    CHECK(pk.a <= kJog.amax * 1.001f);
    CHECK(s.back().p == doctest::Approx(0.3f).epsilon(1e-4));
    CHECK(std::fabs(s.back().v) < 1e-4f);
    const auto an = drain(e);
    CHECK(countKind(an, AnomalyKind::KnotRefused) == 0);
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling) == 0);
}

// ---- a time-giving knot handed motion over its ceilings (kin-v9z, Nucleus val-hlj) ----

namespace {

// Nucleus's factory sets on its arbiter suite's 100 mm window: the input set
// (1200 mm/s, 100000 mm/s^2, 2e7 mm/s^3) and the jog set (50 mm/s,
// 200 mm/s^2, the same jerk).
const Limits kInput{12.0f, 1000.0f, 2.0e5f};
const Limits kSlowJog{0.5f, 2.0f, 2.0e5f};

// As Nucleus sends a jog: flush at now, then a HARD sample due as soon as
// possible after the newest knot.
void jogTo(Engine<>& e, float target, uint64_t now) {
    (void)e.truncateAfter(now, now);
    const Knot h = e.newest();
    Knot k = knotFromSample(target, h.t_us > now ? h.t_us : now, 1000);
    k.has_v = true;
    REQUIRE(e.submit(k, now));
}

// The bound on anything that starts from s under L: the speed s reaches while
// its acceleration ramps out at jmax, and its acceleration or the ceiling.
Peaks reachOf(const State& s, const Limits& L) {
    Peaks b;
    b.v = std::fabs(s.v) + (s.a * s.v >= 0.0f ? s.a * s.a / (2.0f * L.jmax) : 0.0f) + 1e-3f;
    b.a = std::max(std::fabs(s.a), L.amax) * 1.001f;
    return b;
}

}  // namespace

TEST_CASE("a live jog handed motion its ceilings cannot stop renders as its profile and lands: it never runs away") {
    // Nucleus val-hlj: two stream samples a tick apart, a planner tick, then
    // a Manual jog under the jog set. The state at the hand-off is over every
    // jog ceiling and its stop leaves the window, so no legal move exists.
    // The one-tick render it fell back to ended 2000 times over amax, and the
    // starvation brake from there ran 37 m at 4.7 m/s.
    Config cfg; cfg.limits = kInput;
    Engine<> e(cfg, 0.0f);
    uint64_t now = 1000 * kMs;
    REQUIRE(e.submit(knotFromSample(1.0f, now, 61 * kMs), now));
    (void)e.stateAt(0, now);
    now += kMs;
    REQUIRE(e.submit(knotFromSample(0.5f, now, 61 * kMs), now));
    (void)e.stateAt(0, now);   // the planner's tick between the sample and the jog
    (void)drain(e);
    e.setLimits(kSlowJog);
    jogTo(e, 0.9f, now);
    const Solved o = e.solved(0, 0);
    CHECK(o.hard);
    const State h = o.ramp.s0;   // the hand-off: the reaction horizon on the chase
    REQUIRE(std::fabs(h.v) > kSlowJog.vmax);
    // The profile starts from the chase's acceleration held to the jog's amax:
    // unwound at jmax from the chase's, it gained a^2/2J of speed (kin-554).
    CHECK(std::fabs(h.a) <= kSlowJog.amax);
    const float stop = Profile::brake(h, 0, kSlowJog).end().p;
    REQUIRE(stop > 1.0f);
    const uint64_t end = o.t_us + 100 * kMs;
    const auto s = sweep(e, now, end);
    // The chase in flight keeps its own acceleration up to the hand-off.
    const size_t at = size_t((o.ramp.start_us - now) / kMs);
    REQUIRE(at >= 1);
    const Peaks pk = peaksOf(s);
    Peaks b = reachOf(h, kSlowJog);
    b.a = std::max(std::fabs(s[at - 1].a), kSlowJog.amax) * 1.001f;
    MESSAGE("hand-off v ", h.v, " a ", h.a, ", stop at ", stop, "; peaks v ", pk.v, " a ", pk.a, " p ", pk.lo, "..", pk.hi);
    // The fastest stop the jog's ceilings allow, then the jog: nothing faster
    // than the hand-off can reach, nothing past that stop.
    CHECK(pk.v <= b.v);
    CHECK(pk.a <= b.a);
    CHECK(pk.hi <= stop + 1e-3f);
    CHECK(pk.lo >= -1e-3f);
    CHECK(worstJump(s) <= 0.0f);
    CHECK(s.back().p == doctest::Approx(0.9f).epsilon(1e-4));
    CHECK(s.back().v == 0.0f);
    CHECK_FALSE(e.isBusy(end));
    // Over a ceiling, never silent: reported once.
    float worst = 0.0f;
    CHECK(countKind(drain(e), AnomalyKind::PieceOverCeiling, &worst) == 1);
    CHECK(worst > 1.0f);
}

TEST_CASE("a stream sample under ceilings lowered mid-chase converges to them, reported: it never runs away") {
    // The chase's own way out of the one-tick render: the re-plan converges
    // to the new ceilings at jmax (chaseRun), never undone (kin-h1ii).
    Config cfg; cfg.limits = kInput;
    Engine<> e(cfg, 0.0f);
    uint64_t now = 1000 * kMs;
    REQUIRE(e.submit(knotFromSample(1.0f, now, 61 * kMs), now));
    std::vector<State> s;
    for (uint64_t end = now + 50 * kMs; now < end; now += kMs) s.push_back(e.stateAt(0, now));
    REQUIRE(s.back().v > 0.5f * kInput.vmax);
    (void)drain(e);
    e.setLimits({0.25f * kInput.vmax, kInput.amax, kInput.jmax});
    REQUIRE(e.submit(knotFromSample(0.7f, now, 61 * kMs), now));
    for (uint64_t end = now + 3000 * kMs; now <= end; now += kMs) s.push_back(e.stateAt(0, now));
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= kInput.vmax * 1.001f);
    CHECK(pk.a <= kInput.amax * 1.001f);
    CHECK(pk.hi <= 1.0f + 1e-3f);
    CHECK(worstJump(s) <= 0.0f);
    CHECK(s.back().p == doctest::Approx(0.7f).epsilon(1e-4));
    CHECK(s.back().v == 0.0f);
    CHECK_FALSE(e.isBusy(now));
    const auto an = drain(e);
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling) >= 1);
    CHECK(countKind(an, AnomalyKind::KnotTrimmed) == 0);
}

// ---- ceilings lowered under a moving chase (kin-h1ii) -----------------------------

namespace {

// The least time a jerk-limited change of velocity takes from (v0, a0) to
// (vt, 0) under |a| <= A and |j| <= J, in closed form: the bound a
// convergence is held to. An entry acceleration past A starts at A.
float changeTime(float v0, float a0, float vt, float A, float J) {
    float u = v0 - vt, b = u >= 0.0f ? -a0 : a0;   // b > 0 already closes the gap
    u = std::fabs(u);
    b = std::fmax(-A, std::fmin(b, A));
    float t = 0.0f;
    if (b > 0.0f && b * b / (2.0f * J) > u) {   // closing too hard: through vt and back
        t = b / J;
        u = b * b / (2.0f * J) - u;
        b = 0.0f;
    }
    const float peak = std::sqrt(J * u + 0.5f * b * b);
    if (peak <= A) return t + (peak - b) / J + peak / J;
    return t + (A - b) / J + (u - (A * A - b * b) / (2.0f * J) - A * A / (2.0f * J)) / A + A / J;
}

// The stop from (v, 0) under A and J, distance.
float stopDistance(float v, float A, float J) {
    return v >= A * A / J ? 0.5f * v * (v / A + A / J) : v * std::sqrt(v / J);
}

struct Lowered {
    int over = 0, silent = 0, refused = 0;
    float late_v = -1e9f, late_a = -1e9f;   // ms past the bound; negative inside it
    bool tight = false, landed = false;
    float a_out = 0.0f, j_out = 0.0f, lo = 1e9f, hi = -1e9f;   // after the horizon, over the caps
};

// A sine stream of samples under random ceilings, lowered at one submit while
// it moves: vmax and amax always, jmax in a third of the runs. Sampled every
// 1 ms, anomalies drained at every sample.
Lowered loweredRun(uint32_t seed) {
    Rng r(seed);
    Config cfg;
    cfg.limits = {r.uni(1.0f, 6.0f), r.uni(20.0f, 200.0f), r.uni(500.0f, 20000.0f)};
    const Limits L0 = cfg.limits;
    const uint64_t period = uint64_t(r.uni(2.0f, 20.0f)) * kMs;
    const uint32_t lat = uint32_t(float(period) * r.uni(1.0f, 4.0f));
    const float amp = r.uni(0.15f, 0.4f), speed = r.uni(0.3f, 1.2f) * L0.vmax, ph = r.uni(0.0f, 6.28f);
    const float w = std::fmin(speed / amp, std::sqrt(L0.amax / amp));
    const uint64_t drop = uint64_t(r.uni(200.0f, 600.0f)) / (period / kMs) * period;
    Limits L1{L0.vmax * r.uni(0.05f, 1.0f), L0.amax * r.uni(0.01f, 1.0f), L0.jmax};
    if (r.pick(3) == 0) L1.jmax *= r.uni(0.3f, 1.0f);
    const float p0 = 0.5f + amp * std::sin(ph);
    Engine<> e(cfg, p0);
    Lowered out;
    // One tick past the horizon: a knot that near is committed through, so
    // the convergence starts by then.
    const uint64_t t0 = drop + cfg.react_us + kMs, stream_end = 1500 * kMs;
    uint64_t covered = 0, last_v = 0, last_a = 0;
    bool reported = false;
    State prev{}, from{};
    float last_p = p0;
    for (uint64_t t = 0;; t += kMs) {
        if (t % period == 0 && t <= stream_end) {
            if (t == drop) e.setLimits(L1);
            last_p = 0.5f + amp * std::sin(ph + w * float(t) * 1e-6f);
            if (!e.submit(knotFromSample(last_p, t, lat), t)) ++out.refused;
        }
        const State s = e.stateAt(0, t);
        Anomaly an;
        while (e.popAnomaly(an))
            if (t >= drop && an.kind == uint8_t(AnomalyKind::PieceOverCeiling)) { reported = true; covered = std::max(covered, an.t_us); }
        if (t == t0) from = s;
        if (t > drop) {
            const bool ov = std::fabs(s.v) > L1.vmax * 1.001f, oa = std::fabs(s.a) > L1.amax * 1.001f;
            const bool oj = std::fabs(s.a - prev.a) / 1e-3f > L1.jmax * 1.01f;
            if (ov) last_v = t;
            if (oa || oj) last_a = t;
            // Reported by the time it renders: a report whose knot lies at or
            // past the sample (a jerk: past the tick before it).
            if (ov || oa || oj) { ++out.over; if (!reported || covered < (ov || oa ? t : t - kMs + 1)) ++out.silent; }
            if (t > t0) {
                out.a_out = std::fmax(out.a_out, std::fabs(s.a) / std::fmax(L0.amax, L1.amax));
                out.j_out = std::fmax(out.j_out, std::fabs(s.a - prev.a) / 1e-3f / std::fmax(L0.jmax, L1.jmax));
            }
            out.lo = std::fmin(out.lo, s.p);
            out.hi = std::fmax(out.hi, s.p);
        }
        prev = s;
        if (t > stream_end + 200 * kMs && !e.isBusy(t)) { out.landed = std::fabs(s.p - last_p) < 1e-3f && s.v == 0.0f; break; }
        if (t > 60000 * kMs) break;
    }
    // The bound: the fastest jerk-limited change from the state at t0, at
    // most at the amax the motion was planned under, into the new speed
    // ceiling, and to rest when the new set's stop from there leaves the
    // window (5 percent of margin), plus the 1 ms grid.
    const float A = std::fmax(L0.amax, L1.amax), J = L1.jmax;
    const float vnear = std::fmax(-L1.vmax, std::fmin(L1.vmax, from.v + from.a * std::fabs(from.a) / (2.0f * J)));
    const float t_box = changeTime(from.v, from.a, vnear, A, J), t_rest = changeTime(from.v, from.a, 0.0f, A, J);
    const float stop = from.p + 0.5f * (from.v + vnear) * t_box + std::copysign(stopDistance(std::fabs(vnear), L1.amax, J), vnear);
    out.tight = stop > 0.05f && stop < 0.95f;
    auto late = [&](uint64_t last, float bound_s) {
        return last ? (float(last) - float(t0) - bound_s * 1e6f - float(kMs)) * 1e-3f : -1e9f;
    };
    out.late_v = late(last_v, t_box);
    out.late_a = late(last_a, out.tight ? t_box : t_rest);
    return out;
}

}  // namespace

TEST_CASE("ceilings lowered under a moving chase converge at the jerk-limited rate and report the excess (kin-h1ii)") {
    // 4/60/2000, there and back from 0.1, 80 samples 10 ms apart at 16.7 ms
    // latency; at sample 20 (2.5 window/s) the ceilings drop to 0.2/2. The
    // trap: an open re-plan's undo kept the chase planned under the old set
    // and restored the anomaly ring, 88 ms over 0.2 window/s, unreported.
    Config cfg; cfg.limits = {4.0f, 60.0f, 2000.0f};
    const Limits low{0.2f, 2.0f, 2000.0f};
    Engine<> e(cfg, 0.1f);
    const uint64_t drop = 200 * kMs, t0 = drop + cfg.react_us + kMs;
    std::vector<State> s;
    std::vector<Anomaly> an;
    uint64_t first_over = 0, last_over = 0, first_report = 0;
    State from{};
    for (int i = 0; i < 80; ++i) {
        const uint64_t t = uint64_t(i) * 10 * kMs;
        if (t == drop) e.setLimits(low);
        REQUIRE(e.submit(knotFromSample(0.1f + 0.4f * (1.0f - std::cos(3.14159f * float(i) / 40.0f)), t, 16667), t));
        for (uint64_t q = t; q < t + 10 * kMs; q += kMs) {
            s.push_back(e.stateAt(0, q));
            for (const Anomaly& x : drain(e)) if (q >= drop) { an.push_back(x); if (!first_report) first_report = q; }
            if (q == t0) from = s.back();
            if (q > drop && (std::fabs(s.back().v) > low.vmax * 1.001f || std::fabs(s.back().a) > low.amax * 1.001f)) {
                if (!first_over) first_over = q;
                last_over = q;
            }
        }
    }
    for (uint64_t q = 800 * kMs; q < 4000 * kMs; q += kMs) s.push_back(e.stateAt(0, q));
    const float bound = changeTime(from.v, from.a, low.vmax, cfg.limits.amax, low.jmax);
    MESSAGE("from v ", from.v, " a ", from.a, ": over until ", last_over / kMs, " ms, bound ", (float(t0) + bound * 1e6f) / 1e3f, " ms");
    REQUIRE(first_over > 0);
    // Reported by the first sample over the new ceilings, never undone.
    CHECK(first_report > 0);
    CHECK(first_report <= first_over);
    float worst = 0.0f;
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling, &worst) >= 1);
    CHECK(worst > 1.0f);
    CHECK(countKind(an, AnomalyKind::KnotTrimmed) == 0);
    CHECK(countKind(an, AnomalyKind::KnotRefused) == 0);
    // Back inside both as fast as jmax allows from the horizon, decelerating
    // at most at the amax the motion was planned under.
    CHECK(float(last_over) <= float(t0) + bound * 1e6f + float(kMs));
    const std::vector<State> rest(s.begin() + long(last_over / kMs) + 1, s.end());
    const Peaks after = peaksOf(rest), all = peaksOf(s);
    CHECK(after.v <= low.vmax * 1.001f);
    CHECK(after.a <= low.amax * 1.001f);
    CHECK(all.a <= cfg.limits.amax * 1.001f);
    CHECK(all.j <= cfg.limits.jmax * 1.001f);
    CHECK(all.lo >= 0.1f - 1e-3f);
    CHECK(all.hi <= 1.0f + 1e-3f);
    CHECK(worstJump(s) <= 0.0f);
    CHECK(s.back().p == doctest::Approx(0.1f + 0.4f * (1.0f - std::cos(3.14159f * 79.0f / 40.0f))).epsilon(1e-4));
    CHECK(s.back().v == 0.0f);
}

TEST_CASE("property: ceilings lowered under a moving chase converge at the jerk-limited rate, every sample over them reported (kin-h1ii)") {
    // 4000 streams (2 to 20 ms apart, 1 to 4 periods of latency) under random
    // ceilings, lowered at one submit: vmax to 5..100 percent, amax to 1..100,
    // jmax to 30..100 in a third. About 1 s on the host.
    int runs = 0, with_over = 0, tight = 0, silent = 0, late_v = 0, late_a = 0, refused = 0, unlanded = 0, a_out = 0, j_out = 0, window = 0;
    float closest = -1e9f;
    for (uint32_t seed = 1; seed <= 4000; ++seed) {
        const Lowered r = loweredRun(seed);
        ++runs;
        with_over += r.over > 0;
        tight += r.tight;
        silent += r.silent > 0;
        late_v += r.late_v > 0.0f;
        late_a += r.late_a > 0.0f;
        refused += r.refused > 0;
        unlanded += !r.landed;
        a_out += r.a_out > 1.001f;
        j_out += r.j_out > 1.01f;
        window += r.lo < -1e-3f || r.hi > 1.0f + 1e-3f;
        closest = std::fmax(closest, std::fmax(r.late_v, r.late_a));
        if (r.silent || r.late_v > 0.0f || r.late_a > 0.0f || r.refused || !r.landed || r.a_out > 1.001f || r.j_out > 1.01f)
            MESSAGE("seed " << seed << ": silent " << r.silent << " late v " << r.late_v << " a " << r.late_a << " ms, refused " << r.refused
                    << " landed " << r.landed << " a/cap " << r.a_out << " j/cap " << r.j_out);
    }
    MESSAGE(runs << " runs, " << with_over << " over the new ceilings after the drop, " << tight << " with the stop inside the window; closest to the bound "
            << closest << " ms; silent " << silent << ", late v " << late_v << " a " << late_a << ", refused " << refused << ", unlanded " << unlanded);
    // Not vacuous: most drops leave the motion over the new ceilings.
    CHECK(with_over > runs / 2);
    // Every sample over the new ceilings is reported by the time it renders.
    CHECK(silent == 0);
    // Inside the new speed ceiling as fast as jmax allows from one tick past
    // the horizon (plus the 1 ms grid); inside amax and jmax as fast too, or,
    // when the new set's stop from there leaves the window, no later than the
    // stop at the amax the motion was planned under.
    CHECK(late_v == 0);
    CHECK(late_a == 0);
    // Never harder than the set the motion was planned under, never out of
    // the window, never a refusal; the chase lands on its last sample.
    CHECK(a_out == 0);
    CHECK(j_out == 0);
    CHECK(window == 0);
    CHECK(refused == 0);
    CHECK(unlanded == 0);
}

TEST_CASE("a stream paused mid-chase, then a jog during the brake: both are profiles, under their ceilings, unreported") {
    // The other ways a HARD knot follows a sample stream: the pause brake
    // (input set) and the return or a jog under override (jog set), timed
    // from the newest knot, which is the brake's end.
    Config cfg; cfg.limits = kInput;
    Engine<> e(cfg, 0.0f);
    uint64_t now = 1000 * kMs;
    REQUIRE(e.submit(knotFromSample(1.0f, now, 61 * kMs), now));
    std::vector<State> s;
    for (uint64_t end = now + 50 * kMs; now < end; now += kMs) s.push_back(e.stateAt(0, now));
    REQUIRE(s.back().v > 0.5f * kInput.vmax);
    REQUIRE(e.brake(now));
    e.setLimits(kSlowJog);
    jogTo(e, 0.2f, now + kMs);
    for (uint64_t end = now + 5000 * kMs; now <= end; now += kMs) s.push_back(e.stateAt(0, now));
    const Peaks pk = peaksOf(s);
    CHECK(pk.v <= kInput.vmax * 1.001f);
    CHECK(pk.a <= kInput.amax * 1.001f);
    CHECK(pk.hi <= 1.0f + 1e-3f);
    CHECK(worstJump(s) <= 0.0f);
    CHECK(s.back().p == doctest::Approx(0.2f).epsilon(1e-4));
    CHECK(s.back().v == 0.0f);
    const auto an = drain(e);
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling) == 0);
    CHECK(countKind(an, AnomalyKind::KnotRefused) == 0);
}

// ---- a script with velocities renders as its author's cubics (kin-7jd) ------------

namespace {

struct ScriptRun {
    double v_err_max = 0.0, v_err_first = 0.0, v_peak = 0.0, a_jump = 0.0;   // a_jump: largest acceleration change in 1 ms
    int dips = 0, refused = 0, trimmed = 0, failed = 0;
};

// A 1.3 s sine of 0.3 of the window as Phosphor sends a funscript: a segment
// per 100 ms knot with the PCHIP slope as its end velocity, each submitted
// 250 ms before its start, under the 84 mm rig's ceilings. The rendered
// velocity is compared on the 1 ms grid with the derivative of the script's
// own PCHIP curve; v_err_max after the first span, v_err_first in it (the
// carriage starts at rest with no acceleration, the first cubic does not: the
// lead ramp carries the step, kin-tt8).
// open: the knots carry no end velocity (the renderer solves the angles).
ScriptRun runPchipSine(bool open) {
    Config cfg; cfg.limits = {1000.0f / 84.0f, 50000.0f / 84.0f, 1.0e7f / 84.0f};
    Engine<> e(cfg, 0.5f);
    const double period = 1300.0, step = 100.0, amp = 0.3;
    const int n = int(5 * period / step);
    std::vector<double> t(n), p(n), m(n, 0.0);
    for (int i = 0; i < n; ++i) { t[i] = i * step; p[i] = 0.5 + amp * std::sin(6.283185307 * t[i] / period); }
    for (int i = 1; i + 1 < n; ++i) {
        const double a = (p[i] - p[i - 1]) / step, b = (p[i + 1] - p[i]) / step;
        if (a * b <= 0.0) continue;
        m[i] = 2.0 / (1.0 / a + 1.0 / b);   // Fritsch-Carlson on equal spacing (per ms)
    }
    auto pchipV = [&](double ms) {   // window units per second
        for (int i = 1; i < n; ++i) {
            if (ms > t[i]) continue;
            const double h = t[i] - t[i - 1], s = (ms - t[i - 1]) / h;
            const double d00 = 6 * s * s - 6 * s, d10 = 3 * s * s - 4 * s + 1, d01 = -6 * s * s + 6 * s, d11 = 3 * s * s - 2 * s;
            return (d00 * p[i - 1] + d10 * h * m[i - 1] + d01 * p[i] + d11 * h * m[i]) / h * 1000.0;
        }
        return 0.0;
    };
    ScriptRun r;
    std::vector<float> v;
    double a_prev = 0.0;
    int next = 1;
    const uint64_t end = uint64_t(t[n - 1]) * kMs;
    for (uint64_t now = 0; now <= end; now += kMs) {
        while (next < n && uint64_t(t[next - 1]) * kMs <= now + 250 * kMs) {
            const Knot k = knotFromSegment(float(p[next]), uint32_t(step) * kMs, !open, open ? 0.0f : float(m[next] * 1000.0),
                                           uint64_t(t[next - 1]) * kMs);
            if (!e.submit(k, now)) ++r.refused;
            ++next;
        }
        const State st = e.stateAt(0, now);
        if (now) r.a_jump = std::fmax(r.a_jump, std::fabs(double(st.a) - a_prev));
        a_prev = st.a;
        v.push_back(st.v);
        Anomaly a;
        while (e.popAnomaly(a)) {
            if (a.kind == uint8_t(AnomalyKind::KnotTrimmed)) ++r.trimmed;
            if (a.kind == uint8_t(AnomalyKind::PieceOverCeiling)) ++r.failed;
        }
    }
    for (size_t i = 0; i < v.size(); ++i) {
        const double err = std::fabs(v[i] - pchipV(double(i)));
        r.v_peak = std::fmax(r.v_peak, std::fabs(pchipV(double(i))));
        if (i < size_t(step)) r.v_err_first = std::fmax(r.v_err_first, err);
        else r.v_err_max = std::fmax(r.v_err_max, err);
    }
    // A dip: inside a run of one sign, |v| falls and rises again by more
    // than 2 percent of where it was.
    for (size_t i = 2; i + 2 < v.size(); ++i) {
        const float a = v[i - 2], b = v[i], c = v[i + 2];
        if (a * c <= 0.0f || a * b <= 0.0f) continue;
        if (std::fabs(b) < 0.98f * std::fabs(a) && std::fabs(c) > std::fabs(b) + 0.02f * std::fabs(a)) ++r.dips;
    }
    return r;
}

}  // namespace

TEST_CASE("a PCHIP script renders as its author's curve; with no velocities its through points are G2") {
    const ScriptRun au = runPchipSine(false);
    const ScriptRun g2 = runPchipSine(true);
    MESSAGE("authored: v error " << au.v_err_max << " (" << 100.0 * au.v_err_max / au.v_peak << " % of peak " << au.v_peak
            << "), first span " << au.v_err_first << "; open: v error " << g2.v_err_max << ", a step " << g2.a_jump);
    // An authored velocity is the knot's angle.
    CHECK(au.v_err_max <= 0.02 * au.v_peak);
    CHECK(au.v_err_first <= 0.02 * au.v_peak);
    CHECK(au.dips == 0);
    CHECK(au.refused == 0);
    CHECK(au.trimmed == 0);
    CHECK(au.failed == 0);
    // No velocities: every inner knot of the sine is a through point or a
    // crest; the through points are G2 by their solved angle and the crests
    // take the corner ramp, so the acceleration never steps faster than jmax.
    const float jmax = 1.0e7f / 84.0f;
    CHECK(g2.a_jump <= jmax * 1e-3f * 1.001f);
    CHECK(g2.refused == 0);
    CHECK(g2.failed == 0);
}

// The band keeps a piece monotone only at a third (RFC-106 item 3); under
// Pchip the judge reads what a lengthened handle travels backward (kin-ay9).
TEST_CASE("pchip judges monotonicity: a lengthened band-legal piece that overshoots or reverses is over") {
    const handles::Cfg c;
    auto back = [](const handles::Piece& q) {   // backward travel over the chord, sampled
        float top = -1e30f, b = 0.0f;
        for (int k = 0; k <= 20000; ++k) {
            const float x = handles::evalPiece(q, float(k) / 20000.0f).p / q.D;
            if (x > top) top = x; else b = std::fmax(b, top - x);
        }
        return b;
    };
    // The review's pieces: alpha, beta = 3, 0 at a length of 0.5 overshoots
    // its end by 8% of the chord; 3, 3 at 0.4 reverses inside.
    const handles::Piece over{1.0f, 0.5f, 1.5f, 0.0f, 0.5f, 0.5f};
    const handles::Piece rev{1.0f, -0.5f, -1.5f, -1.5f, 0.4f, 0.4f};
    MESSAGE("overshoot " << back(over) << ", reversal " << back(rev) << " of the chord");
    CHECK(back(over) == doctest::Approx(0.08).epsilon(0.01));
    CHECK(back(rev) > 0.05f);
    CHECK(handles::monoOver(over, c) == doctest::Approx(1.0f + back(over)).epsilon(1e-4));
    CHECK(handles::monoOver(rev, c) == doctest::Approx(1.0f + back(rev)).epsilon(1e-4));
    // At a third the band keeps it monotone; smoothness above 0 and a hold are not judged.
    handles::Piece third = over;
    third.i0 = third.i1 = handles::kThird;
    CHECK(handles::monoOver(third, c) <= 1.0f + handles::kTol);
    handles::Cfg sm;
    sm.smoothness = 1.0f;
    CHECK(handles::monoOver(over, sm) == 0.0f);
    handles::Piece hold = over;
    hold.D = 0.004f; hold.s0 = 0.012f;
    CHECK(handles::monoOver(hold, c) == 0.0f);
}

// RFC-087: a bundle that begins exactly where the queue ends replaces nothing;
// the knot at its first start is the end of a segment that started before it.
// The knot keeps the author's velocity, so the author's corner at every knot
// stays.
TEST_CASE("truncateAfter keeps the knot at its time: a bundle starting where the queue ends changes nothing") {
    Config cfg; cfg.limits = {3.0f, 30.0f, 2000.0f};
    Engine<> e(cfg, 0.2f);
    REQUIRE(e.submit(knotFromSegment(0.4f, 200000, true, 0.5f, 0), 0));
    REQUIRE(e.submit(knotFromSegment(0.6f, 200000, true, 0.5f, 200000), 0));
    (void)e.stateAt(0, 1000);
    CHECK(e.pending(0) == 2);
    CHECK(e.truncateAfter(400000, 1000) == 0);   // the queue ends at 400 ms: nothing after it
    CHECK(e.pending(0) == 2);
    CHECK(e.newest().t_us == 400000);
    CHECK(e.truncateAfter(200000, 1000) == 1);   // after 200 ms: the second span goes, the first knot stays
    CHECK(e.pending(0) == 1);
    CHECK(e.newest().t_us == 200000);
    REQUIRE(e.submit(knotFromSegment(0.7f, 200000, true, 0.0f, 200000), 1000));
    CHECK(e.truncateAfter(300000, 1000) == 1);   // inside the span: the hand-off knot stands at 300 ms
    CHECK(e.newest().t_us == 300000);
    CHECK(e.newest().has_v);
}

// ---- authored cubics against the ceilings (kin-y6e) -----------------------------
// An authored cubic the ceilings refuse renders on the author's clock: its
// handle lengths give first (speed caps them from above, acceleration and jerk
// from below), then the amplitude (the later knot moves toward the earlier).
namespace {
struct SpendRun { int trimmed = 0, failed = 0; float v_peak = 0.0f, a_peak = 0.0f, j_peak = 0.0f; std::vector<float> p, v; };
struct Span { uint64_t start_ms, dur_ms; float p; };
// Streams the spans as the player sends them, each 110 ms before its start, and samples every ms.
template <size_t N>
SpendRun runSpans(const Config& cfg, float p0, const Span (&spans)[N], uint64_t end_ms) {
    Engine<> e(cfg, p0);
    SpendRun r;
    size_t next = 0;
    float a_prev = 0.0f;
    for (uint64_t now = 0; now <= end_ms * kMs; now += kMs) {
        while (next < N && spans[next].start_ms * kMs <= now + 110 * kMs) {
            const Span& s = spans[next++];
            REQUIRE(e.submit(knotFromSegment(s.p, uint32_t(s.dur_ms) * kMs, true, 0.0f, s.start_ms * kMs), now));
        }
        const State st = e.stateAt(0, now);
        r.p.push_back(st.p); r.v.push_back(st.v);
        r.v_peak = std::fmax(r.v_peak, std::fabs(st.v));
        r.a_peak = std::fmax(r.a_peak, std::fabs(st.a));
        if (now) r.j_peak = std::fmax(r.j_peak, std::fabs(st.a - a_prev) / 1e-3f);   // finite difference over 1 ms
        a_prev = st.a;
        Anomaly a;
        while (e.popAnomaly(a)) {
            if (a.kind == uint8_t(AnomalyKind::KnotTrimmed)) ++r.trimmed;
            if (a.kind == uint8_t(AnomalyKind::PieceOverCeiling)) ++r.failed;
        }
    }
    return r;
}
}  // namespace

TEST_CASE("a speed-bound authored fall renders on time inside the ceilings: the handles give first, then the amplitude") {
    // The operator's fall (kin-g5u): 96 mm in 125 ms on a 150 mm window, rest to
    // rest, whose cubic peaks at 1152 mm/s against 1000. A hold follows, then
    // the same stroke again. Speed caps the handle length from above (0.23 of
    // the span), acceleration from below (0.29): no factor is legal, so the
    // bottom gives amplitude toward the top, on time (kin-y6e).
    Config cfg; cfg.limits = {1000.0f / 150.0f, 50000.0f / 150.0f, 5.0e6f / 150.0f};
    const float top = 0.64f;
    const Span spans[] = {{0, 375, top}, {375, 125, 0.0f}, {500, 250, 0.0f}, {750, 375, top}, {1125, 125, 0.0f}, {1250, 250, 0.0f}};
    const SpendRun r = runSpans(cfg, 0.0f, spans, 1600);
    MESSAGE("peak v " << r.v_peak << " of " << cfg.limits.vmax << ", a " << r.a_peak << " of " << cfg.limits.amax << ", bottom "
            << r.p[500] << " at 500 ms and " << r.p[1250] << " at 1250 ms, trimmed " << r.trimmed << ", failed " << r.failed);
    CHECK(r.failed == 0);
    CHECK(r.trimmed >= 1);
    CHECK(r.v_peak <= cfg.limits.vmax * 1.001f);
    CHECK(r.a_peak <= cfg.limits.amax * 1.001f);
    CHECK(r.j_peak <= cfg.limits.jmax * 1.001f);
    // The tops on time and whole, the bottoms on time and trimmed, at rest.
    CHECK(std::fabs(r.p[375] - top) <= 1e-3f);
    CHECK(std::fabs(r.p[1125] - top) <= 1e-3f);
    CHECK(r.p[500] > 0.0f);
    CHECK(r.p[500] < top);
    CHECK(std::fabs(r.v[500]) <= 1e-3f);
    // The holds are holds at the trimmed height: a hold after a trimmed knot moves with it.
    float bulge = 0.0f;
    for (size_t i = 500; i <= 750; ++i) bulge = std::fmax(bulge, std::fabs(r.p[i] - r.p[500]));
    for (size_t i = 1250; i <= 1500; ++i) bulge = std::fmax(bulge, std::fabs(r.p[i] - r.p[1250]));
    CHECK(bulge <= 1e-4f);
    // The second stroke is the same spend, not a growing one.
    CHECK(std::fabs(r.p[1250] - r.p[500]) <= 1e-3f);
}

TEST_CASE("an acceleration-bound authored span renders on time inside the ceilings; jmax at its rest ends trims it") {
    // 35 mm in 60 ms on a 100 mm window from rest: the cubic's acceleration is
    // 583 window/s^2 against 500 (ratio 1.17), its speed and jerk legal.
    // Constraint: the kernel rounds the cubic's acceleration steps at both rest
    // ends at jmax (10 ms each): amplitude gives, on time (kin-y6e). The
    // jerk-optimal profile (no Bezier) covers 0.30 in 60 ms; this renderer,
    // tightening only the ceiling its built piece reads over, reaches 0.18 with
    // jmax binding (kin-1ir), and the floor pins that reach.
    Config cfg; cfg.limits = {1000.0f / 100.0f, 50000.0f / 100.0f, 5.0e6f / 100.0f};
    const Span spans[] = {{0, 60, 0.35f}, {60, 300, 0.35f}, {360, 60, 0.0f}, {420, 300, 0.0f}};
    const SpendRun r = runSpans(cfg, 0.0f, spans, 800);
    MESSAGE("peak v " << r.v_peak << ", a " << r.a_peak << ", j " << r.j_peak << ", top " << r.p[60] << ", bottom " << r.p[420]
            << ", trimmed " << r.trimmed << ", failed " << r.failed);
    CHECK(r.trimmed >= 1);
    CHECK(r.failed == 0);
    CHECK(r.v_peak <= cfg.limits.vmax * 1.001f);
    CHECK(r.a_peak <= cfg.limits.amax * 1.001f);
    CHECK(r.j_peak <= cfg.limits.jmax * 1.001f);
    // The top and the bottom on the author's clock, at rest, the holds flat at
    // the trimmed top and at the bottom (reachable: it never moves).
    const float top = r.p[60];
    CHECK(top < 0.35f - 1e-3f);
    CHECK(top >= 0.175f);
    CHECK(std::fabs(r.v[60]) <= 1e-3f);
    CHECK(std::fabs(r.p[420]) <= 1e-3f);
    CHECK(std::fabs(r.v[420]) <= 1e-3f);
    float bulge = 0.0f;
    for (size_t i = 60; i <= 360; ++i) bulge = std::fmax(bulge, std::fabs(r.p[i] - top));
    for (size_t i = 420; i <= 720; ++i) bulge = std::fmax(bulge, std::fabs(r.p[i]));
    CHECK(bulge <= 1e-3f);
}

TEST_CASE("a sawtooth rise from rest over the speed ceiling renders on time with its top trimmed") {
    // The lab's built-in sawtooth on a 500 mm window: 115 mm per 100 ms span
    // on the rise (15 percent over 1000 mm/s on average), PCHIP end
    // velocities the hub clamps to the ceiling, then a slow fall. The first
    // span starts from rest; the second starts and ends at the ceiling. No
    // handle length makes the rise legal: amplitude gives, time never (kin-y6e).
    Config cfg; cfg.limits = {1000.0f / 500.0f, 50000.0f / 500.0f, 5.0e6f / 500.0f};
    Engine<> e(cfg, 0.2f);
    struct K { uint64_t start_ms, dur_ms; float p, v; };
    const K ks[] = {{0, 100, 0.4308f, 2.0f}, {100, 100, 0.6615f, 1.538f}, {200, 100, 0.7769f, 0.0f}, {300, 100, 0.7192f, -0.577f},
                    {400, 100, 0.6615f, -0.577f}, {500, 100, 0.6038f, -0.577f}, {600, 100, 0.5462f, -0.577f}, {700, 100, 0.4885f, -0.577f}};
    size_t next = 0; int trimmed = 0, failed = 0; float v_peak = 0.0f, p_peak = 0.0f; size_t at_peak = 0;
    std::vector<float> v;
    float p300 = 0.0f, p800 = 0.0f;
    for (uint64_t now = 0; now <= 900 * kMs; now += kMs) {
        while (next < 8 && ks[next].start_ms * kMs <= now + 110 * kMs) {
            const K& k = ks[next++];
            REQUIRE(e.submit(knotFromSegment(k.p, uint32_t(k.dur_ms) * kMs, true, k.v, k.start_ms * kMs), now));
        }
        const State st = e.stateAt(0, now);
        v.push_back(st.v);
        v_peak = std::fmax(v_peak, std::fabs(st.v));
        if (st.p > p_peak) { p_peak = st.p; at_peak = now / kMs; }
        if (now == 300 * kMs) p300 = st.p;
        if (now == 800 * kMs) p800 = st.p;
        Anomaly a;
        while (e.popAnomaly(a)) {
            if (a.kind == uint8_t(AnomalyKind::KnotTrimmed)) ++trimmed;
            if (a.kind == uint8_t(AnomalyKind::PieceOverCeiling)) ++failed;
        }
    }
    // The rise never reverses: no sample on it moves down.
    int reversals = 0;
    for (size_t i = 5; i < 300 && i < v.size(); ++i) if (v[i] < -0.05f) ++reversals;
    MESSAGE("peak v " << v_peak << " of " << cfg.limits.vmax << ", peak p " << p_peak << " at " << at_peak << " ms, trimmed " << trimmed << ", failed " << failed << ", reversals " << reversals << ", top " << p300 << " at 300 ms");
    CHECK(failed == 0);
    CHECK(reversals == 0);
    CHECK(v_peak <= cfg.limits.vmax * 1.001f);
    CHECK(trimmed >= 1);                          // the trim is reported
    CHECK(p300 < 0.7769f - 1e-3f);                // the top gave amplitude, on the author's clock
    CHECK(p_peak <= 0.7769f + 1e-4f);             // and nothing passes the authored top
    // Constraint: rule 5 as written keeps a reachable knot where it is, so the
    // fall's first knot (0.7192 at 400 ms), above the trimmed top, becomes the
    // rendered crest: the curve rises past the top to it, on its time.
    // Acceptance (d) asks the crest at 300 ms; a knot whose chord turns
    // against its authored one after a trim would have to move, which the
    // trim-then-reach case above forbids. Operator ruling owed (kin-y6e).
    CHECK(at_peak > 300);
    CHECK(at_peak <= 400);
    // Its authored angle falls: the crest lies just before it. The render that
    // fits the top against its corner ramps' room keeps the top at 0.693 (was
    // 0.615) and the crest 4.8e-3 above the knot (was 2.1e-3), kin-1h7q.
    CHECK(p_peak <= 0.7192f + 6e-3f);
    // The fall's knots are reachable from the trimmed top: they never move.
    CHECK(std::fabs(p800 - 0.4885f) <= 1e-3f);
}

// ---- a bundle start microseconds off the newest knot (kin-554) -----------------
// Nucleus resolves each bundle's start from the sender's stamp, so a span that
// tiles the previous one in the sender's clock lands a few microseconds early
// or late on the hub's. The factory set on a 100 mm window: 1200 mm/s, 1e5
// mm/s^2, 2e7 mm/s^3.
namespace {
const Limits kFactory{12.0f, 1000.0f, 2.0e5f};

// The reversals of the operator's ADSR play on the hub (2026-10-08): every end
// velocity 0, each span sent 125 ms before its start, flushing from there as
// Nucleus does, its start skewed by skew_us from the newest knot. Returns the
// sampled positions from rest at 0.05.
std::vector<float> reversals(int64_t skew_us) {
    Config cfg; cfg.limits = kFactory;
    Engine<> e(cfg, 0.05f);
    const float ps[] = {0.95f, 0.05f, 0.95f, 0.05f, 0.95f, 0.05f, 0.95f, 0.05f};
    const uint64_t durs[] = {300, 633, 300, 634, 300, 300, 600, 633};
    std::vector<float> p;
    uint64_t newest = 100 * kMs, start = newest;
    size_t next = 0;
    for (uint64_t now = 0; now <= 4500 * kMs; now += kMs) {
        while (next < 8 && start <= now + 125 * kMs) {
            if (next) {
                start = uint64_t(int64_t(newest) + skew_us);
                (void)e.truncateAfter(start, now);
            }
            const Knot k = knotFromSegment(ps[next], uint32_t(durs[next] * kMs), true, 0.0f, start);
            REQUIRE(e.submit(k, now));
            newest = k.t_us;
            start = newest;
            ++next;
        }
        p.push_back(e.stateAt(0, now).p);
    }
    return p;
}
}  // namespace

TEST_CASE("a flush microseconds before the newest knot keeps it: a committed reversal is never re-planned as a brake (kin-554)") {
    // Early by 3 us, truncateAfter committed the reversal it could not drop and
    // returned 0; the submit after it read the committed corner ramp as a
    // starvation brake and re-planned from the horizon, dropping the reversal:
    // the curve ran past 0.95 to 1.29 on the hub.
    for (const int64_t skew : {int64_t(-3), int64_t(-30), int64_t(-900), int64_t(0), int64_t(3)}) {
        const std::vector<float> p = reversals(skew);
        float lo = 1.0f, hi = 0.0f;
        for (float x : p) { lo = std::fmin(lo, x); hi = std::fmax(hi, x); }
        CAPTURE(skew);
        CHECK(hi <= 0.95f + 1e-3f);
        CHECK(lo >= 0.05f - 1e-3f);
    }
}

TEST_CASE("a hold microseconds after a moving knot: its junction stays inside the ceilings and nothing winds up (kin-554)") {
    // A late bundle start becomes a hold (Nucleus's rule for a gap). After a
    // knot authored moving, the hold is a 1 ms piece to rest at the same place,
    // over amax by construction; its end acceleration (3892 window units/s^2 on
    // the rig) handed to the next piece wound up a^2/2J = 38 w/s in its lead
    // ramp and ran the plan to 2.96 windows.
    // As Nucleus's arbiter rig met it: the hold and its successor arrive in
    // the later half of the piece into the moving knot, committed through then.
    // The hold is passed by the fastest legal move toward it (passKnot,
    // kin-traw): nothing renders over a ceiling, so nothing is reported over.
    Config cfg; cfg.limits = kFactory;
    Engine<> e(cfg, 0.2f);
    REQUIRE(e.submit(knotAt(150 * kMs, 0.55f, true, 1.946f), 0));
    std::vector<State> s = sweep(e, 0, 80 * kMs);
    REQUIRE(e.submit(knotAt(150 * kMs + 3, 0.55f, true, 0.0f), 80 * kMs));
    REQUIRE(e.submit(knotAt(418 * kMs + 3, 0.9f, true, 0.0f), 80 * kMs));
    for (size_t i = 0; i < 2; ++i) {
        const Solved& o = e.solved(0, i);
        CAPTURE(i);
        CHECK(std::fabs(o.v) <= kFactory.vmax * (1.0f + handles::kTol));
        CHECK(std::fabs(o.a) <= kFactory.amax * (1.0f + handles::kTol));
    }
    const auto an = drain(e);
    CHECK(countKind(an, AnomalyKind::PieceOverCeiling) == 0);
    for (const State& x : sweep(e, 81 * kMs, 700 * kMs)) s.push_back(x);
    const Peaks pk = peaksOf(s);
    MESSAGE("peak p " << pk.hi << ", peak v " << pk.v);
    CHECK(pk.hi <= 0.9f + 2e-3f);
    CHECK(pk.lo >= 0.2f - 1e-3f);
    CHECK(pk.v <= kFactory.vmax * 1.001f);
    CHECK(pk.a <= kFactory.amax * 1.001f);
}

TEST_CASE("a starvation brake and a HARD move start from an acceleration inside amax (kin-554)") {
    // The state at a knot past amax (a piece no trim makes legal) is never
    // what a stop unwinds: a jerk-limited ramp from a gains a^2/2J of speed.
    const State over{0.5f, 0.0f, 3892.0f};
    const Profile br = Profile::brake(over, 0, kFactory);
    float vpk = 0.0f;
    for (float t = 0.0f; t <= br.duration(); t += 1e-4f) vpk = std::fmax(vpk, std::fabs(br.atSeconds(t).v));
    MESSAGE("brake from a = 3892: peak v " << vpk << ", runs " << br.end().p - over.p);
    CHECK(vpk <= kFactory.amax * kFactory.amax / (2.0f * kFactory.jmax) * 1.01f);
    const Profile pt = Profile::point(over, 0.6f, 0, kFactory);
    REQUIRE(pt.n > 0);
    CHECK(std::fabs(pt.atSeconds(pt.duration()).p - 0.6f) <= 1e-4f);
    CHECK(pt.worstRatio(kFactory, -1e30f, 1e30f) <= 1.001f);
}

TEST_CASE("property: segment streams whose starts miss the newest knot by microseconds stay inside the authored envelope (kin-554)") {
    // The stream as Nucleus feeds it: each span 125 ms before its start, a
    // flush from its start, and a gap before it held at the newest knot. The
    // skews are the jitter between two bundles' clock reads (microseconds) and
    // a sender's clock correction (a millisecond or more).
    const int64_t skews[] = {-1500, -900, -30, -3, 0, 0, 0, 3, 30, 1500, 3000};
    int runs = 0, junction = 0, outside = 0;
    float worst = 0.0f;
    for (uint32_t seed = 1; seed <= 200; ++seed) {
        Rng r(seed);
        Config cfg; cfg.limits = kFactory;
        Engine<> e(cfg, 0.5f);
        std::vector<Knot> ks;
        uint64_t t = 100 * kMs;
        float prev = 0.5f;
        for (int i = 0; i < 24; ++i) {
            Knot k;
            k.t_us = t += uint64_t(r.uni(60.0f, 600.0f)) * kMs;
            const float p = r.pick(4) == 0 ? prev : r.uni(0.05f, 0.95f);
            k.p = p;
            k.has_v = true;
            (void)r.pick(2);   // the seeds' sequences stay as accepted
            ks.push_back(k);
            prev = p;
        }
        // End velocities as the player gives them: 0 at a reversal, a hold and
        // the ends, else the mean chord capped at 1.5 times the lesser.
        for (size_t i = 0; i + 1 < ks.size(); ++i) {
            const float tp = i ? float(ks[i - 1].t_us) : 100e3f, pp = i ? ks[i - 1].p : 0.5f;
            const float a = (ks[i].p - pp) / (float(ks[i].t_us) - tp) * 1e6f;
            const float b = (ks[i + 1].p - ks[i].p) / float(ks[i + 1].t_us - ks[i].t_us) * 1e6f;
            ks[i].v = a * b > 0.0f ? std::copysign(std::fmin(std::fabs(0.5f * (a + b)), 1.5f * std::fmin(std::fabs(a), std::fabs(b))), a) : 0.0f;
        }
        uint64_t newest = 0, start = 100 * kMs, base = 100 * kMs;
        size_t next = 0;
        float lo = 0.5f, hi = 0.5f, plo = 1e9f, phi = -1e9f;
        bool bad = false;
        for (uint64_t now = 0; now <= ks.back().t_us + 400 * kMs; now += kMs) {
            while (next < ks.size() && base <= now + 125 * kMs) {
                const uint64_t dur = ks[next].t_us - base;
                start = next ? uint64_t(int64_t(newest) + skews[r.pick(11)]) : base;
                if (next) (void)e.truncateAfter(start, now);
                if (next && start > newest) REQUIRE(e.submit(knotAt(start, ks[next - 1].p, true, 0.0f), now));
                Knot k = ks[next];
                k.t_us = start + dur;
                REQUIRE(e.submit(k, now));
                for (size_t i = 0; i < e.pending(0); ++i) {
                    const Solved& o = e.solved(0, i);
                    if (std::fabs(o.v) > kFactory.vmax * (1.0f + handles::kTol) || std::fabs(o.a) > kFactory.amax * (1.0f + handles::kTol)) bad = true;
                }
                lo = std::fmin(lo, k.p); hi = std::fmax(hi, k.p);
                newest = k.t_us;
                base = ks[next].t_us;
                ++next;
            }
            const float p = e.stateAt(0, now).p;
            plo = std::fmin(plo, p); phi = std::fmax(phi, p);
        }
        ++runs;
        if (bad) ++junction;
        const float out = std::fmax(lo - plo, phi - hi);
        worst = std::fmax(worst, out);
        if (out > 0.01f) { ++outside; if (outside <= 4) MESSAGE("seed " << seed << ": " << out << " of the window outside [" << lo << ", " << hi << "]"); }
    }
    MESSAGE(runs << " runs: " << junction << " with a solved knot past vmax or amax, " << outside << " outside the envelope by more than 1 percent, worst " << worst);
    CHECK(junction == 0);
    CHECK(outside == 0);
}

// ---- expect: a stream owner's horizon (kin-fdh0) -----------------------------

namespace {

// A staircase of free knots, each submitted lead before its predecessor's
// time (the player's lead), every 1 ms sampled. Knot i of n climbs step on
// from 0.2; knot rev (when >= 0) falls three steps instead. With expect, each
// submit first sets the horizon 500 ms on.
struct Stair {
    std::vector<State> s;
    std::vector<Knot> ks;
    std::vector<Solved> sol;   // every pending knot's solve after every submit
    std::vector<Anomaly> an;
};
Stair stair(bool expect, uint64_t span, uint64_t lead, int n = 8, int rev = -1, uint64_t until_from = 500 * kMs) {
    Config cfg;
    cfg.limits = {3.0f, 100.0f, 10000.0f};
    Engine<> e(cfg, 0.2f);
    Stair r;
    float p = 0.2f;
    for (int i = 0; i < n; ++i) {
        p += (i == rev ? -3.0f : 1.0f) * 0.05f;
        r.ks.push_back(knotAt(500 * kMs + uint64_t(i + 1) * span, p));
    }
    size_t next = 0;
    for (uint64_t t = 0; t < r.ks.back().t_us + 600 * kMs; t += kMs) {
        while (next < r.ks.size() && (next ? r.ks[next - 1].t_us : 500 * kMs) <= t + lead) {
            if (expect) e.expect(t + until_from);
            REQUIRE(e.submit(r.ks[next++], t));
            for (size_t i = 0; i < e.pending(); ++i) r.sol.push_back(e.solved(0, i));
        }
        r.s.push_back(e.stateAt(0, t));
        for (const Anomaly& a : drain(e)) r.an.push_back(a);
    }
    return r;
}

}  // namespace

TEST_CASE("expect: streamed free knots 125 ms ahead pass every same-direction knot at chord speed") {
    for (const uint64_t span : {100 * kMs, 200 * kMs, 400 * kMs}) {
        const float chord = 0.05f / (float(span) * 1e-6f);
        float slow[2] = {1e9f, 1e9f};
        for (const bool expect : {false, true}) {
            const Stair r = stair(expect, span, 125 * kMs);
            // Interior: past the launch from rest, before the last knot.
            for (size_t i = 1; i + 1 < r.ks.size(); ++i) slow[expect] = std::min(slow[expect], r.s[r.ks[i].t_us / kMs].v / chord);
            if (!expect) continue;
            const Peaks pk = peaksOf(r.s);
            CHECK(worstJump(r.s) <= 0.0f);
            CHECK(pk.v <= 3.0f * 1.001f);
            CHECK(pk.a <= 100.0f * 1.001f);
            CHECK(pk.j <= 10000.0f * 1.001f);
            CHECK(pk.lo >= -1e-3f);
            CHECK(pk.hi <= 1.0f + 1e-3f);
            for (const Solved& o : r.sol) { CHECK(std::fabs(o.v) <= 3.0f * 1.001f); CHECK(std::fabs(o.a) <= 100.0f * 1.001f); }
            // The horizon outlives the last knot: it is reached moving and the
            // starvation brake stops the axis past it.
            CHECK(countKind(r.an, AnomalyKind::SettleEngaged) == 1);
            CHECK(std::fabs(r.s.back().v) <= 1e-6f);
        }
        MESSAGE("span " << span / kMs << " ms: slowest interior knot " << slow[0] << " of chord speed at rest ends, " << slow[1] << " expected");
        CHECK(slow[1] >= 0.95f);
    }
}

TEST_CASE("expect: a reversal after a provisional continuation turns on its crest inside the ceilings") {
    for (const uint64_t span : {60 * kMs, 100 * kMs, 200 * kMs, 400 * kMs}) {
        const Stair r = stair(true, span, 125 * kMs, 8, 6);
        const Peaks pk = peaksOf(r.s);
        const float crest = r.ks[5].p;
        MESSAGE("span " << span / kMs << " ms: highest " << pk.hi << " (crest " << crest << "), peaks v " << pk.v << " a " << pk.a << " j " << pk.j);
        // The crest is passed at most kKnotTol past (a trim only lowers it).
        CHECK(pk.hi <= crest + kKnotTol);
        CHECK(worstJump(r.s) <= 0.0f);
        CHECK(pk.v <= 3.0f * 1.001f);
        CHECK(pk.a <= 100.0f * 1.001f);
        CHECK(pk.j <= 10000.0f * 1.001f);
        // kin-554: every solved knot hands on a state inside vmax and amax.
        for (const Solved& o : r.sol) { CHECK(std::fabs(o.v) <= 3.0f * 1.001f); CHECK(std::fabs(o.a) <= 100.0f * 1.001f); }
    }
}

TEST_CASE("expect: a lapsed horizon renders as none, bit for bit") {
    // Set before every submit but already past: each solve renders the newest
    // knot at rest, as without it.
    for (const uint64_t span : {100 * kMs, 400 * kMs}) {
        const Stair none = stair(false, span, 125 * kMs);
        const Stair lapsed = stair(true, span, 125 * kMs, 8, -1, 0);
        CHECK(fingerprint(none.s) == fingerprint(lapsed.s));
    }
}

// ---- the conditioner (kin-quis) -----------------------------------------------
// Constraint: each limit set below is a machine class, never a tuning: the
// conditioner reads only the Limits it is handed.

namespace {

constexpr float kSpanMm = 250.0f;
Limits mmLimits(float v, float a, float j) { return {v / kSpanMm, a / kSpanMm, j / kSpanMm}; }
const Limits kCorpusSet = mmLimits(1200.0f, 1.0e5f, 2.0e7f);   // the gate's corpus machine
const Limits kLinearSet = mmLimits(5000.0f, 1.0e6f, 1.0e9f);   // a linear motor
const Limits kLinear10Set = mmLimits(5.0e4f, 1.0e7f, 1.0e10f);
const Limits kWeakSet = mmLimits(400.0f, 2.0e4f, 4.0e6f);

struct CondSolve {
    std::vector<Solved> out;
    std::vector<Knot> cond;
    size_t moved = 0;
    int trims = 0, over = 0;
};

// One window solved from origin o at o_us, the conditioner on or off.
CondSolve condSolve(const State& o, uint64_t o_us, const std::vector<Knot>& kn, const Limits& L, bool on, uint64_t until = 0) {
    static std::unique_ptr<Workspace> ws(new Workspace());
    Config cfg;
    cfg.limits = L;
    cfg.condition = on;
    CondSolve r;
    r.out.assign(kn.size(), Solved{});
    r.cond.assign(kn.size(), Knot{});
    r.moved = cond::condition(o, o_us, kn.data(), kn.size(), L, std::fmin(0.0f, o.p), std::fmax(1.0f, o.p), kHoldEps, kMinSpanUs, r.cond.data());
    new (ws.get()) Workspace();
    auto rep = [&r](AnomalyKind k, size_t, uint64_t, float, float) {
        r.trims += k == AnomalyKind::KnotTrimmed;
        r.over += k == AnomalyKind::PieceOverCeiling;
    };
    solveWindow(o, o_us, kn.data(), kn.size(), cfg, r.out.data(), rep, *ws, until);
    return r;
}

// Knots alternating mid +- amp / 2 every dt from the first at t0 + dt, at rest
// on each (a vibration as the corpus player sends it).
std::vector<Knot> buzz(uint64_t t0, uint64_t dt, int n, float mid, float amp) {
    std::vector<Knot> k;
    for (int i = 0; i < n; ++i) k.push_back(knotAt(t0 + uint64_t(i + 1) * dt, mid + (i % 2 ? -0.5f : 0.5f) * amp, true, 0.0f));
    return k;
}

// The mean chord between knots [a, b) of p (solved knot_p or conditioned p).
template <class F> float meanChord(size_t a, size_t b, F&& p) {
    float s = 0.0f;
    for (size_t i = a; i < b; ++i) s += std::fabs(p(i) - p(i - 1));
    return s / float(b - a);
}

// The corpus worst-64 window 0 (Kinetic kin-quis): from 123 mm rising at 1193
// mm/s into a 35 mm vibration every 15 ms at the top of the window, then down
// to 0. bandScale scales the vibration about its midline.
struct Win { State o; uint64_t o_us, until; std::vector<Knot> k; };
Win window0(float bandScale = 1.0f) {
    Win w;
    w.o = State{0.4924878776f, 4.772468090f, 2.873393297f};
    w.o_us = 77442000;
    w.until = 77938000;
    const float mid = 0.92f, half = 0.07f * bandScale;
    const uint64_t at[6] = {86, 101, 116, 131, 146, 326};
    const float p[6] = {mid + half, mid - half, mid + half, mid - half, mid + half, 0.0f};
    for (int i = 0; i < 6; ++i) w.k.push_back(knotAt(w.o_us + at[i] * kMs, p[i], true, 0.0f));
    return w;
}

}  // namespace

TEST_CASE("conditioner: reach() is never below what the renderer delivers, at every machine class") {
    // A vibration asked at 1, 1.5, 3 and 7 times reach(): the renderer alone
    // (conditioner off) delivers no more than reach() between reversals.
    float worst = 0.0f;
    for (const Limits& L : {kCorpusSet, kLinearSet, kWeakSet})
        for (const uint64_t dt : {15 * kMs, 20 * kMs, 30 * kMs, 50 * kMs, 80 * kMs, 120 * kMs, 200 * kMs}) {
            const float R = cond::reach(float(dt) * 1e-6f, 0.0f, 0.0f, L);
            if (R <= 2.0f * kHoldEps || R > 0.9f) continue;
            for (const float m : {1.0f, 1.5f, 3.0f, 7.0f}) {
                const auto k = buzz(1000 * kMs, dt, 12, 0.5f, std::fmin(0.95f, m * R));
                const CondSolve r = condSolve(State{0.5f, 0.0f, 0.0f}, 1000 * kMs, k, L, false);
                const float got = meanChord(2, k.size() - 1, [&](size_t i) { return r.out[i].knot_p; });
                worst = std::fmax(worst, got / R);
                CHECK(got <= R * (1.0f + handles::kTol));
            }
        }
    MESSAGE("rendered over reach(), worst " << worst);
}

TEST_CASE("conditioner: a window whose every run the ceilings reach is passed bit for bit") {
    int windows = 0, solvedKnots = 0;
    for (uint32_t seed = 1; seed <= 400; ++seed) {
        Rng r(seed * 7919u);
        const Limits sets[4] = {kCorpusSet, kLinearSet, kLinear10Set, kWeakSet};
        const Limits L = sets[r.pick(4)];
        std::vector<Knot> k;
        float p = r.uni(0.2f, 0.8f), dir = r.pick(2) ? 1.0f : -1.0f;
        const State o{p, 0.0f, 0.0f};
        uint64_t t = 0;
        const int n = 3 + r.pick(20);
        for (int i = 0; i < n; ++i) {
            const uint64_t dt = uint64_t(r.uni(15.0f, 400.0f) * 1000.0f);
            t += dt;
            const float room = dir > 0.0f ? 1.0f - p : p;
            const float d = std::fmin(room, 0.9f * r.uni(0.0f, 1.0f) * cond::reach(float(dt) * 1e-6f, 0.0f, 0.0f, L));
            p += dir * d;
            dir = -dir;
            k.push_back(knotAt(t, p, true, 0.0f));
        }
        const CondSolve on = condSolve(o, 0, k, L, true), off = condSolve(o, 0, k, L, false);
        CHECK(on.moved == 0);
        ++windows;
        for (size_t i = 0; i < k.size(); ++i, ++solvedKnots) {
            const Solved &a = on.out[i], &b = off.out[i];
            CHECK(a.t_us == b.t_us);
            CHECK(std::memcmp(&a.p, &b.p, sizeof(float)) == 0);
            CHECK(std::memcmp(&a.v, &b.v, sizeof(float)) == 0);
            CHECK(std::memcmp(&a.a, &b.a, sizeof(float)) == 0);
            CHECK(std::memcmp(&a.knot_p, &b.knot_p, sizeof(float)) == 0);
            CHECK(std::memcmp(&a.share, &b.share, sizeof(float)) == 0);
        }
    }
    MESSAGE(windows << " windows, " << solvedKnots << " knots: conditioner on and off equal");
}

TEST_CASE("garbage knot streams stay inside every ceiling and the window, conditioned or not, bounded in time and reported (kin-traw)") {
    // NaN and infinite targets and angles, duplicate, out-of-order, 0, 1 us
    // and sub-tick spaced times, long gaps, targets far outside the window,
    // absurd rates and angles, a full timeline, alternating extremes, samples,
    // live jogs and rest-if-last knots mixed, at every machine class, the
    // conditioner off and on, trim_max 1, 0.5 and 0.25. Runs 480 on are
    // segment streams the way Nucleus's arbiter feeds them: a start more than
    // one tick past the newest knot first gets a v = 0 hold knot there. Jerk is
    // judged on the 1 ms grid too (kin-icew), allowing what a step under
    // kStepS (ends match, engine_piece.hpp) reads beside a ramp at jmax.
    // Every knot of a window is rendered by at most kOnceAfter passes of the
    // runs a passed knot re-renders and kSlackCap + 2 of its own run: no solve
    // renders more knots than that bound, whatever it is handed (kin-4eco).
    double worstMs = 0.0;
    const uint64_t perSolve = uint64_t(kOnceAfter + kSlackCap + 2) * kWindowKnots;
    uint64_t worstKnots = 0, worstWindows = 0;
    bool overBound = false;
    auto timed = [&](auto&& f) {
        const stats::Counters c0 = stats::g;
        const auto t0 = std::chrono::steady_clock::now();
        f();
        worstMs = std::max(worstMs, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        const uint64_t dk = stats::g.pass_knots - c0.pass_knots, dw = stats::g.windows - c0.windows;
        if (dk > worstKnots) { worstKnots = dk; worstWindows = dw; }
        overBound = overBound || dk > dw * perSolve;
    };
    int runs = 0, refused = 0, trimmed = 0, over = 0, violations = 0, outside = 0, jerky = 0;
    for (uint32_t run = 0; run < 720; ++run) {
        const bool segs = run >= 480;
        const uint32_t seed = (segs ? run - 480 : run) / 2 + 1;
        Rng r(seed * 2246822519u + (segs ? 0x9e3779b9u : 0u));
        const Limits sets[4] = {kCorpusSet, kLinearSet, kLinear10Set, kWeakSet};
        Config cfg;
        cfg.limits = sets[seed % 4];
        cfg.condition = run % 2 != 0;
        const float trims[3] = {1.0f, 0.5f, 0.25f};
        cfg.trim_max = trims[((segs ? run - 480 : run) / 8) % 3];
        cfg.smoothness = r.pick(2) ? 0.0f : r.uni(0.0f, 1.0f);
        const float p0 = r.pick(5) ? r.uni(0.0f, 1.0f) : r.uni(-0.5f, 1.5f);
        auto e = std::make_unique<Engine<>>(cfg, p0);
        const float lo = std::fmin(0.0f, p0), hi = std::fmax(1.0f, p0);
        uint64_t newest = 0, next = 60 * kMs;
        float newest_p = p0;
        Peaks pk;
        std::vector<State> s;
        for (uint64_t now = 0; now <= 2500 * kMs; now += kMs) {
            // Each segment sent 60 ms before its start, 5 to 300 ms long; a
            // fifth start after a gap, a fifth a few microseconds late.
            while (segs && now + 60 * kMs >= next) {
                const uint64_t start = std::max(next, now + kMs);
                if (start >= newest + kMs) {
                    timed([&] { if (e->submit(knotAt(start, newest_p, true, 0.0f), now)) newest = start; else ++refused; });
                }
                Knot k = knotAt(start + uint64_t(r.uni(5.0f, 300.0f) * 1000.0f), r.uni(0.0f, 1.0f));
                const int vk = r.pick(6);
                if (vk == 1) { k.has_v = true; k.v = 0.0f; }
                if (vk == 2) { k.has_v = true; k.v = r.uni(-1.0f, 1.0f) * cfg.limits.vmax; }
                timed([&] { if (e->submit(k, now)) { newest = k.t_us; newest_p = k.p; } else ++refused; });
                const int g = r.pick(5);
                next = k.t_us + (g == 0 ? uint64_t(r.uni(2.0f, 400.0f) * 1000.0f) : g == 1 ? uint64_t(r.uni(1.0f, 3000.0f)) : 0);
            }
            if (!segs && r.pick(4) == 0) {
                const int kind = r.pick(12);
                const int count = kind == 9 ? 100 : 1 + r.pick(3);
                for (int c = 0; c < count; ++c) {
                    Knot k;
                    const uint64_t base = std::max(newest, now);
                    switch (kind) {
                        case 0: k.t_us = base + 1; break;                                     // 1 us after
                        case 1: k.t_us = newest; break;                                       // a duplicate time
                        case 2: k.t_us = newest > 5000 ? newest - 5000 : 0; break;            // out of order
                        case 3: k.t_us = base + uint64_t(r.uni(1.0f, 3.0f) * 1000.0f); break; // absurd rate
                        case 10: k.t_us = base + uint64_t(r.uni(1.0f, 20.0f)); break;         // sub-tick
                        case 11: k.t_us = base + uint64_t(r.uni(300.0f, 3000.0f) * 1000.0f); break; // a long gap
                        default: k.t_us = base + uint64_t(r.uni(5.0f, 300.0f) * 1000.0f); break;
                    }
                    const int pk_kind = r.pick(8);
                    k.p = pk_kind == 0 ? std::numeric_limits<float>::quiet_NaN()
                        : pk_kind == 1 ? std::numeric_limits<float>::infinity()
                        : pk_kind == 2 ? r.uni(-10.0f, 10.0f)
                        : pk_kind == 3 ? float(c % 2)                                         // alternating extremes
                        : r.uni(0.0f, 1.0f);
                    const int vk = r.pick(8);
                    if (vk == 1) { k.has_v = true; k.v = 0.0f; }
                    if (vk == 2) { k.has_v = true; k.v = r.uni(-1e6f, 1e6f); }
                    if (vk == 3) { k.has_v = true; k.v = std::numeric_limits<float>::quiet_NaN(); }
                    if (vk == 4) k.sample = true;
                    if (vk == 5) { k.sample = true; k.has_v = true; k.v = 0.0f; }
                    if (vk == 6) k.rest_if_last = true;
                    if (vk == 7) { k.has_v = true; k.v = r.uni(-2.0f, 2.0f) * cfg.limits.vmax; }
                    timed([&] { if (e->submit(k, now)) newest = std::max(newest, k.t_us); else ++refused; });
                }
            }
            State st;
            timed([&] { st = e->stateAt(0, now); });
            s.push_back(st);
            Anomaly an;
            while (e->popAnomaly(an)) { trimmed += an.kind == uint8_t(AnomalyKind::KnotTrimmed); over += an.kind == uint8_t(AnomalyKind::PieceOverCeiling); }
        }
        pk = peaksOf(s);
        ++runs;
        const bool bad = pk.v > cfg.limits.vmax * 1.001f || pk.a > cfg.limits.amax * 1.001f;
        const bool out = pk.lo < lo - 1e-3f || pk.hi > hi + 1e-3f;
        const bool jerk = pk.j > cfg.limits.jmax * (1.0f + handles::kTol + kStepS / handles::kTick);
        violations += bad;
        outside += out;
        jerky += jerk;
        if (bad || out || jerk) MESSAGE((segs ? "segments seed " : "seed ") << seed << (cfg.condition ? " conditioned" : "") << ": peaks v " << pk.v / cfg.limits.vmax << " a " << pk.a / cfg.limits.amax << " j " << pk.j / cfg.limits.jmax << " of the ceilings, range " << pk.lo << ".." << pk.hi << " of " << lo << ".." << hi);
    }
    MESSAGE(runs << " runs: " << refused << " knots refused, " << trimmed << " trimmed, " << over << " PieceOverCeiling, " << jerky << " over jmax; worst call "
            << worstMs << " ms, " << worstKnots << " knots rendered over " << worstWindows << " solves (bound " << perSolve << " a solve)");
    CHECK(violations == 0);
    CHECK(outside == 0);
    CHECK(jerky == 0);
    CHECK(trimmed > 0);
    CHECK(worstMs < 2000.0);
    CHECK_FALSE(overBound);
}

TEST_CASE("conditioner predictability: more asked never renders less, a nudge never jumps, a steady vibration never pumps") {
    // Vibration amplitude: the mean second difference of knots 0..4 over 2
    // (an alternation of peak to peak A reads A; a trend reads 0).
    auto vib = [](auto&& p) { float m = 0.0f; for (size_t q = 1; q <= 3; ++q) m += std::fabs(p(q + 1) - 2.0f * p(q) + p(q - 1)); return m / 6.0f; };
    for (const bool on : {true, false}) {
        // Monotonic: the vibration of the corpus window 0 scaled up in steps,
        // then every ceiling scaled up in steps.
        float lastC = -1.0f, lastS = -1.0f, dropC = 0.0f, dropS = 0.0f;
        for (int i = 1; i <= 20; ++i) {
            const Win w = window0(0.05f * float(i));
            const CondSolve r = condSolve(w.o, w.o_us, w.k, kCorpusSet, on, w.until);
            const float c = vib([&](size_t q) { return r.cond[q].p; }), s = vib([&](size_t q) { return r.out[q].knot_p; });
            if (lastC >= 0.0f) { dropC = std::fmax(dropC, lastC - c); dropS = std::fmax(dropS, lastS - s); }
            lastC = c; lastS = s;
        }
        float lastL = -1.0f, lastLS = -1.0f, dropL = 0.0f, dropLS = 0.0f;
        for (int i = 0; i <= 20; ++i) {
            const float f = 1.0f + 0.1f * float(i);
            const Win w = window0();
            const CondSolve r = condSolve(w.o, w.o_us, w.k, Limits{kCorpusSet.vmax * f, kCorpusSet.amax * f, kCorpusSet.jmax * f}, on, w.until);
            const float c = vib([&](size_t q) { return r.cond[q].p; }), s = vib([&](size_t q) { return r.out[q].knot_p; });
            if (lastL >= 0.0f) { dropL = std::fmax(dropL, lastL - c); dropLS = std::fmax(dropLS, lastLS - s); }
            lastL = c; lastLS = s;
        }
        // Continuous: one knot nudged 0.01 mm or 1 ms, or every ceiling 1 percent.
        const Win w0 = window0();
        const CondSolve ref = condSolve(w0.o, w0.o_us, w0.k, kCorpusSet, on, w0.until);
        float jumpC = 0.0f, jumpS = 0.0f;
        auto compare = [&](const CondSolve& r) {
            for (size_t q = 0; q < ref.out.size(); ++q) {
                jumpC = std::fmax(jumpC, std::fabs(r.cond[q].p - ref.cond[q].p));
                jumpS = std::fmax(jumpS, std::fabs(r.out[q].knot_p - ref.out[q].knot_p));
            }
        };
        for (size_t q = 0; q < w0.k.size(); ++q)
            for (const int nudge : {0, 1, 2}) {
                Win w = window0();
                if (nudge == 0) w.k[q].p += 0.01f / kSpanMm;
                if (nudge == 1) w.k[q].t_us += kMs;
                if (nudge == 2 && q > 0) w.k[q].t_us -= kMs;
                compare(condSolve(w.o, w.o_us, w.k, kCorpusSet, on, w.until));
            }
        for (const float f : {0.99f, 1.01f})
            compare(condSolve(w0.o, w0.o_us, w0.k, Limits{kCorpusSet.vmax * f, kCorpusSet.amax * f, kCorpusSet.jmax * f}, on, w0.until));
        // Steady: 40 reversals of a 70 mm vibration every 15 ms keep one amplitude.
        const auto k = buzz(1000 * kMs, 15 * kMs, 40, 0.5f, 0.28f);
        const CondSolve r = condSolve(State{0.5f, 0.0f, 0.0f}, 1000 * kMs, k, kCorpusSet, on);
        float cmin = 1e9f, cmax = 0.0f, smin = 1e9f, smax = 0.0f;
        for (size_t q = 2; q + 1 < k.size(); ++q) {
            const float c = std::fabs(r.cond[q].p - r.cond[q - 1].p), s = std::fabs(r.out[q].knot_p - r.out[q - 1].knot_p);
            cmin = std::fmin(cmin, c); cmax = std::fmax(cmax, c); smin = std::fmin(smin, s); smax = std::fmax(smax, s);
        }
        MESSAGE(std::string(on ? "conditioner on" : "conditioner off") << ": vibration scaled up, worst drop conditioned " << dropC * kSpanMm << " mm, rendered " << dropS * kSpanMm
                << " mm; ceilings scaled up, worst drop conditioned " << dropL * kSpanMm << " mm, rendered " << dropLS * kSpanMm << " mm; nudged, conditioned moves "
                << jumpC * kSpanMm << " mm, rendered " << jumpS * kSpanMm << " mm; steady vibration, conditioned chord " << cmin * kSpanMm << ".." << cmax * kSpanMm
                << " mm, rendered " << smin * kSpanMm << ".." << smax * kSpanMm << " mm");
        if (on) {
            CHECK(dropC <= 1e-5f);
            CHECK(dropL <= 1e-5f);
            CHECK(jumpC * kSpanMm <= 3.0f);
            CHECK(cmax - cmin <= 1e-5f);
        }
    }
}
