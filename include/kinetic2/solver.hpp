// kinetic2/solver.hpp -- the lookahead solver: the handle renderer
// (handles.hpp) over every pending knot, a corner ramp where two pieces meet
// in different accelerations, and the HARD point move
// Constraints:
// - Time never gives: every knot is reached at its own time, or one tick
//   after the knot before it when it was authored closer (kMinSpanUs, the
//   floor of every span). A knot the ceilings cannot reach moves toward its
//   predecessor in position only (handles::nudge), reported KnotTrimmed
//   with the share of its chord kept. Angles are capped at what their spans
//   stop and a trimmed knot's angle at its trimmed chord (kin-88m), so the
//   whole trim is legal for speed, acceleration and the window. A knot
//   whose fitted piece is still over a ceiling or the window (a G1 knot
//   whose corner ramp has no room included) is passed at its time wherever
//   the fastest legal move toward it is (passKnot), and the knots after it
//   render from there (kin-traw; jerk too, kin-icew: smooth over fast): a
//   new render while the window's passes are within kOnceAfter, past that
//   built from the pass over the render that passed it (kin-4eco).
//   Only a HARD knot (a live jog, or the tail of a run the pass cap stopped)
//   may land after its time, at the end of Profile::point.
// - Every position a knot asks is held to the window 0..1 first.
// - Every run's end state is stoppable: the brake, HARD move or chase that
//   follows it is legal.
// - Every built piece is judged as the 1 ms grid reads it (the piece, its
//   lead and start correction, the steps beside it, the last knot's brake);
//   nothing over a ceiling is silent. A built piece over a ceiling tightens
//   that ceiling alone for the next pass, from what the render reads of it.
// - A window is rendered whole from the origin: the origin is the render's
//   first knot, its angle the live velocity (never clamped), so a re-plan
//   from mid-flight keeps the velocity exactly and the piece build carries
//   the acceleration (engine_piece.hpp).
// - The renderer's knobs are Config's (smoothness, handle_floor, trim_max);
//   solve_budget is not read yet: every run renders its whole window, and
//   the bound owed is a resumable slice, bit-identical (Valence RFC-108
//   item 8, kin-tnv), never a cut window.
// - A knot's solved state (where the next piece, a starvation brake and a
//   re-plan start) is inside vmax and amax, whatever the piece into it did
//   (emitRun, kin-554); a chase knot its convergence passes keeps the
//   convergence's state (chaseRun), reported.
// - A knot whose two pieces differ in acceleration by more than jmax * kStepS
//   carries a corner ramp at jmax: centered on the knot, ending on it into a
//   flat span, starting on it out of one. Its Solved state is then the ramp's
//   end, where the next piece starts.
// - Float throughout (the P4 has no double FPU).
// - The K2T_* lines are trace hooks (trace.hpp), nothing unless a build
//   defines them.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "conditioner.hpp"
#include "engine_piece.hpp"
#include "handles.hpp"
#include "profile.hpp"
#include "types.hpp"

namespace kinetic2 {

inline constexpr float    kHoldEps   = 0.005f;   // a chord this small is a hold, window units
inline constexpr uint64_t kMinSpanUs = 1000;     // one tick, the floor of every span
inline constexpr float    kIllegal   = 1e30f;    // a ratio for an illegal profile
inline constexpr float    kKnotTol   = 1e-3f;    // a corner ramp passes its knot this near, window units
inline constexpr int      kWalkBack  = 6;        // rounds a corner ramp's walk-back may take to settle

// ---- the solved knot ---------------------------------------------------------
// Where and when the curve passes the knot, with what velocity and acceleration.
struct Solved {
    uint64_t t_us = 0;
    float    p = 0.0f, v = 0.0f, a = 0.0f;
    float    share = 1.0f;       // the share of the chord kept by a trim
    float    stretched_s = 0.0f; // a HARD knot's seconds past its time; else 0
    float    worst = 0.0f;       // the incoming piece's worst ceiling ratio
    bool     clamped = false;    // an authored velocity was held to vmax (reported once)
    uint64_t base_us = 0;        // the authored time
    bool     pin_v = false, pin_a = false;   // always false; ABI fields
    bool     dropped = false;    // always false: a knot is never dropped; ABI field
    bool     infeasible = false; // the incoming piece is over a ceiling after the whole trim
    float    i0 = handles::kThird, i1 = handles::kThird;   // the incoming piece's handle lengths
    float    a_in = 0.0f;        // the end acceleration the incoming piece is matched to
    float    knot_p = 0.0f;      // where the curve passes the knot at its time: authored, or trimmed
    bool     missed = false;     // the corner ramp passes the knot off its render (knot_p is where)
    // The piece into this knot starts on the corner ramp's exit with no
    // acceleration step (Piece::bezier exact): a step under kStepS beside a
    // ramp at jmax reads over jmax on the 1 ms grid (kin-rfw7).
    bool     exact_start = false;
    // The piece into this knot keeps its handle lengths (Piece::bezier keep):
    // matched to its end accelerations it left a ceiling or the window.
    bool     keep_lengths = false;
    // HARD junction: `ramp` is the whole move, Profile::point from the state
    // before the knot, landing at rest on it at t_us. CORNER: the piece ends at
    // head (head_us) and `ramp` carries the jerk-limited step; t_us / p / v / a
    // are then the ramp's END, where the next piece starts.
    bool     hard = false;
    bool     corner = false;
    uint64_t head_us = 0;
    State    head{};
    Profile  ramp{};
};

inline constexpr size_t kWindowKnots = 64;   // a longer window renders in runs; the knot at a cut is an end

// The renderer's scratch, owned by the caller (one per axis). Never a static:
// two engines on two tasks would share it. Never thread_local: ESP-IDF carves
// it out of every task's stack (kin-6tz). Never on the motion task's stack.
// Sized for the origin, a window and the provisional successor (renderRun).
struct Workspace {
    handles::HKnot k[kWindowKnots + 2];
    uint64_t       t_us[kWindowKnots + 2];   // each knot's time, one tick past the one before
    float          built[kWindowKnots + 2];  // each built piece's worst ratio on the 1 ms grid
    float          vax[kWindowKnots + 2];    // the same over speed, acceleration and the window alone
    // Per knot and ceiling (v, a, j): the ratio that asked its last
    // tightening (the passes before this one) and the worst one this pass.
    float          last[kWindowKnots + 2][3];
    float          ask[kWindowKnots + 2][3];
    // The share each was asked under (the render's, before this pass tightens).
    float          lastSl[kWindowKnots + 2][3];
    float          askSl[kWindowKnots + 2][3];
    Piece          pc[kWindowKnots + 2];     // each knot's built piece this pass (emitRun), the pass loop's
    JudgeMemo      memo;   // kept across solves: its key holds every input
    int            passes = 0;   // the render passes this window has taken (solveWindow)
    Knot           cond[kWindowKnots];   // a run as conditioned (Config::condition)
};

// ---- HARD --------------------------------------------------------------------
// The fastest move from s to rest on the knot (Profile::point); the knot's
// time is its own, or the profile's end when that is later (a live jog,
// unreported). Always that profile, even over a ceiling or past the window:
// from a state its ceilings cannot stop inside (a jog handed motion planned
// under a faster set) it is still the fastest stop they allow, flagged
// infeasible for the report. Never rendered at its authored time instead: one
// tick out, that render ended thousands of times over amax and the starvation
// brake from there ran away (kin-v9z, Nucleus val-hlj). False only for a full
// profile, which point() never builds (it needs at most eleven phases).
inline bool hardKnot(const State& s, uint64_t s_us, const Knot& K, const handles::Cfg& c, Solved& o) {
    const uint64_t avail = K.t_us > s_us ? K.t_us - s_us : 0;
    float fastest = 0.0f;
    const Profile pr = Profile::point(s, K.p, s_us, c.lim, float(avail) * 1e-6f, &fastest);
    if (pr.n < 0) return false;
    const float within = pr.worstRatio(c.lim, -1e30f, 1e30f);
    const float ratio = pr.worstRatio(c.lim, c.lo, c.hi) >= 1e29f ? std::fmax(within, 1.0f + 2.0f * handles::kTol) : within;
    const State end = pr.n > 0 ? pr.atSeconds(pr.duration()) : State{s.p, 0.0f, 0.0f};
    o = Solved{};
    o.base_us = K.t_us;
    o.t_us = pr.end_us() > K.t_us ? pr.end_us() : K.t_us;
    o.stretched_s = uint64_t(fastest * 1e6f) > avail + 1 ? float(o.t_us - K.t_us) * 1e-6f : 0.0f;
    // Where the profile lands: the knot, or its own end when float bisection
    // misses it, so the boundary never steps.
    o.p = std::fabs(end.p - K.p) <= 1e-5f ? K.p : end.p;
    o.knot_p = K.p; o.hard = true; o.ramp = pr; o.worst = ratio;
    o.infeasible = !(ratio <= 1.0001f);
    return true;
}

// Whether the fastest stop from s keeps inside the ceilings and the window:
// then every profile from s (a brake, Profile::point, a chase) does.
inline bool stoppable(const State& s, const handles::Cfg& c) {
    return Profile::inside(s, c.lim) && Profile::brake(s, 0, c.lim).worstRatio(c.lim, c.lo, c.hi) <= 1.0f + handles::kTol;
}

// A knot no fitted piece from s reaches inside the ceilings and the window:
// the fastest legal move from s toward it (Profile::point, at rest on it no
// earlier than t_us), passed at t_us wherever that move is. On time,
// legal from a stoppable s, the knot trimmed to where it is passed (kin-traw).
inline void passKnot(const State& s, uint64_t s_us, const Knot& K, uint64_t t_us, const handles::Cfg& c, Solved& o) {
    Profile pr = Profile::point(s, K.p, s_us, c.lim, float(t_us - s_us) * 1e-6f);
    if (pr.n < 0) pr = Profile::brake(s, s_us, c.lim);
    const State x = pr.at(t_us);
    o = Solved{};
    o.base_us = K.t_us;
    o.t_us = t_us;
    o.p = std::fabs(x.p - K.p) <= 1e-5f && x.v == 0.0f && x.a == 0.0f ? K.p : x.p;
    o.v = x.v; o.a = x.a;
    o.knot_p = o.p; o.hard = true; o.ramp = pr;
    o.worst = pr.worstRatio(c.lim, c.lo, c.hi);
    o.infeasible = !(o.worst <= 1.0001f);
}

// ---- the piece the engine renders --------------------------------------------
// From state s at s_us into solved knot k. A HARD knot is its whole profile,
// which starts where the knot was solved from: an origin moved along it (the
// reaction horizon) is on the same curve.
inline Piece buildPiece(const State& s, uint64_t s_us, const Solved& k, const Limits& L, JudgeMemo* m = nullptr) {
    Piece q;
    if (k.hard) {
        q = Piece::profile(k.ramp);
        q.end_us = k.t_us;
    } else if (k.corner) {
        q = Piece::bezier(s_us, s, k.head_us, State{k.head.p, k.head.v, k.a_in}, k.i0, k.i1, L, k.exact_start, k.keep_lengths, m);
        q.has_tail = true;
        q.tail = k.ramp;
        q.end_us = k.t_us;
    } else {
        q = Piece::bezier(s_us, s, k.t_us, State{k.p, k.v, k.a_in}, k.i0, k.i1, L, k.exact_start, k.keep_lengths, m);
    }
    return q;
}

// The rendered piece q from u = ua on (de Casteljau): the same curve, so a
// piece built from a corner's exit stays on the render (its handle lengths
// as shares of the shorter span, its start angle the curve's there).
inline handles::Piece tailOf(const handles::Piece& q, float ua) {
    const float t1 = q.i0 * q.T, t2 = q.T - q.i1 * q.T, p1 = q.s0 * t1, p2 = q.D - q.s1 * q.i1 * q.T;
    auto lerp = [ua](float a, float b) { return a + (b - a) * ua; };
    const float tb = lerp(t1, t2), tc = lerp(t2, q.T), te = lerp(tb, tc), tf = lerp(lerp(0.0f, t1), tb);
    const float pb = lerp(p1, p2), pc = lerp(p2, q.D), pe = lerp(pb, pc), pf = lerp(lerp(0.0f, p1), pb);
    handles::Piece r = q;
    r.T = q.T - lerp(tf, te);
    r.D = q.D - lerp(pf, pe);
    if (!(r.T > 0.0f)) return q;
    const float t0 = q.T - r.T, p0 = q.D - r.D;
    r.i0 = (te - t0) / r.T;
    r.i1 = (q.T - tc) / r.T;
    r.s0 = te > t0 ? (pe - p0) / (te - t0) : q.s0;
    return r;
}

// ---- the corner ramp ---------------------------------------------------------
// The ramp at jmax that replaces the acceleration step at a G1 knot of the
// rendered curve (qL into the knot, qR out of it): from the curve's state h1
// before the knot to its acceleration h2 after, the split bisected until the
// ramp gains the curve's velocity, so the pieces on both sides stay on the
// rendered curve. False when no split lands it.
inline bool rampOnCurve(const handles::Piece& qL, const handles::Piece& qR, float jmax,
                        float& h1, float& h2, handles::Eval& eL, handles::Eval& eR) {
    auto at = [&](float f) {
        float Tr = std::fabs(handles::aStartOf(qR) - handles::aEndOf(qL)) / jmax;
        for (int it = 0; it < 4; ++it) {
            eL = handles::evalPiece(qL, handles::solveU(qL, qL.T - f * Tr));
            eR = handles::evalPiece(qR, handles::solveU(qR, (1.0f - f) * Tr));
            Tr = std::fabs(eR.a - eL.a) / jmax;
        }
        h1 = f * Tr;
        h2 = (1.0f - f) * Tr;
        eL = handles::evalPiece(qL, handles::solveU(qL, qL.T - h1));
        eR = handles::evalPiece(qR, handles::solveU(qR, h2));
        return eL.v + Tr * 0.5f * (eL.a + eR.a) - eR.v;
    };
    float lo = 0.0f, hi = 1.0f;
    const bool up = at(lo) > 0.0f;
    if ((at(hi) > 0.0f) == up) return false;
    for (int it = 0; it < 14; ++it) {
        const float mid = 0.5f * (lo + hi);
        if ((at(mid) > 0.0f) == up) lo = mid; else hi = mid;
    }
    at(0.5f * (lo + hi));
    return true;
}

// The jerk-limited step at knot o from aL, the acceleration the built piece
// into it ends in, to aR, the next piece's start. The piece then ends at the
// ramp's start, before the knot, which moves its end acceleration: rounds of
// the walk-back settle it, and the ramp starts from the head's own end
// state. With the rendered pieces (qL, qR) the ramp is rampOnCurve's;
// without them, or when that finds no split, it is centered on the knot (a
// ramp longer than planned ends past its plan while it fits). The ramp keeps
// to half of what remains of each span (from st_us, and tr_us after the
// knot); one that does not fit leaves the step.
// Settled: the ramp from the head's own end passes the knot within kKnotTol,
// or no further off than its plan (a flat knot's turn lands on its height).
// Once two heads end on either side of their plans the walk-back steps by
// false position inside that bracket. An unsettled on-curve ramp gives way to
// the centered one; an unsettled centered walk-back keeps the round whose head
// ends nearest its plan, with that planned ramp: it passes the knot, and the
// acceleration step left at the head is judged by renderRun (kin-1ir).
// from_flat: the ramp starts on the knot; into_flat: it ends on it (a hold
// stays a hold). A ramp whose speed leaves vmax leaves the step, judged and
// reported with the piece after it: unwinding a step too large for jmax gains
// up to aL^2 / 2 jmax of speed (kin-jsw1).
inline void cornerAt(Solved& o, float aL, float aR, bool from_flat, bool into_flat, const State& st,
                     uint64_t st_us, uint64_t tr_us, const Limits& L, JudgeMemo* m,
                     const handles::Piece* qL = nullptr, const handles::Piece* qR = nullptr) {
    if (std::fabs(aR - aL) <= L.jmax * kStepS) return;
    uint64_t r_us = 0, h_us = 0, use_us = 0;
    State w;
    float jr = 0.0f;
    const float a_in0 = o.a_in, aL0 = aL, aR0 = aR;
    float h1 = 0.0f, h2 = 0.0f;
    handles::Eval eL, eR;
    // Only a piece built near the rendered curve (its end acceleration within
    // a fifth of amax of the curve's) hands the ramp the curve's state; a
    // re-plan from the live state is not on it and takes the knot's ramp.
    bool on_curve = !into_flat && !from_flat && qL && qR
                    && std::fabs(aL - handles::aEndOf(*qL)) <= 0.2f * L.amax
                    && rampOnCurve(*qL, *qR, L.jmax, h1, h2, eL, eR);
    // The ramp on the curve matches its velocity only: one that misses the
    // knot's position by more than kKnotTol takes the knot's centered ramp,
    // which passes the knot exactly.
    if (on_curve) {
        const float jr = (eR.a - eL.a) / (h1 + h2);
        const float at_knot = o.p - qL->D + eL.p + eL.v * h1 + 0.5f * eL.a * h1 * h1 + jr * h1 * h1 * h1 / 6.0f;
        if (std::fabs(at_knot - o.p) > kKnotTol) on_curve = false;
    }
    for (;;) {
        aL = aL0;
        aR = aR0;
        float aP = aL, jP = 0.0f, aH = aL, best = INFINITY;
        float ap = 0.0f, fp = 0.0f, an = 0.0f, fn = 0.0f;   // the bracket: heads ending above / below their plan
        State bw;
        uint64_t br_us = 0, bh_us = 0;
        for (int it = 0; it < (on_curve ? 1 : kWalkBack); ++it) {
            if (on_curve) {
                h_us = uint64_t(h1 * 1e6f + 0.5f);
                r_us = h_us + uint64_t(h2 * 1e6f + 0.5f);
                aL = eL.a;
                aR = eR.a;
            } else {
                r_us = uint64_t(std::fabs(aR - aL) / L.jmax * 1e6f + 0.5f);
                h_us = into_flat ? r_us : from_flat ? 0 : r_us / 2;
            }
            if (r_us == 0 || 2 * (h_us + kMinSpanUs) > o.t_us - st_us || 2 * (r_us - h_us + kMinSpanUs) > tr_us) { o.a_in = a_in0; return; }
            const float Tr = float(r_us) * 1e-6f, h = float(h_us) * 1e-6f;
            const float j = (aR - aL) / Tr;
            w.a = aL;
            if (on_curve) {
                w.v = eL.v;
                w.p = o.p - qL->D + eL.p;
            } else {
                // Through the knot at its velocity (into_flat: ends at rest on it,
                // so a hold stays a hold).
                w.v = o.v - aL * h - 0.5f * j * h * h;
                w.p = o.p - w.v * h - 0.5f * aL * h * h - j * h * h * h / 6.0f;
            }
            // A flat knot where the motion turns is an extremum: the ramp's own
            // turn lands on its height, never past it (a crest on the rail
            // stays in the window). A flat knot the motion passes keeps its
            // position at its time.
            const float disc = aL * aL - 2.0f * j * w.v;
            if (!into_flat && o.v == 0.0f && disc >= 0.0f && (!qL || !qR || qL->D * qR->D <= 0.0f)) {
                const float r = std::sqrt(disc);
                for (const float t : {(-aL - r) / j, (-aL + r) / j})
                    if (t > 0.0f && t < Tr) { w.p += o.p - Profile::step(w, j, t).p; break; }
            }
            aP = aL;
            jP = j;
            aH = aL;
            if (h_us != 0) {
                o.a_in = w.a;
                const Piece head = Piece::bezier(st_us, st, o.t_us - h_us, w, o.i0, o.i1, L, false, o.keep_lengths, m);
                if (head.T > 0.0f) aH = handles::aEndOf(head.q);
            }
            const float res = aH - w.a;   // the head's end past the acceleration it was built to
            if (std::fabs(res) < best) { best = std::fabs(res); bw = w; br_us = r_us; bh_us = h_us; }
            if (std::fabs(res) <= L.jmax * kStepS) break;
            // The next round plans from where this head ends, or by false
            // position once a bracket exists: the plain step can oscillate.
            if (res > 0.0f) { ap = w.a; fp = res; } else { an = w.a; fn = res; }
            aL = fp > 0.0f && fn < 0.0f ? ap - fp * (an - ap) / (fn - fp) : aH;
        }
        aL = aH;
        w.a = aL;
        const uint64_t f_us = uint64_t(std::fabs(aR - aL) / L.jmax * 1e6f + 0.5f);
        use_us = f_us > (on_curve ? r_us : h_us) && 2 * (f_us - h_us + kMinSpanUs) <= tr_us ? f_us : r_us;
        jr = on_curve ? std::fmax(-L.jmax, std::fmin(L.jmax, (aR - aL) / (float(use_us) * 1e-6f)))
                      : (aR - aL) / (float(use_us) * 1e-6f);
        if (into_flat && aR == 0.0f && aL * w.v < 0.0f) {
            // Lands at rest from the head's own end: its velocity and acceleration
            // reach zero together (the planned w can differ from where the head
            // ends when its end acceleration did not match).
            const uint64_t l_us = uint64_t(-2.0f * w.v / aL * 1e6f + 0.5f);
            if (l_us >= h_us && l_us > 0 && std::fabs(aL) <= L.jmax * float(l_us) * 1e-6f * (1.0f + handles::kTol)
                && 2 * (l_us > h_us ? l_us - h_us + kMinSpanUs : 0) <= tr_us) {
                use_us = l_us;
                jr = -aL / (float(l_us) * 1e-6f);
            } else if (use_us > h_us && h_us > 0) {
                // A head ending harder than planned lands only past the knot at
                // jmax, passing the knot still moving. Landing on the knot from
                // its end reads over jmax by what the head missed its plan by
                // (under kStepS: match() leaves that much) and leaves a residual
                // speed under the rest snap: a knot at rest at its time, taken
                // while the read is within the bar.
                const float hs = float(h_us) * 1e-6f, jh = -aL / hs, rj = std::fabs(jh) / L.jmax;
                const State ex = Profile::step(w, jh, hs);
                if (1.0f + std::fmax(0.0f, rj - 1.0f) * std::fmin(hs, handles::kTick) / handles::kTick <= 1.0f + handles::kTol
                    && std::fabs(ex.v) <= L.vmax * 1e-4f + L.amax * kStepS) {
                    use_us = h_us;
                    jr = jh;
                }
            }
        }
        const float hk = float(h_us) * 1e-6f;
        State wp = w;
        wp.a = aP;
        const float off = std::fabs(Profile::step(w, jr, hk).p - o.p);
        if (off <= std::fmax(kKnotTol, std::fabs(Profile::step(wp, jP, hk).p - o.p))) break;
        if (on_curve) { on_curve = false; continue; }
        w = bw; r_us = br_us; h_us = bh_us; use_us = r_us;
        jr = (aR - w.a) / (float(r_us) * 1e-6f);
        o.a_in = w.a;
        break;
    }
    const float Tu = float(use_us) * 1e-6f;
    Profile ramp;
    ramp.start_us = o.t_us - h_us; ramp.s0 = w; ramp.n = 1; ramp.dt[0] = Tu; ramp.jerk[0] = jr;
    ramp.ends_at_rest = false;
    if (ramp.worstRatio(Limits{L.vmax, INFINITY, L.jmax}, -1e30f, 1e30f) > 1.0f + handles::kTol) { o.a_in = a_in0; return; }
    // The exit is where the ramp ends, never the knot's state: the next piece
    // starts from it, so the curve has no jump.
    State exit = Profile::step(w, jr, Tu);
    // A ramp into a flat span lands at rest; what is left of v and a is the
    // microsecond rounding of its length and what a head that settled within
    // kStepS of its planned end acceleration leaves a ramp at jmax (at most
    // amax * kStepS of speed), below what a sample reads.
    if (into_flat && aR == 0.0f && std::fabs(exit.v) <= L.vmax * 1e-4f + L.amax * kStepS && std::fabs(exit.a) <= L.amax * 1e-3f) {
        exit.v = 0.0f; exit.a = 0.0f;
        ramp.ends_at_rest = true;
    }
    o.corner = true; o.head_us = ramp.start_us; o.head = w; o.ramp = ramp;
    o.t_us = ramp.start_us + use_us;
    o.p = exit.p; o.v = exit.v; o.a = exit.a;
}

// A profile's ratio per ceiling; leaving the window reads as just over. Its
// jerk as the 1 ms grid reads it at worst: a phase over jmax shorter than a
// tick shares the tick with neighbors at jmax. A brake or point move is at
// jmax by construction; a corner ramp fitted from a walk-back round can be
// steeper (kin-icew).
inline handles::Over profOver(const Profile& pr, const handles::Cfg& c) {
    handles::Over o;
    o.v = pr.worstRatio(Limits{c.lim.vmax, INFINITY, c.lim.jmax}, -1e30f, 1e30f);
    o.a = pr.worstRatio(Limits{INFINITY, c.lim.amax, c.lim.jmax}, -1e30f, 1e30f);
    for (int i = 0; i < pr.n; ++i) {
        const float r = std::fabs(pr.jerk[i]) / c.lim.jmax;
        if (r > 1.0f) o.j = std::fmax(o.j, 1.0f + (r - 1.0f) * std::fmin(pr.dt[i], handles::kTick) / handles::kTick);
    }
    if (pr.worstRatio(c.lim, c.lo, c.hi) >= 1e29f) o.x = 1.0f + 2.0f * handles::kTol;
    return o;
}

// x held to the ceiling when it is past the legality tolerance; a legal value
// is kept bit for bit.
inline float withinCeiling(float x, float ceiling) {
    return std::fabs(x) > ceiling * (1.0f + handles::kTol) ? std::copysign(ceiling, x) : x;
}

// The worst ceiling ratio of a built piece and its lead ramp.
inline float builtOver(const Piece& pc, const handles::Cfg& c, JudgeMemo* m) {
    float w = overMemo(m, pc.q, pc.p0, c);
    if (pc.has_lead) {
        const handles::Over pl = profOver(pc.lead, c);
        w = std::fmax(w, std::fmax(std::fmax(pl.v, pl.a), std::fmax(pl.j, pl.x)));
    }
    return w;
}

// Whether a built piece and its lead ramp are within the legality bar.
// Constraint: a bounded judge (exits at the first peak over its ceiling) that
// bypasses the JudgeMemo, which holds unbounded verdicts only. Its exit sits 8
// float epsilons above the bar: the exit compares a peak against a product, the
// verdict a division, and at the bar itself the two round apart (51 corpus
// candidates). Below that margin the ratio is the unbounded one, so the verdict
// equals builtOver(...) <= bar; emitRun judges the chosen piece unbounded.
inline bool builtLegal(const Piece& pc, const handles::Cfg& c) {
    const float bar = 1.0f + handles::kTol;
    const float stop = bar * (1.0f + 8.0f * std::numeric_limits<float>::epsilon());
    if (pc.has_lead) {
        const handles::Over pl = profOver(pc.lead, c);
        if (std::fmax(std::fmax(pl.v, pl.a), std::fmax(pl.j, pl.x)) > bar) return false;
    }
    return handles::overOf(pc.q, pc.p0, c, stop) <= bar;
}

// The piece emitRun builds from s at s_us (where the piece before it ends)
// into o: q is the rendered piece into o from q_us, and o carries the
// render's knot (t_us, p, v, a_in, i0, i1, worst).
inline Piece buildInto(const handles::Piece& q, uint64_t q_us, const State& s, uint64_t s_us, Solved& o,
                       const handles::Cfg& c, JudgeMemo* m) {
    // A corner before this piece ends past its knot: the piece starts on
    // its exit with the render's curve from there on.
    if (s_us > q_us && s_us < o.t_us) {
        const handles::Piece tl = tailOf(q, handles::solveU(q, float(s_us - q_us) * 1e-6f));
        if (tl.i0 >= handles::kLMin && tl.i0 <= handles::kLMax && tl.i1 >= handles::kLMin && tl.i1 <= handles::kLMax
            && std::fabs(tl.s0 - s.v) <= 1e-3f * c.lim.vmax) {
            o.i0 = tl.i0;
            o.i1 = tl.i1;
        }
    }
    // A hold after a ramp that landed at rest within kKnotTol of its knot
    // holds where it landed: closing that gap in what is left of the span
    // is a move no jerk ceiling allows.
    const float vr = c.lim.vmax * 1e-4f, ar = c.lim.amax * 1e-3f;
    if (std::fabs(q.D) <= c.holdEps && std::fabs(q.s0) <= vr && std::fabs(q.s1) <= vr && std::fabs(s.v) <= vr
        && std::fabs(s.a) <= ar && std::fabs(o.p - s.p) <= kKnotTol)
        o.p = o.knot_p = s.p;
    Piece in = Piece::bezier(s_us, s, o.t_us, State{o.p, o.v, o.a_in}, o.i0, o.i1, c.lim, false, false, m);
    // The piece starts from the state the one before it built, not the
    // render's knot: one the render fit legal that builds over a ceiling
    // or out of the window takes the nearest legal length factor of its own.
    if (in.T > 0.0f && !(o.worst > 1.0f + handles::kTol) && builtOver(in, c, m) > 1.0f + handles::kTol) {
        bool found = false;
        for (int keep = 0; keep < 2 && !found; ++keep)
            for (int idx = keep ? 0 : 1; idx < handles::kKs && !found; ++idx) {
                const float f = handles::ksAt(idx);
                const float i0 = handles::clampL(o.i0 * f), i1 = handles::clampL(o.i1 * f);
                const Piece t = Piece::bezier(s_us, s, o.t_us, State{o.p, o.v, o.a_in}, i0, i1, c.lim, false, keep != 0, m);
                if (builtLegal(t, c)) { o.i0 = i0; o.i1 = i1; o.keep_lengths = keep != 0; in = t; found = true; }
            }
    }
    return in;
}

// The worst ratio of a built piece over speed, acceleration and the window
// (jerk aside): its Bezier, lead ramp and tail.
inline float vaxOf(const Piece& pc, const handles::Cfg& c, JudgeMemo* m = nullptr) {
    float w = 0.0f;
    auto take = [&w](const handles::Over& o) { w = std::fmax(w, std::fmax(o.v, std::fmax(o.a, o.x))); };
    if (pc.T > 0.0f) {
        handles::Over po;
        overMemo(m, pc.q, pc.p0, c, &po);
        take(po);
    }
    if (pc.has_lead) take(profOver(pc.lead, c));
    if (pc.has_tail) take(profOver(pc.tail, c));
    return w;
}

// The worst ratio of a built piece over every ceiling and the window: vaxOf
// with the jerk of its Bezier and profiles.
inline float overAll(const Piece& pc, const handles::Cfg& c) {
    float w = vaxOf(pc, c);
    if (pc.T > 0.0f) {
        handles::Over po;
        handles::overOf(pc.q, pc.p0, c, INFINITY, &po);
        w = std::fmax(w, po.j);
    }
    for (const Profile* pr : {pc.has_lead ? &pc.lead : nullptr, pc.has_tail ? &pc.tail : nullptr})
        for (int i = 0; pr && i < pr->n; ++i) w = std::fmax(w, std::fabs(pr->jerk[i]) / c.lim.jmax);
    return w;
}

// ---- one run of the renderer -------------------------------------------------
// Fills out[r - 1] for r in [1, me) from the render of knots k[0..m) (te: their
// times), piece by piece from state s as the engine will build them, with the
// corner ramp where the two pieces at a knot differ in acceleration. A knot
// past me (the provisional successor) shapes the corner before it and is
// never emitted. rescue: renderRun's last pass (a ramp may end on its knot).
// r0 > 1: from knot r0 on, after out[0..r0 - 2] (a pass-once sweep, renderRun).
inline void emitRun(const handles::HKnot* k, const uint64_t* te, int m, int me, const Knot* kn, const State& s,
                    const handles::Cfg& c, Solved* out, Workspace& ws, bool rescue = false, int r0 = 1) {
    JudgeMemo* jm = &ws.memo;
    State st = r0 > 1 ? State{out[r0 - 2].p, out[r0 - 2].v, out[r0 - 2].a} : s;
    uint64_t st_us = r0 > 1 ? out[r0 - 2].t_us : te[0];
    uint64_t sp_us = r0 > 2 ? out[r0 - 3].t_us : te[0];   // where the piece into knot r - 1 started
    for (int r = r0; r < me; ++r) {
        const Knot& K = kn[r - 1];
        Solved& o = out[r - 1];
        o = Solved{};
        o.t_us = te[r];
        o.base_us = K.t_us;
        o.p = handles::rendered(k[r]);
        o.knot_p = o.p;
        o.v = k[r].vel;
        o.i0 = k[r - 1].effOut;
        o.i1 = k[r].effIn;
        const float pL = handles::rendered(k[r - 1]);
        const handles::Piece qL = handles::pieceOf(k, r - 1);
        o.worst = overMemo(jm, qL, pL, c);
        // Infeasible against the ceilings themselves: a piece the render found
        // illegal only under its tightened share (slack) is legal.
        o.infeasible = k[r].infeasible && o.worst > 1.0f + handles::kTol;
        o.clamped = K.has_v && o.v != K.v;
        // A hold after a trim moves with it and keeps its whole (zero) chord:
        // share stays 1 (the ABI reads share < 1 as a trim).
        const float authoredPrev = r > 1 ? kn[r - 2].p : s.p;
        if (k[r].dp != 0.0f && K.p != pL && std::fabs(K.p - authoredPrev) > c.holdEps)
            o.share = (o.p - pL) / (K.p - pL);
        o.a_in = handles::aEndOf(qL);
        const bool from_flat = std::fabs(qL.D) <= c.holdEps && qL.s0 == 0.0f && qL.s1 == 0.0f;
        const Piece in = buildInto(qL, te[r - 1], st, st_us, o, c, jm);
        o.a = in.T > 0.0f ? handles::aEndOf(in.q) : 0.0f;
        if (r + 1 < m) {
            const handles::Piece qR = handles::pieceOf(k, r);
            const bool into_flat = std::fabs(qR.D) <= c.holdEps && qR.s0 == 0.0f && qR.s1 == 0.0f;
            const float aR = handles::aStartOf(qR);
            const Solved pre = o;
            cornerAt(o, o.a, aR, from_flat, into_flat, st, st_us, te[r + 1] - te[r], c.lim, jm, &qL, &qR);
            // Constraint: a ramp across the knot hands the next piece its own
            // exit, off the render by up to (aL - aR)^2 / 8 jmax of speed when
            // centered. In the rescue pass a ramp ending on the knot (the next
            // piece starts on the render) replaces it where the pieces on both
            // sides then build less over speed, acceleration or the window
            // (kin-jsw1).
            if (rescue && o.corner && r + 1 < me) {
                auto around = [&](const Solved& x) {
                    Solved nx{};
                    nx.t_us = te[r + 1];
                    nx.p = nx.knot_p = handles::rendered(k[r + 1]);
                    nx.v = k[r + 1].vel;
                    nx.i0 = k[r].effOut;
                    nx.i1 = k[r + 1].effIn;
                    nx.a_in = handles::aEndOf(qR);
                    nx.worst = overMemo(jm, qR, handles::rendered(k[r]), c);
                    const Piece pn = buildInto(qR, te[r], State{x.p, x.v, x.a}, x.t_us, nx, c, jm);
                    return std::fmax(vaxOf(buildPiece(st, st_us, x, c.lim, jm), c, jm), vaxOf(pn, c, jm));
                };
                const float now = around(o);
                if (now > 1.0f + handles::kTol) {
                    Solved alt = pre;
                    cornerAt(alt, pre.a, aR, from_flat, true, st, st_us, te[r + 1] - te[r], c.lim, jm);
                    if (alt.corner && around(alt) < now) o = alt;
                }
            }
        } else if (o.v == 0.0f) {
            cornerAt(o, o.a, 0.0f, from_flat, true, st, st_us, ~uint64_t(0) / 4, c.lim, jm);
        }
        // A corner ramp can pass the knot off its rendered position (a flat
        // knot's turn lands on its height, not at its time): where it passes
        // is knot_p, flagged missed. share stays the render's trim alone.
        if (o.corner && te[r] >= o.head_us && te[r] <= o.t_us) {
            const float pk = Profile::step(o.ramp.s0, o.ramp.jerk[0], float(te[r] - o.head_us) * 1e-6f).p;
            if (std::fabs(pk - o.knot_p) > kKnotTol) {
                o.knot_p = pk;
                o.missed = true;
            }
        }
        // Where the next piece, a starvation brake and a re-plan start: inside
        // the ceilings. A piece no trim makes legal ends past one (a hold a
        // tick after a moving knot ends at several times amax), and the next
        // piece's lead unwound that at jmax, gaining a^2/2J of speed
        // (kin-554). The piece into the knot keeps its own end; it is reported.
        // A corner's exit stays: it is the next piece's own start, reached by
        // the ramp at jmax and judged with it.
        const float v_in = o.v;
        if (!o.corner) { o.v = withinCeiling(o.v, c.lim.vmax); o.a = withinCeiling(o.a, c.lim.amax); }
        // ws.pc[r] is buildPiece(st, st_us, o) for o as emitted: `in` while o
        // keeps every input buildInto built it from, else built here once.
        Piece& pc = ws.pc[r];
        const bool kept = !o.corner && o.v == v_in;
        pc = kept ? in : buildPiece(st, st_us, o, c.lim, jm);
        // A start step under kStepS where a corner ramp ends reads over jmax
        // on the 1 ms grid when the tick before it is near jmax already: the
        // piece the engine builds carries it exactly, unless that takes the
        // piece further over a ceiling or out of the window than the step
        // reads on the grid (every smoothness, kin-9od3, kin-4o6r). So does
        // one at the origin or a passed knot, read on top of jmax: a re-plan's
        // origin can sit on a lead ramp, brake or corner ramp at jmax
        // (kin-icew), a passed knot on its move.
        const bool from_move = r == 1 || out[r - 2].hard;
        if (from_move || out[r - 2].corner) {
            const uint64_t back = st_us > sp_us + kMinSpanUs ? st_us - kMinSpanUs : sp_us;
            const float grid = !(pc.T > 0.0f) ? 0.0f
                             : from_move ? 1.0f + std::fabs(handles::aStartOf(pc.q) - st.a) / (c.lim.jmax * handles::kTick)
                                      : std::fabs(handles::aStartOf(pc.q) - ws.pc[r - 1].at(back).a) / (c.lim.jmax * handles::kTick);
            if (pc.T > 0.0f && !pc.has_lead && pc.q.da == 0.0f && grid > 1.0f + handles::kTol) {
                o.exact_start = true;
                const Piece ex = buildPiece(st, st_us, o, c.lim, jm);
                o.exact_start = overMemo(jm, ex.q, ex.p0, c) <= std::fmax(grid, overMemo(jm, pc.q, pc.p0, c));
                if (o.exact_start) pc = ex;
            }
        }
        sp_us = st_us;
        st = State{o.p, o.v, o.a};
        st_us = o.t_us;
    }
}

// Renders kn[0..cnt) from state s at s_us into out[0..cnt); reports carry the
// window index base + i and the knot's authored position. A built piece (its
// lead and start correction included), corner ramp or last brake over a ceiling (what
// the render alone does not see) tightens the ceilings its pieces are judged
// against by its excess and the run renders again, until a pass tightens
// nothing; what is still over after that is reported PieceOverCeiling.
// Converges by construction: every pass that renders again lowered a share
// (a slack, held to kSlackFloor; the last knot's rail or cap), each only ever
// down. kSlackCap bounds it; a run the cap stops plays HARD point moves from
// its first piece still asking on, reported PieceOverCeiling (kin-pfbw). A
// run the passes leave over speed, acceleration or the window takes passes
// on with emitRun's rescue, one at least.
// Constraint: KINETIC2_SLACK_CAP is for the suites and cap sweeps only (a
// forced cap); firmware and wasm build the default.
#ifndef KINETIC2_SLACK_CAP
#define KINETIC2_SLACK_CAP 16
#endif
inline constexpr int   kSlackCap   = KINETIC2_SLACK_CAP;
// A ceiling no tightening reaches (a corner ramp with no room) stops here: a
// share near zero ranked the least-over fit by a ceiling no piece can meet.
inline constexpr float kSlackFloor = 0.25f;
// A tightening that did not cut its excess lowers the share at least this
// much the next time, and once the share is below it, by the share itself
// (0.9, 0.81, 0.66, 0.43: an excess the share cannot reach, such as a corner ramp
// on an infeasible piece, meets the floor in a few passes, not 27 at 0.95);
// one that left the excess bit for bit where it was (the share does not
// reach it) takes kSlackFloor at once. Measured basis: kin-f0yr.
inline constexpr float kSlackStep  = 0.95f;
// A window renders the knots after a passed knot again while it has taken
// no more passes than one run may; past that, the run that passed it builds
// them from the pass over its own render (pass-once, renderRun): every knot
// renders in at most kOnceAfter + kSlackCap + 2 passes, however many knots a
// window passes (kin-4eco).
// Constraint: KINETIC2_ONCE_AFTER is for the suites only (a forced
// pass-once); firmware and wasm build the default.
#ifndef KINETIC2_ONCE_AFTER
#define KINETIC2_ONCE_AFTER kSlackCap
#endif
inline constexpr int   kOnceAfter  = KINETIC2_ONCE_AFTER;
// until_us: a successor is expected until then (Engine::expect; 0 none). The
// newest knot, free and not a sample, then renders through toward a
// provisional successor at rest: its speed eases from the last chord's (held
// to vmax) to 0 across the horizon left past the knot (at least its last span,
// so its chord is never steeper than that span's; never a deceleration over
// amax), so it lies half that speed times the horizon on (held to the window). Its angle is the style's from its
// predecessors, fit and trimmed like any; an undeclared reversal finds the
// knot slower than chord speed. The successor is never emitted; with none
// arriving, the engine brakes from the knot.
template <typename Report>
inline size_t renderRun(const State& s, uint64_t s_us, const Knot* kn, size_t cnt, const handles::Cfg& c,
                      Solved* out, size_t base, Report& report, Workspace& ws, uint64_t until_us = 0, int warm = 0) {
    K2_STAT(knots, cnt);
    handles::HKnot* k = ws.k;
    uint64_t* te = ws.t_us;
    const int me = int(cnt) + 1;
    const bool through = until_us != 0 && !kn[cnt - 1].has_v && !kn[cnt - 1].sample;
    const int m = me + (through ? 1 : 0);
    k[0] = handles::HKnot{};
    k[0].p = s.p; k[0].v = s.v; k[0].has_v = true; k[0].aIn = s.a;
    te[0] = s_us;
    // warm: the run before passed its knot `warm` (passKnot) and this run
    // renders the knots after it from that state; their render (shares, caps,
    // asks and fits) carries over, shifted, instead of starting over.
    if (warm > 0) {
        for (int r = 1; r < me; ++r) {
            k[r] = k[r + warm];
            for (int x = 0; x < 3; ++x) { ws.last[r][x] = ws.last[r + warm][x]; ws.lastSl[r][x] = ws.lastSl[r + warm][x]; }
        }
    }
    for (int r = 1; r < me; ++r) {
        const Knot& K = kn[r - 1];
        te[r] = K.t_us > te[r - 1] + kMinSpanUs ? K.t_us : te[r - 1] + kMinSpanUs;
        if (warm <= 0) k[r] = handles::HKnot{};
        k[r].t = float(te[r] - s_us) * 1e-6f;
        k[r].p = K.p; k[r].v = K.v; k[r].has_v = K.has_v;
    }
    if (through) {
        const float v = handles::clampV((k[me - 1].p - k[me - 2].p) / (k[me - 1].t - k[me - 2].t), c);
        uint64_t h_us = te[me - 1] - te[me - 2];
        if (until_us > te[me - 1] + h_us) h_us = until_us - te[me - 1];
        const uint64_t brake_us = uint64_t(std::fabs(v) / c.lim.amax * 1e6f) + 1;
        if (h_us < brake_us) h_us = brake_us;
        te[me] = te[me - 1] + h_us;
        k[me] = handles::HKnot{};
        k[me].t = float(te[me] - s_us) * 1e-6f;
        k[me].p = std::fmin(c.hi, std::fmax(c.lo, k[me - 1].p + 0.5f * v * float(h_us) * 1e-6f));
        k[me].has_v = true;
    }
    for (int r = 0; r < m; ++r)
        for (int x = 0; x < 3; ++x) { if (warm <= 0 || r == 0 || r >= me) ws.last[r][x] = INFINITY; ws.ask[r][x] = 0.0f; }
    K2T_RUN(k, te, m, me, base);
    // Judges knot r's built piece ws.pc[r] from st, the state before it, as
    // the 1 ms grid reads it (its lead and start correction, an acceleration
    // step into its corner ramp, the ramp, a run end's brake): ws.built[r] over
    // every ceiling, ws.vax[r] over speed, acceleration and the window; over:
    // the piece or ramp is over one of those. With again (a pass), what is
    // over asks the render to tighten; null (a pass-once sweep), nothing is
    // asked. j_end: |jerk| where the piece before ends; returns its own.
    auto judge = [&](int r, const State& st, float j_end, bool& over, auto&& tighten, bool final, bool* again) {
        float* built = ws.built;
        const Solved& o = out[r - 1];
        const Piece& pc = ws.pc[r];
        built[r] = 0.0f;
        ws.vax[r] = 0.0f;
        float step_ratio = 0.0f;
        if (pc.T > 0.0f && !o.hard) {
            // What the 1 ms grid reads of what the engine builds: the
            // piece with its lead and start correction, and an
            // acceleration step where it ends into a corner ramp; a step a
            // sample interval spans also carries the jerk beside it.
            const float j1ms = c.lim.jmax * 1e-3f;
            handles::Over po;
            float w = overMemo(&ws.memo, pc.q, pc.p0, c, &po);
            if (pc.has_lead) {
                const handles::Over pl = profOver(pc.lead, c);
                po = handles::Over{std::fmax(po.v, pl.v), std::fmax(po.a, pl.a), std::fmax(po.j, pl.j), std::fmax(po.x, pl.x)};
                w = std::fmax(w, std::fmax(std::fmax(pl.v, pl.a), std::fmax(pl.j, pl.x)));
            }
            const float a0 = pc.has_lead ? pc.lead.end().a : st.a;
            const float da0 = std::fabs(handles::aStartOf(pc.q) - a0);
            const float jStart = std::fabs(handles::evalPiece(pc.q, 0.0f).j);
            const float jBefore = pc.has_lead ? std::fabs(pc.lead.jerk[0]) : j_end;
            if (da0 > c.lim.jmax * kStepS) step_ratio = da0 / j1ms + std::fmax(jStart, jBefore) / c.lim.jmax;
            if (o.corner) {
                const float da1 = std::fabs(handles::aEndOf(pc.q) - o.ramp.s0.a);
                const float jj = std::fmax(std::fabs(handles::evalPiece(pc.q, 1.0f).j), std::fabs(o.ramp.jerk[0]));
                if (da1 > c.lim.jmax * kStepS) step_ratio = std::fmax(step_ratio, da1 / j1ms + jj / c.lim.jmax);
            } else if (r + 1 == me && o.v == 0.0f) {
                // A rest end its corner ramp found no room for ends in the
                // piece's acceleration: a brake from v = 0 is a reversal past
                // the knot, so it is judged as the step to rest (kin-6da).
                const float da1 = std::fabs(o.a), jj = std::fabs(handles::evalPiece(pc.q, 1.0f).j);
                if (da1 > c.lim.jmax * kStepS) step_ratio = std::fmax(step_ratio, da1 / j1ms + jj / c.lim.jmax);
            }
            built[r] = std::fmax(w, step_ratio);
            ws.vax[r] = std::fmax(po.v, std::fmax(po.a, po.x));
            over = over || ws.vax[r] > 1.0f + handles::kTol;
            po.j = std::fmax(po.j, step_ratio);
            if (!o.infeasible) tighten(r, po, true, 0, pc.has_lead && r == 1);
        }
        if (o.corner) {
            const handles::Over pr = profOver(o.ramp, c);
            ws.vax[r] = std::fmax(ws.vax[r], std::fmax(pr.v, std::fmax(pr.a, pr.x)));
            over = over || ws.vax[r] > 1.0f + handles::kTol;
            built[r] = std::fmax(built[r], std::fmax(std::fmax(pr.v, pr.a), std::fmax(pr.j, pr.x)));
            // Constraint: the ramp's start is the head's end, on the piece into
            // r; when that piece is infeasible, an excess at the start (not
            // its end, a peak inside or the window) that a tightening did not
            // cut is the residual it forces: reported, never re-asked. Both
            // shares answer the rest (the angle at r moves both ends).
            unsigned resid = 0;
            if (o.infeasible && !(pr.x > 1.0f)) {
                const State e = Profile::step(o.ramp.s0, o.ramp.jerk[0], o.ramp.dt[0]);
                if (std::fabs(o.ramp.s0.v) / c.lim.vmax >= pr.v && std::fabs(e.v) / c.lim.vmax < pr.v) resid |= 1u;
                if (std::fabs(o.ramp.s0.a) / c.lim.amax >= pr.a && std::fabs(e.a) / c.lim.amax < pr.a) resid |= 2u;
            }
            // A ramp's jerk is exact, never read under by the u sampling
            // a built piece is judged at: within the bar it asks nothing
            // (a landing on a flat knot from a head that ends within
            // kStepS of its plan reads a hair over jmax).
            handles::Over pa = pr;
            if (pa.j <= 1.0f + handles::kTol) pa.j = 0.0f;
            tighten(r, pa, true, resid);
            tighten(r + 1, pa, false, resid);
        }
        // A run's end starts a profile: the engine's brake, a HARD move or a
        // chase from its state, which must stop inside the ceilings and the
        // window (a run into a HARD knot handed it speed past vmax, kin-traw).
        // An authored angle is held lower.
        if (r + 1 == me && !o.hard && (o.v != 0.0f || o.a != 0.0f)) {
            const Profile br = Profile::brake(State{o.p, o.v, o.a}, 0, c.lim);
            const State e = br.end();
            const float gap = o.v > 0.0f ? c.hi - o.p : o.p - c.lo, run = std::fabs(e.p - o.p);
            const float wb = br.worstRatio(c.lim, -1e30f, 1e30f);
            const bool out_of = e.p < c.lo - 1e-6f || e.p > c.hi + 1e-6f;
            built[r] = std::fmax(built[r], out_of ? 1.0f + (run - gap) / (c.hi - c.lo) : wb);
            ws.vax[r] = std::fmax(ws.vax[r], out_of ? 1.0f + (run - gap) / (c.hi - c.lo) : wb);
            if (again && final && (out_of || wb > 1.0f + handles::kTol)) *again = true;
            else if (again && (out_of || wb > 1.0f + handles::kTol)) {
                if (kn[r - 1].has_v) k[r].rail *= out_of ? 0.95f * gap / run : 0.95f;
                else if (out_of && through) k[r].vcap = std::fmin(k[r].vcap, std::fabs(o.v) * 0.95f * gap / run);
                // A brake over a ceiling (its speed overshoots while the
                // acceleration it enters with ramps out) caps the angle.
                if (wb > 1.0f + handles::kTol) k[r].vcap = std::fmin(k[r].vcap, std::fabs(o.v) / wb * (1.0f - handles::kTol));
                const float wt = std::fmax(wb, 1.0f + 2.0f * handles::kTol);
                tighten(r, handles::Over{wt, wt, wt, 1.0f});
                *again = true;
            }
        }
        return o.corner ? std::fabs(o.ramp.jerk[0])
             : (pc.T > 0.0f && !o.hard) ? std::fabs(handles::evalPiece(pc.q, 1.0f).j) : 0.0f;
    };
    bool capped = false, rescue = false, early = false;
    for (int pass = 0;; ++pass) {
        K2_STAT(judges, 1);
        K2_STAT(pass_knots, cnt);
        ++ws.passes;
        K2T_PASS(pass, rescue);
        handles::render(k, m, c);
        emitRun(k, te, m, me, kn, s, c, out, ws, rescue);
        // The piece from the run's start no trim makes legal over speed,
        // acceleration or the window in the first pass is passKnot's at once:
        // its start is fixed, and the passes that move its knot's angle took
        // four to twelve on the corpus's worst windows and kept less stroke
        // than passKnot does (kin-traw).
        if (pass == 0 && out[0].infeasible) {
            handles::Over p1;
            overMemo(&ws.memo, handles::pieceOf(k, 0), handles::rendered(k[0]), c, &p1);
            if (std::fmax(p1.v, std::fmax(p1.a, p1.x)) > 1.0f + handles::kTol) { early = true; break; }
        }
        const bool final = pass >= kSlackCap;
        bool again = false;   // final: a piece still asks (the cap stopped the run)
        bool over = false;    // a built piece or ramp over speed, acceleration or the window
        // Only the ceiling that is over tightens; a window excursion tightens
        // all three. A built piece within half the tolerance of a ceiling
        // tightens too: its u samples read under the 1 ms grid by about that.
        // Speed and acceleration tighten from what the render itself reads of
        // the piece (a lead ramp can put the built piece over while the
        // render is well inside), by at most half per pass.
        // seed: o is r's own piece or corner ramp. lead: o is the origin's built
        // piece on a lead ramp. resid: the ceilings (bit x)
        // whose excess no share answers once it stalls (kin-5g6c). An excess
        // of the piece into the first knot no greater than the origin's own
        // (its speed or acceleration over a ceiling) is the origin's: never
        // asked (kin-5g6c).
        const float origin[3] = {std::fabs(s.v) / c.lim.vmax, std::fabs(s.a) / c.lim.amax, 0.0f};
        auto tighten = [&](int r, const handles::Over& o, bool seed = false, unsigned resid = 0, bool lead = false) {
            if (r >= m) return;
            handles::Over rp;
            overMemo(&ws.memo, handles::pieceOf(k, r - 1), handles::rendered(k[r - 1]), c, &rp);
            const float rs[3] = {o.v, o.a, o.j}, own[3] = {rp.v, rp.a, INFINITY};
            for (int x = 0; x < 3; ++x) {
                const float w = std::fmax(rs[x], o.x);
                if (w <= 1.0f + 0.5f * handles::kTol) continue;
                if (r == 1 && w <= origin[x] * (1.0f + 0.5f * handles::kTol)) continue;
                const bool stalled = !(w < ws.last[r][x] * (1.0f - 0.5f * handles::kTol));
                if ((resid >> x & 1u) && stalled) continue;
                if (ws.ask[r][x] == 0.0f) ws.askSl[r][x] = k[r].slack[x];
                ws.ask[r][x] = std::fmax(ws.ask[r][x], w);
                const float s = std::fmin(k[r].slack[x], std::fmax(own[x], 0.5f * k[r].slack[x]));
                float t = s * (1.0f - 0.5f * handles::kTol) / w;
                // Stalled (the last tightening did not cut the excess): at
                // least kSlackStep, squared below it, so a share no fit
                // answers reaches its floor. Constraint: never the floor on a
                // hair alone (an ask that stalls once and answers the next
                // step went infeasible at the floor, j up to 7.6, kin-f0yr).
                if (stalled)
                    t = std::fmin(t, std::fmin(kSlackStep, k[r].slack[x]) * k[r].slack[x]);
                // lead: the origin's built piece starts on a lead ramp, which takes a
                // fixed part of its span, so its excess answers the share less than in
                // proportion. The last two asks give e, the share of the cut asked
                // that the excess answered, and this cut is the one needed over e.
                // Constraints: that piece only (for every ask it ended cascades on new
                // reports, kin-vlk3); + - * / only, so every target rounds it alike.
                else if (lead && ws.last[r][x] < INFINITY && ws.lastSl[r][x] > k[r].slack[x]) {
                    const float e = (1.0f - w / ws.last[r][x]) / (1.0f - k[r].slack[x] / ws.lastSl[r][x]);
                    if (e >= 0.5f && e < 1.0f) t = std::fmin(t, k[r].slack[x] * (1.0f - (1.0f - (1.0f - 0.5f * handles::kTol) / w) / e));
                }
                if (w == ws.last[r][x]) t = kSlackFloor;
                t = std::fmax(kSlackFloor, t);
                if (t < k[r].slack[x]) {
                    // A first ask behind a tightened successor is the step from
                    // the untightened shares to the tightened ones, and each
                    // tightening moves it one knot back: the knots before r
                    // take r's share in this pass. ponytail: the walk runs to the
                    // head (or a knot as tight); a cascade that would stop partway
                    // gives up the stroke before it; bound the walk if a window shows it.
                    if (seed && !final && ws.last[r][x] == INFINITY && r + 1 < m && k[r + 1].slack[x] < k[r].slack[x])
                        for (int j = r - 1; j >= 1 && t < k[j].slack[x]; --j) k[j].slack[x] = t;
                    if (!final) k[r].slack[x] = t;
                    again = true;
                }
            }
        };
        State st = s;
        float j_end = 0.0f;   // |jerk| where the previous piece (or its ramp) ends
        for (int r = 1; r < me; ++r) {
            j_end = judge(r, st, j_end, over, tighten, final, &again);
            st = State{out[r - 1].p, out[r - 1].v, out[r - 1].a};
        }
        K2T_PASS_END(k, ws.built, me, again, over);
        for (int r = 0; r < m; ++r)
            for (int x = 0; x < 3; ++x)
                if (ws.ask[r][x] > 0.0f) { ws.last[r][x] = ws.ask[r][x]; ws.lastSl[r][x] = ws.askSl[r][x]; ws.ask[r][x] = 0.0f; }
        if (!again || final) {
            if (over && !rescue) { rescue = true; continue; }
            capped = final && again;
            break;
        }
    }
    if (capped) K2_STAT(capped, 1);
    // Over a ceiling as built after the last pass; after the cap, every piece
    // still asking to tighten.
    const float bar = 1.0f + (capped ? 0.5f : 1.0f) * handles::kTol;
    // Constraint: a run the cap stops never renders a piece it left asking.
    // From the first such knot (rf) on, every knot is a HARD point move from
    // the state before it, landing at rest on it (hardKnot: inside the
    // ceilings and the window from any state that can stop there, at its time
    // or the move's end); rf steps back while the move from its state cannot.
    // Reported PieceOverCeiling with the ratio its piece asked (kin-pfbw).
    // Constraint: no run renders a piece over a ceiling or the window
    // (kin-traw, kin-icew), whatever Config::trim_max: its first such knot (rf,
    // back while the state before it is not stoppable) is passKnot's, trimmed
    // past trim_max when it must be. The knots after it render from there:
    // within kOnceAfter, the caller renders them again (the return is the
    // count of knots this run solved); past it, the sweep below.
    int rf = early ? 1 : me;
    for (int r = 1; !early && r < me; ++r)
        if (ws.built[r] > bar) { rf = r; break; }
    for (; rf > 1 && rf < me; --rf) {
        const Solved& p = out[rf - 2];
        const State ps{p.p, p.v, p.a};
        Solved h;
        if (!capped ? stoppable(ps, c) : !hardKnot(ps, p.t_us, kn[rf - 1], c, h) || !h.infeasible) break;
    }
    const bool passed = !capped && rf < me;
    for (int r = rf; r < (passed ? rf + 1 : me); ++r) {
        const Solved* p = r > 1 ? &out[r - 2] : nullptr;
        const State ps = p ? State{p->p, p->v, p->a} : s;
        const uint64_t ps_us = p ? p->t_us : s_us;
        // A knot whose fitted piece is legal in speed, acceleration and the
        // window (over jerk alone, or stepped back to) was reached there: the
        // move aims at where the render put it, never past it toward the
        // authored position (smooth over fast).
        Knot aim = kn[r - 1];
        if (!early && !(ws.vax[r] > 1.0f + handles::kTol)) aim.p = out[r - 1].knot_p;
        if (passed) passKnot(ps, ps_us, aim, te[r] > ps_us + kMinSpanUs ? te[r] : ps_us + kMinSpanUs, c, out[r - 1]);
        else (void)hardKnot(ps, ps_us, kn[r - 1], c, out[r - 1]);
    }
    // Pass-once: in a window past kOnceAfter passes, the knots after a passed
    // one are emitted from it over this render and judged one by one; one over
    // a ceiling or the window is passed in turn (back while the state before
    // it is not stoppable, never to a knot passed before).
    const bool once = passed && ws.passes > kOnceAfter;
    float j_end = 0.0f;   // |jerk| where the piece before r ends
    for (int r = rf + 1, last = rf; once && r < me; ++r) {
        emitRun(k, te, m, r + 1, kn, s, c, out, ws, rescue, r);
        bool over = false;
        const Solved& p = out[r - 2];
        j_end = judge(r, State{p.p, p.v, p.a}, p.hard ? 0.0f : j_end, over, [](auto&&...) {}, false, nullptr);
        // Kept, its piece is the one built from the pass, within the bar: the
        // render's verdict on its own piece (from the knot passed) is moot.
        if (!(ws.built[r] > bar)) { out[r - 1].infeasible = false; continue; }
        int q = r;
        while (q > last + 1 && !stoppable(State{out[q - 2].p, out[q - 2].v, out[q - 2].a}, c)) --q;
        Knot aim = kn[q - 1];
        if (!(ws.vax[q] > 1.0f + handles::kTol)) aim.p = out[q - 1].knot_p;
        const Solved& pq = out[q - 2];
        passKnot(State{pq.p, pq.v, pq.a}, pq.t_us, aim, te[q] > pq.t_us + kMinSpanUs ? te[q] : pq.t_us + kMinSpanUs, c, out[q - 1]);
        last = r = q;
    }
    const int done = passed && !once ? rf : me - 1;
    K2T_RUN_END(out, done + 1);
    for (int r = 1; r <= done; ++r) {
        const Knot& K = kn[r - 1];
        const Solved& o = out[r - 1];
        const size_t idx = base + size_t(r - 1);
        if (o.clamped) report(AnomalyKind::EndVelClamped, idx, o.t_us, K.p, o.v);
        const float authoredPrev = r > 1 ? kn[r - 2].p : s.p;
        if (passed && r >= rf && o.hard) {
            const float prev = r > 1 ? out[r - 2].knot_p : s.p;
            const float chord = std::fabs(K.p - prev), miss = std::fabs(o.knot_p - K.p);
            out[r - 1].share = miss == 0.0f ? 1.0f : chord > c.holdEps ? std::fmax(0.0f, 1.0f - miss / chord) : 0.0f;
            if (out[r - 1].share < 1.0f && std::fabs(K.p - authoredPrev) > c.holdEps)
                report(AnomalyKind::KnotTrimmed, idx, o.t_us, K.p, o.share);
            if (o.infeasible) report(AnomalyKind::PieceOverCeiling, idx, o.t_us, K.p, o.worst);
            continue;
        }
        // A knot after a passed one starts where that knot was passed: off its
        // authored position with no trim of the render's (a corner ramp from
        // the pass), it is trimmed toward the pass and reported.
        if (once && r > rf && out[r - 2].hard && o.share == 1.0f && std::fabs(o.knot_p - K.p) > kKnotTol) {
            const float chord = std::fabs(K.p - out[r - 2].knot_p), miss = std::fabs(o.knot_p - K.p);
            out[r - 1].share = chord > c.holdEps ? std::fmax(0.0f, 1.0f - miss / chord) : 0.0f;
            if (std::fabs(K.p - authoredPrev) > c.holdEps) report(AnomalyKind::KnotTrimmed, idx, o.t_us, K.p, o.share);
        } else if ((r < rf || passed) && k[r].dp != 0.0f && std::fabs(K.p - authoredPrev) > c.holdEps)
            report(AnomalyKind::KnotTrimmed, idx, o.t_us, K.p, o.share);
        if (o.infeasible || (!passed && r >= rf && (r == rf || ws.built[r] > bar)))
            report(AnomalyKind::PieceOverCeiling, idx, o.t_us, K.p, std::fmax(o.infeasible ? o.worst : 0.0f, ws.built[r]));
    }
    return size_t(done);
}

// ---- CHASE: samples ------------------------------------------------------------
// A sample carries position only (operator ruling 2026-10-08, kin-j6g): a run
// of samples renders as ONE fastest legal move from s to rest on the newest
// of them (Profile::point, no hold), never a Bezier, never trimmed. The
// earlier samples of the run are passed wherever the profile is at their
// times; the newest lands at its time, or at the profile's end when that is
// later (stretched, like a HARD knot). Each new sample re-plans the run from
// the live origin, so a stream in motion never reaches the rest. False when
// the profile is full or leaves the window: the run then renders as knots.
// From an origin outside the ceilings (Profile::inside), or one whose stop
// they no longer fit in the window (lowered under the motion: plan, the set
// it was planned under, is over them), the move starts with Profile::converge
// at jmax, or at plan's jerk when none at jmax stays in the window, to the
// highest speed from which the move is legal; every knot whose piece the
// convergence overlaps is infeasible when it is over a ceiling, worst its
// ratio, and the knots it passes keep its states (the next solve converges
// on from them).
// Paced to the sender's cadence (operator ruling 2026-12-03, kin-41e): a run
// of two or more samples takes at least kChasePace of its mean sample period
// from s, never past the newest's time, and launches at once (Profile::point
// launch), so consecutive samples render as one pass near the sender's
// speed; a lone sample is the fastest move. Constraint: at 2 periods the
// next sample re-plans the move before its stop begins for any stop shorter
// than a period; at 1 every move ends at rest, the sawtooth again.
// ponytail: the cadence is read off the pending run only, so a grant latency
// under one sample period (a lone pending sample) chases unpaced; carry the
// previous sample's time through the engine if that case matters.
inline constexpr float kChasePace = 2.0f;
inline bool chaseRun(const State& s, uint64_t s_us, const Knot* kn, size_t cnt, const handles::Cfg& c, Solved* out,
                     const Limits& plan) {
    const Knot& last = kn[cnt - 1];
    Profile pr;
    float over = 0.0f, ratio = 0.0f;
    uint64_t conv_us = s_us;
    Limits cap{c.lim.vmax, plan.amax, c.lim.jmax};
    const uint64_t pace_us = cnt > 1 ? uint64_t(kChasePace * float(last.t_us - kn[0].t_us) / float(cnt - 1)) : 0;
    const uint64_t paced_us = s_us + pace_us < last.t_us ? s_us + pace_us : last.t_us;
    // The move from s keeping share of the speed a convergence aims at.
    auto build = [&](float share) {
        float fastest = 0.0f;
        pr = Profile::converge(s, s_us, c.lim, cap, share);
        over = pr.n ? std::fmax(pr.worstRatio(c.lim, c.lo, c.hi), cap.jmax / c.lim.jmax) : 0.0f;
        conv_us = pr.n ? pr.end_us() : s_us;
        const float at_least = paced_us > conv_us ? float(paced_us - conv_us) * 1e-6f : 0.0f;
        const Profile mv = Profile::point(pr.n ? pr.atSeconds(pr.duration()) : s, last.p, conv_us, c.lim, at_least, &fastest, true);
        ratio = mv.n < 0 ? kIllegal : mv.worstRatio(c.lim, c.lo, c.hi);
        if (!(ratio <= 1.0001f) || over >= 1e29f) return false;
        if (!pr.n) { pr = mv; return true; }
        for (int i = 0; i < mv.n; ++i) if (!pr.add(mv.dt[i], mv.jerk[i])) return false;
        pr.ends_at_rest = true;
        return true;
    };
    if (!build(1.0f)) {
        if (!pr.n && !(plan.amax > c.lim.amax) && !(plan.jmax > c.lim.jmax)) return false;
        if (!build(0.0f)) {
            if (!(plan.jmax > c.lim.jmax)) return false;
            cap.jmax = plan.jmax;
            if (!build(0.0f)) return false;
        }
        // The highest share to 1/4096, then 2 percent under it: a re-plan
        // from a point on a move at the edge of legal lands just past it.
        float lo = 0.0f, hi = 1.0f;
        for (int it = 0; it < 12; ++it) {
            const float mid = 0.5f * (lo + hi);
            if (build(mid)) lo = mid; else hi = mid;
        }
        if (!build(0.98f * lo)) (void)build(lo);
    }
    const uint64_t end_us = pr.n > 0 ? pr.end_us() : s_us;
    uint64_t prev_us = s_us;
    for (size_t r = 0; r < cnt; ++r) {
        const Knot& K = kn[r];
        Solved& o = out[r];
        o = Solved{};
        o.base_us = K.t_us;
        o.knot_p = K.p;
        o.hard = true;
        o.ramp = pr;
        const bool newest = r + 1 == cnt;
        uint64_t t_us = K.t_us > prev_us + kMinSpanUs ? K.t_us : prev_us + kMinSpanUs;
        if (newest && end_us > t_us) t_us = end_us;
        o.t_us = t_us;
        o.stretched_s = newest && end_us > K.t_us ? float(end_us - K.t_us) * 1e-6f : 0.0f;
        const State st = pr.n > 0 ? pr.atSeconds(float(t_us - s_us) * 1e-6f) : State{s.p, 0.0f, 0.0f};
        o.p = st.p; o.v = st.v; o.a = st.a;
        if (newest || t_us >= end_us) { o.p = last.p; o.v = 0.0f; o.a = 0.0f; }
        o.infeasible = over > 1.0f + handles::kTol && prev_us < conv_us;
        o.worst = o.infeasible ? over : ratio;
        prev_us = t_us;
    }
    return true;
}

// ---- the solver --------------------------------------------------------------
// knots[0..n) pending, in time order; origin is the state the first piece
// starts from. Writes out[0..n) and reports every trim, every infeasible piece
// and every clamped authored velocity through `report`. Returns n: a window is
// always solved whole. until_us: a successor of the newest knot is expected
// until then, 0 none (renderRun).
// plan: the ceilings the motion in flight was planned under, when they were
// lowered under it (chaseRun); null, the current ones. window: the bounds
// judged (Engine's win_lo, win_hi); null, 0..1 and the origin.
template <typename Report>
inline size_t solveWindow(const State& origin, uint64_t origin_us, const Knot* knots, size_t n,
                          const Config& cfg, Solved* out, Report&& report, Workspace& ws, uint64_t until_us = 0,
                          const Limits* plan = nullptr, const float* window = nullptr) {
    if (n == 0) return 0;
    K2_STAT(windows, 1);
    handles::Cfg c;
    c.lim = cfg.limits;
    c.lo = window ? window[0] : std::fmin(0.0f, origin.p);
    c.hi = window ? window[1] : std::fmax(1.0f, origin.p);
    c.holdEps = kHoldEps;
    c.lfloor = cfg.handle_floor;
    c.trim = cfg.trim_max * (c.hi - c.lo);
    c.smoothness = cfg.smoothness;
    c.trimLast = true;
    c.railStop = true;
    K2T_SOLVE(origin, origin_us, n, c);
    ws.passes = 0;
    State s = origin;
    uint64_t s_us = origin_us;
    size_t i = 0;
    // A knot outside the window (0..1, never the origin's extension of it) is
    // held to it, conditioned or not (kin-traw: unheld, a free knot at -7
    // rendered there; held to an origin outside, a knot led the motion
    // further out).
    // Config::condition: a knot the conditioner moved, or one after it.
    // Either reports its trim once, the share of its authored chord kept as
    // rendered; every report names the authored position.
    const bool conditioning = cfg.condition && cfg.trim_max >= 1.0f;
    auto shareOf = [&](size_t r, size_t first, const State& from) {
        const float prev = r > first ? out[r - 1].knot_p : from.p, authoredPrev = r > first ? knots[r - 1].p : from.p;
        const float chord = std::fabs(knots[r].p - prev), miss = std::fabs(out[r].knot_p - knots[r].p);
        out[r].share = miss == 0.0f ? 1.0f : chord > c.holdEps ? std::fmax(0.0f, 1.0f - miss / chord) : 0.0f;
        if (out[r].share < 1.0f && std::fabs(knots[r].p - authoredPrev) > c.holdEps)
            report(AnomalyKind::KnotTrimmed, r, out[r].t_us, knots[r].p, out[r].share);
    };
    auto inWindow = [&](const Knot& k) { Knot h = k; h.p = std::fmin(1.0f, std::fmax(0.0f, k.p)); return h; };
    bool handoff = false;   // the run before ended at a knot passKnot passed
    int warm = 0;           // the knots the run before solved, the last of them passed
    while (i < n) {
        if (knots[i].sample || junctionOf(knots[i]) == Junction::Hard) handoff = false;
        if (knots[i].sample && !knots[i].has_v) {
            // A run of position-only samples: the chase.
            size_t j = i + 1;
            while (j < n && j - i < kWindowKnots && knots[j].sample && !knots[j].has_v) ++j;
            bool held = false;
            for (size_t r = i; r < j; ++r) { ws.cond[r - i] = inWindow(knots[r]); held = held || ws.cond[r - i].p != knots[r].p; }
            if (chaseRun(s, s_us, held ? ws.cond : knots + i, j - i, c, out + i, plan ? *plan : cfg.limits)) {
                K2T_CHASE(i, j, out);
                for (size_t r = i; r < j; ++r) {
                    if (out[r].infeasible) report(AnomalyKind::PieceOverCeiling, r, out[r].t_us, knots[r].p, out[r].worst);
                    if (held && ws.cond[r - i].p != knots[r].p) shareOf(r, i, s);
                }
                s = State{out[j - 1].p, 0.0f, 0.0f};
                s_us = out[j - 1].t_us;
                i = j;
                continue;
            }
        }
        const Knot kh = inWindow(knots[i]);
        if (junctionOf(kh) == Junction::Hard && hardKnot(s, s_us, kh, c, out[i])) {
            K2T_HARD(i, out[i]);
            if (out[i].infeasible) report(AnomalyKind::PieceOverCeiling, i, out[i].t_us, knots[i].p, out[i].worst);
            if (kh.p != knots[i].p) shareOf(i, i, s);
            s = State{out[i].p, 0.0f, 0.0f};
            s_us = out[i].t_us;
            ++i;
            continue;
        }
        size_t j = i + 1;
        while (j < n && j - i < kWindowKnots && junctionOf(knots[j]) != Junction::Hard) ++j;
        const size_t asked = j;
        // trim_max under 1 bounds the render's own trims, which a conditioned
        // knot's would add to: the conditioner stands aside.
        bool held = false;
        if (conditioning) held = cond::condition(s, s_us, knots + i, j - i, c.lim, 0.0f, 1.0f, c.holdEps, kMinSpanUs, ws.cond) > 0;
        else for (size_t r = i; r < j; ++r) { ws.cond[r - i] = inWindow(knots[r]); held = held || ws.cond[r - i].p != knots[r].p; }
        if (held) {
            const Knot* kc = ws.cond;
            auto moved = [&](size_t r) { return kc[r - i].p != knots[r].p || (r > i && kc[r - 1 - i].p != knots[r - 1].p); };
            auto rep = [&](AnomalyKind k, size_t idx, uint64_t t, float, float d) {
                if (!(k == AnomalyKind::KnotTrimmed && moved(idx))) report(k, idx, t, knots[idx].p, d);
            };
            const State from = s;
            j = i + renderRun(s, s_us, kc, j - i, c, out + i, i, rep, ws, j == n ? until_us : 0, handoff ? warm : 0);
            for (size_t r = i; r < j; ++r) if (moved(r)) shareOf(r, i, from);
        } else {
            j = i + renderRun(s, s_us, knots + i, j - i, c, out + i, i, report, ws, j == n ? until_us : 0, handoff ? warm : 0);
        }
        // A run from a passed knot starts where that knot was passed: its first
        // knot passed off its authored position (lying flat on the pass, or a
        // corner ramp from it) is trimmed toward its predecessor and reported.
        if (handoff && !out[i].hard && out[i].share == 1.0f && std::fabs(out[i].knot_p - knots[i].p) > kKnotTol) shareOf(i, i - 1, s);
        handoff = j < asked && out[j - 1].hard;
        warm = int(j - i);
        s = State{out[j - 1].p, out[j - 1].v, out[j - 1].a};
        s_us = out[j - 1].t_us;
        i = j;
    }
    return n;
}

}  // namespace kinetic2

