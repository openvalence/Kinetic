// kinetic2/conditioner.hpp -- the conditioner: knots the ceilings cannot reach
// move to what they allow before the render, so the solver trims only the
// residual (Config::condition, kin-quis)
// Constraints:
// - Everything derives from the Limits and the window: no constant of one
//   machine. A run every ceiling can reach as authored is passed bit for bit.
// - reach() bounds the travel of ANY motion under the ceilings with free
//   accelerations at both ends, so it is never below what the renderer
//   delivers (it carries acceleration through a reversal): a tighter bound
//   costs stroke. Measured against the renderer in kin-quis.
// - + - * / and sqrt only, fixed iteration counts, no allocation: host, wasm
//   and the P4 condition bit for bit.
// - Only positions move (and an authored angle with its knot). No knot is
//   dropped, no time changes. A run is the knots between two reversals (a
//   hold, a sample or the window's end ends one too); the run from the origin
//   starts from its speed and acceleration, every later one from rest.
//   Every position stays in the window.
// - An inner knot is held to reachFree(), which starts from no acceleration:
//   with a free start acceleration the render was handed pieces it built
//   over amax (property seed 752, kin-quis).
// - The applied gain is a pure function of the window: no state between
//   solves, so a window renders the same whatever came before it.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "handles.hpp"
#include "types.hpp"

namespace kinetic2::cond {

// The fastest change from speed u up to vp (u <= vp), from any start
// acceleration to none: its seconds and its travel.
struct Leg { float t = 0.0f, d = 0.0f; };
inline Leg leg(float u, float vp, const Limits& L) {
    const float dv = vp - u, A = L.amax, J = L.jmax;
    if (!(dv > 0.0f)) return {};
    if (dv <= A * A / (2.0f * J)) {
        const float t = std::sqrt(2.0f * dv / J);
        return {t, u * t + J * t * t * t / 3.0f};
    }
    const float h = dv / A - A / (2.0f * J);
    return {h + A / J, u * h + 0.5f * A * h * h + (u + A * h) * (A / J) + A * A * A / (3.0f * J * J)};
}

// The farthest travel in T seconds from speed u0 to speed u1, each toward the
// move and held to [0, vmax], accelerations free at both ends.
inline float reach(float T, float u0, float u1, const Limits& L) {
    if (!(T > 0.0f)) return 0.0f;
    const float V = L.vmax, A = L.amax, J = L.jmax;
    u0 = std::fmin(V, std::fmax(0.0f, u0));
    u1 = std::fmin(V, std::fmax(0.0f, u1));
    auto both = [&](float vp, float& d) {
        const Leg a = leg(u0, vp, L), b = leg(u1, vp, L);
        d = a.d + b.d;
        return a.t + b.t;
    };
    float d = 0.0f;
    const float tV = both(V, d);
    if (tV <= T) return d + V * (T - tV);
    if (u0 == 0.0f && u1 == 0.0f) {
        // Reversal to reversal: the peak at T / 2, jerk-bound below 2 amax / jmax.
        if (T <= 2.0f * A / J) return J * T * T * T / 12.0f;
        return 0.25f * A * T * T - A * A * A / (3.0f * J * J);
    }
    float lo = std::fmax(u0, u1);
    if (both(lo, d) >= T) return lo * T;
    float hi = V;
    for (int it = 0; it < 24; ++it) {
        const float mid = 0.5f * (lo + hi);
        if (both(mid, d) < T) lo = mid; else hi = mid;
    }
    both(hi, d);
    return d;
}

// The farthest travel in T seconds from speed u0 (toward the move, held to
// [0, vmax]) and no acceleration, the end speed free: jmax up to amax, then
// amax, never past vmax.
inline float reachFree(float T, float u0, const Limits& L) {
    if (!(T > 0.0f)) return 0.0f;
    const float V = L.vmax, A = L.amax, J = L.jmax;
    u0 = std::fmin(V, std::fmax(0.0f, u0));
    const float t1 = A / J;
    float d;
    if (T <= t1) d = u0 * T + J * T * T * T / 6.0f;
    else {
        const float h = T - t1;
        d = u0 * t1 + J * t1 * t1 * t1 / 6.0f + (u0 + 0.5f * A * t1) * h + 0.5f * A * h * h;
    }
    return std::fmin(d, V * T);
}

// A start acceleration a0 against the move (a0 < 0, toward the move
// positive) first ramps out at jmax: the seconds, travel and speed that takes.
// From its end the bounds above apply.
struct Unwind { float t = 0.0f, d = 0.0f, u = 0.0f; };
inline Unwind unwind(float u0, float a0, const Limits& L) {
    if (!(a0 < 0.0f)) return {0.0f, 0.0f, u0};
    const float t = -a0 / L.jmax;
    return {t, u0 * t + 0.5f * a0 * t * t + L.jmax * t * t * t / 6.0f, u0 + 0.5f * a0 * t};
}
// reach() and reachFree() from speed u0 and acceleration a0 (toward the move).
inline float reachFrom(float T, float u0, float a0, float u1, bool free, const Limits& L) {
    const Unwind w = unwind(u0, a0, L);
    if (T <= w.t) return std::fmax(0.0f, u0 * T + 0.5f * a0 * T * T + L.jmax * T * T * T / 6.0f);
    return std::fmax(0.0f, w.d + (free ? reachFree(T - w.t, w.u, L) : reach(T - w.t, w.u, u1, L)));
}

// Conditions kn[0..n) (n <= the caller's room) from state s at s_us into
// o[0..n), inside the window [lo, hi]. Returns how many knots moved; at 0, o
// is a copy of kn.
inline size_t condition(const State& s, uint64_t s_us, const Knot* kn, size_t n, const Limits& L, float lo, float hi,
                        float holdEps, uint64_t minSpanUs, Knot* o) {
    auto sign = [holdEps](float d) { return std::fabs(d) <= holdEps ? 0 : d > 0.0f ? 1 : -1; };
    auto after = [minSpanUs](uint64_t t, uint64_t prev) { return t > prev + minSpanUs ? t : prev + minSpanUs; };
    // Whether knot i ends its run (a its first knot): the next chord turns, holds, or there is none.
    auto ends = [&](size_t i, size_t a, float pa) {
        const int sg = sign(kn[i].p - (i == a ? pa : kn[i - 1].p));
        return i + 1 == n || kn[i + 1].sample || sign(kn[i + 1].p - kn[i].p) != sg;
    };
    // The speed toward the move a run ends with: its knot's angle, free at the window's end.
    auto endSpeed = [&](size_t i, float dir) { return i + 1 == n && !kn[i].has_v ? L.vmax : kn[i].has_v ? kn[i].v * dir : 0.0f; };
    size_t moved = 0;
    float pa = s.p, xa = s.p, ua = s.v, aa = s.a;   // the run's start: authored, conditioned, speed, acceleration
    uint64_t ta = s_us, tp = s_us;
    size_t a = 0;
    for (size_t i = 0; i < n; ++i) {
        o[i] = kn[i];
        if (kn[i].sample) {
            o[i].p = std::fmin(hi, std::fmax(lo, kn[i].p));
            moved += o[i].p != kn[i].p;
            pa = kn[i].p; xa = o[i].p; ua = 0.0f; aa = 0.0f; ta = tp = kn[i].t_us; a = i + 1;
            continue;
        }
        tp = after(kn[i].t_us, tp);
        if (!ends(i, a, pa)) continue;
        const float E = kn[i].p - pa, dir = E > 0.0f ? 1.0f : -1.0f;
        const float R = reachFrom(float(tp - ta) * 1e-6f, ua * dir, aa * dir, endSpeed(i, dir), false, L);
        // Toward the authored end, at most R from where the run before ended
        // (a reachable run with an unmoved start lands on it exactly). A run
        // the ceilings cannot reach as authored blends, by how far past R it
        // asks (fully at 2 R), to keeping its direction: toward its end, at
        // least as far as the run after it can return (a vibration keeps
        // vibrating wherever it was left). Continuous in every input.
        float xb = kn[i].p;
        const float tr = (kn[i].p - xa) * dir;
        if (std::fabs(E) > R || tr > R || tr < -R) {
            float Rn = R;
            if (i + 1 < n && !kn[i + 1].sample) {
                size_t j = i + 1;
                uint64_t tj = after(kn[j].t_us, tp);
                while (!ends(j, i + 1, kn[i].p)) { ++j; tj = after(kn[j].t_us, tj); }
                Rn = std::fmin(R, reach(float(tj - tp) * 1e-6f, 0.0f, endSpeed(j, -dir), L));
            }
            const float f = R > 0.0f ? std::fmin(1.0f, std::fmax(0.0f, (std::fabs(E) - R) / R)) : 1.0f;
            xb = xa + dir * ((1.0f - f) * std::fmin(R, std::fmax(-R, tr)) + f * std::fmin(R, std::fmax(Rn, tr)));
        }
        xb = std::fmin(hi, std::fmax(lo, xb));
        uint64_t tr_us = ta, tq = ta;
        float pq = xa;   // the knot before r, conditioned, and its time
        for (size_t r = a; r <= i; ++r) {
            float q = xb;
            tr_us = r < i ? after(kn[r].t_us, tr_us) : tp;
            if (r < i) {
                // Inner knots: kept when neither end moved, else scaled with
                // the run; then held to what their own time reaches from the
                // run's start.
                q = xb == kn[i].p && xa == pa ? kn[r].p : E != 0.0f ? xa + (kn[r].p - pa) * (xb - xa) / E : xa;
                const float Ri = reachFrom(float(tr_us - ta) * 1e-6f, ua * dir, aa * dir, 0.0f, true, L);
                if (q > xa + Ri) q = xa + Ri; else if (q < xa - Ri) q = xa - Ri;
                q = std::fmin(hi, std::fmax(lo, q));
            }
            if (q != kn[r].p) {
                o[r].p = q;
                // A moved knot's authored angle keeps to its new chord, as the
                // render holds a trimmed one (handles::bandHold).
                if (o[r].has_v) o[r].v = handles::bandHold(o[r].v, q - pq, float(tr_us - tq) * 1e-6f);
                ++moved;
            }
            pq = q;
            tq = tr_us;
        }
        pa = kn[i].p; xa = xb; ua = 0.0f; aa = 0.0f; ta = tp; a = i + 1;
    }
    return moved;
}

}  // namespace kinetic2::cond
