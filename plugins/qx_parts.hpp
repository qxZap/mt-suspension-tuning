// The panel's drawing of one side's suspension (ViewParts from the front, ViewPartsTop from above), in the card's own
// pixels. Shared with the panel's preview (MoreTuning/SuspensionPanel/panel_widgets.cpp), so both draw the same.
// Same places as pose() in suspension_tuning.cpp, at rest and wheels straight: change one, change the other.
#pragma once
#include <cmath>
namespace qx {
struct Setup {  // cm; what the axle carries
    double R = 33, W = 20, cIn = 0, eIn = 10, inset = 0; bool driven = false;
    double disc = 1, brake = 0, upIn = 0, upUp = 0, lowIn = 0, lowUp = 0, topIn = 0, topUp = 0, topFwd = 0, size = 1, armIn = 0, armUp = 0, spread = 50, cvOff = 0;
};
enum Lit { L_NONE, L_UPPER, L_LOWER, L_TOP, L_SIZE, L_PIVOT, L_SPREAD, L_JOINT };  // what the last moved setting moves
struct Seg { const char* name; double x0, y0, x1, y1, w; bool on, lit; };  // from its top end to its bottom end
struct Dot { const char* name; double x, y; bool on, lit; };
struct Parts { Seg seg[6]; Dot dot[7]; };
inline Parts layParts(const Setup& s, const Setup& stock, bool above, Lit lit) {
    const double X0 = -104, Y0 = above ? 72 : 80, k = 74 / s.R;  // the hub, and the drawn wheel's radius over the real one
    struct P { double in, up, fwd; };
    struct All { P hub, U, J, top, a, b, joint, S; };
    auto at = [](const Setup& s) {
        double sc = s.R * 0.45 * s.disc / 30, h = s.cIn + s.inset * s.W - s.brake, D = s.R * 0.32;
        D = D < 6 ? 6 : D > 60 ? 60 : D;
        double reach = s.eIn + D * 0.55 + 1.5 - h;
        if (reach < 9 * sc) reach = 9 * sc;
        double u = reach + s.upIn, l = reach + s.lowIn, stub = 3.5 * sc + s.cvOff;
        if (u < 4.5 * sc) u = 4.5 * sc;
        if (l < 4.5 * sc) l = 4.5 * sc;
        double pin = s.eIn + s.R * 1.1 + s.armIn, pup = -s.R * 0.32 + s.armUp;
        return All{{h, 0, 0}, {h + u, s.upUp + 28 * sc, 0}, {h + l, s.lowUp - 23 * sc, 0}, {s.eIn + s.R * 0.35 + s.topIn, s.R * 0.72 + s.topUp, s.topFwd},
                   {pin, pup, s.spread / 2}, {pin, pup, -s.spread / 2}, {h + 4.5 * sc + (stub < 2 ? 2 : stub), 0, 0}, {s.eIn + s.R * 1.3, 0, 0}};
    };
    All p = at(s), q = at(stock);
    auto keep = [](double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; };  // a far setting stays at the edge
    auto x = [&](const P& a) { return keep(X0 + a.in * k, -164, 164); };
    auto y = [&](const P& a) { return above ? keep(Y0 - a.fwd * k, 6, 138) : keep(Y0 - a.up * k, 6, 138); };
    auto seg = [&](const char* n, const P& a, const P& b, double w, bool on, bool l) { return Seg{n, x(a), y(a), x(b), y(b), w, on, l}; };
    auto dot = [&](const char* n, const P& a, bool on, bool l) { return Dot{n, x(a), y(a), on, l}; };
    double coil = std::fmin(s.R * 0.32 * k * 1.35, 0.42 * std::hypot(x(p.top) - x(p.U), y(p.top) - y(p.U))) * s.size;  // a short one stays in proportion
    const P* g = lit == L_UPPER ? &q.U : lit == L_LOWER ? &q.J : lit == L_TOP ? &q.top : lit == L_PIVOT || lit == L_SPREAD ? &q.a : lit == L_JOINT ? &q.joint : nullptr;
    const P* now = lit == L_UPPER ? &p.U : lit == L_LOWER ? &p.J : lit == L_TOP ? &p.top : lit == L_PIVOT || lit == L_SPREAD ? &p.a : &p.joint;
    bool moved = g && std::fabs(x(*g) - x(*now)) + std::fabs(y(*g) - y(*now)) > 3;
    bool arm = lit == L_PIVOT || lit == L_SPREAD;
    return {{seg("PShaft", p.hub, p.S, 6, s.driven, false), seg("PArm", p.J, p.a, 6, true, arm), seg("PArm2", p.J, p.b, 6, above, arm),
             seg("PUpper", p.U, p.hub, 7, true, lit == L_UPPER), seg("PLower", p.hub, p.J, 7, true, lit == L_LOWER),
             seg("PCoil", p.top, p.U, keep(coil, 8, 70), true, lit == L_SIZE || lit == L_TOP)},
            {dot("PGhost", g ? *g : p.hub, moved, false), dot("PTopDot", p.top, true, lit == L_TOP), dot("PUpDot", p.U, true, lit == L_UPPER), dot("PLowDot", p.J, true, lit == L_LOWER),
             dot("PPivot", p.a, true, arm), dot("PPivot2", p.b, above, arm), dot("PJoint", p.joint, s.driven, lit == L_JOINT)}};
}
inline double tiltOf(const Seg& s) { return std::atan2(-(s.x1 - s.x0), s.y1 - s.y0) * 180 / 3.14159265358979; }  // of an upright bar, clockwise
inline double lengthOf(const Seg& s) { double l = std::hypot(s.x1 - s.x0, s.y1 - s.y0); return l < 1 ? 1 : l; }
inline const float P_LIT[4] = {1.0f, 0.38f, 0.04f, 1}, P_BAR[4] = {0.30f, 0.32f, 0.36f, 1}, P_DOT[4] = {0.62f, 0.65f, 0.70f, 1}, P_COIL[4] = {1, 1, 1, 1}, P_GHOST[4] = {1, 1, 1, 0.28f};
}  // namespace qx
