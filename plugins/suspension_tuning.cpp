#include <atomic>
#include <array>
#include <unordered_map>
// Suspension Tuning -- a brake disc + caliper and a coilover at every wheel, as
// plugins\mt_plugin_SuspensionTuning.dll. Local visuals only: nothing replicated, no physics touched.
//
// What drives it: each MHWheelComponent (MTVehicle.Wheels) is moved by the game every frame --
// RelativeLocation carries the suspension travel, RelativeRotation the spin and the steer. The
// wheel CDO's RelativeLocation is the blueprint's own wheel position, which is the fixed reference
// the top mount hangs off: a raised (dune) build puts the live wheel further below it, so the shock
// reads longer. Steer comes off the wheel's axle direction (the Y axis of its rotation), which spin
// leaves alone -- so the brake unit steers with the wheel but never turns with it.
//
// The coilover grows from the wheel's socket -- the blueprint's own wheel position, fixed on the
// body -- a little inboard and above it, down to the knuckle at the tyre's inner face. It is the
// Suspension attachment's mesh (PolygonStreetRacer SM_Prop_Suspension_01) stretched to that length,
// so ride height, spacers and wheel width lengthen and lean it, and it never rises past the arch.
// Below it a knuckle carries the disc, a lower arm runs from the knuckle to a pivot fixed at the
// socket, and a driven wheel (one with a differential or drive shaft) gets a half-shaft to the
// body's middle -- so the brake reads as part of the car. Arini's SM_Coilover (Spring/Damper slots),
// SM_Knuckle, SM_HalfShaft and SM_ControlArm (/Game/SuspensionVisuals); BasicShapes without them.
// Paint: a fitted brake kit lists Brake Caliper, Brake Disc, Suspension and Dampers on the game's
// own Paint screen (its ColorSlots); the colours come back from Customization.BodyColors by slot name.
// All pieces are added to the vehicle at runtime and attached to the wheel's own parent, so their
// relative transforms are in the same space as the wheel's, and re-posed within ~1 ms of the game
// moving the wheel (a thread of its own queues the tick every millisecond; an unmoved wheel costs a compare).
//
// Cost: only the MaxVehicles nearest the camera within Range metres are decorated, one new vehicle
// per frame at most. Components are made once per vehicle and destroyed when it leaves the range.
// A piece is moved only when its wheel moved or steered. One tick queued at a time, no per-frame
// allocation or logging. A fault in the tick pauses it, five stop it for the session.
//
// Settings: plugins\suspension_tuning.ini [General] Disabled, [SuspensionTuning] Range (60 m),
// MaxVehicles (8), BrakeInset (0.25: how far the disc sits inboard of the tyre centre, in tyre widths).
// Per car, opt-in: Tuning > Brakes & Suspension > Detailed suspension On, and only on the player's own cars (not rented,
// not another player's, not traffic or a dealer's); every other car gets nothing, so it costs nothing.
//
// shortcut: vehicles with fewer than three wheels (bikes) are skipped, and a dual-wheel pair gets
// one set on the inner wheel. Solid axles still get a coilover per wheel.
// The brake unit is Arini's disc + caliper cut from a pack wheel (/Game/SuspensionVisuals, in the MoreTuning pak);
// without them, primitives.
// shortcut: which end of the prop is the spring is a guess; [SuspensionTuning] FlipShock=1 turns it.

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>
#include <string>
#include <vector>
#include "../include/mt_plugin.hpp"
#include "qx_panel.hpp"
#include <timeapi.h>
#pragma comment(lib, "winmm.lib")

using namespace mt;

struct Ref { int index; uintptr_t ptr; };
static bool alive(const Ref& r) { return r.ptr && api->object(r.index) == r.ptr; }
static Ref refOf(uintptr_t o) { return {o ? get<int>(o + L().obj_index) : 0, o}; }
static bool usable(const Ref& r) { return alive(r) && !(get<uint32_t>(r.ptr + L().obj_flags) & 0x18000); }  // not being destroyed

struct FStr { const wchar_t* data; int num, max; };
static FStr str(const wchar_t* s) { int n = (int)wcslen(s) + 1; return {s, n, n}; }

// ---- math (UE: X forward, Y right, Z up; FQuat x y z w) ----
struct V { double x, y, z; };
struct Q { double x, y, z, w; };
static V add(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static V sub(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static V mul(V a, double k) { return {a.x * k, a.y * k, a.z * k}; }
static double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static double len(V a) { return sqrt(dot(a, a)); }
static Q qmul(Q a, Q b) {
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
static V rot(Q q, V v) {
    V u{q.x, q.y, q.z}, t = mul(cross(u, v), 2);
    return add(add(v, mul(t, q.w)), cross(u, t));
}
static Q axisAngle(V a, double r) { double s = sin(r / 2); return {a.x * s, a.y * s, a.z * s, cos(r / 2)}; }
static Q fromZ(V u) {  // the rotation taking +Z onto unit u
    V ax = cross({0, 0, 1}, u);
    double s = len(ax), c = u.z;
    if (s < 1e-9) return c > 0 ? Q{0, 0, 0, 1} : Q{1, 0, 0, 0};
    return axisAngle(mul(ax, 1 / s), atan2(s, c));
}
static Q fromBasis(V x, V y, V z) {  // the rotation taking X, Y, Z onto these unit axes
    double t = x.x + y.y + z.z;
    if (t > 0) { double r = sqrt(1 + t) * 2; return {(y.z - z.y) / r, (z.x - x.z) / r, (x.y - y.x) / r, r / 4}; }
    if (x.x > y.y && x.x > z.z) { double r = sqrt(1 + x.x - y.y - z.z) * 2; return {r / 4, (y.x + x.y) / r, (z.x + x.z) / r, (y.z - z.y) / r}; }
    if (y.y > z.z) { double r = sqrt(1 + y.y - x.x - z.z) * 2; return {(y.x + x.y) / r, r / 4, (z.y + y.z) / r, (z.x - x.z) / r}; }
    double r = sqrt(1 + z.z - x.x - y.y) * 2; return {(z.x + x.z) / r, (z.y + y.z) / r, r / 4, (x.y - y.x) / r};
}
static Q along(V u, V ref) {  // Z on u, X square to u and ref (so a flat piece lies with ref through its thickness)
    V x = cross(ref, u);
    if (len(x) < 1e-6) x = cross(V{1, 0, 0}, u);
    x = mul(x, 1 / len(x));
    return fromBasis(x, cross(u, x), u);
}
static Q yAlong(V a) {  // Y on unit a, Z as near up as it can be (a flat piece lies flat)
    V x = cross(a, V{0, 0, 1});
    if (len(x) < 1e-6) x = V{1, 0, 0};
    x = mul(x, 1 / len(x));
    return fromBasis(x, a, cross(x, a));
}
static const double PI = 3.14159265358979;

// ---- engine ----
static uintptr_t cVeh, cWheel, cMesh, fAdd, fFinish, fSetMesh, fMobility, fCollision, fShadow, fSetMaterial, fXf, fAttach, fDestroy, fSetVisComp;
static uintptr_t fMeshBounds, fLoc, fCompLoc, fCamMgr, fCamLoc, gameplayCDO, fMakeMid, matCDO, fMidColor, fToName, stringCDO;
static uintptr_t fPath, fRef, fLoad, systemCDO, fRendered;
static int oParts = -1, oPartKey = -1, oPartSlot = -1, partSize;
static int oId = -1;  // MTVehicle.Net_VehicleId: the key of a car's Tuning settings
static bool kPaintSlots = true, kDirt = true, kSpin = true;  // [SuspensionTuning] PaintSlots / Dirt / Spin
static bool kAlignment = true;   // [SuspensionTuning] Alignment: the camber and the toe on the wheel
static bool kDebug = false;  // [SuspensionTuning] Debug=1: the per-wheel status, sync, paint probe and colour dumps (12-18: off for play)
static bool kTireVisual = true;  // [SuspensionTuning] TyreVisual: the plugin draws the tyre, so the camber sticks
// The caster is the game's own (CasterDegree on the wheel); the camber and the toe the game has not, so they
// are added to the wheel's rotation.
static int oCaster = -1, oSteer = -1;
static int kSettleMs = 10000;                                // [SuspensionTuning] SettleSeconds
static const char* volatile gStep = "-";  // what the tick is doing, for a fault's log line
static int oBodyColors = -1, oColSlot, oColColor, colSize, oDiffComp = -1, oShaftComp = -1;  // paint, and whether a wheel is driven
static const int SLOT_BRAKE_POWER = 202;  // EMTVehiclePartSlot::BrakePower (usmap 720T6)
static int oWheels, oRelLoc, oRelRot, oRelScale, oParent, oRoot, oStaticMesh, pXf, pXfTeleport;
static int kRange, kMax;
static double kInset;
static bool kFlip;

static uintptr_t loadAsset(const wchar_t* path) {
    unsigned char a[0x80] = {0}, b[0x80] = {0}, c[0x80] = {0};
    FStr s = str(path);
    int in = off(fRef, "SoftObjectPath"), load = off(fLoad, "Asset"), got = off(fLoad, "ReturnValue");
    memcpy(a + off(fPath, "PathString"), &s, sizeof s);
    api->process_event(systemCDO, fPath, a);
    memcpy(b + in, a + off(fPath, "ReturnValue"), off(fRef, "ReturnValue") - in);
    api->process_event(systemCDO, fRef, b);
    memcpy(c + load, b + off(fRef, "ReturnValue"), got - load);
    api->process_event(systemCDO, fLoad, c);
    uintptr_t out = 0;
    memcpy(&out, c + got, 8);
    return rooted(out);
}

// A mesh's local box: centre and full size.
struct Box { V centre, size; };
static Box boundsOf(uintptr_t mesh) {
    unsigned char b[0x40] = {0};
    api->process_event(mesh, fMeshBounds, b);
    V o, e; memcpy(&o, b, 24); memcpy(&e, b + 24, 24);
    return {o, mul(e, 2)};
}

// ---- assets: kept by Ref, reloaded when the GC took them (nothing holds them with no car decorated) ----
// Calipers: the kit's colour (MoreTuning's C0001_BBK<mm>_<Colour> BrakePower rows), else grey.
enum { M_DISC, M_BODY, M_GREY, M_RED, M_YELLOW, M_BLUE, M_BLACK, M_SILVER, M_GOLD, NMAT };
static const float COLOURS[NMAT][3] = {{0.06f, 0.06f, 0.065f}, {0.03f, 0.03f, 0.035f}, {0.30f, 0.30f, 0.32f}, {0.55f, 0.02f, 0.01f}, {0.85f, 0.60f, 0.02f},
                                       {0.02f, 0.10f, 0.55f}, {0.02f, 0.02f, 0.02f}, {0.70f, 0.71f, 0.73f}, {0.75f, 0.52f, 0.12f}};
static const char* const KIT_COLOURS[] = {"Red", "Yellow", "Blue", "Black", "Silver", "Gold"};  // M_RED.. in order
static Ref cylinder, cube, shock, disc, caliper, mats[NMAT];
static Ref coil, knuckle, halfShaft, arm, kHub, kWeb, kMounts, spacer, kArm, kEye, kBall, spBody, spLugs, shStub, cvBoot, cvInner, cvBall, cvRubber, coBot, coTop, coBody, coSpring, dBody, dRod, armBall, armLink, armBush;  // the coilover split: rigid eyes, stretching middle  // kEye/kBall: the mounts split, each moved on its own  // kArm: the two rods hub -> mounts, in place of the web  // kHub/kWeb/kMounts: the knuckle split so only the web stretches  // Arini's suspension set (/Game/SuspensionVisuals)
static bool suspMesh;
static bool brakeMesh;  // Arini's disc + caliper (cut from a pack wheel), painted through M_Body
static Box cylBox, cubeBox, shockBox;
static Q shockPre;  // turns the prop's long axis onto +Z
static uint64_t colorName;

// A material of our own in one colour (linear RGB): M_Body under Arini's meshes, else BasicShapeMaterial.
static Ref newMid(uintptr_t world, const float rgb[3]) {
    uintptr_t base = brakeMesh ? loadAsset(L"/Game/Cars/Materials/Body/M_Body.M_Body") : 0;
    if (!base) base = loadAsset(L"/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial");
    if (!base) return {};
    unsigned char p[0x40] = {0};
    memcpy(p + off(fMakeMid, "WorldContextObject"), &world, 8);
    memcpy(p + off(fMakeMid, "Parent"), &base, 8);
    api->process_event(matCDO, fMakeMid, p);
    uintptr_t mid = 0;
    memcpy(&mid, p + off(fMakeMid, "ReturnValue"), 8);
    if (mid) {
        struct { uint64_t name; float rgba[4]; } c = {colorName, {rgb[0], rgb[1], rgb[2], 1}};
        api->process_event(mid, fMidColor, &c);
    }
    return refOf(mid);
}
static void setColour(const Ref& mid, uint32_t bgra) {  // the Paint screen's sRGB FColor, as linear
    float rgb[3] = {(float)pow(((bgra >> 16) & 255) / 255.0, 2.2), (float)pow(((bgra >> 8) & 255) / 255.0, 2.2), (float)pow((bgra & 255) / 255.0, 2.2)};
    struct { uint64_t name; float rgba[4]; } c = {colorName, {rgb[0], rgb[1], rgb[2], 1}};
    if (usable(mid)) api->process_event(mid.ptr, fMidColor, &c);
}
// ---- dirt (0.7.20): M_Body draws it from Dirt* parameters the game's MTVehicleDirtComponent sets on each car
// material (state texture, lookups, the wheel's sample offset, the wheel-uniform mask). Our pieces are wheel parts,
// so each corner's materials take every Dirt* parameter of its own wheel's material: the same dirt as that wheel.
static int oSclVals = -2, oVecVals, oTexVals, sclSize, vecSize, texSize, oInfoName, oSclVal, oVecVal, oTexVal;
static uintptr_t cMatInst, fMidScalar, fMidTex, fGetMat;
static bool dirtReady() {
    if (oSclVals != -2) return oSclVals >= 0;
    oSclVals = -1;
    cMatInst = api->find_object("Class", "MaterialInstance", "/Script/Engine");
    uintptr_t sScl = api->find_object("ScriptStruct", "ScalarParameterValue", "/Script/Engine"),
              sVec = api->find_object("ScriptStruct", "VectorParameterValue", "/Script/Engine"),
              sTex = api->find_object("ScriptStruct", "TextureParameterValue", "/Script/Engine"),
              sInfo = api->find_object("ScriptStruct", "MaterialParameterInfo", "/Script/Engine");
    fMidScalar = api->find_object("Function", "SetScalarParameterValue", "MaterialInstanceDynamic");
    fMidTex = api->find_object("Function", "SetTextureParameterValue", "MaterialInstanceDynamic");
    fGetMat = api->find_object("Function", "GetMaterial", "PrimitiveComponent");
    if (!cMatInst || !sScl || !sVec || !sTex || !sInfo || !fMidScalar || !fMidTex || !fGetMat) { MT_LOG("dirt: material layout not found -- pieces stay clean"); return false; }
    int vals[3] = {off(cMatInst, "ScalarParameterValues"), off(cMatInst, "VectorParameterValues"), off(cMatInst, "TextureParameterValues")};
    int info = off(sScl, "ParameterInfo");
    oInfoName = off(sInfo, "Name");
    oSclVal = off(sScl, "ParameterValue"); oVecVal = off(sVec, "ParameterValue"); oTexVal = off(sTex, "ParameterValue");
    sclSize = get<int>(sScl + L().struct_child_props + 8); vecSize = get<int>(sVec + L().struct_child_props + 8); texSize = get<int>(sTex + L().struct_child_props + 8);
    if (vals[0] < 0 || vals[1] < 0 || vals[2] < 0 || info != 0 || oInfoName != 0 || oSclVal < 0 || oVecVal < 0 || oTexVal < 0 || sclSize <= 0 || vecSize <= 0 || texSize <= 0) {
        MT_LOG("dirt: parameter layout not as expected -- pieces stay clean"); return false;
    }
    oVecVals = vals[1]; oTexVals = vals[2]; oSclVals = vals[0];
    return true;
}
static bool isDirtName(uintptr_t at) { char b[64]; return api->fname(at, b, sizeof b) && !strncmp(b, "Dirt", 4); }
// The wheel's first material that carries the dirt state texture.
static uintptr_t dirtSource(uintptr_t wheel) {
    for (int slot = 0; slot < 6; slot++) {
        struct { int index; uintptr_t ret; } q = {slot, 0};
        api->process_event(wheel, fGetMat, &q);
        if (!q.ret || !api->is_a(classOf(q.ret), cMatInst)) continue;
        uintptr_t d = get<uintptr_t>(q.ret + oTexVals);
        int n = get<int>(q.ret + oTexVals + 8);
        for (int i = 0; d && i < n && i < 64; i++)
            if (isDirtName(d + (uintptr_t)i * texSize + oInfoName) && get<uintptr_t>(d + (uintptr_t)i * texSize + oTexVal)) return q.ret;
    }
    return 0;
}
static int copyDirt(uintptr_t from, const Ref& to) {
    if (!from || !usable(to)) return 0;
    int done = 0;
    uintptr_t d = get<uintptr_t>(from + oSclVals); int n = get<int>(from + oSclVals + 8);
    for (int i = 0; d && i < n && i < 128; i++) {
        uintptr_t e = d + (uintptr_t)i * sclSize;
        if (!isDirtName(e + oInfoName)) continue;
        struct { uint64_t name; float v; } q = {get<uint64_t>(e + oInfoName), get<float>(e + oSclVal)};
        api->process_event(to.ptr, fMidScalar, &q); done++;
    }
    d = get<uintptr_t>(from + oVecVals); n = get<int>(from + oVecVals + 8);
    for (int i = 0; d && i < n && i < 128; i++) {
        uintptr_t e = d + (uintptr_t)i * vecSize;
        if (!isDirtName(e + oInfoName)) continue;
        struct { uint64_t name; float c[4]; } q = {get<uint64_t>(e + oInfoName), {}};
        rd(e + oVecVal, q.c, sizeof q.c);
        api->process_event(to.ptr, fMidColor, &q); done++;
    }
    d = get<uintptr_t>(from + oTexVals); n = get<int>(from + oTexVals + 8);
    for (int i = 0; d && i < n && i < 128; i++) {
        uintptr_t e = d + (uintptr_t)i * texSize;
        if (!isDirtName(e + oInfoName)) continue;
        struct { uint64_t name; uintptr_t t; } q = {get<uint64_t>(e + oInfoName), get<uintptr_t>(e + oTexVal)};
        if (q.t) { api->process_event(to.ptr, fMidTex, &q); done++; }
    }
    return done;
}
static void setMat(const Ref& piece, const Ref& m, int slot = 0) {
    if (!usable(piece) || !usable(m)) return;
    unsigned char q[0x20] = {0};
    memcpy(q + off(fSetMaterial, "ElementIndex"), &slot, 4);
    memcpy(q + off(fSetMaterial, "Material"), &m.ptr, 8);
    api->process_event(piece.ptr, fSetMaterial, q);
}

static bool assets(uintptr_t world) {
    if (!usable(cylinder)) { cylinder = refOf(loadAsset(L"/Engine/BasicShapes/Cylinder.Cylinder")); if (cylinder.ptr) cylBox = boundsOf(cylinder.ptr); }
    if (!usable(cube)) { cube = refOf(loadAsset(L"/Engine/BasicShapes/Cube.Cube")); if (cube.ptr) cubeBox = boundsOf(cube.ptr); }
    if (!cylinder.ptr || !cube.ptr || cylBox.size.z <= 0 || cubeBox.size.z <= 0) return false;
    if (!usable(shock)) {
        shock = refOf(loadAsset(L"/Game/Models/PolygonStreetRacer/Meshes/Props/SM_Prop_Suspension_01.SM_Prop_Suspension_01"));
        if (shock.ptr) {
            shockBox = boundsOf(shock.ptr);
            V z = shockBox.size;
            shockPre = z.x >= z.y && z.x >= z.z ? axisAngle({0, 1, 0}, -PI / 2) : z.y >= z.z ? axisAngle({1, 0, 0}, PI / 2) : Q{0, 0, 0, 1};
            if (kFlip) shockPre = qmul(axisAngle({1, 0, 0}, PI), shockPre);
            static bool told;
            if (!told) { told = true; MT_LOG("shock mesh %.1f x %.1f x %.1f cm", z.x, z.y, z.z); }
        } else MT_LOG("shock mesh not found -- plain cylinders instead");
    }
    if (!colorName) {
        unsigned char n[0x40] = {0};
        FStr name = str(L"Color");
        memcpy(n + off(fToName, "InString"), &name, sizeof name);
        api->process_event(stringCDO, fToName, n);
        memcpy(&colorName, n + off(fToName, "ReturnValue"), 8);
    }
    if (!usable(disc)) disc = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_BrakeDisc.SM_BrakeDisc"));
    if (!usable(caliper)) caliper = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_BrakeCaliper.SM_BrakeCaliper"));
    if (!usable(coil)) coil = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_Coilover.SM_Coilover"));
    if (!usable(knuckle)) knuckle = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_Knuckle.SM_Knuckle"));
    if (!usable(halfShaft)) halfShaft = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_HalfShaft.SM_HalfShaft"));
    if (!usable(arm)) arm = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_ControlArm.SM_ControlArm"));
    if (!usable(kHub)) kHub = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_KnuckleHub.SM_KnuckleHub"));
    if (!usable(kWeb)) kWeb = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_KnuckleWeb.SM_KnuckleWeb"));
    if (!usable(kMounts)) kMounts = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_KnuckleMounts.SM_KnuckleMounts"));
    if (!usable(spBody)) spBody = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_BrakeSpacerBody.SM_BrakeSpacerBody"));
    if (!usable(spLugs)) spLugs = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_BrakeSpacerLugs.SM_BrakeSpacerLugs"));
    if (!usable(armBall)) armBall = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_ArmBall.SM_ArmBall"));
    if (!usable(armLink)) armLink = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_ArmLink.SM_ArmLink"));
    if (!usable(armBush)) armBush = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_ArmBushing.SM_ArmBushing"));
    if (!usable(coSpring)) coSpring = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_CoiloverSpring.SM_CoiloverSpring"));
    if (!usable(dBody)) dBody = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_DamperBody.SM_DamperBody"));
    if (!usable(dRod)) dRod = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_DamperRod.SM_DamperRod"));
    if (!usable(coBot)) coBot = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_CoiloverBottom.SM_CoiloverBottom"));
    if (!usable(coTop)) coTop = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_CoiloverTop.SM_CoiloverTop"));
    if (!usable(coBody)) coBody = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_CoiloverBody.SM_CoiloverBody"));
    if (!usable(shStub)) shStub = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_ShaftStub.SM_ShaftStub"));
    if (!usable(cvBoot)) cvBoot = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_CVBoot.SM_CVBoot"));
    if (!usable(cvBall)) cvBall = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_CVBall.SM_CVBall"));
    if (!usable(cvRubber)) cvRubber = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_CVBootRubber.SM_CVBootRubber"));
    if (!usable(cvInner)) cvInner = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_CVInner.SM_CVInner"));
    if (!usable(kEye)) kEye = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_KnuckleEye.SM_KnuckleEye"));
    if (!usable(kBall)) kBall = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_KnuckleBall.SM_KnuckleBall"));
    if (!usable(kArm)) kArm = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_KnuckleArm.SM_KnuckleArm"));
    if (!usable(spacer)) spacer = refOf(loadAsset(L"/Game/SuspensionVisuals/SM_BrakeSpacer.SM_BrakeSpacer"));
    bool hadSusp = suspMesh;
    suspMesh = coil.ptr && knuckle.ptr && halfShaft.ptr && arm.ptr;
    static bool toldSusp, toldBrake;  // log the first answer too: a missing pak used to be silent
    if (suspMesh != hadSusp || !toldSusp) { toldSusp = true; MT_LOG(suspMesh ? "suspension: coilover, knuckle, half-shaft and arm meshes" : "suspension meshes not found (is qxZap_SuspensionVisuals_P enabled under Mods?) -- plain shapes instead"); }
    bool had = brakeMesh;
    brakeMesh = disc.ptr && caliper.ptr;
    if (brakeMesh != had || !toldBrake) {
        toldBrake = true;
        MT_LOG(brakeMesh ? "brake unit: disc + caliper meshes" : "brake unit meshes not found -- plain shapes instead");
        for (auto& m : mats) m = {};  // their parent material changes with it
    }
    for (int i = 0; i < NMAT; i++) {
        if (usable(mats[i])) continue;
        mats[i] = newMid(world, COLOURS[i]);
        if (!mats[i].ptr) return false;
    }
    return true;
}

// A vehicle an AIController drives (traffic, taxis, buses, company drivers): APawn.Controller. Parked cars have none.
static bool aiDriven(uintptr_t veh) {
    static uintptr_t cAI; static int oCtrl = -2;
    if (oCtrl == -2) {
        cAI = api->find_object("Class", "AIController", "/Script/AIModule");
        uintptr_t cPawn = api->find_object("Class", "Pawn", "/Script/Engine");
        oCtrl = cAI && cPawn ? off(cPawn, "Controller") : -1;
    }
    if (oCtrl < 0) return false;
    uintptr_t c = get<uintptr_t>(veh + oCtrl);
    return c && api->is_a(classOf(c), cAI);
}

static Ref makePiece(uintptr_t actor, uintptr_t parent, uintptr_t mesh, int mat) {
    alignas(16) unsigned char p[0x100] = {0};
    int at = off(fAdd, "RelativeTransform");
    double spin[4] = {0, 0, 0, 1}, scale[3] = {0.01, 0.01, 0.01};
    memcpy(p + off(fAdd, "Class"), &cMesh, 8);
    memcpy(p + at, spin, sizeof spin);
    memcpy(p + at + 0x40, scale, sizeof scale);
    p[off(fAdd, "bDeferredFinish")] = 1;
    api->process_event(actor, fAdd, p);
    uintptr_t c = 0;
    memcpy(&c, p + off(fAdd, "ReturnValue"), 8);
    if (!c) return {};
    uint8_t movable = 2, none = 0;
    api->process_event(c, fMobility, &movable);
    api->process_event(c, fCollision, &none);
    api->process_event(c, fShadow, &none);
    unsigned char m[0x10] = {0};
    memcpy(m, &mesh, 8);
    api->process_event(c, fSetMesh, m);
    if (mat >= 0) {  // else the mesh keeps its own
        unsigned char q[0x20] = {0};
        memcpy(q + off(fSetMaterial, "Material"), &mats[mat].ptr, 8);
        api->process_event(c, fSetMaterial, q);
    }
    neverCull(c);  // the maps' cull-distance volumes dropped these small meshes a little way off
    alignas(16) unsigned char f[0x100] = {0};
    memcpy(f + off(fFinish, "Component"), &c, 8);
    memcpy(f + off(fFinish, "RelativeTransform"), p + at, 0x60);
    api->process_event(actor, fFinish, f);
    if (parent && parent != get<uintptr_t>(actor + oRoot)) {  // into the wheel's space: KeepRelative x3
        unsigned char a[0x40] = {0};
        memcpy(a + off(fAttach, "Parent"), &parent, 8);
        api->process_event(c, fAttach, a);
    }
    return refOf(c);
}

// A NaN or a zero/infinite scale reaches the GPU as NaN pixels, which the ESC menu's and the HUD's background blur
// smear purple across the screen (12-17, "purple ... in car on ESC"). Such a frame is skipped: the piece keeps its last.
static bool sane(V& v) {
    for (double* c : {&v.x, &v.y, &v.z}) {
        if (!std::isfinite(*c) || fabs(*c) > 1e5) {
            static int told;
            if (told++ < 8) MT_LOG("guard: a piece got a broken transform (%g %g %g), frame skipped", v.x, v.y, v.z);
            return false;
        }
    }
    return true;
}
static bool saneScale(V& s) {
    if (!sane(s)) return false;
    for (double* c : {&s.x, &s.y, &s.z}) if (fabs(*c) < 1e-3) {
        static int told;
        if (told++ < 8) MT_LOG("guard: a piece got a zero scale (%g %g %g), held at 0.001", s.x, s.y, s.z);
        *c = *c < 0 ? -1e-3 : 1e-3;
    }
    return true;
}

// Puts a mesh whose local box is `b` so that box is centred at `at`, turned by q, `size` big.
static void put(const Ref& c, const Box& b, V at, Q q, V size) {
    if (!usable(c)) return;
    alignas(16) static unsigned char p[0x400];
    memset(p, 0, sizeof p);
    V s{size.x / b.size.x, size.y / b.size.y, size.z / b.size.z};
    if (!saneScale(s)) return;
    V t = sub(at, rot(q, V{b.centre.x * s.x, b.centre.y * s.y, b.centre.z * s.z}));
    if (!sane(t) || !std::isfinite(q.x + q.y + q.z + q.w)) return;
    double xf[12] = {q.x, q.y, q.z, q.w, t.x, t.y, t.z, 0, s.x, s.y, s.z, 0};
    memcpy(p + pXf, xf, sizeof xf);
    p[pXfTeleport] = 1;
    api->process_event(c.ptr, fXf, p);
}

// Puts a mesh with its own origin at `at`, turned by q, scaled by s (no box fitting).
static void place(const Ref& c, V at, Q q, V s) {
    if (!usable(c) || !saneScale(s) || !sane(at) || !std::isfinite(q.x + q.y + q.z + q.w)) return;
    alignas(16) static unsigned char p[0x400];
    memset(p, 0, sizeof p);
    double xf[12] = {q.x, q.y, q.z, q.w, at.x, at.y, at.z, 0, s.x, s.y, s.z, 0};
    memcpy(p + pXf, xf, sizeof xf);
    p[pXfTeleport] = 1;
    api->process_event(c.ptr, fXf, p);
}

// ---- one wheel's set ----
enum { P_DISC, P_CALIPER, P_SHOCK, P_KNUCKLE, P_ARM, P_SHAFT, P_WEB, P_MOUNTS, P_SPACER, P_WEB2, P_MOUNTS2, P_SPLUGS, P_SHAFT2, P_BOOT, P_CBOT, P_CTOP, P_LINK1, P_LINK2, P_BUSH1, P_BUSH2, P_CVIN, P_BOOTW, P_BOOTC, P_BOOTI, P_DBODY, P_DROD, P_SWAYBAR, P_SWAYEND, P_DROP, P_TIRE, NPIECE };
// Paint: the brake kits' ColorSlots (BrakeKits/run.py), stored by the game's Paint screen in Customization.BodyColors.
enum { PC_CALIPER, PC_DISC, PC_SUSP, PC_DAMPER, PC_SPACER, PC_LUGS, PC_ARMS, PC_SHAFT, NPAINT };
static const char* const PAINT_SLOTS[NPAINT] = {"QX_BrakeCaliper", "QX_BrakeDisc", "QX_Suspension", "QX_Damper", "QX_Spacer", "QX_Lugs", "QX_Arms", "QX_Shaft"};
static const wchar_t* const PAINT_WIDE[NPAINT] = {L"QX_BrakeCaliper", L"QX_BrakeDisc", L"QX_Suspension", L"QX_Damper", L"QX_Spacer", L"QX_Lugs", L"QX_Arms", L"QX_Shaft"};
static int paintName[NPAINT];  // their pool indices
// The names made by the game (Conv_StringToName), not looked up: nothing in the tables registers them since the kits
// lost their ColorSlots, and a lookup only found them on a save that already carried them.
static int paintIndex(int i) {
    if (!paintName[i] && fToName && stringCDO) {
        unsigned char n[0x40] = {0};
        FStr t = str(PAINT_WIDE[i]);
        memcpy(n + off(fToName, "InString"), &t, sizeof t);
        api->process_event(stringCDO, fToName, n);
        paintName[i] = get<int>((uintptr_t)n + off(fToName, "ReturnValue"));
    }
    return paintName[i];
}

// The Paint screen greys out a colour entry no mesh on the car carries as a material slot (2026-11-09: our four were
// listed, greyed, never painted). So our meshes' slots take the QX_* names, in memory: they are our own assets.
// FStaticMaterial: MaterialInterface @0, MaterialSlotName @8, 48 bytes.
static void nameMeshSlots() {
    static int oMats = -2;
    if (oMats == -2) { uintptr_t c = api->find_object("Class", "StaticMesh", "/Script/Engine"); oMats = c ? off(c, "StaticMaterials") : -1; }
    if (oMats < 0) return;
    struct { const Ref* mesh; int slot, paint; } map[] = {
        {&caliper, 0, PC_CALIPER}, {&disc, 0, PC_DISC}, {&disc, 1, PC_DISC}, {&disc, 2, PC_LUGS}, {&spacer, 0, PC_SPACER}, {&spacer, 1, PC_LUGS},
        {&coil, 0, PC_SUSP}, {&coil, 1, PC_DAMPER}, {&kHub, 0, PC_ARMS}, {&kArm, 0, PC_ARMS}, {&kMounts, 0, PC_ARMS},
        {&knuckle, 0, PC_ARMS}, {&kWeb, 0, PC_ARMS}, {&arm, 0, PC_ARMS}, {&halfShaft, 0, PC_SHAFT}, {&kEye, 0, PC_ARMS}, {&kBall, 0, PC_ARMS}, {&spBody, 0, PC_SPACER}, {&spLugs, 0, PC_LUGS},
        {&shStub, 0, PC_SHAFT}, {&cvBoot, 1, PC_SHAFT}, {&cvInner, 1, PC_SHAFT}, {&cvBall, 0, PC_SHAFT}, {&cvRubber, 1, PC_SHAFT},
        {&coBody, 0, PC_SUSP}, {&coBody, 1, PC_DAMPER}, {&coBot, 0, PC_DAMPER}, {&coTop, 0, PC_DAMPER},
        {&coSpring, 0, PC_SUSP}, {&dBody, 0, PC_DAMPER}, {&dRod, 0, PC_DAMPER},
        {&armBall, 0, PC_ARMS}, {&armLink, 0, PC_ARMS}, {&armBush, 0, PC_ARMS}};  // the bushing's slot 1 is rubber  // the boot's slot 0 is rubber: never painted
    static int told;
    int named = 0;
    for (auto& m : map) {
        if (!usable(*m.mesh) || !paintName[m.paint]) continue;
        uintptr_t data = get<uintptr_t>(m.mesh->ptr + oMats);
        int n = get<int>(m.mesh->ptr + oMats + 8);
        if (!data || m.slot >= n || n > 16) continue;
        uintptr_t nm = data + (uintptr_t)m.slot * 48 + 8;
        uint32_t want[2] = {(uint32_t)paintName[m.paint], 0};
        if (get<uint32_t>(nm) != want[0] || get<uint32_t>(nm + 4)) { api->write(nm, want, 8); named++; }
    }
    if (named && told++ < 4) MT_LOG("paint: %d mesh slots named for the Paint screen", named);
}
struct Corner {
    Ref wheel, piece[NPIECE];
    double spacer = 0;  // cm the game's wheel spacer pushes this wheel out
    V rest;         // the blueprint's wheel position
    double side;    // +1 right of the centreline, -1 left
    V lastLoc, lastScale; double lastSteer;
    double lastYaw = 0, lastRoll = 0;   // the wheel's own rotation, as the plugin last left it
    double lastCaster = 0;              // the caster written to the wheel, so it is written once
    // from the wheel mesh and its scale
    double R, W, cIn, eIn;
    bool prop;      // the shock is the attachment's mesh, not a cylinder
    bool driven;    // has a differential or drive shaft: gets a half-shaft
    bool steers;    // MHWheelComponent.bSteer (or its reverse/5th-wheel/tag-axle siblings, same byte)
    Ref mid[8];     // this corner's own material per paint entry: its wheel's dirt differs from the others'
    DWORD dirtAt = 0;
    bool haveStraight = false; double straightX = 0, straightY = 0;  // the hub's x, y while not steered
    double spin = 0, lastSpin = 0;  // the wheel's roll angle about its axle (rad)
    bool tireDrawn = false;         // the plugin draws this tyre, the game's wheel is hidden
    double damperZ = 0;  // the damper's length scale, fixed once (0 = not yet): it telescopes, never squeezes
    double linkRun[2] = {0, 0}, shaftRun = 0;  // lower arm links and shaft tube, fixed once: rigid, they swing and plunge
    // sway bar (2026-11-09, the user's diagram): a rigid bar across the axle on the body, a drop link from each end down
    // to the middle of the lower arm. The end is taken once (on the body); the drop link keeps its length and swings
    V armMid{}, swayEnd{}; bool haveArm = false, haveSway = false, posed = false; double dropRun = 0, swayW = 1;
    int axle;       // 0 = the front axle, counted back: the Tuning section's "Axle 1, 2, ..."
    uintptr_t tyreMat[6] = {}; DWORD tyreMatAt = 0;  // the wheel's live materials, mirrored on the drawn tyre
    uintptr_t sim = 0; bool simTried = false; DWORD simAt = 0;  // the game's physics block for this wheel (camber physics), looked for every 2 s until found: a car just spawned has none yet
};
static const int MAXAXLE = 20;  // a heavy trailer has 18 (the user, 12-22); was 8, and axles past it took axle 1's setup
struct Car {
    Ref veh; std::vector<Corner> corners; long long id = 0;
    int axles = 0; bool axleDriven[MAXAXLE] = {}, axleSteer[MAXAXLE] = {};
    DWORD bornAt = 0;  // when it was decorated: its paint maps are left alone for a while
    bool tyresWanted = false;     // a camber or toe was set when it was decorated: a change re-decorates it
    bool drop = false;            // out of range (or re-decorating): its pieces go, its wheels come back
    DWORD flipAt = 0;             // when its camber/toe first differed from how it was decorated
    V lastPos{}; DWORD lastPosAt = 0; double kmh = 0;  // its speed, for the camber physics fade
    DWORD resentAt = 0; int kitMm = 0, kitMat = M_GREY; std::string kit = "?";
    uint32_t paint[NPAINT] = {};  // FColor as painted, 0 = not painted
    Ref mid[NPAINT];              // this car's own material per painted slot
};

// ---- Tuning > Brakes & Suspension: where the pieces sit, per car and axle (2026-11-09, the user: "so the whole
// thing fits nicely" on a supercar's inboard suspension as well as a truck's). Stored in suspension_tuning.ini,
// [Vehicle<id>] Front.<key> / Rear.<key>, as spin-box steps.
enum { F_AXLE, F_BRAKE, F_SPACER, F_UPIN, F_UPUP, F_LOWIN, F_LOWUP, F_TOPIN, F_TOPUP, F_TOPFWD, F_SIZE, F_ARMIN, F_ARMUP, F_ARMSPREAD, F_CVOFF, F_SPSIZE, F_HIDE, F_CAMBER, F_TOE, F_CASTER, F_ACKER, F_PRESS, F_FORCE, F_DISC, NFIT };
static const struct { const wchar_t* label; const wchar_t* key; int top, def; double zero, step; const wchar_t* unit; } FIT[NFIT] = {
    {L"Axle (* driven)", L"Axle", MAXAXLE - 1, 0, 0, 1, nullptr},
    {L"Brake position", L"Brake", 400, 200, -100, 0.5, L"cm"},
    {L"Spacer length", L"Spacer", 400, 200, -100, 0.5, L"cm"},
    {L"Upper mount inboard", L"UpIn", 400, 200, -100, 0.5, L"cm"},
    {L"Upper mount height", L"UpUp", 400, 200, -100, 0.5, L"cm"},
    {L"Lower mount inboard", L"LowIn", 400, 200, -100, 0.5, L"cm"},
    {L"Lower mount height", L"LowUp", 400, 200, -100, 0.5, L"cm"},
    {L"Coilover top inboard", L"TopIn", 200, 100, -100, 1, L"cm"},
    {L"Coilover top height", L"TopUp", 200, 100, -100, 1, L"cm"},
    {L"Coilover top forward", L"TopFwd", 200, 100, -100, 1, L"cm"},
    {L"Coilover size", L"Size", 50, 10, 0.5, 0.05, L"x"},
    {L"Arm pivot inboard", L"ArmIn", 200, 100, -100, 1, L"cm"},
    {L"Arm pivot height", L"ArmUp", 200, 100, -100, 1, L"cm"},
    {L"Arm mount spacing", L"ArmSpreadCm", 150, 50, 0, 1, L"cm"},  // 0 joins the two mounts into one (8 bits: the 5 words are full)
    {L"Shaft joint position", L"CvOff", 200, 20, -10, 0.5, L"cm"},
    {L"Spacer size", L"SpacerSize", 50, 10, 0.5, 0.05, L"x"},
    // 2026-11-12, the user: "configure it ... enabled on and off" -- and then: only "for vehicles that I own and I go
    // specifically within tuning into suspension tuning, and I enable that feature on". Whole car (set on every axle);
    // opt-in: 1 = shown, 0 (every car never switched on, and old saves) = no pieces at all.
    {L"Detailed suspension", L"Show", 1, 0, 0, 1, nullptr},
    // The alignment (2026-11-17, the user: "we have width, tuning radius ... but we don't have camber and toe").
    // They go at the END of the table: the values are packed into the vehicle's own saved bits, and a new
    // entry in the middle would shift every one of them.
    {L"Camber", L"Camber", 140, 90, -45.0, 0.5, L"deg"},  // -45 (top in) to +25; the default 0
    {L"Toe", L"Toe", 100, 50, -10.0, 0.2, L"deg"},        // -10 to +10; the default 0
    {L"Caster", L"Caster", 100, 50, -10.0, 0.2, L"deg"},  // -10 to +10; the default 0
    // Ackermann (2026-12-20, the user: for drift, "the more Ackermann, the more one of the wheels is gonna turn more than
    // the other"). Whole car, steering wheels only: it is the game's own MTVehicle.ParallelSteering. 0 = Stock (the car's
    // own value, and what every older save unpacks to), 1..51 = -100 % (anti: the outer wheel turns more) to +150 %.
    {L"Ackermann", L"Ackermann", 51, 0, -105.0, 5.0, L"%"},
    // Tyre pressure (2026-12-22, the user: "it's time to add it"). Per axle, a share of the tyre's own nominal pressure:
    // 0 = Stock (and every older save), 1..41 = 50 % .. 150 %. Last in the table, like the alignment, so nothing saved moves.
    {L"Tyre pressure", L"Pressure", 41, 0, 47.5, 2.5, L"%"},
    // The brakes (2026-12-22, the user: "missing some things about the brakes"). Per axle, 0 = Stock like the pressure: the
    // braking force 50 .. 150 % (front against back is the brake balance) and the drawn disc and caliper 70 .. 130 %.
    // These fill the 7 saved words to the last bit (168): one more setting needs an 8th word.
    {L"Brake force", L"BrakeForce", 41, 0, 47.5, 2.5, L"%"},
    {L"Brake disc size", L"DiscSize", 31, 0, 68, 2, L"%"}};
struct Fit { int v[MAXAXLE][NFIT]; };
struct Geo { double discSize = 1, spSize = 1, cvOff = 0, spread = 1, brake = 0, spacer = 0, upIn = 0, upUp = 0, lowIn = 0, lowUp = 0, topIn = 0, topUp = 0, topFwd = 0, size = 1, armIn = 0, armUp = 0, camber = 0, toe = 0, caster = 0; };
static std::map<long long, Fit> fits;
static const int FIT_WORDS = 7;  // 24-bit words per axle; the alignment rows made it 145 bits, 6 words dropped caster's top bit (12-18)
static int bitsOf(int top) { int b = 0; while ((1 << b) <= top) b++; return b; }
static void packAxle(const int* v, uint32_t out[FIT_WORDS]) {
    uint64_t acc = 0; int have = 0, w = 0;
    for (int i = 0; i < FIT_WORDS; i++) out[i] = 0;
    for (int i = 1; i < NFIT; i++) {
        acc |= (uint64_t)v[i] << have; have += bitsOf(FIT[i].top);
        while (have >= 24 && w < FIT_WORDS) { out[w++] = (uint32_t)(acc & 0xFFFFFF); acc >>= 24; have -= 24; }
    }
    if (have > 0 && w < FIT_WORDS) out[w] = (uint32_t)(acc & 0xFFFFFF);
}
static void unpackAxle(const uint32_t in[FIT_WORDS], int* v) {
    uint64_t acc = 0; int have = 0, w = 0;
    for (int i = 1; i < NFIT; i++) {
        int b = bitsOf(FIT[i].top);
        while (have < b && w < FIT_WORDS) { acc |= (uint64_t)(in[w++] & 0xFFFFFF) << have; have += 24; }
        int x = (int)(acc & ((1u << b) - 1)); acc >>= b; have -= b;
        v[i] = x > FIT[i].top ? FIT[i].def : x;
    }
}
static int fitWord[MAXAXLE][FIT_WORDS];  // the entries' name indices
static int fitWordName(int a, int w) {
    if (!fitWord[a][w] && fToName && stringCDO) {
        wchar_t t[16]; swprintf_s(t, L"QXS%d%c", a + 1, L'A' + w);
        unsigned char n[0x40] = {0};
        FStr f = str(t);
        memcpy(n + off(fToName, "InString"), &f, sizeof f);
        api->process_event(stringCDO, fToName, n);
        fitWord[a][w] = get<int>((uintptr_t)n + off(fToName, "ReturnValue"));
    }
    return fitWord[a][w];
}
static bool isFitWord(uint32_t nm, int& a, int& w) {
    for (a = 0; a < MAXAXLE; a++) for (w = 0; w < FIT_WORDS; w++) if (nm && fitWordName(a, w) == (int)nm) return true;
    return false;
}
// What the car carries; false when it carries nothing of ours (a car never tuned keeps the defaults).
static bool readCarFit(uintptr_t v, Fit& out) {
    if (oBodyColors < 0) return false;
    uintptr_t d = get<uintptr_t>(v + oBodyColors);
    int n = get<int>(v + oBodyColors + 8);
    uint32_t words[MAXAXLE][FIT_WORDS] = {};
    int got[MAXAXLE] = {};
    for (int e = 0; d && e < n && e < 400; e++) {
        uintptr_t c = d + (uintptr_t)e * colSize;
        int a, w;
        if (get<uint32_t>(c + oColSlot + 4) || !isFitWord(get<uint32_t>(c + oColSlot), a, w)) continue;
        words[a][w] = get<uint32_t>(c + oColColor) & 0xFFFFFF;
        got[a] |= 1 << w;
    }
    bool any = false;
    for (int a = 0; a < MAXAXLE; a++) {
        for (int i = 1; i < NFIT; i++) out.v[a][i] = FIT[i].def;
        if ((got[a] & 0x3F) == 0x3F) { unpackAxle(words[a], out.v[a]); any = true; }  // a car saved with 6 words reads its 7th as 0
    }
    return any;
}
static uintptr_t fSendFit, fGetPCFit;
// What was last sent per car: until the server sends it back, the car still carries the old words, and reading those
// put the old values back on the page (12-18, Tommy: values jumping -14 -> +25 -> -13 on a server).
static std::map<long long, std::pair<Fit, DWORD>> sentFits;
static int pSendVeh = -1, pSendCus = -1, oCustom = -1, custSize = 0;
// The car's list goes back whole -- its own colours, the paint, plates, the tune -- with our words replaced.
static void sendFit(uintptr_t v, const Fit& k, int axles) {
    if (!fSendFit || !fGetPCFit || pSendVeh < 0 || pSendCus < 0 || oCustom < 0 || custSize <= 0 || custSize > 0x200 || colSize > 0x40) return;
    uintptr_t d = get<uintptr_t>(v + oBodyColors);
    int n = get<int>(v + oBodyColors + 8), have = 0;
    if (n < 0 || n > 400) return;
    static unsigned char list[0x40 * (400 + MAXAXLE * FIT_WORDS)];
    for (int e = 0; d && e < n; e++) {
        uintptr_t c = d + (uintptr_t)e * colSize;
        int a, w;
        if (!get<uint32_t>(c + oColSlot + 4) && isFitWord(get<uint32_t>(c + oColSlot), a, w)) continue;
        rd(c, list + (uintptr_t)have * colSize, colSize);
        have++;
    }
    if (axles < 1) axles = 2;
    if (axles > MAXAXLE) axles = MAXAXLE;
    for (int a = 0; a < axles; a++) {
        uint32_t words[FIT_WORDS];
        packAxle(k.v[a], words);
        for (int w = 0; w < FIT_WORDS; w++) {
            unsigned char* e = list + (uintptr_t)have++ * colSize;
            memset(e, 0, colSize);
            uint32_t key[2] = {(uint32_t)fitWordName(a, w), 0}, col = words[w] | 0xFF000000u;
            memcpy(e + oColSlot, key, 8);
            memcpy(e + oColColor, &col, 4);
        }
    }
    struct { uintptr_t context; int index; uintptr_t ret; } pc = {v, 0, 0};
    api->process_event(gameplayCDO, fGetPCFit, &pc);
    if (!pc.ret) return;
    unsigned char q[0x240] = {0};
    memcpy(q + pSendVeh, &v, 8);
    rd(v + oCustom, q + pSendCus, custSize);
    struct { void* data; int num, max; } colors = {list, have, have};
    memcpy(q + pSendCus + (oBodyColors - oCustom), &colors, sizeof colors);
    api->process_event(pc.ret, fSendFit, q);
    if (oId >= 0) sentFits[get<long long>(v + oId)] = {k, GetTickCount() + 15000};
    MT_LOG("Brakes & Suspension: %d axles saved on the car (%d colours in its list)", axles, have);
}
static std::wstring fitSection(long long id) { return L"Vehicle" + std::to_wstring(id); }
static bool tunedHere(long long id) {  // this machine set it up: the ini has its section
    static std::map<long long, bool> known;
    auto k = known.find(id);
    if (k != known.end()) return k->second;
    wchar_t buf[8];
    bool has = id > 0 && GetPrivateProfileStringW(fitSection(id).c_str(), L"Axle1.Brake", L"", buf, 8, iniPath(L"suspension_tuning.ini").c_str()) > 0;
    return known[id] = has;
}
static Fit& fitOf(long long id) {
    auto f = fits.find(id);
    if (f != fits.end()) return f->second;
    Fit k{};
    bool ini = tunedHere(id);
    for (int a = 0; a < MAXAXLE; a++)
        for (int i = 1; i < NFIT; i++) {
            int v = ini ? iniInt(L"suspension_tuning.ini", fitSection(id).c_str(), (L"Axle" + std::to_wstring(a + 1) + L"." + FIT[i].key).c_str(), FIT[i].def) : FIT[i].def;
            k.v[a][i] = v < 0 || v > FIT[i].top ? FIT[i].def : v;
        }
    return fits[id] = k;
}
static int axlesOf(long long id);
static void saveFitIni(long long id) {
    if (id <= 0) return;
    const Fit& k = fitOf(id);
    int axles = axlesOf(id);  // only the ones it has: 20 axles are 420 keys
    for (int a = 0; a < axles; a++)
        for (int i = 1; i < NFIT; i++)
            iniSet(L"suspension_tuning.ini", fitSection(id).c_str(), (L"Axle" + std::to_wstring(a + 1) + L"." + FIT[i].key).c_str(), std::to_wstring(k.v[a][i]).c_str(), true);
}
static double fitNum(const Fit& k, int a, int i) { return FIT[i].zero + FIT[i].step * k.v[a][i]; }
static bool axleSteers(long long id, int axle);
static Geo geoOf(long long id, int axle) {
    const Fit& k = fitOf(id);
    int a = axle < 0 ? 0 : axle >= MAXAXLE ? MAXAXLE - 1 : axle;
    Geo g;
    g.brake = fitNum(k, a, F_BRAKE); g.spacer = fitNum(k, a, F_SPACER);
    g.upIn = fitNum(k, a, F_UPIN); g.upUp = fitNum(k, a, F_UPUP); g.lowIn = fitNum(k, a, F_LOWIN); g.lowUp = fitNum(k, a, F_LOWUP);
    g.topIn = fitNum(k, a, F_TOPIN); g.topUp = fitNum(k, a, F_TOPUP); g.topFwd = fitNum(k, a, F_TOPFWD);
    g.size = fitNum(k, a, F_SIZE); g.armIn = fitNum(k, a, F_ARMIN); g.armUp = fitNum(k, a, F_ARMUP);
    g.spread = fitNum(k, a, F_ARMSPREAD); g.cvOff = fitNum(k, a, F_CVOFF); g.spSize = fitNum(k, a, F_SPSIZE);
    g.discSize = k.v[a][F_DISC] ? fitNum(k, a, F_DISC) / 100 : 1;
    // alignment off: a straight wheel, whatever is saved (the missing rows once saved their minimum, -45 deg camber)
    if (kAlignment) { g.camber = fitNum(k, a, F_CAMBER); g.toe = fitNum(k, a, F_TOE); g.caster = fitNum(k, a, F_CASTER); }
    else g.camber = g.toe = g.caster = 0;
    if (!axleSteers(id, a)) g.caster = 0;  // caster leans a wheel as it steers; on a fixed wheel it only wobbled (12-20, the user)
    return g;
}

// The fitted kit's row name, in any slot: "C0001_BBK360" (a Brake Pads part since 2026-11-09) gives a 360 mm disc;
// the old BrakePower rows "C0001_BBK360_Red" also carry a caliper colour. No kit: the BrakePower row, for the log.
static std::string fittedBrake(uintptr_t v) {
    if (oParts < 0) return "";
    uintptr_t data = get<uintptr_t>(v + oParts);
    int n = get<int>(v + oParts + 8);
    char buf[128];
    std::string power, oldKit;
    for (int i = 0; data && i < n && i < 256; i++) {
        uintptr_t part = data + (uintptr_t)i * partSize;
        if (!api->fname(part + oPartKey, buf, sizeof buf)) continue;
        if (const char* b = strstr(buf, "C0001_BBK")) {
            if (!strchr(b + 9, '_')) return buf;  // C0001_BBK400: the Brake Pads kit
            oldKit = buf;                         // C0001_BBK400_Gold: a hidden BrakePower kit, used only without one
        }
        if (get<uint8_t>(part + oPartSlot) == SLOT_BRAKE_POWER) power = buf;
    }
    return oldKit.empty() ? power : oldKit;
}
static void readKit(Car& c, const std::string& key) {
    c.kit = key; c.kitMm = 0; c.kitMat = M_GREY;
    size_t at = key.find("BBK");
    if (at == std::string::npos) return;
    c.kitMm = atoi(key.c_str() + at + 3);
    size_t u = key.find('_', at);
    for (int i = 0; u != std::string::npos && i < 6; i++)
        if (key.compare(u + 1, std::string::npos, KIT_COLOURS[i]) == 0) c.kitMat = M_RED + i;
}
// The colour the Paint screen stored for a slot (FColor BGRA packed), or 0.
static void readPaint(uintptr_t v, uint32_t out[NPAINT]) {
    for (int i = 0; i < NPAINT; i++) out[i] = 0;
    if (oBodyColors < 0) return;
    for (int i = 0; i < NPAINT; i++)
        paintIndex(i);
    uintptr_t data = get<uintptr_t>(v + oBodyColors);
    int n = get<int>(v + oBodyColors + 8);
    for (int e = 0; data && e < n && e < 128; e++) {
        uintptr_t c = data + (uintptr_t)e * colSize;
        uint32_t nm = get<uint32_t>(c + oColSlot);
        for (int i = 0; i < NPAINT; i++)
            if (paintName[i] && nm == (uint32_t)paintName[i] && !get<uint32_t>(c + oColSlot + 4)) out[i] = get<uint32_t>(c + oColColor) | 0x01000000;
    }
}

// ---- the four entries on the game's Paint screen ----
// The Paint screen lists MTVehicle.ColorSlots (TMap<FName, FMTVehicleColorSlot>) and ignores the ColorSlots of a
// brake part, which has no mesh (tested 2026-11-09: a kit fitted, still only Body_0/Body_1). So every decorated car
// gets the four QX_* entries added to that map in memory; the game paints them into Customization.BodyColors like
// any slot, and readPaint() reads them back. The game rebuilds the map when parts change, so a missing entry is added
// again on the next second. UE 5.5 TMap layout: TSparseArray (data, num, max | TBitArray inline[4], heap, numBits,
// maxBits | firstFree, numFree), then the hash (inline[1], heap, size); an element is the pair, HashNextId, HashIndex.
static int oColorSlots = -1, pairSize, oSlotText, oSlotText2, oSlotColor, oSlotMetal, oSlotRough, oT2Pattern, oT2Override;
static int pPadIn, pPadCount, pPadRet, pTextIn, pTextRet;
static uintptr_t fRightPad, fToText, textCDO;
static bool slotsBroken;
static const wchar_t* const PAINT_LABELS[NPAINT] = {L"Brake Caliper", L"Brake Disc", L"Suspension", L"Dampers", L"Wheel Spacer", L"Lug Nuts", L"Knuckle & Arms", L"Drive Shaft"};
// FColor BGRA: red, steel, grey, yellow, dark grey, silver
static const uint32_t PAINT_START[NPAINT] = {0xFF8C0503, 0xFF6E6E6E, 0xFF8C8C8C, 0xFFD99905, 0xFF3C3C3C, 0xFFB4B4B4, 0xFF505050, 0xFF1E1E1E};
template <class T> static void poke(uintptr_t p, T v) { api->write(p, &v, sizeof v); }

// A block the game's allocator owns, so the game may free it later: the buffer of a padded FString it builds.
static uintptr_t gameAlloc(size_t bytes) {
    unsigned char b[0x40] = {0};
    FStr none = str(L"");
    memcpy(b + pPadIn, &none, sizeof none);
    int chars = (int)(bytes / 2) + 8;
    memcpy(b + pPadCount, &chars, 4);
    api->process_event(stringCDO, fRightPad, b);
    uintptr_t data = get<uintptr_t>((uintptr_t)b + pPadRet);
    int max = get<int>((uintptr_t)b + pPadRet + 12);
    return data && (size_t)max * 2 >= bytes ? data : 0;  // the FString is dropped, not freed: the block is the map's now
}

// An FText the game made, its one reference handed to whoever stores it.
static void makeText(const wchar_t* s, unsigned char out[16]) {
    unsigned char b[0x40] = {0};
    FStr in = str(s);
    memcpy(b + pTextIn, &in, sizeof in);
    api->process_event(textCDO, fToText, b);
    memcpy(out, b + pTextRet, 16);
}

static void addPaintSlots(uintptr_t v) {
    if (oColorSlots < 0 || slotsBroken) return;
    for (int i = 0; i < NPAINT; i++)
        paintIndex(i);
    uintptr_t m = v + oColorSlots;
    const int stride = pairSize + 8;
    uintptr_t data = get<uintptr_t>(m);
    int num = get<int>(m + 8), max = get<int>(m + 12);
    uintptr_t bitsHeap = get<uintptr_t>(m + 32);
    int numBits = get<int>(m + 40), maxBits = get<int>(m + 44), firstFree = get<int>(m + 48), numFree = get<int>(m + 52);
    int hashSize = get<int>(m + 72);
    uintptr_t hash = hashSize > 1 ? get<uintptr_t>(m + 64) : m + 56, bits = bitsHeap ? bitsHeap : m + 16;
    if (!data || hashSize <= 0 || (hashSize & (hashSize - 1)) || numBits != num || num > max || !hash) return;  // empty or unfamiliar: leave it
    auto used = [&](int i) { return (get<uint32_t>(bits + (uintptr_t)(i >> 5) * 4) >> (i & 31)) & 1; };
    bool have[NPAINT] = {};
    for (int i = 0; i < num; i++) {
        if (!used(i)) continue;
        uintptr_t e = data + (uintptr_t)i * stride;
        uint32_t cmp = get<uint32_t>(e), nb = get<uint32_t>(e + 4);
        int hi = get<int>(e + pairSize + 4), hn = get<int>(e + pairSize);
        if (hi < 0 || hi >= hashSize || hn < -1 || hn >= num) {
            slotsBroken = true;
            MT_LOG("paint slots: the car's colour-slot map is not laid out as expected -- no Paint entries");
            return;
        }
        for (int k = 0; k < NPAINT; k++) have[k] |= paintName[k] && cmp == (uint32_t)paintName[k] && !nb;
    }
    int added = 0;
    for (int k = 0; k < NPAINT; k++) {
        if (have[k] || !paintName[k]) continue;
        int idx = numFree > 0 ? firstFree : num;
        if (idx < 0 || idx >= maxBits) { if (!added) MT_LOG("paint slots: no room in the map's flags -- no Paint entries on this car"); break; }
        if (numFree > 0) {  // a hole: unlink it from the free list (FSparseArrayFreeListLink {prev, next})
            int next = get<int>(data + (uintptr_t)idx * stride + 4);
            if (next >= 0) poke<int>(data + (uintptr_t)next * stride, -1);
            firstFree = next; numFree--;
            poke<int>(m + 48, firstFree); poke<int>(m + 52, numFree);
        } else {
            if (num == max) {  // grow by 8 into a block the game can free
                uintptr_t block = gameAlloc((size_t)(max + 8) * stride);
                if (!block) { MT_LOG("paint slots: no memory for the map -- no Paint entries"); slotsBroken = true; return; }
                std::vector<unsigned char> old((size_t)num * stride);
                api->read(data, old.data(), old.size());
                api->write(block, old.data(), old.size());
                // shortcut: the old block is left allocated (a few hundred bytes per car per growth); freeing it needs
                // FMemory::Free, which the loader does not expose. Upgrade if the loader ever gets an allocator.
                data = block; max += 8;
                poke<uintptr_t>(m, data); poke<int>(m + 12, max);
            }
            num++;
            poke<int>(m + 8, num);
            poke<int>(m + 40, num);
        }
        uintptr_t flag = bits + (uintptr_t)(idx >> 5) * 4;
        poke<uint32_t>(flag, get<uint32_t>(flag) | (1u << (idx & 31)));
        std::vector<unsigned char> e(stride, 0);
        uint32_t key[2] = {(uint32_t)paintName[k], 0};
        memcpy(e.data(), key, 8);
        unsigned char* val = e.data() + 8;  // FMTVehicleColorSlot: every FText a real one, the arrays empty
        makeText(PAINT_LABELS[k], val + oSlotText);
        makeText(L"", val + oSlotText2 + oT2Pattern);
        makeText(PAINT_LABELS[k], val + oSlotText2 + oT2Override);
        memcpy(val + oSlotColor, &PAINT_START[k], 4);
        float metal = 0.0f, rough = 0.5f;
        memcpy(val + oSlotMetal, &metal, 4); memcpy(val + oSlotRough, &rough, 4);
        api->write(data + (uintptr_t)idx * stride, e.data(), e.size());  // chained below
        added++;
    }
    if (added) {
        // The game's FName hash is not index + number on this build (seven entries disagreed), so instead of
        // bucketing by it, every entry goes into one bucket: HashSize 1, one chain. Lookups walk the chain and find
        // anything; the game's next Add to this map rehashes it with its own hash. With a heap hash buffer the
        // allocator keeps using it (TInlineAllocator prefers the secondary allocation), so bucket 0 is hash[0].
        int head = -1;
        for (int i = 0; i < num; i++) {
            if (!used(i)) continue;
            uintptr_t e = data + (uintptr_t)i * stride;
            poke<int>(e + pairSize, head);
            poke<int>(e + pairSize + 4, 0);
            head = i;
        }
        poke<int>(hash, head);
        poke<int>(m + 72, 1);
        MT_LOG("%s: %d paint slots added to the Paint screen", objName(classOf(v)).c_str(), added);
    }
}

// The Paint screen edits only colours the car already holds in Customization.BodyColors (tested 2026-11-09: our
// entries were listed but no pick ever reached the car, and Confirm sent nothing), so the four go in there too, at
// their start colours. FMTVehicleCustomizationColor is plain data: name, FColor, metallic, roughness.
static std::atomic<uintptr_t> gWatch;  // the nearest decorated car, for the paint probe
static std::unordered_map<uintptr_t, std::array<uint32_t, NPAINT>> lastQX;  // the colours a car's entries held last
static bool paintFromIni(long long id, std::array<uint32_t, NPAINT>& out) {
    if (id <= 0) return false;
    bool any = false;
    for (int j = 0; j < NPAINT; j++) {
        std::wstring v = iniGet(L"suspension_tuning.ini", (L"Vehicle" + std::to_wstring(id)).c_str(), (L"Paint." + std::wstring(PAINT_WIDE[j])).c_str());
        if (v.empty()) continue;
        out[j] = (uint32_t)wcstoul(v.c_str(), nullptr, 16); any = true;
    }
    return any;
}
static void addBodyColors(uintptr_t v) {
    if (oBodyColors < 0 || slotsBroken || colSize < 20) return;
    nameMeshSlots();
    uintptr_t a = v + oBodyColors;
    uintptr_t data = get<uintptr_t>(a);
    int num = get<int>(a + 8), max = get<int>(a + 12);
    if (num < 0 || num > max || max > 4096 || (max && !data)) return;
    bool have[NPAINT] = {};
    for (int e = 0; e < num; e++) {
        uintptr_t c = data + (uintptr_t)e * colSize;
        for (int k = 0; k < NPAINT; k++) have[k] |= paintName[k] && get<uint32_t>(c + oColSlot) == (uint32_t)paintName[k] && !get<uint32_t>(c + oColSlot + 4);
    }
    auto seen = lastQX.find(v);
    long long vid = oId >= 0 ? get<long long>(v + oId) : 0;
    if (seen == lastQX.end()) {  // first look at this car: what this machine saved for it, else the start colours
        std::array<uint32_t, NPAINT> st;
        for (int j = 0; j < NPAINT; j++) st[j] = PAINT_START[j];
        paintFromIni(vid, st);
        lastQX[v] = st; seen = lastQX.find(v);
    }
    std::array<uint32_t, NPAINT> before = seen->second;
    for (int e = 0; e < num; e++) {  // remember what the player painted, so a re-add puts it back rather than the start colour
        uintptr_t c = data + (uintptr_t)e * colSize;
        for (int k = 0; k < NPAINT; k++)
            if (paintName[k] && get<uint32_t>(c + oColSlot) == (uint32_t)paintName[k] && !get<uint32_t>(c + oColSlot + 4)) {
                seen->second[k] = get<uint32_t>(c + oColColor);
            }
    }
    if (vid > 0 && seen->second != before)  // painted: kept for the next load
        for (int j = 0; j < NPAINT; j++)
            if (seen->second[j] != before[j]) {
                wchar_t h[16]; swprintf_s(h, L"%08X", seen->second[j]);
                iniSet(L"suspension_tuning.ini", (L"Vehicle" + std::to_wstring(vid)).c_str(), (L"Paint." + std::wstring(PAINT_WIDE[j])).c_str(), h, true);
            }
    int need = 0;
    for (int k = 0; k < NPAINT; k++) need += paintName[k] && !have[k];
    if (!need) return;
    if (num + need > max) {
        int nmax = num + need + 4;
        uintptr_t block = gameAlloc((size_t)nmax * colSize);
        if (!block) return;
        if (num) { std::vector<unsigned char> old((size_t)num * colSize); api->read(data, old.data(), old.size()); api->write(block, old.data(), old.size()); }
        // shortcut: the old block leaks (num * 20 bytes, once per car), as in addPaintSlots.
        data = block; max = nmax;
        poke<uintptr_t>(a, data); poke<int>(a + 12, max);
    }
    for (int k = 0; k < NPAINT; k++) {
        if (!paintName[k] || have[k]) continue;
        std::vector<unsigned char> e(colSize, 0);
        uint32_t key[2] = {(uint32_t)paintName[k], 0};
        float metal = 0.0f, rough = 0.5f;
        memcpy(e.data() + oColSlot, key, 8);
        uint32_t col = seen->second[k];
        memcpy(e.data() + oColColor, &col, 4);
        memcpy(e.data() + oColColor + 4, &metal, 4); memcpy(e.data() + oColColor + 8, &rough, 4);
        api->write(data + (uintptr_t)num * colSize, e.data(), e.size());
        num++;
    }
    poke<int>(a + 8, num);
    MT_LOG("%s: %d brake/suspension colours added to the car's paint", objName(classOf(v)).c_str(), need);
}
static std::vector<Car> cars;
static int axlesOf(long long id) { for (auto& c : cars) if (c.id == id && c.axles > 0) return c.axles; return 8; }
static bool axleSteers(long long id, int axle) {  // unknown car or no bSteer: assume it steers
    if (oSteer < 0) return true;
    for (auto& c : cars) if (c.id == id) return axle < 0 || axle >= MAXAXLE || c.axleSteer[axle];
    return true;
}

// The wheel's axle in its parent's space: FRotationMatrix's Y axis, which the spin (pitch) leaves alone.
// The camber and the toe are the plugin's own, so they are taken off again here: they tilt the axle
// (a camber does) and the toe turns it, and without taking them off the plugin reads its own
// tuning as a steering angle and re-poses the whole suspension every frame (2026-11-17: "the wheels
// are constantly trying to respawn").
static V axleOf(uintptr_t wheel, double camber = 0, double toe = 0) {
    double r[3]; rd(wheel + oRelRot, r, sizeof r);  // Pitch, Yaw, Roll in degrees
    r[1] -= toe;
    r[2] -= camber;
    double sp = sin(r[0] * PI / 180), cp = cos(r[0] * PI / 180), sy = sin(r[1] * PI / 180), cy = cos(r[1] * PI / 180),
           sr = sin(r[2] * PI / 180), cr = cos(r[2] * PI / 180);
    return {sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, -sr * cp};
}
static double steerOf(uintptr_t wheel, double camber = 0, double toe = 0) {
    V y = axleOf(wheel, camber, toe);
    double a = atan2(-y.x, y.y);
    return a - PI * floor(a / PI + 0.5);  // a left wheel's mesh is turned half round
}

static void measure(Corner& k, V scale) {
    uintptr_t mesh = get<uintptr_t>(k.wheel.ptr + oStaticMesh);
    Box b = mesh ? boundsOf(mesh) : Box{{0, 0, 0}, {66, 22, 66}};
    k.R = b.size.z * fabs(scale.z) / 2;
    k.W = b.size.y * fabs(scale.y);
    if (k.R < 5) k.R = 33;
    if (k.W < 3) k.W = 20;
    // Where the tyre's middle and inner face sit along "inboard", off the wheel's pivot.
    double s = (axleOf(k.wheel.ptr).y >= 0 ? 1 : -1) * -k.side;  // the mesh's +Y, seen inboard
    double lo = (b.centre.y - b.size.y / 2) * scale.y * s, hi = (b.centre.y + b.size.y / 2) * scale.y * s;
    k.cIn = (lo + hi) / 2;
    k.eIn = lo > hi ? lo : hi;
}

// A tyre tilted about its middle sinks its low edge into the road: lowest point R cos a + W/2 sin a below the hub
// instead of R. A real one stands on its contact patch, so the drawn tyre and the hub's parts are lifted by the
// difference (12-16, the user's screenshot: a stanced NSX's tyres through the ground). The game's wheel is not moved.
static double tyreLift(const Corner& k, double lean) {
    double a = fabs(lean);
    if (a < 1e-4) return 0;
    double lift = k.R * cos(a) + k.W * 0.5 * sin(a) - k.R;
    return lift > 0 ? lift : 0;
}
static void pose(Corner& k, V hub, double steer, int kitMm, const Geo& g);
static void pose(Corner& k, V hub, double steer, int kitMm, const Geo& g) {
    // The hub's frame: the steer, then the alignment the tyre is drawn with (placeTyre) -- camber about the steered
    // forward axis, caster as a lean into the turn, toe about up -- so the knuckle, disc and caliper lean and turn with
    // the tyre, and only the disc spins (12-16, the user: "the brakes should be moving along with the wheels").
    Q qs = axisAngle({0, 0, 1}, steer);
    {
        V f = rot(qs, V{1, 0, 0});
        double lean = (-k.side * g.camber - g.caster * sin(steer)) * PI / 180, toe = -k.side * g.toe * PI / 180;
        qs = qmul(axisAngle(V{0, 0, 1}, toe), qmul(axisAngle(f, lean), qs));
        hub.z += tyreLift(k, lean);
    }
    V in = rot(qs, {0, -k.side, 0}), up{0, 0, 1};
    double R = k.R;
    // brake: disc inside the rim, caliper at the top rear of it
    // a kit's disc as a share of the tyre radius, so it fills the rim on any car: 320 / 360 / 400 mm
    double rd = kitMm >= 400 ? R * 0.64 : kitMm >= 360 ? R * 0.59 : kitMm ? R * 0.54 : R * 0.45;
    rd = (std::min)(rd * g.discSize, R * 0.78);  // past that it is through the rim
    double thick = R * 0.085 + 0.5;
    // A wheel spacer (the game's Suspension part) pushes the wheel out of its blueprint spot: the brake and knuckle stay
    // on the hub, the spacer below grows to the wheel.
    // shortcut: the game's Wheel Spacers part is not read -- hub vs blueprint gave 15/30 cm on a car with none
    // (the track is wider than the blueprint's). The Tuning row "Brake position" closes any gap by hand.
    k.spacer = k.side * (hub.y - k.rest.y);
    double sp = 0;
    double bIn = kInset * k.W + sp - g.brake;  // the disc's distance inboard of the tyre's middle
    V at = add(hub, mul(in, k.cIn + bIn));
    if (brakeMesh) {
        // the unit's frame: axle along Y, origin mid-disc, disc radius 30; its caliper's fat side is -Y,
        // inboard on a right wheel, so a left wheel's set is mirrored in Y
        double sc = rd / 30;
        V s{sc, sc * k.side, sc};
        Q qw = qmul(qs, axisAngle(V{0, 1, 0}, k.spin));  // turning with the wheel
        place(k.piece[P_DISC], at, qw, s);
        place(k.piece[P_CALIPER], at, qs, s);
        // spacer: from the hat's face (unit y +6, toward the wheel) out to the tyre's middle, where the rim bolts on
        double gap = kInset * k.W + sp - 6 * sc + g.spacer;  // its own length: moving the brake no longer shrinks it
        if (gap < 0.5) gap = 0.5;
        V face = sub(at, mul(in, 6 * sc));
        double sd = sc * g.spSize;  // the Spacer size row: diameter and bolt circle, never the length
        place(k.piece[P_SPACER], face, qw, V{sd, k.side * gap / 10, sd});
        place(k.piece[P_SPLUGS], sub(face, mul(in, gap)), qw, V{sd, k.side * sc, sd});  // on the outer face, unscaled in length
    } else {
    V disc = at;
    put(k.piece[P_DISC], cylBox, disc, qmul(qs, axisAngle({1, 0, 0}, PI / 2)), {rd * 2, rd * 2, thick});
    double th = 35 * PI / 180, rc = rd * 0.88;
    put(k.piece[P_CALIPER], cubeBox, add(disc, rot(qs, {-sin(th) * rc, 0, cos(th) * rc})), qmul(qs, axisAngle({0, 1, 0}, -th)),
        {rd * 0.6, thick + R * 0.12, rd * 0.32});
    }
    // coilover: grown from the socket (the blueprint wheel position, on the body), inboard of the
    // tyre and up inside the arch, to the knuckle just inboard of the tyre's inner face
    V low = add(add(hub, mul(in, k.eIn + R * 0.06)), mul(up, R * 0.05));
    V top = add(k.rest, V{g.topFwd, -k.side * (k.eIn + R * 0.35 + g.topIn), R * 0.72 + g.topUp});
    V d = sub(top, low);
    double L = len(d);
    if (L < R * 0.3) { low = sub(top, mul(L > 1 ? mul(d, 1 / L) : up, R * 0.3)); d = sub(top, low); L = R * 0.3; }  // bottomed out
    V u = mul(d, 1 / L);
    double D = (R * 0.32 < 6 ? 6 : R * 0.32 > 60 ? 60 : R * 0.32) * g.size;  // a kart's to a monster truck's (wheel size tuning)
    if (suspMesh) {
    } else if (k.prop) {
        V sz = shockBox.size, size = sz.x >= sz.y && sz.x >= sz.z ? V{L, D, D} : sz.y >= sz.z ? V{D, L, D} : V{D, D, L};
        put(k.piece[P_SHOCK], shockBox, add(low, mul(d, 0.5)), qmul(fromZ(u), shockPre), size);
    } else {
        put(k.piece[P_SHOCK], cylBox, add(low, mul(d, 0.5)), fromZ(u), {D * 0.5, D * 0.5, L});
    }
    if (suspMesh) {
        // Arini's set. The knuckle is in the brake unit's frame, its +Y inboard of the disc; its mounts
        // (unit cm): coilover eye (0,9,28), ball joint (0,9,-23), outer CV (0,6,0).
        double sc = rd / 30;
        // The knuckle reaches inboard until its two mounts (coilover eye, ball joint) clear the tyre's inner face by
        // half a coilover and a bit, so neither the coilover nor the arm cuts through the rim (2026-11-09).
        double reach = k.eIn + D / g.size * 0.55 + 1.5 - (k.cIn + bIn);  // the size grows the coilover, not the knuckle
        if (reach < 9 * sc) reach = 9 * sc;
        double upR = reach + g.upIn, lowR = reach + g.lowIn;  // each mount its own way in (the user: the top and the bottom
        if (upR < 4.5 * sc) upR = 4.5 * sc;                     // both touched the wheel on some cars)
        if (lowR < 4.5 * sc) lowR = 4.5 * sc;
        V U, Jm, C;
        if (usable(k.piece[P_WEB])) {  // the split set: hub fixed, web stretched, mounts moved -- end detail never squashed
            V sk{sc, -sc * k.side, sc};
            // the mounts as if the wheel pointed straight ahead: they are the steering axis, the knuckle turns about them
            if (!k.haveStraight || fabs(steer) < 0.02) { k.haveStraight = true; k.straightX = hub.x; k.straightY = hub.y; }
            V in0{0, -k.side, 0}, at0 = add(V{k.straightX, k.straightY, hub.z}, mul(in0, k.cIn + bIn));
            Q q0 = axisAngle(V{0, 0, 1}, 0);
            V Mu = add(at0, V{0, -k.side * upR, g.upUp}), Ml = add(at0, V{0, -k.side * lowR, g.lowUp});
            place(k.piece[P_KNUCKLE], at, qs, sk);
            place(k.piece[P_MOUNTS], Mu, q0, sk);   // the eye (or both mounts, without the split meshes)
            place(k.piece[P_MOUNTS2], Ml, q0, sk);  // the ball joint
            U = add(Mu, V{0, 0, 28 * sc}); Jm = add(Ml, V{0, 0, -23 * sc}); C = add(at, mul(in, 6 * sc));
            if (usable(k.piece[P_WEB2])) {  // two rods: hub bosses (0,4.5,+-12) to the eye and the ball joint
                V h = add(at, mul(in, 4.5 * sc));
                V rods[2][2] = {{add(h, rot(qs, V{0, 0, 12 * sc})), U}, {add(h, rot(qs, V{0, 0, -12 * sc})), Jm}};
                for (int r = 0; r < 2; r++) {
                    V d = sub(rods[r][1], rods[r][0]); double l = len(d);
                    if (l > 0.5) place(k.piece[r ? P_WEB2 : P_WEB], rods[r][0], yAlong(mul(d, 1 / l)), V{sc, l / 10, sc});
                }
            } else place(k.piece[P_WEB], add(at, mul(in, 4.5 * sc)), qs, V{sc, -k.side * (reach - 4.5 * sc) / 4.5, sc});
        } else {
            V sk{sc, -k.side * reach / 9, sc};
            auto mount = [&](double x, double y, double z) { return add(at, rot(qs, V{x * sk.x, y * sk.y, z * sk.z})); };
            place(k.piece[P_KNUCKLE], at, qs, sk);
            U = mount(0, 9, 28); Jm = mount(0, 9, -23); C = mount(0, 6, 0);
        }
        // coilover: bottom eye on the knuckle, top eye at the body mount; 62.76 cm eye to eye, ~11.8 across
        V cd = sub(top, U); double cl = len(cd);
        if (cl < R * 0.3) cl = R * 0.3;
        V cu = len(cd) > 1 ? mul(cd, 1 / len(cd)) : up;
        double r = D / 11.8;  // the coilover's thickness scale
        if (usable(k.piece[P_CBOT])) {
            // Arini's split (coil_split.py): the eyes and perches stay rigid; only the spring and rod between them
            // stretch -- body from bottom eye +7.88 to top eye -8.02, unit 0..50 (the user: ends never squash)
            Q qc = along(cu, V{0, -k.side, 0});  // not with the steering: the coilover stays put
            V T = add(U, mul(cu, cl));
            place(k.piece[P_CBOT], U, qc, V{r, r, r});
            place(k.piece[P_CTOP], T, qc, V{r, r, r});
            double gap = cl - (7.88 + 8.02) * r;  // SM_CoiloverTop re-cut compact (perch 8 cm under the eye)
            if (gap < 1) gap = 1;
            place(k.piece[P_SHOCK], add(U, mul(cu, 7.88 * r)), qc, V{r, r, gap / 50});
            if (usable(k.piece[P_DBODY])) {
                // Arini's telescoping damper: the cylinder rides on the bottom perch, the rod hangs from the top one and
                // slides into it. Both rigid; their length scale is set once from this corner's coilover (Arini's
                // pair suits a 46.86 gap), so a kart's and a truck's both telescope instead of squeezing.
                if (k.damperZ <= 0) k.damperZ = gap / (46.86 * r) < 0.3 ? 0.3 : gap / (46.86 * r);
                double z = r * k.damperZ;
                place(k.piece[P_DBODY], add(U, mul(cu, 7.88 * r)), qc, V{r, r, z});
                place(k.piece[P_DROD], sub(T, mul(cu, 8.02 * r)), qc, V{r, r, z});
            }
        } else place(k.piece[P_SHOCK], U, along(cu, V{0, -k.side, 0}), V{r, r, cl / 62.76});
        // lower arm: ball joint at the origin, bushings at +Y 100 (50 apart), to the body pivot
        V P = add(k.rest, V{0, -k.side * (k.eIn + R * 1.1 + g.armIn), -R * 0.32 + g.armUp});
        V ad = sub(P, Jm); double al = len(ad), aw = R / 40 < 0.4 ? 0.4 : R / 40 > 4 ? 4 : R / 40;
        if (usable(k.piece[P_LINK1])) {
            // Arini's split: the ball end and the two chassis bushings are rigid, only the links stretch. The
            // bushings sit fore and aft of the pivot (bore along the car), their spacing a Tuning row; 0 joins them.
            place(k.piece[P_ARM], Jm, al > 1e-3 ? yAlong(mul(ad, 1 / al)) : yAlong(V{0, -k.side, 0}), V{aw, aw, aw});
            double half = g.spread / 2;  // the row is the bushings' spacing in cm (the user: centimetres, not a multiplier)
            V Bs[2] = {add(P, V{half, 0, 0}), add(P, V{-half, 0, 0})};
            Q straight = axisAngle(V{0, 0, 1}, 0);
            V brace[2];
            for (int b = 0; b < 2; b++) {
                place(k.piece[b ? P_BUSH2 : P_BUSH1], Bs[b], straight, V{aw, aw, aw});
                V ld = sub(Bs[b], Jm); double ll = len(ld);
                V u = ll > 1e-3 ? mul(ld, 1 / ll) : V{0, -k.side, 0};
                // rigid, pivoting at the knuckle (the user, 2026-11-09): the link hangs from the ball at its fixed
                // length and the travel's small arc is lost in the bushing. Taken again if the gap outgrows the bushing
                // (a length taken mid-setup left both links hanging in the air)
                double r0 = ll - (3.0 + 2.5) * aw; if (r0 < 0.01) r0 = 0.01;
                if (k.linkRun[b] <= 0) k.linkRun[b] = r0;  // kept within the bushing: it gives at the edge, never jumps
                if (k.linkRun[b] < r0 - 1.5 * aw) k.linkRun[b] = r0 - 1.5 * aw;
                if (k.linkRun[b] > r0 + 1.5 * aw) k.linkRun[b] = r0 + 1.5 * aw;
                place(k.piece[b ? P_LINK2 : P_LINK1], add(Jm, mul(u, 3.0 * aw)), yAlong(u), V{aw, k.linkRun[b] / 10, aw});
                brace[b] = add(Jm, mul(u, 3.0 * aw + 0.55 * k.linkRun[b]));
            }
            // the brace across the two branches (the user, 2026-11-09: the arm closes into a four-sided frame, no bar
            // across the car): it rides on both links, so it swings with the arm
            V bd = sub(brace[1], brace[0]); double bl = len(bd);
            if (bl > 1) place(k.piece[P_SWAYBAR], brace[0], yAlong(mul(bd, 1 / bl)), V{aw * 0.8, bl / 10, aw * 0.8});
        } else if (al > 1) place(k.piece[P_ARM], Jm, yAlong(mul(ad, 1 / al)), V{aw, al / 100, aw});
        if (k.driven) {
            V S = add(k.rest, V{0, -k.side * (k.eIn + R * 1.3), 0});
            if (S.y * k.side < 8) S.y = k.side * 8;
            V C0 = add(at, mul(in, 4.5 * sc));  // inside the knuckle's hub boss, which wraps it (through the brake read wrong)
            (void)C;
            double sw = R / 33 < 0.5 ? 0.5 : R / 33 > 4 ? 4 : R / 33;
            // straight out of the hub along the wheel's own axle, so it lines up with the wheel; its end is the boot
            // (the shaft mesh's CV end), and from there the shaft bends off toward the car (the user, 2026-11-09)
            double stub = 3.5 * sc + g.cvOff;  // just past the hub boss's bearing cap (y 7.2), plus the Tuning row
            if (stub < 2) stub = 2;
            V B = add(C0, mul(in, stub));
            if (usable(k.piece[P_BOOTW])) {
                // Arini's modular joint (2026-11-09): a ball at each joint, a boot along each shaft out of it (rubber
                // from inside the ball, clamp band at 8.8..9.6), every tube starting 9.0 from a ball's centre. All one
                // uniform scale -- a boot scaled in X/Z only opens a gap at its clamp.
                double bs = sw;
                V axle = rot(qs, V{0, 1, 0});
                // a piece along `a` spinning with the wheel: the wheel turns k.spin about +axle, so about `a` by
                // k.spin times the side `a` points to (CV joints pass the same speed)
                auto spun = [&](V a) { return qmul(yAlong(a), axisAngle(V{0, 1, 0}, (dot(a, axle) >= 0 ? 1 : -1) * k.spin)); };
                V Jc = add(C0, mul(in, stub + 9 * bs));  // the outer ball: the stub ends inside its wheel-side clamp
                place(k.piece[P_SHAFT2], C0, spun(in), V{bs, stub / 10, bs});
                place(k.piece[P_BOOT], Jc, spun(in), V{bs, bs, bs});
                place(k.piece[P_BOOTW], Jc, spun(mul(in, -1)), V{bs, bs, bs});
                V sd = sub(S, Jc); double sl = len(sd);
                V d = sl > 1e-3 ? mul(sd, 1 / sl) : in;
                place(k.piece[P_BOOTC], Jc, spun(d), V{bs, bs, bs});
                place(k.piece[P_CVIN], S, spun(d), V{bs, bs, bs});
                place(k.piece[P_BOOTI], S, spun(mul(d, -1)), V{bs, bs, bs});
                // rigid tube from the outer joint; its inner end plunges in the inner boot as the wheel travels
                // it may only plunge in, up to the inner ball's centre: past either end it gives just enough to stay
                // inside -- never a gap at the boot (2026-11-09: long travel pulled it out)
                if (k.shaftRun <= 0) k.shaftRun = sl - 18 * bs;
                if (k.shaftRun < sl - 18 * bs) k.shaftRun = sl - 18 * bs;
                if (k.shaftRun > sl - 10 * bs) k.shaftRun = sl - 10 * bs;
                double run = k.shaftRun;
                if (run > 0.5) place(k.piece[P_SHAFT], add(Jc, mul(d, 9 * bs)), spun(d), V{bs, run / 10, bs});
                return;
            }
            bool parts = usable(k.piece[P_BOOT]);  // SM_ShaftStub (3 cm pipe, 0..10) + SM_CVBoot (10.5 long, cup 6.7..10.5)
            double bs = sw;                        // one thickness scale for pipe, boot and shaft: they stay flush
            if (usable(k.piece[P_SHAFT2])) place(k.piece[P_SHAFT2], C0, yAlong(in), V{bs, stub / (parts ? 10 : 100), bs});
            else B = C0;
            V sd = sub(S, B); double sl = len(sd);
            if (sl > 1) {
                V dir = mul(sd, 1 / sl);
                if (parts && usable(k.piece[P_CVIN])) {
                    // Arini's set: outer joint at the stub's end, inner one at the car, the plain tube between, each
                    // end sunk 9 into its joint's clamp band. Each joint faces halfway between its two shafts.
                    auto unit = [](V v) { double l = len(v); return l > 1e-6 ? mul(v, 1 / l) : V{0, 0, 1}; };
                    V jo = unit(add(in, dir)), ji = unit(add(V{0, -k.side, 0}, dir));
                    place(k.piece[P_BOOT], B, yAlong(jo), V{bs, bs, bs});
                    place(k.piece[P_CVIN], S, yAlong(ji), V{bs, bs, bs});
                    V a0 = add(B, mul(jo, 9 * bs)), a1 = sub(S, mul(ji, 9 * bs)), td = sub(a1, a0);
                    double run = len(td);
                    if (run > 0.5) place(k.piece[P_SHAFT], a0, yAlong(mul(td, 1 / run)), V{bs, run / 10, bs});
                } else {
                    if (parts) { place(k.piece[P_BOOT], B, yAlong(dir), V{bs, bs, bs}); B = add(B, mul(dir, 9 * bs)); sd = sub(S, B); sl = len(sd); }
                    if (sl > 1) place(k.piece[P_SHAFT], B, yAlong(mul(sd, 1 / sl)), V{sw, sl / 100, sw});
                }
            }
        }
        return;
    }
    // what ties it to the car: a knuckle behind the disc from the lower ball joint up to the coilover's
    // foot, a lower arm from that joint to a pivot fixed on the body, and on a driven wheel a half-shaft
    // from the hub to the body's middle. The body ends sit at the socket, so travel swings them.
    V kn = add(at, mul(in, R * 0.1)), J = add(kn, mul(up, -R * 0.38));
    V kd = sub(low, J); double kl = len(kd);
    if (kl > 1) put(k.piece[P_KNUCKLE], cubeBox, add(J, mul(kd, 0.5)), along(mul(kd, 1 / kl), in), {R * 0.22, R * 0.1, kl});
    V P = add(k.rest, V{0, -k.side * (k.eIn + R * 1.1), -R * 0.32});
    if (P.y * k.side < 10) P.y = k.side * 10;
    V ad = sub(P, J); double al = len(ad);
    if (al > 1) put(k.piece[P_ARM], cubeBox, add(J, mul(ad, 0.5)), along(mul(ad, 1 / al), up), {R * 0.28, 2.5, al});
    if (k.driven) {
        V S = add(k.rest, V{0, -k.side * (k.eIn + R * 1.3), 0});
        if (S.y * k.side < 8) S.y = k.side * 8;
        V sd = sub(S, kn); double sl = len(sd), sw = R * 0.13 < 3 ? 3 : R * 0.13 > 20 ? 20 : R * 0.13;
        if (sl > 1) put(k.piece[P_SHAFT], cylBox, add(kn, mul(sd, 0.5)), fromZ(mul(sd, 1 / sl)), {sw, sw, sl});
    }
}

// The tyre the plugin draws, with the alignment in it: the wheel's own place and rotation (the game
// writes it every frame, so a camber written on the wheel itself is taken away again) plus the camber
// and the toe the Tuning page sets. Its own function: pose() returns early on the mesh path, and the
// tyre placed there never moved -- it sat inside the body while the game's wheels were hidden (12-16).
static Q fromRotator(double pitch, double yaw, double roll) {  // FRotator::Quaternion, degrees
    double d = PI / 360, sp = sin(pitch * d), cp = cos(pitch * d), sy = sin(yaw * d), cy = cos(yaw * d), sr = sin(roll * d), cr = cos(roll * d);
    return {cr * sp * sy - sr * cp * cy, -cr * sp * cy - sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy};
}

static void placeTyre(Corner& k, V hub, const Geo& g) {
    if (!usable(k.piece[P_TIRE])) return;
    // The game's wheel as one rotation. Never its pitch/yaw/roll one by one: past 90 deg of spin the
    // same angle reads back as pitch 180-p with yaw and roll turned half round, and pulling them apart
    // made a steered tyre snap about frame to frame (12-16, "fine straight, falls apart in a turn").
    double rr[3]; api->read(k.wheel.ptr + oRelRot, rr, sizeof rr);   // pitch, yaw, roll
    Q qw = fromRotator(rr[0], rr[1], rr[2]);
    // The alignment goes on top, about the steered wheel's own axes, which the spin leaves alone:
    // forward = axle x up (pointing ahead, whichever way the mesh is turned), up = Z.
    V axle = rot(qw, V{0, 1, 0}), up{0, 0, 1}, f = cross(axle, up);
    double fl = len(f);
    if (fl < 1e-6) { place(k.piece[P_TIRE], hub, qw, k.lastScale); return; }
    f = mul(f, 1 / fl);
    if (f.x < 0) f = mul(f, -1);
    double s = hub.y >= 0 ? 1 : -1;            // Y right: +1 the right side
    double steer = atan2(f.y, f.x);            // the game's steer: < 0 turning left
    // camber: negative puts the top in; caster: a steered wheel leans into the turn, both sides alike
    double lean = (-s * g.camber - g.caster * sin(steer)) * PI / 180;
    double toe = -s * g.toe * PI / 180;        // positive toe points the front in
    Q qt = qmul(axisAngle(up, toe), qmul(axisAngle(f, lean), qw));
    hub.z += tyreLift(k, lean);
    place(k.piece[P_TIRE], hub, qt, k.lastScale);  // the same mesh as the wheel's, so the same origin: at the hub
}

static bool mathCheck() {  // the rotator and the lean, checked once at start
    auto same = [](V a, V b) { return len(sub(a, b)) < 1e-6; };
    if (!same(rot(fromRotator(0, 90, 0), V{1, 0, 0}), V{0, 1, 0})) return false;      // yaw 90 takes X to Y
    if (!same(rot(fromRotator(90, 0, 0), V{1, 0, 0}), V{0, 0, 1})) return false;      // pitch 90 lifts X to Z
    for (double p : {30.0, 75.0}) {  // the same angle written the other way round is the same rotation
        V a = rot(fromRotator(p, 20, 0), V{0.3, 0.5, 0.7}), b = rot(fromRotator(180 - p, 200, 180), V{0.3, 0.5, 0.7});
        if (!same(a, b)) return false;
    }
    V top = rot(axisAngle(V{1, 0, 0}, 2 * PI / 180), V{0, 0, 1});  // right wheel, camber -2: lean +2 about forward
    return top.y < 0;  // the top goes in (towards -Y, the middle of the car)
}

static V readV(uintptr_t at) { V v{}; rd(at, &v, sizeof v); return v; }

static std::mutex lock;  // the worker's lists, swapped in by the tick with try_lock
static std::vector<Ref> found, candidates;
static std::map<uint64_t, V> foundRest, rests;  // (class index << 32 | wheel name) -> the CDO wheel's RelativeLocation

// Boats get no suspension, brakes or shafts (2026-11-11, the user: "the front and back have suspensions... disable
// suspensions for boats"): their wheels are propellers. Same class words as the Boats plugin, [Boats] Vehicles in boats.ini.
static std::vector<std::string> boatWords;
static bool isBoat(uintptr_t cls) {
    std::string n = objName(cls);
    for (auto& c : n) c = (char)tolower((unsigned char)c);
    for (auto& w : boatWords) if (!w.empty() && n.find(w) != std::string::npos) return true;
    return false;
}
static void loadBoatWords() {
    wchar_t buf[512] = {0};
    GetPrivateProfileStringW(L"Boats", L"Vehicles", L"tugboat|ferry|boat_|ship_|containership", buf, 512, iniPath(L"boats.ini").c_str());
    std::string w;
    for (wchar_t* c = buf;; c++) {
        if (!*c || *c == L'|') { if (!w.empty()) boatWords.push_back(w); w.clear(); if (!*c) break; }
        else w += (char)tolower((int)*c);
    }
}

static void setVis(uintptr_t comp, bool on) {  // SceneComponent.SetVisibility(bNewVisibility, bPropagateToChildren)
    if (!comp || !fSetVisComp) return;
    struct { uint8_t vis, children; } p = {(uint8_t)on, 0};
    api->process_event(comp, fSetVisComp, &p);
}

static bool pageEditing(long long id);  // the Tuning page has unsaved changes for this car (defined with the page)
static bool alignedFit(long long id) {  // a camber or a toe on any axle of this car
    if (!kAlignment || !id) return false;
    for (int a = 0; a < MAXAXLE; a++) { Geo g = geoOf(id, a); if (fabs(g.camber) > 0.01 || fabs(g.toe) > 0.01) return true; }
    return false;
}

static bool pressedFit(long long id) {  // a tyre pressure on any axle: the plugin draws the tyre, sunk into the road
    if (!kTireVisual || !id) return false;
    for (int a = 0; a < MAXAXLE; a++) if (fitOf(id).v[a][F_PRESS] || fitOf(id).v[a][F_FORCE]) return true;
    return false;
}
static void decorate(const Ref& veh) {
    Car car{veh, {}};
    if (oId >= 0) car.id = get<long long>(veh.ptr + oId);
    uintptr_t arr = get<uintptr_t>(veh.ptr + oWheels);
    int n = get<int>(veh.ptr + oWheels + 8);
    if (n < 3 || n > 4 * MAXAXLE || isBoat(classOf(veh.ptr))) { cars.push_back(car); return; }  // a bike, or nothing yet: kept so it is not tried every frame
    // The vehicle draws its wheels itself (MTVehicle.WheelVisualComponent), and the wheel components
    // draw their own mesh too. With a camber or toe set, the plugin draws the tyre instead, so the
    // alignment can be in it: the game's own drawing is hidden and the plugin's piece takes its place.
    // The wheel's collision stays where it is. Hidden only once every tyre is drawn (below).
    if (car.id && !pageEditing(car.id)) {  // what the car carries, before it is asked whether it is aligned
        Fit f{};
        if (readCarFit(veh.ptr, f)) fits[car.id] = f;
    }
    car.tyresWanted = kTireVisual && (alignedFit(car.id) || pressedFit(car.id));
    bool tyres = car.tyresWanted;
    uintptr_t clsIndex = get<int>(classOf(veh.ptr) + L().obj_index);
    std::vector<uintptr_t> wheels;
    for (int i = 0; i < n; i++) {
        uintptr_t w = get<uintptr_t>(arr + 8ull * i);
        if (w && usable(refOf(w))) wheels.push_back(w);
    }
    // shortcut: no plugin tyres on dual wheels (the outer tyre gets no corner); give the outer wheel its own tyre if wanted
    for (uintptr_t w : wheels)
        for (uintptr_t o : wheels) {
            V a = readV(w + oRelLoc), b = readV(o + oRelLoc);
            if (o != w && fabs(b.x - a.x) < 15 && b.y * a.y > 0 && tyres) { tyres = false; MT_LOG("%s: dual wheels, the alignment is not drawn", objName(classOf(veh.ptr)).c_str()); }
        }
    for (uintptr_t w : wheels) {
        V at = readV(w + oRelLoc);
        bool inner = true;  // of a dual pair, only the inner wheel gets a set
        for (uintptr_t o : wheels)
            if (o != w) {
                V b = readV(o + oRelLoc);
                if (fabs(b.x - at.x) < 15 && b.y * at.y > 0 && fabs(b.y) < fabs(at.y) - 5) inner = false;
            }
        if (!inner) continue;
        Corner k{};
        k.wheel = refOf(w);
        uint64_t key = clsIndex << 32 | get<uint32_t>(w + L().obj_name);
        auto r = rests.find(key);
        for (uintptr_t c = superOf(classOf(veh.ptr)); r == rests.end() && c; c = superOf(c))  // a child blueprint inherits its parent's wheels
            r = rests.find((uint64_t)get<int>(c + L().obj_index) << 32 | get<uint32_t>(w + L().obj_name));
        k.rest = r != rests.end() ? r->second : at;
        if (r == rests.end()) MT_LOG("  %s: no blueprint position, resting on the first one seen", objName(w).c_str());
        k.side = at.y >= 0 ? 1 : -1;
        k.lastScale = readV(w + oRelScale);
        measure(k, k.lastScale);
        uintptr_t parent = get<uintptr_t>(w + oParent);
        k.prop = usable(shock);
        // The tyre, drawn by the plugin: the game writes the wheel's rotation every frame (its
        // physics is a component tick, after the actor tick the plugin's work runs in), so a camber
        // written on the wheel itself is taken away again -- there is no hook after the physics but
        // the renderer. So the plugin draws the tyre (the wheel's own mesh and material) and the
        // game's wheel is hidden; its collision stays.
        if (tyres) {
            uintptr_t wm = get<uintptr_t>(k.wheel.ptr + oStaticMesh);
            if (wm) {
                k.piece[P_TIRE] = makePiece(veh.ptr, parent, wm, -1);   // the mesh keeps its own material
                if (usable(k.piece[P_TIRE])) {
                    uint8_t shadow = 1;
                    api->process_event(k.piece[P_TIRE].ptr, fShadow, &shadow);
                    k.tireDrawn = true;
                }
            }
        }
        k.piece[P_DISC] = makePiece(veh.ptr, parent, brakeMesh ? disc.ptr : cylinder.ptr, M_DISC);
        k.piece[P_CALIPER] = makePiece(veh.ptr, parent, brakeMesh ? caliper.ptr : cube.ptr, M_GREY);
        bool coSplit = suspMesh && coBot.ptr && coTop.ptr && coBody.ptr;
        if (coSplit) { k.piece[P_CBOT] = makePiece(veh.ptr, parent, coBot.ptr, M_YELLOW); k.piece[P_CTOP] = makePiece(veh.ptr, parent, coTop.ptr, M_YELLOW); }
        bool tele = coSplit && coSpring.ptr && dBody.ptr && dRod.ptr;  // spring + rigid cylinder + rigid rod
        if (tele) { k.piece[P_DBODY] = makePiece(veh.ptr, parent, dBody.ptr, M_YELLOW); k.piece[P_DROD] = makePiece(veh.ptr, parent, dRod.ptr, M_YELLOW); }
        k.piece[P_SHOCK] = suspMesh ? makePiece(veh.ptr, parent, tele ? coSpring.ptr : coSplit ? coBody.ptr : coil.ptr, M_GREY)
                                    : makePiece(veh.ptr, parent, k.prop ? shock.ptr : cylinder.ptr, k.prop ? -1 : M_BODY);
        if (suspMesh) setMat(k.piece[P_SHOCK], mats[M_YELLOW], 1);
        k.steers = oSteer >= 0 && get<uint8_t>(w + oSteer);
        k.driven = (oDiffComp >= 0 && get<uintptr_t>(w + oDiffComp)) || (oShaftComp >= 0 && get<uintptr_t>(w + oShaftComp));
        bool split = suspMesh && kHub.ptr && kWeb.ptr && kMounts.ptr;
        k.piece[P_KNUCKLE] = makePiece(veh.ptr, parent, split ? kHub.ptr : suspMesh ? knuckle.ptr : cube.ptr, M_GREY);
        if (split) {
            bool two = kEye.ptr && kBall.ptr;
            k.piece[P_MOUNTS] = makePiece(veh.ptr, parent, two ? kEye.ptr : kMounts.ptr, M_GREY);
            if (two) k.piece[P_MOUNTS2] = makePiece(veh.ptr, parent, kBall.ptr, M_GREY);
            k.piece[P_WEB] = makePiece(veh.ptr, parent, kArm.ptr ? kArm.ptr : kWeb.ptr, M_GREY);
            if (kArm.ptr) k.piece[P_WEB2] = makePiece(veh.ptr, parent, kArm.ptr, M_GREY);
        }
        if (brakeMesh && spBody.ptr && spLugs.ptr) {  // the studs ride on the end, never stretched
            k.piece[P_SPACER] = makePiece(veh.ptr, parent, spBody.ptr, M_GREY);
            k.piece[P_SPLUGS] = makePiece(veh.ptr, parent, spLugs.ptr, M_GREY);
        } else if (brakeMesh && spacer.ptr) k.piece[P_SPACER] = makePiece(veh.ptr, parent, spacer.ptr, M_GREY);
        bool armSplit = suspMesh && armBall.ptr && armLink.ptr && armBush.ptr;
        k.piece[P_ARM] = makePiece(veh.ptr, parent, armSplit ? armBall.ptr : suspMesh ? arm.ptr : cube.ptr, M_GREY);
        if (armSplit) {
            k.piece[P_LINK1] = makePiece(veh.ptr, parent, armLink.ptr, M_GREY);
            k.piece[P_LINK2] = makePiece(veh.ptr, parent, armLink.ptr, M_GREY);
            k.piece[P_BUSH1] = makePiece(veh.ptr, parent, armBush.ptr, M_GREY);
            k.piece[P_BUSH2] = makePiece(veh.ptr, parent, armBush.ptr, M_GREY);
            setMat(k.piece[P_BUSH1], mats[M_BLACK], 1);
            setMat(k.piece[P_BUSH2], mats[M_BLACK], 1);
            k.piece[P_SWAYBAR] = makePiece(veh.ptr, parent, armLink.ptr, M_GREY);  // the brace across the arm's two branches
        }
        bool joints = suspMesh && shStub.ptr && cvBoot.ptr && cvInner.ptr;  // stub, outer joint, tube, inner joint
        if (k.driven) k.piece[P_SHAFT] = makePiece(veh.ptr, parent, joints ? shStub.ptr : suspMesh ? halfShaft.ptr : cylinder.ptr, M_BLACK);
        if (k.driven && suspMesh) {  // the stub on the axle, the outer joint where the shaft bends off, the inner one
            k.piece[P_SHAFT2] = makePiece(veh.ptr, parent, shStub.ptr ? shStub.ptr : halfShaft.ptr, M_BLACK);
            bool modular = shStub.ptr && cvBall.ptr && cvRubber.ptr;  // a ball per joint, a boot along each shaft
            if (modular) {
                k.piece[P_BOOT] = makePiece(veh.ptr, parent, cvBall.ptr, M_BLACK);
                k.piece[P_CVIN] = makePiece(veh.ptr, parent, cvBall.ptr, M_BLACK);
                for (int b : {P_BOOTW, P_BOOTC, P_BOOTI}) k.piece[b] = makePiece(veh.ptr, parent, cvRubber.ptr, M_BLACK);
                if (k.piece[P_SHAFT].ptr) { api->process_event(k.piece[P_SHAFT].ptr, fDestroy, &k.piece[P_SHAFT].ptr); }
                k.piece[P_SHAFT] = makePiece(veh.ptr, parent, shStub.ptr, M_BLACK);
            } else if (joints) {
                k.piece[P_BOOT] = makePiece(veh.ptr, parent, cvBoot.ptr, M_BLACK);
                k.piece[P_CVIN] = makePiece(veh.ptr, parent, cvInner.ptr, M_BLACK);
            }
        }
        k.lastLoc = {1e9, 0, 0};
        car.corners.push_back(k);
    }
    std::vector<double> xs;  // the axles, front first: wheels within 15 cm of each other along the car share one
    for (auto& k : car.corners) {
        bool known = false;
        for (double x : xs) known = known || fabs(x - k.rest.x) < 15;
        if (!known) xs.push_back(k.rest.x);
    }
    std::sort(xs.begin(), xs.end(), [](double a, double b) { return a > b; });
    car.axles = (int)xs.size() < MAXAXLE ? (int)xs.size() : MAXAXLE;
    for (auto& k : car.corners) {
        k.axle = 0;
        for (int i = 0; i < car.axles; i++) if (fabs(xs[i] - k.rest.x) < 15) k.axle = i;
        if (k.driven) car.axleDriven[k.axle] = true;
        if (k.steers) car.axleSteer[k.axle] = true;
    }
    if (tyres) {  // every wheel has its tyre: only then hide the game's, or a wheel would go missing
        bool all = !car.corners.empty();
        for (auto& k : car.corners) all = all && k.tireDrawn;
        if (all) {
            // Only the wheels: MTVehicle.WheelVisualComponent is an ActorComponent, not a SceneComponent, and
            // SetVisibility on it wrote past its end into other memory (the purple screens, to 2026-12-22).
            for (auto& k : car.corners) setVis(k.wheel.ptr, false);
        } else {
            for (auto& k : car.corners) { if (usable(k.piece[P_TIRE])) api->process_event(k.piece[P_TIRE].ptr, fDestroy, &k.piece[P_TIRE].ptr); k.piece[P_TIRE] = {}; k.tireDrawn = false; }
            MT_LOG("%s: a tyre could not be drawn, the alignment is not shown", objName(classOf(veh.ptr)).c_str());
        }
    }
    car.bornAt = GetTickCount();
    MT_LOG("decorated %s: %d of %d wheels%s", objName(classOf(veh.ptr)).c_str(), (int)car.corners.size(), n, !car.corners.empty() && car.corners[0].tireDrawn ? ", tyres drawn with the alignment" : "");
    cars.push_back(std::move(car));
}

static void strip(Car& car) {
    // the game's own wheels back first: a car left without its pieces must not be left without its wheels
    for (auto& k : car.corners) if (k.tireDrawn && usable(k.wheel)) setVis(k.wheel.ptr, true);
    for (auto& k : car.corners)
        for (auto& p : k.piece)
            if (usable(p)) api->process_event(p.ptr, fDestroy, &p.ptr);
    car.corners.clear();
}

static bool camera(uintptr_t context, V& at) {  // false: no local camera, the world is loading or being torn down
    struct { uintptr_t context; int index; uintptr_t ret; } p = {context, 0, 0};
    api->process_event(gameplayCDO, fCamMgr, &p);
    if (p.ret) api->process_event(p.ret, fCamLoc, &at);
    return p.ret != 0;
}

static void evidence(Car& car) {
    for (auto& k : car.corners) {
        if (!usable(k.wheel) || !usable(k.piece[P_DISC])) continue;
        V hub = readV(k.wheel.ptr + oRelLoc), wWorld{}, dWorld{}, sWorld{};
        api->process_event(k.wheel.ptr, fCompLoc, &wWorld);
        api->process_event(k.piece[P_DISC].ptr, fCompLoc, &dWorld);
        api->process_event(k.piece[P_SHOCK].ptr, fCompLoc, &sWorld);
        int drawn = 0;
        for (auto& pc : k.piece) {
            struct { float tolerance; bool ret; } r = {0.5f, false};
            if (usable(pc)) api->process_event(pc.ptr, fRendered, &r);
            drawn += r.ret;
        }
        Geo gg = geoOf(car.id, k.axle);
        MT_LOG("  %s: %d/%d pieces drawn | axle %d | hub %.1f %.1f %.1f rest z %.1f -> up %.1f | steer %.1f deg | camber %.1f toe %.1f caster %.1f | R %.1f W %.1f | disc %.1f cm off the hub (world) | shock centre %.1f cm off | spacer %.1f cm",
               objName(k.wheel.ptr).c_str(), drawn, NPIECE, k.axle, hub.x, hub.y, hub.z, k.rest.z, hub.z - k.rest.z,
               steerOf(k.wheel.ptr) * 180 / PI,
               gg.camber, gg.toe, gg.caster, k.R, k.W,
               len(sub(dWorld, wWorld)), len(sub(sWorld, wWorld)), k.spacer);
    }
}

static long long tickTicks, tickCount;  // the tick's own cost, for the log
static LARGE_INTEGER qpcHz;

// ---- the Tuning screen rows (the Custom Plates / ECU Tuning pattern: a menu button, then W_Setting spin rows) ----
struct FitRow { uintptr_t widget, spin, value; };
static struct {
    Ref screen; uintptr_t button, inner, veh; bool held, open; int labelFrames, axle; long long id; DWORD dirty;
    FitRow rows[NFIT]; std::vector<uintptr_t> hidden;
    uintptr_t copyBtn, pasteBtn, copyInner, pasteInner; bool copyHeld, pasteHeld; int btnFrames;
} fp;
static int clip[NFIT]; static bool haveClip;  // an axle's setup, to paste on another axle or another car
static std::mutex builtLock;
static std::vector<Ref> builtScreens, screens;
static uintptr_t cScreen, cSetting, cButton, cButtonBase, cTextBlock, widgetCDO;
static uintptr_t fCreate, fAddChild, fChildIndex, fChildAt, fChildCount, fSetText, fSetRich, fPressed, fRemove, fSetVis, fIsVisible, fPadding;
static int oScreenVeh = -1, oBox, oRowName, oRowSpin, oSpinText, oSpinValue, oBtnName, oBtnRich, oBtnText, oBtnInner;
static void (__fastcall* spinRange)(uintptr_t self, float min, float max, float step, bool snap);
static void (__fastcall* spinSet)(uintptr_t self, float value);
static bool canTune;
static const wchar_t* const BUTTON = L"Brakes & Suspension";

static int onScreenBuilt(uintptr_t obj, uintptr_t, void*, void*) {
    if (cScreen && obj && api->is_a(classOf(obj), cScreen)) { std::lock_guard<std::mutex> g(builtLock); builtScreens.push_back(refOf(obj)); }
    return 0;
}
static bool uiFlag(uintptr_t obj, uintptr_t fn) { unsigned char p[0x10] = {0}; api->process_event(obj, fn, p); return p[0] != 0; }
static bool isA(uintptr_t o, uintptr_t cls) { return o && api->is_a(classOf(o), cls); }
static void uiText(uintptr_t block, const wchar_t* text) {
    unsigned char p[0x40] = {0};
    FStr t = str(text);
    memcpy(p + pTextIn, &t, sizeof t);
    api->process_event(textCDO, fToText, p);
    api->process_event(block, isA(block, cTextBlock) ? fSetText : fSetRich, p + pTextRet);
}
static uintptr_t uiCreate(uintptr_t screen, uintptr_t cls, uintptr_t box) {
    struct { uintptr_t context, cls, player, ret; } c = {screen, cls, 0, 0};
    api->process_event(widgetCDO, fCreate, &c);
    if (!c.ret) return 0;
    struct { uintptr_t content, slot; } add = {c.ret, 0};
    api->process_event(box, fAddChild, &add);
    float pad[4] = {5, 5, 5, 5};
    if (add.slot) api->process_event(add.slot, fPadding, pad);
    return c.ret;
}
static int uiIndex(uintptr_t box, uintptr_t child) {
    struct { uintptr_t content; int ret; } at = {child, -1};
    if (child) api->process_event(box, fChildIndex, &at);
    return at.ret;
}
static void uiShow(uintptr_t w, bool on) { uint8_t v = on ? 0 : 1; api->process_event(w, fSetVis, &v); }
// The spin box scales its step by the value's magnitude, so it holds a step count in 1.00 .. 9.99.
static float toSpin(int v) { return (float)(1 + 0.01 * v); }
static int fromSpin(float v) { return (int)floor((v - 1) / 0.01 + 0.5); }
static const Car* carOfId(long long id) {
    for (auto& c : cars) if (c.id == id) return &c;
    return nullptr;
}
static int axleTop() { const Car* c = carOfId(fp.id); return c && c->axles > 0 ? c->axles - 1 : 1; }
// Tyre pressure's spin box has Stock in the middle (12-22, the user: left softer, right harder). Saved, 0 is Stock (older
// saves) and 1..41 are 50..150 %; on the spin box, 0..40 with Stock at 20.
// MenuDry (12-22 purple hunt, the user: "it's from the UI menu"): the page moves and shows its values but touches nothing --
// no refit, no save, no tyre or spring -- so a purple that still comes with it is the widgets themselves.
static bool kMenuDry = false; static Fit dryFit; static long long dryId = -1;
static Fit& menuFit(long long id) { if (!kMenuDry) return fitOf(id); if (dryId != id) { dryFit = fitOf(id); dryId = id; } return dryFit; }
// The brake force and disc size are saved the same way.
static bool midStock(int i) { return i == F_PRESS || i == F_FORCE || i == F_DISC; }
static int spinTop(int i) { return midStock(i) ? FIT[i].top - 1 : FIT[i].top; }
static int stockPos(int i) { return midStock(i) ? spinTop(i) / 2 : FIT[i].def; }
static int posStored(int i, int pos) { return !midStock(i) ? pos : pos == stockPos(i) ? 0 : pos + 1; }
static int fitPos(int a, int i) { int v = menuFit(fp.id).v[a][i]; return !midStock(i) ? v : v ? v - 1 : stockPos(i); }
static int fitValue(int i) { return i == F_AXLE ? fp.axle : fitPos(fp.axle, i); }
static double pressNominalBar(long long id, int axle);
static void fitText(int a, int i, wchar_t (&t)[48]) {
    if (i == F_AXLE) {
        const Car* c = carOfId(fp.id);
        bool driven = c && a < MAXAXLE && c->axleDriven[a];
        swprintf_s(t, L"%d%s", a + 1, driven ? L" *" : L"");
    }
    else if (i == F_HIDE) swprintf_s(t, L"%s", menuFit(fp.id).v[a][i] ? L"On" : L"Off");
    else if (i == F_ACKER) { int v = menuFit(fp.id).v[a][i]; if (v) swprintf_s(t, L"%+.0f %%", fitNum(menuFit(fp.id), a, i)); else swprintf_s(t, L"Stock"); }
    else if (i == F_PRESS) {
        int v = menuFit(fp.id).v[a][i];
        double bar = pressNominalBar(fp.id, a);
        if (!v) swprintf_s(t, L"%.1f bar", bar);
        else swprintf_s(t, L"%.1f bar", bar * fitNum(menuFit(fp.id), a, i) / 100);
    }
    else if (midStock(i)) { int v = menuFit(fp.id).v[a][i]; swprintf_s(t, L"%.0f %%", v ? floor(fitNum(menuFit(fp.id), a, i) + 0.5) : 100.0); }
    else if (FIT[i].unit[0] == L'x') swprintf_s(t, L"x%.2f", fitNum(menuFit(fp.id), a, i));
    else if (FIT[i].unit[0] == L'd') swprintf_s(t, L"%+.1f\u00B0", fitNum(menuFit(fp.id), a, i));
    else swprintf_s(t, L"%+.1f cm", fitNum(menuFit(fp.id), a, i));
}
static void fitShow(int i) { wchar_t t[48]; fitText(fp.axle, i, t); uiText(fp.rows[i].value, t); }
// Every row on the open page shows the current values. A row that was not made (the alignment rows while
// kAlignment is off) has no spin box: writing to it crashed the game the moment Detailed suspension was
// switched on (2026-11-18, the car's saved setup came back and refreshed every row).
// Caster and Ackermann only mean something on a wheel that steers (12-20, the user: not on the back wheels).
// A car not drawn yet (no axle info) shows them.
static void fitRowsVisible() {
    const Car* c = carOfId(fp.id);
    bool steers = !c || oSteer < 0 || (fp.axle < MAXAXLE && c->axleSteer[fp.axle]);
    for (int i : {F_CASTER, F_ACKER}) if (fp.rows[i].widget) uiShow(fp.rows[i].widget, steers);
}
static void fitRefresh() {
    fitRowsVisible();
    for (int i = 0; i < NFIT; i++)
        if (fp.rows[i].spin) { spinSet(fp.rows[i].spin, toSpin(fitValue(i))); fitShow(i); }
}
static uintptr_t fitButton(uintptr_t screen, uintptr_t box, const wchar_t* label) {
    uintptr_t b = uiCreate(screen, cButton, box);
    if (!b) return 0;
    unsigned char p[0x40] = {0};
    FStr t = str(label);
    memcpy(p + pTextIn, &t, sizeof t);
    api->process_event(textCDO, fToText, p);
    wr(b + oBtnText, p + pTextRet, 16);  // moved in raw: nothing destroys the buffer
    return b;
}
static void fitOpen(uintptr_t screen, uintptr_t box) {
    int count = 0;
    api->process_event(box, fChildCount, &count);
    fp.hidden.clear();
    for (int i = 0; i < count; i++) {
        struct { int index; uintptr_t ret; } at = {i, 0};
        api->process_event(box, fChildAt, &at);
        if (at.ret) { uiShow(at.ret, false); fp.hidden.push_back(at.ret); }
    }
    // The rows are stacked in the order they are created in. The detailed suspension's on/off goes
    // to the top, above the axle selection (the user, 2026-11-17). The values are packed by their
    // index in FIT, so the order the rows are made in does not move anything that is saved.
    for (auto& r : fp.rows) r = {};  // rows from an earlier page are gone with it
    int order[NFIT], n = 0;
    order[n++] = F_HIDE;
    order[n++] = F_AXLE;
    for (int i = 1; i < NFIT; i++) {  // the alignment rows last (12-18, the user: at the bottom, not the top)
        if (i == F_HIDE) continue;
        // the alignment rows are not made while the alignment is off: a control that does nothing
        // is worse than no control
        if (!kAlignment && (i == F_CAMBER || i == F_TOE || i == F_CASTER)) continue;
        order[n++] = i;
    }
    for (int k = 0; k < n; k++) {
        int i = order[k];
        uintptr_t w = uiCreate(screen, cSetting, box);
        uintptr_t spin = w ? get<uintptr_t>(w + oRowSpin) : 0;
        if (!spin) { MT_LOG("could not create the Brakes & Suspension rows"); return; }
        fp.rows[i] = {w, spin, get<uintptr_t>(spin + oSpinText)};
        uiText(get<uintptr_t>(w + oRowName), FIT[i].label);
        spinRange(spin, 1, toSpin(i == F_AXLE ? axleTop() : spinTop(i)), 0.01f, true);
        spinSet(spin, toSpin(fitValue(i)));
        fitShow(i);
    }
    fp.copyBtn = fitButton(screen, box, L"Copy axle");
    fp.pasteBtn = fitButton(screen, box, L"Paste axle");
    fp.copyInner = fp.copyBtn ? get<uintptr_t>(fp.copyBtn + oBtnInner) : 0;
    fp.pasteInner = fp.pasteBtn ? get<uintptr_t>(fp.pasteBtn + oBtnInner) : 0;
    fp.copyHeld = fp.pasteHeld = false;
    fp.btnFrames = 60;
    fp.open = true;
    fitRowsVisible();
}
static void fitClose() {
    for (uintptr_t b : {fp.copyBtn, fp.pasteBtn}) if (b) api->process_event(b, fRemove, nullptr);
    fp.copyBtn = fp.pasteBtn = 0;
    for (auto& r : fp.rows) if (r.widget) api->process_event(r.widget, fRemove, nullptr);
    for (uintptr_t w : fp.hidden) uiShow(w, true);
    fp.hidden.clear();
    memset(fp.rows, 0, sizeof fp.rows);
    fp.open = false;
}
static bool pageEditing(long long id) { return fp.dirty && fp.id == id; }
static void saveFit() {
    saveFitIni(fp.id);
    if (fp.id <= 0 || !fp.veh || oId < 0 || get<long long>(fp.veh + oId) != fp.id) return;
    const Car* c = nullptr;
    for (auto& x : cars) if (x.id == fp.id) c = &x;
    sendFit(fp.veh, fitOf(fp.id), c ? c->axles : 2);
}
static void refit(long long id) {
    for (auto& c : cars)
        if (c.id == id) for (auto& k : c.corners) { k.lastLoc.x = 1e9; k.damperZ = 0; k.linkRun[0] = k.linkRun[1] = k.shaftRun = 0; k.haveSway = false; k.dropRun = 0; }
}
// ---- our own panel (12-22, the user: "design the UI from the ground up"), opened by the same menu button ----
// [SuspensionTuning] Panel=0 (or no panel in the pak): the rows in the game's own menu.
static qx::Panel pn;
static const struct { const wchar_t* tab; struct { int i; const wchar_t* label; } row[4]; } PANEL[] = {
    {L"Alignment", {{F_CAMBER, L"Camber"}, {F_TOE, L"Toe"}, {F_CASTER, L"Caster"}, {F_ACKER, L"Ackermann"}}},
    {L"Tyres", {{F_PRESS, L"Pressure"}, {F_SPACER, L"Spacer length"}, {F_SPSIZE, L"Spacer size"}}},
    {L"Brakes", {{F_FORCE, L"Force"}, {F_DISC, L"Disc size"}, {F_BRAKE, L"Position"}}},
    {L"Mounts", {{F_UPIN, L"Upper inboard"}, {F_UPUP, L"Upper height"}, {F_LOWIN, L"Lower inboard"}, {F_LOWUP, L"Lower height"}}},
    {L"Coilover", {{F_TOPIN, L"Top inboard"}, {F_TOPUP, L"Top height"}, {F_TOPFWD, L"Top forward"}, {F_SIZE, L"Size"}}},
    {L"Arms", {{F_ARMIN, L"Pivot inboard"}, {F_ARMUP, L"Pivot height"}, {F_ARMSPREAD, L"Mount spacing"}, {F_CVOFF, L"Shaft joint"}}}};
static double pressRatio(int v);
// what the parts drawing lights up for a setting, and the side it shows from
static qx::Lit litOf(int i) {
    return i == F_UPIN || i == F_UPUP ? qx::L_UPPER : i == F_LOWIN || i == F_LOWUP ? qx::L_LOWER : i == F_TOPIN || i == F_TOPUP || i == F_TOPFWD ? qx::L_TOP : i == F_SIZE ? qx::L_SIZE
         : i == F_ARMIN || i == F_ARMUP ? qx::L_PIVOT : i == F_ARMSPREAD ? qx::L_SPREAD : i == F_CVOFF ? qx::L_JOINT : qx::L_NONE;
}
static int viewOf(int i) {
    return i == F_TOE ? qx::TOP : i == F_CASTER ? qx::SIDE : i == F_TOPFWD || i == F_ARMSPREAD ? qx::PARTSTOP : litOf(i) != qx::L_NONE ? qx::PARTS : qx::FRONT;
}
static int panelLast;  // the setting last moved
static void panelParts(int a) {
    if (pn.view != qx::PARTS && pn.view != qx::PARTSTOP) return;
    qx::Setup s, d;
    const Car* c = carOfId(fp.id);
    if (c) for (auto& k : c->corners) if (k.axle == a) { s.R = k.R; s.W = k.W; s.cIn = k.cIn; s.eIn = k.eIn; s.driven = k.driven; break; }
    if (!(s.R > 1)) s.R = 33;
    s.inset = kInset; d = s;
    Fit stock; for (auto& v : stock.v) for (int i = 0; i < NFIT; i++) v[i] = FIT[i].def;
    auto fill = [&](qx::Setup& q, const Fit& f) {
        q.disc = f.v[a][F_DISC] ? fitNum(f, a, F_DISC) / 100 : 1; q.brake = fitNum(f, a, F_BRAKE);
        q.upIn = fitNum(f, a, F_UPIN); q.upUp = fitNum(f, a, F_UPUP); q.lowIn = fitNum(f, a, F_LOWIN); q.lowUp = fitNum(f, a, F_LOWUP);
        q.topIn = fitNum(f, a, F_TOPIN); q.topUp = fitNum(f, a, F_TOPUP); q.topFwd = fitNum(f, a, F_TOPFWD); q.size = fitNum(f, a, F_SIZE);
        q.armIn = fitNum(f, a, F_ARMIN); q.armUp = fitNum(f, a, F_ARMUP); q.spread = fitNum(f, a, F_ARMSPREAD); q.cvOff = fitNum(f, a, F_CVOFF);
    };
    fill(s, menuFit(fp.id)); fill(d, stock);
    pn.card[a].parts(s, d, pn.view == qx::PARTSTOP, litOf(panelLast));
}
static void panelShow(int a) {
    if (a >= (int)pn.card.size()) return;
    qx::Card& c = pn.card[a];
    for (auto& r : c.row) { wchar_t t[48]; fitText(a, r.id, t); r.say(t); }
    const Fit& f = menuFit(fp.id);
    // a stock tyre just into the road line, half the pressure 14 px down: far more than its real 1.5 cm, which would be 3 px
    double soft = 1 / pressRatio(f.v[a][F_PRESS]) - 1;
    c.pose(fitNum(f, a, F_CAMBER), fitNum(f, a, F_TOE), fitNum(f, a, F_CASTER), 4 + soft * (soft > 0 ? 10 : 6));
    panelParts(a);
}
static void panelRefresh() {  // the values changed under the open panel: or its bars would read as the player moving them
    for (int a = 0; a < (int)pn.card.size(); a++) {
        for (auto& r : pn.card[a].row) r.set(fitPos(a, r.id));
        qx::show(pn.card[a].paste.b, haveClip);
        panelShow(a);
    }
    qx::text(pn.toggleText, menuFit(fp.id).v[0][F_HIDE] ? L"Detailed suspension: On" : L"Detailed suspension: Off");
}
static bool panelTab(int t) {
    pn.pick(t);
    panelLast = PANEL[t].row[0].i;
    pn.look(t < 3 ? qx::FRONT : qx::PARTS);  // Mounts, Coilover, Arms: the parts themselves
    const Car* c = carOfId(fp.id);
    for (int a = 0; a < (int)pn.card.size(); a++)
        for (auto& r : PANEL[t].row) {
            if (!r.label) break;
            if ((r.i == F_CASTER || r.i == F_ACKER) && c && oSteer >= 0 && !c->axleSteer[a]) continue;  // only on a wheel that steers
            if (!pn.addRow(pn.card[a], r.i, r.label, spinTop(r.i), fitPos(a, r.i))) return false;
        }
    panelRefresh();
    return true;
}
static void panelClose() { if (pn.w) pn.close(usable(fp.screen)); }
static bool panelOpen(uintptr_t screen, uintptr_t box, uintptr_t vehicle) {
    const wchar_t *ini = L"suspension_tuning.ini", *sec = L"SuspensionTuning";
    if (!iniInt(ini, sec, L"Panel", 1) || !kAlignment || !qx::load(loadAsset)) return false;
    if (!pn.open(screen, BUTTON, qx::carName(vehicle).c_str(), qx::Panel::where(ini, sec))) return false;
    const Car* c = carOfId(fp.id);
    bool ok = true;
    for (int a = 0; a <= axleTop() && ok; a++) ok = pn.addCard((L"Axle " + std::to_wstring(a + 1)).c_str(), c && c->axleDriven[a] ? L"Driven" : L"") != nullptr;
    for (auto& t : PANEL) pn.addTab(t.tab);
    qx::show(pn.toggle.b, true); qx::show(pn.resetAll.b, pn.confirm && pn.yes.b && pn.no.b);
    if (!ok || !panelTab(0)) { pn.close(); MT_LOG("panel: a card could not be made -- the menu rows are used"); return false; }
    pn.hideMenu(box);
    pn.put();
    MT_LOG("panel: open, %d axles, menu %s", (int)pn.card.size(), pn.menu != box ? "hidden" : "panel not found");
    return true;
}
static void panelTick(long long id, DWORD now) {
    if (!pn.tick()) { panelClose(); MT_LOG("panel: closed"); return; }
    pn.remember(L"suspension_tuning.ini", L"SuspensionTuning");
    for (int t = 0; t < pn.tabs; t++)
        if (pn.tab[t].up() && t != pn.at) { if (!panelTab(t)) panelClose(); return; }
    auto touched = [&] { if (!kMenuDry) { fp.dirty = now; refit(id); } };
    Fit& f = menuFit(id);
    if (pn.toggle.up()) {
        int on = !f.v[0][F_HIDE];
        for (auto& v : f.v) v[F_HIDE] = on;
        panelRefresh(); touched();
    }
    if (pn.sure()) {  // every axle and every setting, detailed suspension too (12-22, the user: "everything back as normal")
        for (auto& v : f.v) for (int i = 1; i < NFIT; i++) v[i] = FIT[i].def;
        pn.look(pn.at < 3 ? qx::FRONT : qx::PARTS); panelRefresh(); touched();
        MT_LOG("panel: every axle back to stock");
        return;
    }
    for (int a = 0; a < (int)pn.card.size(); a++) {
        if (!pn.inView(a)) continue;
        if (pn.card[a].copy.up()) { memcpy(clip, f.v[a], sizeof clip); haveClip = true; panelRefresh(); }
        if (pn.card[a].paste.up() && haveClip) {
            int hide = f.v[a][F_HIDE], acker = f.v[a][F_ACKER];  // these two are the whole car's
            memcpy(f.v[a] + 1, clip + 1, sizeof(int) * (NFIT - 1));
            f.v[a][F_HIDE] = hide; f.v[a][F_ACKER] = acker;
            panelRefresh(); touched();
        }
        for (auto& row : pn.card[a].row) {
            int i = row.id;
            row.buttons(now, stockPos(i));
            int v = row.pos();
            if (v == fitPos(a, i)) continue;
            f.v[a][i] = posStored(i, v);
            if (i == F_ACKER) { for (auto& x : f.v) x[i] = v; panelRefresh(); }  // car-wide
            int see = viewOf(i);  // the side the change shows from
            bool turned = i != F_ACKER && (see != pn.view || litOf(i) != litOf(panelLast));
            panelLast = i;
            if (turned) { pn.look(see); for (int b = 0; b < (int)pn.card.size(); b++) panelShow(b); }
            else panelShow(a);
            touched();
        }
    }
}
static void tickFit(DWORD now) {
    {
        std::lock_guard<std::mutex> g(builtLock);
        for (auto& r : builtScreens)
            if (std::none_of(screens.begin(), screens.end(), [&](const Ref& s) { return s.ptr == r.ptr; })) screens.push_back(r);
        builtScreens.clear();
    }
    if (!cButton) {
        cSetting = api->find_object("WidgetBlueprintGeneratedClass", "W_Setting_C", "/Game/UI/Component/W_Setting");
        cButton = api->find_object("WidgetBlueprintGeneratedClass", "W_Button_C", "/Game/UI/Button/W_Button");
        if (!cSetting) cButton = 0;
        if (!cButton) return;
    }
    if (fp.dirty && now - fp.dirty > 3000) { saveFit(); fp.dirty = 0; }  // each send makes the game re-apply the car (a hitch): only once the changes stop
    screens.erase(std::remove_if(screens.begin(), screens.end(), [](const Ref& r) { return !usable(r); }), screens.end());
    uintptr_t screen = 0, box = 0;
    for (auto& r : screens) {
        uintptr_t b = get<uintptr_t>(r.ptr + oBox);
        if (b && uiFlag(r.ptr, fIsVisible)) { screen = r.ptr; box = b; break; }
    }
    if (pn.w && screen != fp.screen.ptr) panelClose();
    if (!screen) { if (fp.dirty) { saveFit(); fp.dirty = 0; } if (fp.open && usable(fp.screen)) fitClose(); fp.open = false; return; }
    uintptr_t vehicle = get<uintptr_t>(screen + oScreenVeh);
    long long id = vehicle && oId >= 0 ? get<long long>(vehicle + oId) : 0;
    if (id <= 0) return;
    if (isBoatVehicle(vehicle)) {  // no suspension tuning on a boat (the user, 2026-11-13): no button, page closed if open
        if (fp.open && usable(fp.screen)) fitClose();
        fp.open = false;
        return;
    }
    if (!fp.dirty) fp.veh = vehicle;
    if (fp.screen.ptr != screen) {
        if (fp.dirty) { saveFit(); fp.dirty = 0; }
        if (fp.open && usable(fp.screen)) fitClose();
        fp.screen = refOf(screen); fp.button = 0; fp.open = false; fp.hidden.clear();
    }
    if (pn.w) {
        if (fp.id != id) { if (fp.dirty) { saveFit(); fp.dirty = 0; } panelClose(); return; }  // another car on the same screen
        panelTick(id, now);
        return;
    }
    if (fp.open) {
        if (uiIndex(box, fp.rows[0].widget) < 0) { fp.open = false; fp.button = 0; fp.hidden.clear(); memset(fp.rows, 0, sizeof fp.rows); return; }
        if (fp.id != id) {  // another car on the same screen
            if (fp.dirty) { saveFit(); fp.dirty = 0; }
            fp.id = id;
            fitRefresh();
            return;
        }
        if (fp.btnFrames > 0) {  // the game writes its own label over a new button for a few frames
            fp.btnFrames--;
            for (auto [b, l] : {std::pair<uintptr_t, const wchar_t*>{fp.copyBtn, L"Copy axle"}, {fp.pasteBtn, haveClip ? L"Paste axle" : L"Paste axle (copy one first)"}})
                if (b) for (int at : {oBtnName, oBtnRich}) if (uintptr_t t = get<uintptr_t>(b + at)) uiText(t, l);
        }
        auto clickedUp = [](uintptr_t inner, bool& held) { bool down = inner && uiFlag(inner, fPressed), up = held && !down; held = down; return up; };
        if (clickedUp(fp.copyInner, fp.copyHeld)) {
            memcpy(clip, fitOf(id).v[fp.axle], sizeof clip);
            haveClip = true; fp.btnFrames = 2;
            MT_LOG("Brakes & Suspension: axle %d copied", fp.axle + 1);
        }
        if (clickedUp(fp.pasteInner, fp.pasteHeld) && haveClip) {
            memcpy(fitOf(id).v[fp.axle] + 1, clip + 1, sizeof(int) * (NFIT - 1));
            fp.dirty = now;
            refit(id);
            fitRefresh();
            MT_LOG("Brakes & Suspension: pasted onto axle %d", fp.axle + 1);
            return;
        }
        for (int i = 0; i < NFIT; i++) {
            if (!fp.rows[i].spin) continue;  // a row that was not made reads as 0, which was saved as the setting's minimum
            int v = fromSpin(get<float>(fp.rows[i].spin + oSpinValue));
            int top = i == F_AXLE ? axleTop() : spinTop(i);
            v = v < 0 ? 0 : v > top ? top : v;
            if (v == fitValue(i)) { fitShow(i); continue; }  // held at the end of its range the spin box writes its own number
            if (i == F_AXLE) {
                fp.axle = v;
                fitRefresh();
                return;
            }
            menuFit(id).v[fp.axle][i] = posStored(i, v);
            if (i == F_HIDE || i == F_ACKER) for (int a = 0; a < MAXAXLE; a++) menuFit(id).v[a][i] = v;  // car-wide
            if (kMenuDry) { fitShow(i); continue; }
            fp.dirty = now;
            if (kDebug) MT_LOG("fit axle %d %ls = %d (%.1f)", fp.axle + 1, FIT[i].key, menuFit(id).v[fp.axle][i], fitNum(menuFit(id), fp.axle, i));
            fitShow(i);
            refit(id);
        }
        return;
    }
    if (uiIndex(box, fp.button) >= 0) {
        if (fp.labelFrames > 0) {
            fp.labelFrames--;
            for (int at : {oBtnName, oBtnRich}) if (uintptr_t b = get<uintptr_t>(fp.button + at)) uiText(b, BUTTON);
        }
        bool down = uiFlag(fp.inner, fPressed), up = fp.held && !down;
        fp.held = down;
        if (up) { fp.id = id; if (fp.axle > axleTop()) fp.axle = 0; if (!panelOpen(screen, box, vehicle)) fitOpen(screen, box); }
        return;
    }
    struct { int index; uintptr_t ret; } first = {0, 0};
    api->process_event(box, fChildAt, &first);
    if (!isA(first.ret, cButtonBase) || !uiFlag(first.ret, fIsVisible)) return;  // not the menu, or another plugin's rows are open
    // a button made before and still in the list: keep it rather than add a second
    static std::vector<Ref> made;
    for (auto& r : made)
        if (usable(r) && uiIndex(box, r.ptr) >= 0) { fp.button = r.ptr; fp.inner = get<uintptr_t>(r.ptr + oBtnInner); fp.held = false; return; }
    made.erase(std::remove_if(made.begin(), made.end(), [](const Ref& r) { return !usable(r); }), made.end());
    fp.button = uiCreate(screen, cButton, box);
    if (!fp.button) return;
    made.push_back(refOf(fp.button));
    unsigned char p[0x40] = {0};
    FStr t = str(BUTTON);
    memcpy(p + pTextIn, &t, sizeof t);
    api->process_event(textCDO, fToText, p);
    wr(fp.button + oBtnText, p + pTextRet, 16);  // moved in raw: nothing destroys the buffer
    fp.labelFrames = 60;
    fp.inner = get<uintptr_t>(fp.button + oBtnInner);
    fp.held = false;
    MT_LOG("Brakes & Suspension button made");
}

// Only the player's own cars: the owner is this player (Net_OwnerPlayerState), and it is no rental and no dealer's car.
// Other players' cars, traffic, rentals, test drives and dealer displays never get parts, whatever they carry.
static bool mine(uintptr_t v) {
    static int oOwnPS = -2, oRental = -1, oSeller = -1, oCtrlPS = -1;
    if (oOwnPS == -2) {
        oOwnPS = off(cVeh, "Net_OwnerPlayerState"); oRental = off(cVeh, "RentalComponent"); oSeller = off(cVeh, "SellerComponent");
        if (uintptr_t cC = api->find_object("Class", "Controller", "/Script/Engine")) oCtrlPS = off(cC, "PlayerState");
        if (oOwnPS < 0 || oCtrlPS < 0) MT_LOG("ownership fields not found: no car counts as yours, no parts");
    }
    if (oOwnPS < 0 || oCtrlPS < 0 || !fGetPCFit) return false;
    if ((oRental >= 0 && get<uintptr_t>(v + oRental)) || (oSeller >= 0 && get<uintptr_t>(v + oSeller))) return false;
    uintptr_t owner = get<uintptr_t>(v + oOwnPS);
    if (!owner) return false;
    struct { uintptr_t context; int index; uintptr_t ret; } pc = {v, 0, 0};
    api->process_event(gameplayCDO, fGetPCFit, &pc);
    return pc.ret && get<uintptr_t>(pc.ret + oCtrlPS) == owner;
}
// The car's "Detailed suspension" switch, opt-in: on only for the player's own car that has it switched on.
static bool detailOff(uintptr_t v) {
    if (isBoatVehicle(v)) return true;  // never on a boat (the user, 2026-11-13)
    long long id = oId >= 0 ? get<long long>(v + oId) : 0;
    if (!mine(v)) {  // another player's car: drawn as its owner set it up, from the words it carries (12-18, Tommy saw none)
        Fit f{};
        if (!readCarFit(v, f) || f.v[0][F_HIDE] == 0) return true;
        if (id > 0) fits[id] = f;  // drawn from its first frame with the owner's numbers, not the defaults
        return false;
    }
    if (fp.dirty && fp.id == id) return fitOf(id).v[0][F_HIDE] == 0;  // being changed on the Tuning page right now
    Fit f{};
    if (readCarFit(v, f)) return f.v[0][F_HIDE] == 0;
    return !(id > 0 && tunedHere(id) && fitOf(id).v[0][F_HIDE] != 0);
}

// The drawn tyre wears the wheel's own materials -- the very objects the game keeps dirty -- so the dirt shows as on
// the game's wheel, with nothing copied. Checked every 2 s per wheel; set only when one changed.
static void syncTyreMats(Corner& k, DWORD now) {
    if (!usable(k.piece[P_TIRE]) || !usable(k.wheel)) return;
    // A wheel changed in the garage swaps the wheel's mesh: the drawn tyre follows it, re-measured (12-16, the user:
    // "changing wheels does nothing in menu, car needs to be respawned").
    uintptr_t wm = get<uintptr_t>(k.wheel.ptr + oStaticMesh);
    if (wm && wm != get<uintptr_t>(k.piece[P_TIRE].ptr + oStaticMesh)) {
        unsigned char m[0x10] = {0};
        memcpy(m, &wm, 8);
        api->process_event(k.piece[P_TIRE].ptr, fSetMesh, m);
        measure(k, k.lastScale);
        memset(k.tyreMat, 0, sizeof k.tyreMat);
        k.tyreMatAt = 0;
        MT_LOG("tyre: the wheel's mesh changed, the drawn tyre follows (R %.1f W %.1f)", k.R, k.W);
    }
    if (k.tyreMatAt && (int)(now - k.tyreMatAt) < 2000) return;
    k.tyreMatAt = now | 1;
    static uintptr_t fGetM = api->find_object("Function", "GetMaterial", "PrimitiveComponent");
    if (!fGetM) return;
    for (int slot = 0; slot < 6; slot++) {
        struct { int index; uintptr_t ret; } q = {slot, 0};
        api->process_event(k.wheel.ptr, fGetM, &q);
        if (!q.ret || q.ret == k.tyreMat[slot]) continue;
        k.tyreMat[slot] = q.ret;
        setMat(k.piece[P_TIRE], refOf(q.ret), slot);
    }
}

// ---- Camber in the physics (2026-12-16, the user: "time to change it in terms of physics as well") ----
// The game's tyre is a brush model: the contact patch in bristles, and one term of the sideways deflection is
// bristle / k * mh.tireCamberThrustMultiplier * camber angle. The angle is the wheel's real lean, worked out each frame
// from its geometry (sign * acos(...), radians), and the multiplier is registered at 0 -- off in vanilla. So the tyre
// model, with the tyre's own patch, width, size and load, already knows what a camber does: the plugin adds the tuned
// camber to that angle where the game stores it, and switches the multiplier on. Per wheel: a small table
// {physics block, radians}, filled every tick; a stub at the store looks the block (rdi there) up and adds it.
// Signatures (unique on 0.7.21): the store, the wheel array's place in the vehicle and its block size.
struct CamEntry { uintptr_t sim; float rad, pad; };
static const int CAM_MAX = 63;
static CamEntry* camTable;  // CAM_MAX entries + a zero one, in the stub's page
static int oSimArr = -1, simSize = 0;
static bool kCamPhys = true; static double kCamGain = 1, kCamThrust = 0.5;
static double camThrustSet = -1;

static void camberPatch() {
    if (!iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"CamberPatch", 1)) { MT_LOG("camber physics: CamberPatch=0, the code is left alone"); return; }
    auto st = find_sig("48 8D 95 ?? ?? ?? ?? F2 0F 5A C0 F3 0F 11 85 ?? ?? ?? ?? F3 0F 10 45");
    auto wa = find_sig("48 69 F8 F0 04 00 00 F3 44 0F 11 AD ?? ?? ?? ?? 48 03 BE ?? ?? ?? ??");
    auto sb = find_sig("48 8D B0 ?? ?? ?? ?? 49 8B 45 00");
    if (st.size() != 1 || wa.size() != 1 || sb.size() != 1) {
        MT_LOG("camber physics: not on this build (%d/%d/%d matches) -- the camber stays visual", (int)st.size(), (int)wa.size(), (int)sb.size());
        return;
    }
    simSize = get<int>(wa[0] + 3);
    oSimArr = get<int>(sb[0] + 3) + get<int>(wa[0] + 19);
    uintptr_t at = st[0] + 11, back = at + 8;
    int disp = get<int>(at + 4);
    uint8_t* stub = nullptr;
    for (uintptr_t q = (at & ~(uintptr_t)0xFFFF) - 0x10000; at - q < 0x70000000 && !stub; q -= 0x10000)
        stub = (uint8_t*)VirtualAlloc((void*)q, 0x1000, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE);
    if (!stub) { MT_LOG("camber physics: no memory by the exe -- the camber stays visual"); return; }
    camTable = (CamEntry*)(stub + 0x100);
    memset(camTable, 0, sizeof(CamEntry) * (CAM_MAX + 1));
    uint8_t code[47] = {
        0x50,                                       // push rax
        0x48, 0xB8, 0, 0, 0, 0, 0, 0, 0, 0,         // mov rax, camTable
        0x48, 0x83, 0x38, 0x00,                     // L: cmp qword [rax],0
        0x74, 0x10,                                 //    je done
        0x48, 0x39, 0x38,                           //    cmp [rax],rdi      (rdi: this wheel's physics block)
        0x74, 0x06,                                 //    je hit
        0x48, 0x83, 0xC0, 0x10,                     //    add rax,16
        0xEB, 0xEF,                                 //    jmp L
        0xF3, 0x0F, 0x58, 0x40, 0x08,               // hit: addss xmm0,[rax+8]
        0x58,                                       // done: pop rax
        0xF3, 0x0F, 0x11, 0x85, 0, 0, 0, 0,         // movss [rbp+disp],xmm0   (the original)
        0xE9, 0, 0, 0, 0};                          // jmp back
    uintptr_t tbl = (uintptr_t)camTable;
    memcpy(code + 3, &tbl, 8);
    memcpy(code + 38, &disp, 4);
    int rel = (int)(back - ((uintptr_t)stub + 47));
    memcpy(code + 43, &rel, 4);
    memcpy(stub, code, sizeof code);
    uint8_t jmp[8] = {0xE9, 0, 0, 0, 0, 0x90, 0x90, 0x90};
    int r2 = (int)((uintptr_t)stub - (at + 5));
    memcpy(jmp + 1, &r2, 4);
    if (!api->patch_bytes(at, jmp, sizeof jmp)) { MT_LOG("camber physics: patch refused -- the camber stays visual"); camTable = nullptr; return; }
    MT_LOG("camber physics: on (wheel blocks at vehicle+0x%x, 0x%x each)", oSimArr, simSize);

    // The purple (12-18, found in the game's per-bristle tyre code, exe 5aa9860 on the 12-15 build): with the multiplier
    // on, each bristle's sideways deflection gets  -camber * p[i] / load * multiplier  added every tick, and the only
    // guard is load > 1e-8. When a tyre goes light, p[i] is still the last tick's pressure, p/load runs to millions, the
    // deflection (kept from tick to tick) explodes into NaN, and the menu and HUD blur spread the NaN pixels as purple.
    // A bristle carries at most the whole load: p/load is clamped to 0..1 (NaN to 0). Vanilla never runs this (the
    // multiplier is 0 there), so nothing of the game's own changes.
    auto br = find_sig("F3 42 0F 10 0C BB 48 8B 9C 24 ?? ?? ?? ?? F3 41 0F 5E C8 F3 41 0F 59 C9 F3 0F 59 C1");
    if (br.size() != 1) { MT_LOG("camber physics: bristle site not found (%d) -- UNGUARDED, the multiplier stays off", (int)br.size()); camTable = nullptr; return; }
    uintptr_t site = br[0] + 14, ret = site + 10;  // divss xmm1,xmm8 ; mulss xmm1,xmm9
    uint8_t* s2 = stub + 0x600;
    float one = 1.0f; memcpy(stub + 0x6F0, &one, 4);
    uint8_t c2[] = {
        0xF3, 0x41, 0x0F, 0x5E, 0xC8,              // divss xmm1,xmm8      p / load (the original)
        0xF3, 0x0F, 0x5F, 0xCA,                    // maxss xmm1,xmm2      xmm2 is 0 here: NaN and negatives to 0
        0xF3, 0x0F, 0x5D, 0x0D, 0, 0, 0, 0,        // minss xmm1,[one]     at most the whole load
        0xF3, 0x41, 0x0F, 0x59, 0xC9,              // mulss xmm1,xmm9      * multiplier (the original)
        0xE9, 0, 0, 0, 0};                         // jmp back
    int rOne = (int)((uintptr_t)(stub + 0x6F0) - ((uintptr_t)s2 + 17));
    memcpy(c2 + 13, &rOne, 4);
    int rBack = (int)(ret - ((uintptr_t)s2 + sizeof c2));
    memcpy(c2 + 23, &rBack, 4);
    memcpy(s2, c2, sizeof c2);
    uint8_t j2[10] = {0xE9, 0, 0, 0, 0, 0x90, 0x90, 0x90, 0x90, 0x90};
    int rTo = (int)((uintptr_t)s2 - (site + 5));
    memcpy(j2 + 1, &rTo, 4);
    if (!api->patch_bytes(site, j2, sizeof j2)) { MT_LOG("camber physics: bristle guard refused -- the multiplier stays off"); camTable = nullptr; return; }
    MT_LOG("camber physics: bristle load share guarded (0..1)");
}

// The game's physics block of this wheel: the one of the vehicle's blocks that holds the wheel component's pointer.
static uintptr_t simOf(uintptr_t veh, uintptr_t wheel) {
    uintptr_t arr = get<uintptr_t>(veh + oSimArr);
    int n = get<int>(veh + oSimArr + 8);
    if (!arr || n < 1 || n > 4 * MAXAXLE || simSize < 0x40 || simSize > 0x2000) { static int told; if (told++ < 4) MT_LOG("camber physics: wheel blocks %p x %d -- not usable", (void*)arr, n); return 0; }
    for (int i = 0; i < n; i++)
        for (int o = 0; o < simSize; o += 8)
            if (get<uintptr_t>(arr + (uintptr_t)i * simSize + o) == wheel) return arr + (uintptr_t)i * simSize;
    // the 12-16 dump: a block's first pointer is inside its wheel component (wheel+0x668) -- the nearest above the wheel,
    // since a car's wheel components can sit next to each other
    uintptr_t best = 0, gap = 0x2000;
    for (int i = 0; i < n; i++) {
        uintptr_t p = get<uintptr_t>(arr + (uintptr_t)i * simSize);
        if (p > wheel && p - wheel < gap) { gap = p - wheel; best = arr + (uintptr_t)i * simSize; }
    }
    if (best) return best;
    // no pointer to the wheel in them (12-16: none on the Cora): the same place in the vehicle's Wheels list, when the
    // counts agree. shortcut: assumes the game builds its blocks in Wheels order; check the log's dump if a car pulls
    uintptr_t wl = get<uintptr_t>(veh + oWheels); int wn = get<int>(veh + oWheels + 8);
    static int dumped;
    if (dumped++ < 1) {
        std::string d;
        for (int o = 0; o < 0x80; o += 8) { char b[24]; sprintf_s(b, " %llx", (unsigned long long)get<uintptr_t>(arr + o)); d += b; }
        MT_LOG("camber physics: %d blocks, %d wheels; block 0 starts:%s | wheel 0 %p", n, wn, d.c_str(), (void*)(wl ? get<uintptr_t>(wl) : 0));
    }
    if (wl && wn == n)
        for (int i = 0; i < wn; i++)
            if (get<uintptr_t>(wl + 8ull * i) == wheel) return arr + (uintptr_t)i * simSize;
    return 0;
}

static void setThrust(uintptr_t ctx, double v) {  // mh.tireCamberThrustMultiplier, only when it changes
    static uintptr_t fExec = api->find_object("Function", "ExecuteConsoleCommand", "KismetSystemLibrary");
    if (!fExec || !systemCDO || camThrustSet == v) return;
    int oCtx = off(fExec, "WorldContextObject"), oCmd = off(fExec, "Command");
    if (oCtx < 0 || oCmd < 0) return;
    wchar_t c[96]; swprintf_s(c, L"mh.tireCamberThrustMultiplier %g", v);
    alignas(16) unsigned char a[0x40] = {0};
    FStr fs = str(c);
    memcpy(a + oCtx, &ctx, 8); memcpy(a + oCmd, &fs, sizeof fs);
    api->process_event(systemCDO, fExec, a);
    camThrustSet = v;
    MT_LOG("camber physics: %ls", c);
}

static void camberTick(DWORD now) {
    if (!camTable) return;
    static DWORD iniAt;
    if ((int)(now - iniAt) >= 0) {  // read live: the values can be tried without a restart
        iniAt = now + 2000;
        kCamPhys = iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"CamberPhysics", 1) != 0;
        kCamGain = iniNum(L"suspension_tuning.ini", L"SuspensionTuning", L"CamberGain", 1.0);
        kCamThrust = iniNum(L"suspension_tuning.ini", L"SuspensionTuning", L"CamberThrust", 0.5);
    }
    int n = 0;
    // The multiplier is the game's own camber term for every tyre, and it is unstable slowly: it divides by a value
    // that goes to 0 with the tyre (12-16: #t4 shook a standing car; at 1 the car went NaN -- screen shaking, grey,
    // purple). So it is on only while a tuned car is moving (> 25 km/h, off again below 15), else 0.
    bool fast = false; uintptr_t ctx = 0;
    for (auto& c : cars) if (kCamPhys && c.tyresWanted && usable(c.veh) && alignedFit(c.id)) { ctx = c.veh.ptr; if (c.kmh > (camThrustSet > 0 ? 15 : 25)) fast = true; }
    // Held 3 s after a switch: the speed read jitters and it flipped the multiplier several times a second (12-17 log).
    static DWORD heldTo;
    double want = ctx && fast ? kCamThrust : 0;
    if (ctx && want != camThrustSet && (int)(now - heldTo) >= 0) { setThrust(ctx, want); heldTo = now + 3000; }
    // no tuned car left: off. (Was a bare else since the hold (05b0488): it switched the multiplier off the very next
    // tick, so it was on for one frame every 3 s while driving -- the on/off pairs in every log since 12-17.)
    else if (!ctx && camThrustSet > 0 && !cars.empty() && usable(cars[0].veh)) setThrust(cars[0].veh.ptr, 0);
    for (auto& c : cars) {
        if (!kCamPhys || !c.tyresWanted || !usable(c.veh) || !alignedFit(c.id)) continue;
        V at{}; api->process_event(c.veh.ptr, fLoc, &at);
        if (c.lastPosAt && now != c.lastPosAt) {
            double kmh = len(sub(at, c.lastPos)) / ((now - c.lastPosAt) / 1000.0) * 0.036;
            c.kmh = c.kmh * 0.8 + kmh * 0.2;
        }
        c.lastPos = at; c.lastPosAt = now;
        // fades in from 25 to 40 km/h, above where the multiplier comes on: a slow tyre pushed sideways rocks the car
        double fade = c.kmh < 25 ? 0 : c.kmh > 40 ? 1 : (c.kmh - 25) / 15;
        for (auto& k : c.corners) {
            if (!usable(k.wheel) || n >= CAM_MAX) continue;
            if (!k.sim && (!k.simAt || (int)(now - k.simAt) >= 2000)) {
                k.simAt = now | 1; k.sim = simOf(c.veh.ptr, k.wheel.ptr);
                if (!k.sim && !k.simTried) MT_LOG("camber physics: %s has no physics block yet, looking again every 2 s", objName(k.wheel.ptr).c_str());
                k.simTried = true;
            }
            if (!k.sim) continue;
            Geo g = geoOf(c.id, k.axle);
            // the game's angle is a roll about the car's forward axis, the same sense on both sides (axle axis (0,1) in its
            // code), so the tuned camber (negative = top in) is mirrored; the same sign on both pulled the car to the left (12-22)
            double deg = k.side * g.camber;
            deg = deg > 10 ? 10 : deg < -10 ? -10 : deg;  // a tyre's camber thrust stops growing by ~10 deg; a -29 deg stance would only shake the physics
            camTable[n].rad = (float)(deg * PI / 180 * kCamGain * fade);
            camTable[n].sim = k.sim;
            n++;
        }
    }
    camTable[n].sim = 0;  // the end
    for (int i = n + 1; i <= CAM_MAX && camTable[i].sim; i++) camTable[i].sim = 0;
}

// ---- Ackermann (2026-12-20) ----
// The game steers each steering wheel by (0x5b75330 on the 12-15 build): angle = a + ParallelSteering * (steer - a), with
// a = atan2(wheelbase, |turn radius - the wheel's side offset|), the true Ackermann angle of that wheel. So 0 is full
// Ackermann, 1 parallel, and nothing clamps it: above 1 the outer wheel turns more (anti-Ackermann, what drift cars run),
// below 0 more than Ackermann. The plugin writes the value on the car and puts the car's own back when set to Stock.
static int oParallel = -1;
static double ackParallel(int v) { return 1.0 - (FIT[F_ACKER].zero + FIT[F_ACKER].step * v) / 100.0; }
struct AckSet { Ref veh; float stock; };
static std::map<uintptr_t, AckSet> ackSet;  // cars whose ParallelSteering the plugin changed, with the car's own value
static void ackermannTick() {
    if (oParallel < 0) return;
    std::set<uintptr_t> live;
    for (auto& c : cars) {
        if (!usable(c.veh) || isBoatVehicle(c.veh.ptr)) continue;
        int v = fitOf(c.id).v[0][F_ACKER];
        if (!v) continue;
        float want = (float)ackParallel(v);
        float* p = (float*)(c.veh.ptr + oParallel);
        auto it = ackSet.find(c.veh.ptr);
        if (it == ackSet.end()) { ackSet[c.veh.ptr] = {c.veh, *p}; MT_LOG("ackermann: %s %.0f %% (ParallelSteering %.2f, its own %.2f)", objName(c.veh.ptr).c_str(), FIT[F_ACKER].zero + FIT[F_ACKER].step * v, want, *p); }
        if (*p != want) *p = want;
        live.insert(c.veh.ptr);
    }
    for (auto it = ackSet.begin(); it != ackSet.end();) {  // set back to Stock, switched off, or no longer drawn: the car's own value again
        if (live.count(it->first)) { ++it; continue; }
        if (usable(it->second.veh)) *(float*)(it->first + oParallel) = it->second.stock;
        it = ackSet.erase(it);
    }
}

// ---- Tyre pressure (2026-12-22) ----
// A wheel's tyre is MHWheelComponent.TirePhysicsData, an MTTirePhysicsDataAsset shared by every car on that tyre. A wheel
// with a pressure set gets its own copy (GameplayStatics.SpawnObject, kept from GC) with the pressure worked into the
// game's own tyre numbers; Stock, the car going, or the tyre being changed puts the shared one back. The curves:
// under-inflated grips a little more (more off-road), is slower to answer (softer sidewall), rolls heavier, heats
// faster; over-inflated grips less, answers sharper, rolls lighter; both away from nominal wear faster.
enum { TP_SMU, TP_DMU, TP_SPX, TP_SPY, TP_WARM, TP_WEAR, TP_MAXKG, TP_OFF, TP_RR, TP_PATCH, NTP };
static const char* TPN[NTP] = {"StaticMu", "SlidingMu", "SpringX", "SpringY", "WarmUpSpeed", "WearRate", "MaxWeightKg", "OffroadFriction", "RollingResistanceCoeff", "PatchLengthCoefficient"};
static int oSpringLen = -1;
static int oTireData = -1, oTireParams = -1, tireParamsSize = 0, tpOff[NTP];
static uintptr_t cTireAsset, fSpawnObj;
// Live switches (re-read every 2 s, 12-22 purple hunt): Tyre = the wheel's own tyre copy, Spring = the corner sits lower,
// Patch = the longer footprint (unverified, off by default). Off puts that part back to the car's own.
static bool kPressTyre = true, kPressSpring = true, kPressPatch = false;
static double pressRatio(int v) { return v ? (FIT[F_PRESS].zero + FIT[F_PRESS].step * v) / 100.0 : 1.0; }
static void pressCurve(float* f, double r) {  // f: the params by TP_*, scaled in place for pressure ratio r (0.5 .. 1.5)
    double lo = r < 1 ? 1 - r : 0, hi = r > 1 ? r - 1 : 0;
    // 0.5: +25 %, 1.5: -25 % / -30 % sliding. More than a real tyre's: the user wants to feel it in a burnout (12-22).
    f[TP_SMU] *= (float)(1 + 0.50 * lo - 0.50 * hi);
    f[TP_DMU] *= (float)(1 + 0.50 * lo - 0.60 * hi);   // sliding loses more when hard
    f[TP_SPX] *= (float)pow(r, 0.3);                   // tread stiffness, braking/traction response
    f[TP_SPY] *= (float)(r < 1 ? pow(r, 0.6) : pow(r, 0.25));  // the sidewall: soft and slow below, a little sharper above
    f[TP_WARM] *= (float)(1 / r);                      // a soft tyre flexes and heats
    f[TP_WEAR] *= (float)(1 + 0.8 * (lo + hi));        // shoulders below, centre above
    f[TP_OFF] *= (float)(1 + 0.4 * lo - 0.2 * hi);     // airing down for the dirt
    f[TP_RR] *= (float)pow(r, -0.7);                   // 0.5: x1.6, 1.5: x0.75
    // the footprint: patch length = load / coefficient (a tyre made for more load has a bigger one), so a soft tyre gets
    // a smaller coefficient, a longer patch. 0.5: x0.71 (patch +41 %), 1.5: x1.22. Under test (12-22): if soft feels
    // worse on grip instead of softer, the game reads it the other way round.
    if (kPressPatch) f[TP_PATCH] *= (float)pow(r, 0.5);
}
// How much lower a corner sits on a soft tyre (cm, + = lower): a tyre's deflection goes with load / pressure, and at its
// nominal pressure a car tyre is down ~1.5 cm, a truck's ~2.5, a bike's ~1. 0.5: +1.5 cm on a car, 1.5: -0.5 cm.
static double pressSag(double maxKg, double r) {
    double d0 = maxKg <= 350 ? 1.0 : maxKg <= 1000 ? 1.5 : 2.5;
    return d0 * (1 / r - 1);
}
static double pressNominalBar(long long id, int axle) {  // the tyre's nominal by the load it is made for
    double kg = 700;
    if (const Car* c = carOfId(id))
        for (auto& k : c->corners)
            if (k.axle == axle && usable(k.wheel) && oTireData >= 0 && tpOff[TP_MAXKG] >= 0) {
                uintptr_t a = get<uintptr_t>(k.wheel.ptr + oTireData);
                if (a) { float m = get<float>(a + oTireParams + tpOff[TP_MAXKG]); if (m > 0) kg = m; }
                break;
            }
    return kg <= 350 ? 2.5 : kg <= 1000 ? 2.3 : kg <= 2500 ? 4.0 : 8.0;
}
// ---- Brake force (2026-12-22) ----
// MHWheelComponent.BrakeRatio, the wheel's share of the braking: the game copies it into the wheel's physics every step,
// times the brake balance part's front or rear multiplier (0x5b15034 on the 12-15 build). Written here, put back on Stock.
static int oBrakeRatio = -1;
struct ForceSet { Ref wheel; float stock, mine; };
static std::map<uintptr_t, ForceSet> forceSet;
static void brakeForceTick() {
    if (oBrakeRatio < 0) return;
    std::set<uintptr_t> live;
    for (auto& c : cars) {
        if (!usable(c.veh) || isBoatVehicle(c.veh.ptr)) continue;
        const Fit& f = fitOf(c.id);
        for (auto& k : c.corners) {
            int a = k.axle < 0 ? 0 : k.axle >= MAXAXLE ? MAXAXLE - 1 : k.axle;
            if (!f.v[a][F_FORCE] || !usable(k.wheel)) continue;
            float* p = (float*)(k.wheel.ptr + oBrakeRatio);
            auto it = forceSet.find(k.wheel.ptr);
            if (it == forceSet.end()) it = forceSet.insert({k.wheel.ptr, {k.wheel, *p, *p}}).first;
            else if (*p != it->second.mine) it->second.stock = *p;  // the game gave the wheel another: that is its own now
            float want = (float)(it->second.stock * fitNum(f, a, F_FORCE) / 100);
            if (!_finite(want) || want < 0) want = it->second.stock;
            if (*p != want) { *p = want; MT_LOG("brake force: %s %.3f -> %.3f", objName(k.wheel.ptr).c_str(), it->second.stock, want); }
            it->second.mine = want;
            live.insert(k.wheel.ptr);
        }
    }
    for (auto it = forceSet.begin(); it != forceSet.end();) {
        if (live.count(it->first)) { ++it; continue; }
        if (usable(it->second.wheel) && get<float>(it->first + oBrakeRatio) == it->second.mine) *(float*)(it->first + oBrakeRatio) = it->second.stock;
        it = forceSet.erase(it);
    }
}
struct PressSet { Ref wheel; uintptr_t stock = 0, mine = 0, live = 0; int v = 0; float springStock = 0, springMine = 0; };
static std::map<uintptr_t, PressSet> pressSet;              // wheel -> its own tyre
static std::map<std::pair<uintptr_t, int>, uintptr_t> pressCopies;  // (shared tyre, setting) -> the copy, reused
static uintptr_t pressCopy(uintptr_t stock, int v) {
    auto key = std::make_pair(stock, v * 2 + (kPressPatch ? 1 : 0));
    auto it = pressCopies.find(key);
    if (it != pressCopies.end()) return it->second;
    unsigned char p[0x40] = {0};
    memcpy(p + off(fSpawnObj, "ObjectClass"), &cTireAsset, 8);
    memcpy(p + off(fSpawnObj, "Outer"), &stock, 8);
    api->process_event(gameplayCDO, fSpawnObj, p);
    uintptr_t mine = get<uintptr_t>((uintptr_t)p + off(fSpawnObj, "ReturnValue"));
    if (!mine) return 0;
    api->keep(mine); api->keep(stock);  // the shared one too: with no wheel pointing at it, it could be collected before it goes back
    static unsigned char buf[0x100];
    rd(stock + oTireParams, buf, tireParamsSize);
    float f[NTP];
    for (int i = 0; i < NTP; i++) memcpy(&f[i], buf + tpOff[i], 4);
    float before[NTP]; memcpy(before, f, sizeof f);
    pressCurve(f, pressRatio(v));
    for (int i = 0; i < NTP; i++) if (!_finite(f[i]) || f[i] < 0) f[i] = before[i];  // never a broken number into the tyre
    for (int i = 0; i < NTP; i++) memcpy(buf + tpOff[i], &f[i], 4);
    api->write(mine + oTireParams, buf, tireParamsSize);
    MT_LOG("tyre pressure: %s at %.1f %% -> mu %.3f/%.3f (was %.3f/%.3f), springY %.0f (was %.0f), rolling %.4f (was %.4f), patch coef %.0f (was %.0f)",
           objName(stock).c_str(), pressRatio(v) * 100, f[TP_SMU], f[TP_DMU], before[TP_SMU], before[TP_DMU], f[TP_SPY], before[TP_SPY], f[TP_RR], before[TP_RR], f[TP_PATCH], before[TP_PATCH]);
    return pressCopies[key] = mine;
}
// The physics never looks at the asset: MHWheelComponent.BrushTirePhysics starts with the wheel's own copy of its numbers,
// taken when the wheel is made (all 3152 wheels of the 11-11 dump). So a pressure set on the asset alone changed nothing.
// Written only over numbers that are known: the shared tyre's, or the ones written here before.
static int oBrush = -1;
static void pressLive(PressSet& ps, uintptr_t want) {
    if (oBrush < 0 || !want || tireParamsSize > 0x100) return;
    uintptr_t from = ps.live ? ps.live : ps.stock;
    if (!from || from == want) return;
    unsigned char now[0x100], was[0x100], to[0x100];
    uintptr_t at = ps.wheel.ptr + oBrush;
    if (!api->read(at, now, tireParamsSize) || !api->read(from + oTireParams, was, tireParamsSize) || !api->read(want + oTireParams, to, tireParamsSize)) return;
    if (memcmp(now, to, tireParamsSize) != 0) {
        if (memcmp(now, was, tireParamsSize) != 0) {  // a wheel still being made has the class's numbers: tried again next tick
            static int told;
            if (told++ < 3) MT_LOG("tyre pressure: %s runs on numbers that are not its tyre's -- waiting", objName(ps.wheel.ptr).c_str());
            return;
        }
        api->write(at, to, tireParamsSize);
        float mu[2]; memcpy(&mu[0], to + tpOff[TP_SMU], 4); memcpy(&mu[1], to + tpOff[TP_DMU], 4);
        MT_LOG("tyre pressure: %s drives on mu %.3f/%.3f", objName(ps.wheel.ptr).c_str(), mu[0], mu[1]);
    }
    ps.live = want == ps.stock ? 0 : want;
}
static void pressureTick() {
    if (oTireData < 0) return;
    static DWORD iniAt;
    DWORD now = GetTickCount();
    if ((int)(now - iniAt) >= 0) {
        iniAt = now + 2000;
        bool t = iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"PressureTyre", 1) != 0, sp = iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"PressureSpring", 1) != 0,
             pa = iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"PressurePatch", 0) != 0;
        if (t != kPressTyre || sp != kPressSpring || pa != kPressPatch) {
            MT_LOG("tyre pressure: tyre %d, spring %d, patch %d", (int)t, (int)sp, (int)pa);
            if (pa != kPressPatch) for (auto& [w, ps] : pressSet) ps.v = -1;  // the copies change: made again
        }
        kPressTyre = t; kPressSpring = sp; kPressPatch = pa;
        bool dry = iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"MenuDry", 0) != 0;
        if (dry != kMenuDry) { MT_LOG("Brakes & Suspension: MenuDry %d (the page changes nothing on the car)", (int)dry); dryId = -1; }
        kMenuDry = dry;
    }
    std::set<uintptr_t> live;
    for (auto& c : cars) {
        if (!usable(c.veh) || isBoatVehicle(c.veh.ptr)) continue;
        for (auto& k : c.corners) {
            if (!usable(k.wheel)) continue;
            int v = fitOf(c.id).v[k.axle < 0 ? 0 : k.axle >= MAXAXLE ? MAXAXLE - 1 : k.axle][F_PRESS];
            if (!v) continue;
            uintptr_t* slot = (uintptr_t*)(k.wheel.ptr + oTireData);
            float* spring = oSpringLen >= 0 ? (float*)(k.wheel.ptr + oSpringLen) : nullptr;
            PressSet& ps = pressSet[k.wheel.ptr];
            ps.wheel = k.wheel;
            // the tyre: its own copy; the game putting another one on (a tyre part changed) starts again from that
            if (ps.mine && *slot != ps.mine) ps.stock = ps.mine = ps.live = 0;
            if (kPressTyre) {
                if (!ps.stock) ps.stock = *slot;
                if (ps.stock && (!ps.mine || ps.v != v)) { if (uintptr_t m = pressCopy(ps.stock, v)) { *slot = m; ps.mine = m; } }
                pressLive(ps, ps.mine);
            }
            else if (ps.mine) { pressLive(ps, ps.stock); *slot = ps.stock; ps.stock = ps.mine = ps.live = 0; }
            // the spring: a shorter one at rest, never under half its own length
            if (spring) {
                if (ps.springMine && *spring != ps.springMine) ps.springStock = ps.springMine = 0;
                if (kPressSpring && (!ps.springMine || ps.v != v)) {
                    if (!ps.springMine) ps.springStock = *spring;
                    uintptr_t a = ps.stock ? ps.stock : *slot;
                    float kg = a && tpOff[TP_MAXKG] >= 0 ? get<float>(a + oTireParams + tpOff[TP_MAXKG]) : 700;
                    double want = ps.springStock - pressSag(kg > 0 ? kg : 700, pressRatio(v));
                    if (want < ps.springStock * 0.5) want = ps.springStock * 0.5;
                    ps.springMine = _finite(want) ? (float)want : ps.springStock;
                    *spring = ps.springMine;
                    MT_LOG("tyre pressure: %s spring %.2f -> %.2f cm", objName(k.wheel.ptr).c_str(), ps.springStock, ps.springMine);
                }
                else if (!kPressSpring && ps.springMine) { *spring = ps.springStock; ps.springStock = ps.springMine = 0; }
            }
            ps.v = v;
            live.insert(k.wheel.ptr);
        }
    }
    for (auto it = pressSet.begin(); it != pressSet.end();) {  // Stock again, switched off, or no longer drawn: the car's own back
        if (live.count(it->first)) { ++it; continue; }
        if (usable(it->second.wheel)) {
            if (it->second.live && get<uintptr_t>(it->first + oTireData) == it->second.mine) pressLive(it->second, it->second.stock);
            if (it->second.mine && get<uintptr_t>(it->first + oTireData) == it->second.mine) *(uintptr_t*)(it->first + oTireData) = it->second.stock;
            if (oSpringLen >= 0 && it->second.springMine && get<float>(it->first + oSpringLen) == it->second.springMine) *(float*)(it->first + oSpringLen) = it->second.springStock;
        }
        it = pressSet.erase(it);
    }
}

// The purple hunt (12-22: gone with the plugin off, and neither the pieces nor the car's position ever broke). Looks at what
// the camera sees and at the game's own numbers for each tuned wheel, and logs the first to stop being a number, once per
// place. A physics block also holds pointers and indices that read as NaN, so only a float that was fine before counts.
// Only the exact values arithmetic makes (12-22: halves of doubles and pointers matched anything looser), where a sane number was.
static bool badBits(uint32_t b) { return b == 0x7FC00000 || b == 0xFFC00000 || b == 0x7F800000 || b == 0xFF800000; }
static int nanScan(const uint32_t* was, const uint32_t* is, int n) {  // the first float gone bad, or -1
    for (int i = 0; i < n; i++) {
        bool wide = (i & 1) && !is[i - 1] && ((is[i] & 0x7FFFFFFF) == 0x7FF80000 || (is[i] & 0x7FFFFFFF) == 0x7FF00000);  // a double
        if (wide) { double d; memcpy(&d, &was[i - 1], 8); if (d == 0 || (fabs(d) > 1e-9 && fabs(d) < 1e9)) return i; continue; }
        if (!badBits(is[i])) continue;
        float f; memcpy(&f, &was[i], 4);
        if (f != 0 && !(fabsf(f) > 1e-9f && fabsf(f) < 1e7f)) continue;
        if (f != 0 && !(was[i] & 0xFFFF)) continue;  // no float: a 16-bit value in the high half (+0x480, false hits every minute)
        uint32_t hi = is[i | 1];  // the low half of a heap or exe pointer is no float
        if (!(i & 1) && i + 1 < n && hi && hi < 0x8000) continue;
        return i;
    }
    return -1;
}
static void nanWatch() {
    static std::set<uintptr_t> told;
    static std::map<uintptr_t, std::vector<uint32_t>> last;  // by physics block
    if (told.size() > 12) return;  // the first ones say it
    auto fine = [](V v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); };
    auto tell = [&](uintptr_t key, const Car* c, const Corner* k, const char* what) {
        if (!told.insert(key).second) return;
        std::string car = c ? objName(c->veh.ptr) : "-", wheel = k ? objName(k->wheel.ptr) : "-";
        MT_LOG("BROKEN: %s | %s %s | axle %d, %.0f km/h, camber multiplier %g, camber %.1f, pressure %.0f %%, tyre asset %s", what, car.c_str(), wheel.c_str(),
               k ? k->axle + 1 : 0, c ? c->kmh : 0, camThrustSet, c && k ? geoOf(c->id, k->axle).camber : 0,
               c && k ? pressRatio(fitOf(c->id).v[k->axle < MAXAXLE ? k->axle : MAXAXLE - 1][F_PRESS]) * 100 : 0, k && oTireData >= 0 && pressSet.count(k->wheel.ptr) ? "ours" : "stock");
    };
    std::set<uintptr_t> live;
    for (auto& c : cars) {
        if (!usable(c.veh)) continue;
        if (V at{}; c.corners.size() && camera(c.veh.ptr, at) && !fine(at)) tell(1, &c, nullptr, "the camera's position");
        V at{}; api->process_event(c.veh.ptr, fLoc, &at);
        if (!fine(at)) tell(c.veh.ptr, &c, nullptr, "the car's position");
        for (auto& k : c.corners) {
            if (!usable(k.wheel)) continue;
            if (!fine(readV(k.wheel.ptr + oRelLoc)) || !fine(readV(k.wheel.ptr + oRelRot))) tell(k.wheel.ptr, &c, &k, "the wheel's position or rotation");
            if (!k.sim || simSize <= 0) continue;
            std::vector<uint32_t> b(simSize / 4);
            if (!rd(k.sim, b.data(), b.size() * 4)) continue;
            live.insert(k.sim);
            auto& was = last[k.sim];
            int i = was.size() == b.size() ? nanScan(was.data(), b.data(), (int)b.size()) : -1;
            if (i >= 0) { char w[96]; float f; memcpy(&f, &was[i], 4); sprintf_s(w, "the game's wheel physics +0x%x (was %g)", i * 4, f); tell(k.sim, &c, &k, w); }
            was = std::move(b);
        }
    }
    for (auto it = last.begin(); it != last.end();) it = live.count(it->first) ? std::next(it) : last.erase(it);
}

// How far a soft tyre is drawn into the road (cm, vehicle up): its extra deflection over nominal. The game's tyre is
// rigid, so the hub, brake and tyre go down together and the bottom of the tyre sinks below the surface, the bulge a
// rigid mesh can show. The body comes down as much through the shorter spring. A hard tyre: nothing (it cannot float).
static double tyreSink(long long id, const Corner& k) {
    int v = fitOf(id).v[k.axle < 0 ? 0 : k.axle >= MAXAXLE ? MAXAXLE - 1 : k.axle][F_PRESS];
    if (!v || oTireData < 0 || !usable(k.wheel)) return 0;
    auto it = pressSet.find(k.wheel.ptr);
    uintptr_t a = it != pressSet.end() ? it->second.stock : get<uintptr_t>(k.wheel.ptr + oTireData);
    float kg = a && tpOff[TP_MAXKG] >= 0 ? get<float>(a + oTireParams + tpOff[TP_MAXKG]) : 700;
    double d = pressSag(kg > 0 ? kg : 700, pressRatio(v));
    return d > 0 && _finite(d) ? d : 0;
}

static void tick(void*) {
    camberTick(GetTickCount());
    ackermannTick();
    pressureTick();
    brakeForceTick();
    gStep = "nan watch"; if (loggingOn()) nanWatch();
    if (lock.try_lock()) {
        if (!found.empty()) { candidates.swap(found); found.clear(); rests.swap(foundRest); foundRest.clear(); }
        lock.unlock();
    }
    for (size_t i = 0; i < cars.size();) {  // a vehicle that is gone took its pieces with it
        if (!usable(cars[i].veh)) { cars[i] = std::move(cars.back()); cars.pop_back(); continue; }
        i++;
    }
    static DWORD pickAt, logAt;
    DWORD now = GetTickCount();
    if ((int)(now - pickAt) >= 0 && !candidates.empty()) {
        pickAt = now + 500;
        // the MaxVehicles nearest the camera within Range; further than 1.15 x Range loses its set
        static std::vector<std::pair<double, int>> nearby;
        nearby.clear();
        V cam{};
        bool haveCam = false;
        for (int i = 0; i < (int)candidates.size(); i++) {
            if (!usable(candidates[i])) continue;
            if (!haveCam) { if (!camera(candidates[i].ptr, cam)) return; haveCam = true; }  // no world to touch (12-22: stripping the cars of a dying one faulted, 5 s stuck)
            if (aiDriven(candidates[i].ptr)) continue;  // traffic and AI drivers: no parts (2026-11-09: FPS with NPCs)
            V at{};
            api->process_event(candidates[i].ptr, fLoc, &at);
            double d = len(sub(at, cam));
            if (d < kRange * 115.0 && !detailOff(candidates[i].ptr)) nearby.push_back({d, i});
        }
        std::sort(nearby.begin(), nearby.end());
        if ((int)nearby.size() > kMax) nearby.resize(kMax);
        for (auto& c : cars) {
            bool keep = false;
            for (auto& n : nearby) keep = keep || candidates[n.second].ptr == c.veh.ptr;
            // camber or toe switched on or off since it was decorated: dropped and decorated again, with or without tyres
            // (held 1.5 s first: the Tuning page and the car's saved copy disagree for a moment while it is edited)
            if (keep && kTireVisual && c.id && (alignedFit(c.id) || pressedFit(c.id)) != c.tyresWanted) {
                if (!c.flipAt) c.flipAt = now | 1;
                else if ((int)(now - c.flipAt) > 1500) keep = false;
            } else c.flipAt = 0;
            if (!keep) c.drop = true;  // dropped below
        }
        for (size_t i = 0; i < cars.size();) {
            if (cars[i].drop) {
                strip(cars[i]);
                cars[i] = std::move(cars.back()); cars.pop_back(); continue;
            }
            i++;
        }
        for (auto& n : nearby) {  // one new vehicle per pass, the nearest first
            if (n.first > kRange * 100.0) break;
            bool have = false;
            for (auto& c : cars) have = have || c.veh.ptr == candidates[n.second].ptr;
            if (have) continue;
            gStep = "decorate"; if (assets(candidates[n.second].ptr)) decorate(candidates[n.second]);
            break;
        }
        if (kDebug && (int)(now - logAt) >= 0 && !cars.empty() && !nearby.empty()) {
            logAt = now + 3000;
            for (auto& c : cars)
                if (c.veh.ptr == candidates[nearby[0].second].ptr) {
                    gWatch = c.veh.ptr;
                    if (!qpcHz.QuadPart) QueryPerformanceFrequency(&qpcHz);
                    MT_LOG("nearest, %s at %.0f m; %d vehicles decorated, tick %.3f ms average", objName(classOf(c.veh.ptr)).c_str(), nearby[0].first / 100,
                           (int)cars.size(), tickCount ? 1000.0 * tickTicks / tickCount / qpcHz.QuadPart : 0.0);
                    tickTicks = tickCount = 0;
                    evidence(c);
                }
        }
    }
    // sync probe: does the wheel's RelativeLocation move as often as the wheel is drawn moving?
    if (kDebug && !cars.empty() && !cars[0].corners.empty() && usable(cars[0].corners[0].wheel)) {
        static DWORD probeAt; static int nTick, nRel, nWorld; static V lastRel, lastW; static double worst;
        uintptr_t w = cars[0].corners[0].wheel.ptr, par = get<uintptr_t>(w + oParent);
        V rel = readV(w + oRelLoc), ww{}, pw{};
        api->process_event(w, fCompLoc, &ww);
        if (par) api->process_event(par, fCompLoc, &pw);
        V dw = sub(ww, pw);
        nTick++;
        if (len(sub(rel, lastRel)) > 0.01) nRel++;
        if (len(sub(dw, lastW)) > 0.01) nWorld++;
        double gap = fabs(len(dw) - len(rel));
        if (gap > worst) worst = gap;
        lastRel = rel; lastW = dw;
        if ((int)(now - probeAt) >= 0) {
            probeAt = now + 1000;
            MT_LOG("sync %s: %d ticks/s, wheel RelativeLocation moved %d, world offset moved %d, worst |world|-|rel| %.2f cm, rel z %.2f",
                   objName(w).c_str(), nTick, nRel, nWorld, worst, rel.z);
            nTick = nRel = nWorld = 0; worst = 0;
        }
    }
    gStep = "tuning panel"; if (canTune) tickFit(now);  // every tick: at 33 ms a quick click fell between two looks (2026-11-09)
    for (auto& c : cars) if (!c.id && oId >= 0) c.id = get<long long>(c.veh.ptr + oId);
    static DWORD kitAt;
    bool kits = (int)(now - kitAt) >= 0;
    if (kits) kitAt = now + 1000;
    for (auto& c : cars) {
        if (kits && !c.corners.empty()) {  // a kit fitted or swapped in the garage
            bool settled = (int)(now - c.bornAt) >= kSettleMs;
            gStep = "paint slots"; if (kPaintSlots && settled) addPaintSlots(c.veh.ptr);
            gStep = "body colours"; if (kPaintSlots && settled) addBodyColors(c.veh.ptr);
            gStep = "fit read";
            if (c.id && !(fp.dirty && fp.id == c.id)) {
                Fit f{};
                bool carries = readCarFit(c.veh.ptr, f);
                if (!carries && tunedHere(c.id) && (int)(now - c.resentAt) >= 0) {  // lost on load: put it back
                    c.resentAt = now + 5000;
                    sendFit(c.veh.ptr, fitOf(c.id), c.axles);
                    for (auto& k : c.corners) k.lastLoc.x = 1e9;
                } else if (carries && memcmp(&f, &fitOf(c.id), sizeof f) != 0 &&
                           !(sentFits.count(c.id) && (int)(sentFits[c.id].second - now) > 0 &&
                             memcmp(&sentFits[c.id].first, &fitOf(c.id), sizeof f) == 0)) {  // not the old list before our send comes back
                    fits[c.id] = f;
                    for (auto& k : c.corners) k.lastLoc.x = 1e9;
                    if (fp.open && fp.id == c.id) fitRefresh();
                    if (pn.w && fp.id == c.id) panelRefresh();
                }
            }
            gStep = "kit"; std::string key = fittedBrake(c.veh.ptr);
            uint32_t paint[NPAINT];
            readPaint(c.veh.ptr, paint);
            bool repaint = key != c.kit || memcmp(paint, c.paint, sizeof paint) != 0;
            if (key != c.kit) {
                readKit(c, key);
                for (auto& k : c.corners) k.lastLoc.x = 1e9;
                MT_LOG("%s: brakes %s -> disc %d mm, caliper %d", objName(classOf(c.veh.ptr)).c_str(), key.empty() ? "(none)" : key.c_str(), c.kitMm, c.kitMat);
            }
            gStep = "repaint";
            if (repaint) {  // a painted slot gets this car's own material; an unpainted one the kit's or the default
                memcpy(c.paint, paint, sizeof paint);
                static const int dflt[NPAINT] = {-1, M_DISC, M_GREY, -1, M_GREY, M_GREY, M_GREY, M_BLACK};
                for (auto& k : c.corners) {
                    Ref use[NPAINT];
                    for (int i = 0; i < NPAINT; i++) {
                        if (paint[i] && i < 8) {
                            if (!usable(k.mid[i])) { k.mid[i] = newMid(c.veh.ptr, COLOURS[M_GREY]); k.dirtAt = 0; }
                            setColour(k.mid[i], paint[i]);
                            use[i] = k.mid[i];
                        } else use[i] = mats[i == PC_CALIPER ? c.kitMat : dflt[i] < 0 ? M_GREY : dflt[i]];
                    }
                    setMat(k.piece[P_CALIPER], use[PC_CALIPER]);
                    setMat(k.piece[P_DISC], use[PC_DISC]);
                    setMat(k.piece[P_DISC], use[PC_DISC], 1);
                    setMat(k.piece[P_DISC], use[PC_LUGS], 2);
                    setMat(k.piece[P_SPACER], use[PC_SPACER]);
                    if (usable(k.piece[P_SPLUGS])) setMat(k.piece[P_SPLUGS], use[PC_LUGS]);
                    else setMat(k.piece[P_SPACER], use[PC_LUGS], 1);
                    setMat(k.piece[P_KNUCKLE], use[PC_ARMS]);
                    setMat(k.piece[P_WEB], use[PC_ARMS]);
                    setMat(k.piece[P_WEB2], use[PC_ARMS]);
                    setMat(k.piece[P_MOUNTS], use[PC_ARMS]);
                    setMat(k.piece[P_MOUNTS2], use[PC_ARMS]);
                    setMat(k.piece[P_ARM], use[PC_ARMS]);
                    for (int pc : {P_LINK1, P_LINK2, P_BUSH1, P_BUSH2, P_SWAYBAR, P_SWAYEND, P_DROP}) setMat(k.piece[pc], use[PC_ARMS]);
                    setMat(k.piece[P_SHAFT], use[PC_SHAFT]);
                    setMat(k.piece[P_SHAFT2], use[PC_SHAFT]);
                    setMat(k.piece[P_BOOT], use[PC_SHAFT], 1);
                    setMat(k.piece[P_CVIN], use[PC_SHAFT], 1);
                    if (usable(k.piece[P_BOOTW])) {  // the balls are all metal; the boots' clamps too, their rubber stays black
                        setMat(k.piece[P_BOOT], use[PC_SHAFT]); setMat(k.piece[P_CVIN], use[PC_SHAFT]);
                        for (int b : {P_BOOTW, P_BOOTC, P_BOOTI}) setMat(k.piece[b], use[PC_SHAFT], 1);
                    }
                    if (suspMesh) {  // SM_Coilover's slot 0 is "Spring", slot 1 "Damper"
                        setMat(k.piece[P_SHOCK], use[PC_SUSP], 0);
                        setMat(k.piece[P_SHOCK], paint[PC_DAMPER] ? use[PC_DAMPER] : mats[M_YELLOW], 1);
                        setMat(k.piece[P_CBOT], paint[PC_DAMPER] ? use[PC_DAMPER] : mats[M_YELLOW]);
                        setMat(k.piece[P_DBODY], paint[PC_DAMPER] ? use[PC_DAMPER] : mats[M_YELLOW]);
                        setMat(k.piece[P_DROD], paint[PC_DAMPER] ? use[PC_DAMPER] : mats[M_YELLOW]);
                        setMat(k.piece[P_CTOP], paint[PC_DAMPER] ? use[PC_DAMPER] : mats[M_YELLOW]);
                    } else if (!k.prop) setMat(k.piece[P_SHOCK], paint[PC_DAMPER] ? use[PC_DAMPER] : mats[M_BODY]);  // the prop's one section keeps its own look
                }
                if (kDebug) {
                    std::string names;
                    if (oBodyColors >= 0) {
                        uintptr_t data = get<uintptr_t>(c.veh.ptr + oBodyColors);
                        int n = get<int>(c.veh.ptr + oBodyColors + 8);
                        char b[96];
                        for (int e = 0; data && e < n && e < 40; e++)
                            if (api->fname(data + (uintptr_t)e * colSize + oColSlot, b, sizeof b)) { names += ' '; names += b; }
                    }
                    MT_LOG("%s: paint caliper %08x disc %08x suspension %08x dampers %08x | body colours:%s", objName(classOf(c.veh.ptr)).c_str(),
                           paint[0], paint[1], paint[2], paint[3], names.c_str());  // spacer/lugs: see "colours now"
                }
            }
        }
        gStep = "tyre materials";
        for (auto& k : c.corners) syncTyreMats(k, now);
        gStep = "dirt";
        if (kits && kDirt && brakeMesh && dirtReady())
            for (auto& k : c.corners) {
                if (!usable(k.wheel) || (k.dirtAt && (int)(now - k.dirtAt) < 3000)) continue;
                bool first = !k.dirtAt;
                k.dirtAt = now | 1;
                uintptr_t src = dirtSource(k.wheel.ptr);
                int n = 0;
                for (int i = 0; i < NPAINT && i < 8; i++) n += copyDirt(src, k.mid[i]);
                static int told;
                if (first && told < 6) { told++; MT_LOG("%s %s: dirt %s (%d parameters)", objName(classOf(c.veh.ptr)).c_str(), objName(k.wheel.ptr).c_str(), src ? "from its wheel" : "-- the wheel has none", n); }
            }
        for (auto& k : c.corners) {
            k.posed = false;
            if (!usable(k.wheel)) continue;
            V hub = readV(k.wheel.ptr + oRelLoc), sc = readV(k.wheel.ptr + oRelScale);
            Geo g = geoOf(c.id, k.axle);
            // The game's own steer. Since the plugin stopped writing the alignment on the wheel (846a594), taking the
            // camber and toe off it here worked on the spin-dependent rotator and made the knuckle and the rods wobble
            // with the wheel's turning (12-16, "the knuckle is rotating constantly"). pose() puts the alignment back on.
            double steer = steerOf(k.wheel.ptr);  // the game's own steer: the alignment is not on its wheel any more
            if (len(sub(sc, k.lastScale)) > 1e-4) { k.lastScale = sc; measure(k, sc); k.lastLoc.x = 1e9; }  // wheel size tuned
            double rr[3]; rd(k.wheel.ptr + oRelRot, rr, sizeof rr);  // Pitch, Yaw, Roll: the wheel's spin is its pitch
            k.spin = kSpin ? -rr[0] * PI / 180 : 0;
            // The camber and the toe (2026-11-17). The game has neither, so they are added to the
            // wheel's own rotation: the roll is the lean (a negative camber puts the top in) and the
            // yaw is the steering, which the toe rides on (a positive toe points the front in). The
            // game writes the rotation itself every frame, so this is the game's value plus the
            // tuning -- but if it did not write it, ours is still there and adding again would double
            // it, so the last written yaw and roll are remembered.
            // The alignment is not written here: the game writes the wheel's rotation after this (its
            // physics is a component tick, which runs after the actor tick this work runs in), so it
            // would be taken away again and the wheel would rock. onCamera writes it once the camera
            // is updated, which is after the physics.
            // The caster is the game's own (CasterDegree on the wheel): 0 leaves it as it is, and
            // it is written only when it changes -- the game sets it too, and writing it every frame
            // fought the game over it (2026-11-17: "swapping the caster constantly is making the
            // wheel respawn constantly").
            if (len(sub(hub, k.lastLoc)) < 0.05 && fabs(steer - k.lastSteer) < 0.002 && fabs(k.spin - k.lastSpin) < 0.004) continue;
            k.lastLoc = hub; k.lastSteer = steer; k.lastSpin = k.spin;
            gStep = "pose"; { Geo gp = geoOf(c.id, k.axle); if (c.tyresWanted) hub.z -= tyreSink(c.id, k); pose(k, hub, steer, c.kitMm, gp); placeTyre(k, hub, gp); } k.posed = true;
        }
    }
}

// ---- the guard (no C++ objects in here, so it can hold __try) ----
static const int MAX_FAULTS = 5;
static void* faultAt; static uintptr_t faultRead; static unsigned faultCode;
static volatile LONG faults, disabled, queued;
static DWORD pauseUntil;
static int faultFilter(unsigned code, EXCEPTION_POINTERS* ep) {
    if (ep && ep->ExceptionRecord) {
        faultAt = ep->ExceptionRecord->ExceptionAddress; faultCode = code;
        faultRead = ep->ExceptionRecord->NumberParameters > 1 ? (uintptr_t)ep->ExceptionRecord->ExceptionInformation[1] : 0;
    }
    return ownFaultOnly(code, ep);
}
static void logFault(LONG n) {
    HMODULE mod = nullptr; char name[MAX_PATH] = "?";
    if (GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT, (LPCSTR)faultAt, &mod) && mod)
        GetModuleFileNameA(mod, name, MAX_PATH);
    const char* base = strrchr(name, '\\') ? strrchr(name, '\\') + 1 : name;
    MT_LOG("FAULT %ld of %d in step '%s': %08x at %s+0x%llx, address 0x%llx -- retrying in 500 ms", n, MAX_FAULTS, gStep, faultCode, base,
           (unsigned long long)((uintptr_t)faultAt - (uintptr_t)mod), (unsigned long long)faultRead);
}
static void forget() { for (auto& c : cars) strip(c); cars.clear(); }
static void guardedTick(void* p) {
    InterlockedExchange(&queued, 0);
    if (disabled || (int)(GetTickCount() - pauseUntil) < 0) return;
    LARGE_INTEGER a, b;
    QueryPerformanceCounter(&a);
    __try {
        tick(p);
    } __except (faultFilter(GetExceptionCode(), GetExceptionInformation())) {
        LONG n = InterlockedIncrement(&faults);
        pauseUntil = GetTickCount() + 500;
        logFault(n);
        if (n >= MAX_FAULTS) { InterlockedExchange(&disabled, 1); MT_LOG("too many faults: Suspension Tuning stops for this session"); }
        __try { forget(); } __except (EXCEPTION_EXECUTE_HANDLER) { InterlockedExchange(&disabled, 1); }
        return;
    }
    QueryPerformanceCounter(&b);
    tickTicks += b.QuadPart - a.QuadPart; tickCount++;
}

// The tick is queued from a thread of its own: the scan below takes about a second, and queuing from the
// scanning thread froze every piece for that second, then snapped it to the wheel (the "two syncs a second").
// Probe (2026-11-09): every change to the nearest car's BodyColors, as it happens, to see what the Paint screen does.
static DWORD WINAPI paintWatch(LPVOID) {
    std::string last;
    for (;;) {
        if (api->stopping()) return 0;   // the game is closing: this thread ends with it
        Sleep(16);
        uintptr_t v = gWatch.load();
        if (!v || oBodyColors < 0) continue;
        uintptr_t a[2] = {};
        if (!api->read(v + oBodyColors, a, sizeof a)) continue;
        int n = (int)(a[1] & 0xffffffff);
        if (!a[0] || n <= 0 || n > 24) continue;
        unsigned char buf[24 * 32];
        if (colSize > 32 || !api->read(a[0], buf, (size_t)n * colSize)) continue;
        std::string cur;
        char b[96], h[16];
        for (int e = 0; e < n; e++) {
            if (api->fname(a[0] + (uintptr_t)e * colSize + oColSlot, b, sizeof b)) cur += b;
            snprintf(h, sizeof h, "=%08x ", *(uint32_t*)(buf + e * colSize + oColColor)); cur += h;
        }
        if (cur != last) { MT_LOG("colours now: %s", cur.c_str()); last = cur; }
    }
}
static DWORD WINAPI pump(LPVOID) {
    timeBeginPeriod(1);  // a 1 ms Sleep: the tick runs within ~1 ms of the game moving a wheel
    while (!disabled) {
        if (api->game_thread_ready() && !InterlockedCompareExchange(&queued, 1, 0)) api->run_on_game_thread(guardedTick, nullptr);
        Sleep(1);
    }
    return 0;
}

// Probe (2026-11-09): what the Paint screen sends on Confirm -- are the QX_* colours in it?
static int pSendCust = -1, oCustColors = -1;
static int onSendCustom(uintptr_t obj, uintptr_t, void* parms, void*) {
    if (pSendCust < 0 || oCustColors < 0 || !parms) return 0;
    uintptr_t arr = (uintptr_t)parms + pSendCust + oCustColors;
    uintptr_t data = get<uintptr_t>(arr);
    int n = get<int>(arr + 8);
    std::string names;
    char b[96];
    for (int e = 0; data && e < n && e < 40; e++) {
        uintptr_t c = data + (uintptr_t)e * colSize;
        if (api->fname(c + oColSlot, b, sizeof b)) { names += ' '; names += b; char h[16]; snprintf(h, sizeof h, "=%08x", get<uint32_t>(c + oColColor)); names += h; }
    }
    MT_LOG("paint sent (%s): %d colours:%s", objName(classOf(obj)).c_str(), n, names.c_str());
    return 0;
}
static void migrateIni() {
    // renamed from Suspension Visuals (2026-11-09): its ini moves over once, section and all, so setups and paint stay
    std::wstring dir = gameDir() + L"plugins\\", from = dir + L"suspension_visuals.ini", to = dir + L"suspension_tuning.ini";
    if (GetFileAttributesW(to.c_str()) != INVALID_FILE_ATTRIBUTES || GetFileAttributesW(from.c_str()) == INVALID_FILE_ATTRIBUTES) return;
    FILE* f = _wfopen(from.c_str(), L"rb");
    if (!f) return;
    std::string text; char buf[4096]; size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) text.append(buf, n);
    fclose(f);
    if (text.size() >= 2 && (unsigned char)text[0] == 0xFF && (unsigned char)text[1] == 0xFE) {  // UTF-16: replace as wide text
        std::wstring w((const wchar_t*)(text.data() + 2), (text.size() - 2) / 2);
        for (size_t at; (at = w.find(L"[SuspensionVisuals]")) != std::wstring::npos;) w.replace(at, 19, L"[SuspensionTuning]");
        text.assign(text.data(), 2);
        text.append((const char*)w.data(), w.size() * 2);
    } else
        for (size_t at; (at = text.find("[SuspensionVisuals]")) != std::string::npos;) text.replace(at, 19, "[SuspensionTuning]");
    if (FILE* g = _wfopen(to.c_str(), L"wb")) { fwrite(text.data(), 1, text.size(), g); fclose(g); }
    MoveFileW(from.c_str(), (from + L".migrated").c_str());
    MT_LOG("settings moved over from suspension_visuals.ini");
}
static DWORD WINAPI run(LPVOID) {
    MT_LOG("Suspension Tuning loaded");
    kRange = iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"Range", 60);
    kMax = iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"MaxVehicles", 8);
    kInset = iniNum(L"suspension_tuning.ini", L"SuspensionTuning", L"BrakeInset", 0.25);
    kFlip = iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"FlipShock", 0) != 0;
    kPaintSlots = iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"PaintSlots", 1) != 0;
    // Off by default (12-16): copying the wheel's dirt parameters onto the pieces made the screen flicker purple (the
    // bisect: Dirt=1 purple, Dirt=0 clean, PaintSlots either way) -- likely a dirt render target bound where the pieces'
    // material wants a plain texture. The drawn tyres take the wheel's own materials instead (syncTyreMats).
    kDebug = iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"Debug", 0) != 0;
    kDirt = false;  // off for good: it was the purple flicker (12-16), and the 11-25 release wrote Dirt=1 into players' inis
    kSpin = iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"Spin", 1) != 0;
    kAlignment = true;  // always on, whatever an old ini says (12-18, the user: "set it to 1, as we gonna ship this")
    // On again (2026-12-16, the user: camber, visual first). The 11-17 16:53 crash it was blamed on ran
    // with the camera watch on, the re-entrancy that crashed again at 17:34 on its own (c91011d); the
    // tyres are now drawn only on a car with a camber or toe, and the game's wheels come back with strip().
    // always on: 11-17..12-16 its default was 0, and the loader writes a default into the ini -- every player of the
    // 11-25 release carries TyreVisual=0 and saw the knuckle lean but never the tyre (12-18, Tommy's log)
    kTireVisual = true;
    if (kTireVisual && !mathCheck()) { kTireVisual = false; MT_LOG("tyre maths self-check failed: the alignment is not drawn"); }
    kSettleMs = 1000 * iniInt(L"suspension_tuning.ini", L"SuspensionTuning", L"SettleSeconds", 10);
    MT_LOG("paint entries %s (after %d s), dirt %s, spin %s", kPaintSlots ? "on" : "OFF", kSettleMs / 1000, kDirt ? "on" : "OFF", kSpin ? "on" : "OFF");
    MT_LOG("alignment: camber, toe and caster are per axle in the Tuning page (camber %.1f, toe %.1f, caster %.1f by default)",
           FIT[F_CAMBER].zero, FIT[F_TOE].zero, FIT[F_CASTER].zero);
    if (!api->wait_engine(INFINITE)) { MT_LOG("FAILED: no engine"); return 0; }
    cVeh = api->find_object("Class", "MTVehicle", "/Script/MotorTown");
    cWheel = api->find_object("Class", "MHWheelComponent", "/Script/MotorTown");
    cMesh = api->find_object("Class", "StaticMeshComponent", "/Script/Engine");
    uintptr_t cClass = api->find_object("Class", "Class", "/Script/CoreUObject");
    uintptr_t cScene = api->find_object("Class", "SceneComponent", "/Script/Engine"), cActor = api->find_object("Class", "Actor", "/Script/Engine");
    fAdd = api->find_object("Function", "AddComponentByClass", "Actor");
    fFinish = api->find_object("Function", "FinishAddComponent", "Actor");
    fLoc = api->find_object("Function", "K2_GetActorLocation", "Actor");
    fSetMesh = api->find_object("Function", "SetStaticMesh", "StaticMeshComponent");
    fMobility = api->find_object("Function", "SetMobility", "SceneComponent");
    fXf = api->find_object("Function", "K2_SetRelativeTransform", "SceneComponent");
    fAttach = api->find_object("Function", "K2_AttachToComponent", "SceneComponent");
    fCompLoc = api->find_object("Function", "K2_GetComponentLocation", "SceneComponent");
    fCollision = api->find_object("Function", "SetCollisionEnabled", "PrimitiveComponent");
    fSetVisComp = api->find_object("Function", "SetVisibility", "SceneComponent");
    fShadow = api->find_object("Function", "SetCastShadow", "PrimitiveComponent");
    fSetMaterial = api->find_object("Function", "SetMaterial", "PrimitiveComponent");
    fDestroy = api->find_object("Function", "K2_DestroyComponent", "ActorComponent");
    fRendered = api->find_object("Function", "WasRecentlyRendered", "PrimitiveComponent");
    fMeshBounds = api->find_object("Function", "GetBounds", "StaticMesh");
    fCamMgr = api->find_object("Function", "GetPlayerCameraManager", "GameplayStatics");
    fCamLoc = api->find_object("Function", "GetCameraLocation", "PlayerCameraManager");
    gameplayCDO = api->find_object("GameplayStatics", "Default__GameplayStatics", "/Script/Engine");
    fMakeMid = api->find_object("Function", "CreateDynamicMaterialInstance", "KismetMaterialLibrary");
    matCDO = api->find_object("KismetMaterialLibrary", "Default__KismetMaterialLibrary", "/Script/Engine");
    fMidColor = api->find_object("Function", "SetVectorParameterValue", "MaterialInstanceDynamic");
    fToName = api->find_object("Function", "Conv_StringToName", "KismetStringLibrary");
    stringCDO = api->find_object("KismetStringLibrary", "Default__KismetStringLibrary", "/Script/Engine");
    systemCDO = api->find_object("KismetSystemLibrary", "Default__KismetSystemLibrary", "/Script/Engine");
    fPath = api->find_object("Function", "MakeSoftObjectPath", "KismetSystemLibrary");
    fRef = api->find_object("Function", "Conv_SoftObjPathToSoftObjRef", "KismetSystemLibrary");
    fLoad = api->find_object("Function", "LoadAsset_Blocking", "KismetSystemLibrary");
    uintptr_t need[] = {cClass, cVeh, cWheel, cMesh, cScene, cActor, fAdd, fFinish, fLoc, fSetMesh, fMobility, fXf, fAttach, fCompLoc, fCollision, fShadow, fSetMaterial,
                        fDestroy, fRendered, fMeshBounds, fCamMgr, fCamLoc, gameplayCDO, fMakeMid, matCDO, fMidColor, fToName, stringCDO, systemCDO, fPath, fRef, fLoad};
    for (uintptr_t p : need)
        if (!p) { MT_LOG("FAILED: engine functions not found -- nothing drawn"); return 0; }
    oWheels = off(cVeh, "Wheels"); oRoot = off(cActor, "RootComponent"); oStaticMesh = off(cMesh, "StaticMesh");
    oRelLoc = off(cScene, "RelativeLocation"); oRelRot = off(cScene, "RelativeRotation"); oRelScale = off(cScene, "RelativeScale3D");
    if (cWheel) { oCaster = off(cWheel, "CasterDegree"); oSteer = off(cWheel, "bSteer"); }
    if (cVeh) oParallel = off(cVeh, "ParallelSteering");
    MT_LOG("ackermann: %s", oParallel >= 0 ? "on (MTVehicle.ParallelSteering)" : "OFF: ParallelSteering not found");
    {   // tyre pressure: the wheel's tyre asset, its params struct and the fields the curves touch
        cTireAsset = api->find_object("Class", "MTTirePhysicsDataAsset", "/Script/MotorTown");
        fSpawnObj = api->find_object("Function", "SpawnObject", "GameplayStatics");
        uintptr_t sTire = api->find_object("ScriptStruct", "MTTirePhysicsParams", "/Script/MotorTown");
        bool ok = cWheel && cTireAsset && fSpawnObj && sTire && off(fSpawnObj, "ObjectClass") >= 0 && off(fSpawnObj, "Outer") >= 0 && off(fSpawnObj, "ReturnValue") >= 0;
        if (ok) { oTireData = off(cWheel, "TirePhysicsData"); oTireParams = off(cTireAsset, "TirePhysicsParams"); tireParamsSize = get<int>(sTire + L().struct_child_props + 8); }
        for (int i = 0; ok && i < NTP; i++) { tpOff[i] = off(sTire, TPN[i]); ok = tpOff[i] >= 0 && tpOff[i] + 4 <= tireParamsSize; }
        ok = ok && oTireData >= 0 && oTireParams >= 0 && tireParamsSize > 0 && tireParamsSize <= 0x100;
        if (!ok) oTireData = -1;
        if (ok) oSpringLen = off(cWheel, "SpringLength");
        if (ok) oBrush = off(cWheel, "BrushTirePhysics");
        oBrakeRatio = off(cWheel, "BrakeRatio");
        {  // the saved words hold every setting: an 8th word is needed past 168 bits
            int bits = 0; for (int i = 1; i < NFIT; i++) bits += bitsOf(FIT[i].top);
            int in[NFIT], out[NFIT]; uint32_t w[FIT_WORDS]; bool same = bits <= 24 * FIT_WORDS;
            for (int i = 0; i < NFIT; i++) in[i] = FIT[i].top;
            packAxle(in, w); unpackAxle(w, out);
            for (int i = 1; i < NFIT; i++) same = same && in[i] == out[i];
            MT_LOG("brake force: field at %d | settings: %d bits, %s", oBrakeRatio, bits, same ? "saved and read back whole" : "SELF-CHECK FAILED");
        }
        MT_LOG("tyre pressure: %s (asset size %d, params at 0x%x + %d, the wheel's own at 0x%x)", ok ? "on (own copy of MTTirePhysicsDataAsset per tuned wheel)" : "OFF: tyre fields not found",
               cTireAsset ? get<int>(cTireAsset + L().struct_child_props + 8) : -1, oTireParams, tireParamsSize, oBrush);
        int bits = 0; for (int i = 1; i < NFIT; i++) bits += bitsOf(FIT[i].top);
        if (bits > 24 * FIT_WORDS) MT_LOG("BUG: the rows need %d bits, the car carries %d -- the last ones are lost", bits, 24 * FIT_WORDS);
    }
    oParent = off(cScene, "AttachParent");
    if (uintptr_t sPart = api->find_object("ScriptStruct", "MTVehiclePart", "/Script/MotorTown")) {
        oParts = off(cVeh, "Net_Parts"); oPartKey = off(sPart, "Key"); oPartSlot = off(sPart, "Slot");
        partSize = get<int>(sPart + L().struct_child_props + 8);
        if (oPartKey < 0 || oPartSlot < 0 || partSize <= 0) oParts = -1;
    }
    if (oParts < 0) MT_LOG("fitted parts not readable -- every brake is the stock one");
    uintptr_t sCust = api->find_object("ScriptStruct", "MTVehicleCustomization", "/Script/MotorTown"),
              sCol = api->find_object("ScriptStruct", "MTVehicleCustomizationColor", "/Script/MotorTown");
    if (sCust && sCol && off(cVeh, "Customization") >= 0 && off(sCust, "BodyColors") >= 0) {
        oBodyColors = off(cVeh, "Customization") + off(sCust, "BodyColors");
        oColSlot = off(sCol, "MaterialSlotName"); oColColor = off(sCol, "Color");
        colSize = get<int>(sCol + L().struct_child_props + 8);
        if (oColSlot < 0 || oColColor < 0 || colSize <= 0) oBodyColors = -1;
    }
    if (oBodyColors < 0) MT_LOG("paint not readable -- brakes and suspension keep their default colours");
    fRightPad = api->find_object("Function", "RightPad", "KismetStringLibrary");
    fToText = api->find_object("Function", "Conv_StringToText", "KismetTextLibrary");
    textCDO = api->find_object("KismetTextLibrary", "Default__KismetTextLibrary", "/Script/Engine");
    uintptr_t sSlot = api->find_object("ScriptStruct", "MTVehicleColorSlot", "/Script/MotorTown"),
              sT2 = api->find_object("ScriptStruct", "MTTextByTexts", "/Script/MotorTown");
    if (oBodyColors >= 0 && fRightPad && fToText && textCDO && sSlot && sT2) {
        oColorSlots = off(cVeh, "ColorSlots");
        int valSize = get<int>(sSlot + L().struct_child_props + 8);
        pairSize = (8 + valSize + 7) & ~7;
        oSlotText = off(sSlot, "DisplayName"); oSlotText2 = off(sSlot, "DisplayName2"); oSlotColor = off(sSlot, "DefaultColor");
        oSlotMetal = off(sSlot, "DefaultMetallic"); oSlotRough = off(sSlot, "DefaultRoughness");
        oT2Pattern = off(sT2, "Pattern"); oT2Override = off(sT2, "FullStringOverride");
        pPadIn = off(fRightPad, "SourceString"); pPadCount = off(fRightPad, "ChCount"); pPadRet = off(fRightPad, "ReturnValue");
        pTextIn = off(fToText, "InString"); pTextRet = off(fToText, "ReturnValue");
        for (int o : {oColorSlots, valSize, oSlotText, oSlotText2, oSlotColor, oSlotMetal, oSlotRough, oT2Pattern, oT2Override, pPadIn, pPadCount, pPadRet, pTextIn, pTextRet})
            if (o < 0) oColorSlots = -1;
        if (valSize != 112) oColorSlots = -1;  // the layout this was written against (0.7.20); anything else, stay out
    }
    MT_LOG(oColorSlots >= 0 ? "paint slots: Brake Caliper, Brake Disc, Suspension and Dampers go on the Paint screen"
                            : "paint slots: layout not found -- no Paint entries");
    oDiffComp = off(cWheel, "DifferentialComponent"); oShaftComp = off(cWheel, "DriveShaftComponent");
    pXf = off(fXf, "NewTransform"); pXfTeleport = off(fXf, "bTeleport");
    for (int o : {oWheels, oRoot, oStaticMesh, oRelLoc, oRelRot, oRelScale, oParent, pXf, pXfTeleport})
        if (o < 0) { MT_LOG("FAILED: layout not found -- nothing drawn"); return 0; }
    MT_LOG("ready: Range %d m, MaxVehicles %d, BrakeInset %.2f", kRange, kMax, kInset);
    camberPatch();

    if (uintptr_t fSend = api->find_object("Function", "ServerSetVehicleCustomization", "MotorTownPlayerController")) {
        uintptr_t sCust = api->find_object("ScriptStruct", "MTVehicleCustomization", "/Script/MotorTown");
        pSendCust = off(fSend, "Customization"); oCustColors = sCust ? off(sCust, "BodyColors") : -1;
        static const char* kSend[] = {"ServerSetVehicleCustomization"};
        if (kDebug) {
            MT_LOG("paint probe %s", api->watch_functions(kSend, 1, onSendCustom, nullptr) ? "on" : "OFF");
            CloseHandle(CreateThread(nullptr, 0, paintWatch, nullptr, 0, nullptr));
        }
    }
    oId = off(cVeh, "Net_VehicleId");
    fSendFit = api->find_object("Function", "ServerSetVehicleCustomization", "MotorTownPlayerController");
    fGetPCFit = api->find_object("Function", "GetPlayerController", "GameplayStatics");
    if (fSendFit) { pSendVeh = off(fSendFit, "Vehicle"); pSendCus = off(fSendFit, "Customization"); }
    oCustom = off(cVeh, "Customization");
    if (uintptr_t sC = api->find_object("ScriptStruct", "MTVehicleCustomization", "/Script/MotorTown")) custSize = get<int>(sC + L().struct_child_props + 8);
    if (!fSendFit || !fGetPCFit || pSendVeh < 0 || pSendCus < 0 || oCustom < 0 || custSize <= 0) MT_LOG("customisation send not found -- Brakes & Suspension settings stay until the game closes");
    cScreen = api->find_object("Class", "GarageTuningWidget", "/Script/MotorTown");
    uintptr_t cChild = api->find_object("Class", "GarageChildWidget", "/Script/MotorTown");
    uintptr_t cRowBase = api->find_object("Class", "SettingWidget", "/Script/MotorTown");
    uintptr_t cSpinRow = api->find_object("Class", "SpinBoxString", "/Script/MotorTown");
    cButtonBase = api->find_object("Class", "MTButtonWidget", "/Script/MotorTown");
    cTextBlock = api->find_object("Class", "TextBlock", "/Script/UMG");
    widgetCDO = api->find_object("WidgetBlueprintLibrary", "Default__WidgetBlueprintLibrary", "/Script/UMG");
    fCreate = api->find_object("Function", "Create", "WidgetBlueprintLibrary");
    fAddChild = api->find_object("Function", "AddChild", "PanelWidget");
    fChildIndex = api->find_object("Function", "GetChildIndex", "PanelWidget");
    fChildAt = api->find_object("Function", "GetChildAt", "PanelWidget");
    fChildCount = api->find_object("Function", "GetChildrenCount", "PanelWidget");
    fSetText = api->find_object("Function", "SetText", "TextBlock");
    fSetRich = api->find_object("Function", "SetText", "RichTextBlock");
    fPressed = api->find_object("Function", "IsPressed", "Button");
    fRemove = api->find_object("Function", "RemoveFromParent", "Widget");
    fSetVis = api->find_object("Function", "SetVisibility", "Widget");
    fIsVisible = api->find_object("Function", "IsVisible", "Widget");
    fPadding = api->find_object("Function", "SetPadding", "VerticalBoxSlot");
    canTune = oId >= 0 && cScreen && cChild && cRowBase && cSpinRow && cButtonBase && cTextBlock && widgetCDO && fCreate && fAddChild && fChildIndex &&
              fChildAt && fChildCount && fSetText && fSetRich && fPressed && fRemove && fSetVis && fIsVisible && fPadding && fToText && textCDO;
    if (canTune) {
        oScreenVeh = off(cChild, "Vehicle"); oBox = off(cScreen, "TuningVerticalBox");
        oRowName = off(cRowBase, "NameTextBlock"); oRowSpin = off(cRowBase, "SpinBoxString");
        oSpinText = off(cSpinRow, "TextBlock");
        oBtnName = off(cButtonBase, "NameTextBlock"); oBtnRich = off(cButtonBase, "NameRichTextBlock");
        oBtnText = off(cButtonBase, "ButtonName"); oBtnInner = off(cButtonBase, "MenuButton");
        for (int o : {oScreenVeh, oBox, oRowName, oRowSpin, oSpinText, oBtnName, oBtnRich, oBtnText, oBtnInner}) canTune = canTune && o >= 0;
        auto range = find_sig("48 89 5C 24 08 48 89 74 24 10 57 48 83 EC 20 0F B6 44 24 50 48 8B D9 88 81 ?? ?? ?? ?? F3 0F 11 89");
        auto value = find_sig("40 53 48 83 EC 20 80 B9 ?? ?? ?? ?? 00 48 8B D9 F3 0F 10 81 ?? ?? ?? ?? F3 0F 5D C1 F3 0F 5F 81");
        if (range.size() == 1 && value.size() == 1) {
            spinRange = (decltype(spinRange))range[0]; spinSet = (decltype(spinSet))value[0];
            oSpinValue = get<int>(range[0] + 57);  // the fourth store: value = min
        } else canTune = false;
    }
    static const char* kConstruct[] = {"Construct"};
    if (canTune) canTune = api->watch_functions(kConstruct, 1, onScreenBuilt, nullptr) != 0;
    {
        uint32_t was[6] = {0x3F800000, 0, 5, 0, 0xFFFFFFFF, 0}, ok[6] = {0x40000000, 0, 0x7F912340, 0x1FF, 0x7FC00000, 0xFFFFFFFF}, bad[6] = {0x3F800000, 0x7FC00000, 5, 0, 0xFFFFFFFF, 0};
        MT_LOG("nan watch: %s", nanScan(was, ok, 6) == -1 && nanScan(was, bad, 6) == 1 ? "on" : "SELF-CHECK FAILED");
    }
    MT_LOG("Tuning > Brakes & Suspension %s", canTune ? "ready" : "OFF -- a piece of the Tuning screen is missing");
    CloseHandle(CreateThread(nullptr, 0, pump, nullptr, 0, nullptr));
    for (DWORD scanAt = GetTickCount();;) {
        if ((int)(GetTickCount() - scanAt) >= 0) {
            scanAt = GetTickCount() + 2000;  // about two seconds: the vehicles, and the blueprint wheel positions
            std::vector<Ref> v;
            std::map<uint64_t, V> r;
            // 2026-11-10: is_a on all ~680k objects every scan cost ~1 s, half a core all session. The answer per
            // class is cached (a few thousand classes); cleared now and then in case a class is freed and its
            // address reused.
            static std::unordered_map<uintptr_t, uint8_t> kind;  // 0 other, 1 vehicle, 2 wheel
            static int scans;
            if (++scans % 30 == 0) kind.clear();
            for (int i = 0, n = api->num_objects(); i < n; i++) {
                uintptr_t o = api->object(i);
                if (!o) continue;
                uintptr_t c = classOf(o);
                auto k = kind.find(c);
                if (k == kind.end()) k = kind.emplace(c, api->is_a(c, cVeh) ? 1 : api->is_a(c, cWheel) ? 2 : 0).first;
                if (k->second == 1) { if (!isCDO(o)) v.push_back({i, o}); continue; }
                if (k->second != 2) continue;
                // the blueprint's own wheel: a CDO subobject, or an SCS template "Wheel0_GEN_VARIABLE" on the class
                uintptr_t outer = outerOf(o);
                if (!outer) continue;
                if (isCDO(outer)) {
                    r[(uint64_t)get<int>(classOf(outer) + L().obj_index) << 32 | get<uint32_t>(o + L().obj_name)] = readV(o + oRelLoc);
                } else if (api->is_a(classOf(outer), cClass)) {
                    std::string nm = objName(o);
                    size_t cut = nm.rfind("_GEN_VARIABLE");
                    // name_index walks the whole FName pool: the real cost of this scan (~0.8 s). Indices never change.
                    static std::unordered_map<std::string, int> nameIdx;
                    int base = 0;
                    if (cut != std::string::npos) {
                        std::string b = nm.substr(0, cut);
                        auto it = nameIdx.find(b);
                        base = it != nameIdx.end() ? it->second : (nameIdx[b] = api->name_index(b.c_str()));
                    }
                    if (base > 0) r[(uint64_t)get<int>(outer + L().obj_index) << 32 | (uint32_t)base] = readV(o + oRelLoc);
                }
            }
            if (scans <= 5 || scans % 300 == 0)
                MT_LOG("scan %d: %zu vehicles, %d ms", scans, v.size(), (int)(GetTickCount() + 2000 - scanAt));
            std::lock_guard<std::mutex> g(lock);
            found.swap(v); foundRest.swap(r);
        }
        if (disabled) return 0;
        Sleep(50);
    }
}

extern "C" __declspec(dllexport) int PluginInit(const MtApi* a) {
    if (!attach(a)) return 1;
    loadBoatWords();
    migrateIni();  // before anything opens the new ini: iniDisabled would create it and the move would skip
    if (iniDisabled(L"suspension_tuning.ini")) return 0;
    CloseHandle(CreateThread(nullptr, 0, run, nullptr, 0, nullptr));
    return 0;
}
