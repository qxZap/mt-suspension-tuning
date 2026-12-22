// Our own UI panels: cooked widgets (/Game/QXPanel, built by D:\MT\UiCook) that a plugin opens and fills in. Any plugin can
// include this: Panel is the frame, cards, tabs, sliders, choices, colours. Everything is polled, like the menu buttons:
// tick() from the game thread while it is open. Without the pak load() is false, and the plugin keeps its own menu rows.
#pragma once
#include <cmath>
#include <string>
#include <vector>
#include "../include/mt_plugin.hpp"
#include "qx_parts.hpp"

namespace qx {
using namespace mt;
inline uintptr_t cPanel, cAxle, cRow, uiCDO, txtCDO;
inline uintptr_t fnCreate, fnAdd, fnViewport, fnRemove, fnVis, fnText, fnToText, fnPressed, fnSetBar, fnAngle, fnShift, fnPad, fnScroll, fnGetScroll,
    layoutCDO, fnClear, fnTint, fnMouse, fnView, fnScale, fnPlace, fnSize,
    cCard, cChoice, cSwatches, cPlate, fnWidth, fnImage, fnInk, fnBox, fnGrow, fnTyped, fnType, fnFromText, fnFocusIn, fnPadV, fnParent;
inline int oBar = -1, oSlot = -1, oVis = -1, txtIn = -1, txtRet = -1;
enum Vis : uint8_t { SHOWN = 0, COLLAPSED = 1 };

inline bool load(uintptr_t (*loadAsset)(const wchar_t*)) {  // once: a missing pak is not looked for again
    static int ok = -1;
    if (ok >= 0) return ok == 1;
    ok = 0;
    auto fn = [](const char* f, const char* c) { return api->find_object("Function", f, c); };
    uiCDO = api->find_object("WidgetBlueprintLibrary", "Default__WidgetBlueprintLibrary", "/Script/UMG");
    txtCDO = api->find_object("KismetTextLibrary", "Default__KismetTextLibrary", "/Script/Engine");
    fnCreate = fn("Create", "WidgetBlueprintLibrary"); fnToText = fn("Conv_StringToText", "KismetTextLibrary");
    fnAdd = fn("AddChild", "PanelWidget"); fnViewport = fn("AddToViewport", "UserWidget"); fnRemove = fn("RemoveFromParent", "Widget");
    fnVis = fn("SetVisibility", "Widget"); fnText = fn("SetText", "TextBlock"); fnPressed = fn("IsPressed", "Button");
    fnSetBar = fn("SetValue", "Slider"); fnAngle = fn("SetRenderTransformAngle", "Widget"); fnShift = fn("SetRenderTranslation", "Widget");
    fnPad = fn("SetPadding", "HorizontalBoxSlot"); fnScroll = fn("SetScrollOffset", "ScrollBox"); fnGetScroll = fn("GetScrollOffset", "ScrollBox");
    layoutCDO = api->find_object("WidgetLayoutLibrary", "Default__WidgetLayoutLibrary", "/Script/UMG");
    fnClear = fn("ClearChildren", "PanelWidget"); fnTint = fn("SetBackgroundColor", "Button"); fnSize = fn("GetDesiredSize", "Widget");
    fnMouse = fn("GetMousePositionOnViewport", "WidgetLayoutLibrary"); fnView = fn("GetViewportSize", "WidgetLayoutLibrary");
    fnScale = fn("GetViewportScale", "WidgetLayoutLibrary"); fnPlace = fn("SetPosition", "CanvasPanelSlot");
    fnWidth = fn("SetWidthOverride", "SizeBox"); fnImage = fn("SetColorAndOpacity", "Image"); fnInk = fn("SetColorAndOpacity", "TextBlock");
    fnBox = fn("SetSize", "CanvasPanelSlot"); fnGrow = fn("SetRenderScale", "Widget"); fnTyped = fn("GetText", "EditableTextBox"); fnType = fn("SetText", "EditableTextBox");
    fnFromText = fn("Conv_TextToString", "KismetTextLibrary"); fnFocusIn = fn("HasFocusedDescendants", "Widget"); fnPadV = fn("SetPadding", "VerticalBoxSlot");
    fnParent = fn("GetParent", "Widget");
    if (uintptr_t c = api->find_object("Class", "Widget", "/Script/UMG")) oVis = off(c, "Visibility");
    if (uintptr_t c = api->find_object("Class", "Slider", "/Script/UMG")) { oBar = off(c, "Value"); oSlot = off(c, "Slot"); }
    if (fnToText) { txtIn = off(fnToText, "InString"); txtRet = off(fnToText, "ReturnValue"); }
    for (uintptr_t p : {uiCDO, txtCDO, fnCreate, fnToText, fnAdd, fnViewport, fnRemove, fnVis, fnText, fnPressed, fnSetBar, fnAngle, fnShift, fnPad, fnScroll, fnGetScroll,
                        layoutCDO, fnClear, fnTint, fnMouse, fnView, fnScale, fnPlace, fnSize,
                        fnWidth, fnImage, fnInk, fnBox, fnGrow, fnTyped, fnType, fnFromText, fnFocusIn, fnPadV, fnParent})
        if (!p) { MT_LOG("panel: a UMG function is missing -- the menu rows are used"); return false; }
    if (oBar < 0 || oSlot < 0 || oVis < 0 || txtIn < 0 || txtRet < 0) return false;
    ok = 1;
    for (auto& [c, n] : {std::pair<uintptr_t*, const wchar_t*>{&cPanel, L"Panel"}, {&cAxle, L"Axle"}, {&cRow, L"Row"}, {&cCard, L"Card"}, {&cChoice, L"Choice"}, {&cSwatches, L"Swatches"}, {&cPlate, L"Plate"}}) {
        std::wstring w = std::wstring(L"W_QX_") + n;
        if (ok) *c = loadAsset((L"/Game/QXPanel/" + w + L"." + w + L"_C").c_str());
        ok = ok && *c && kept(*c);  // kept: cached class pointers must survive a GC
    }
    MT_LOG("panel: %s", ok ? "widgets loaded" : "widgets not in the paks -- the menu rows are used");
    return ok == 1;
}
inline uintptr_t part(uintptr_t w, const char* n) { int o = w ? off(classOf(w), n) : -1; return o >= 0 ? get<uintptr_t>(w + o) : 0; }
inline uintptr_t make(uintptr_t ctx, uintptr_t cls) { struct { uintptr_t ctx, cls, player, ret; } c = {ctx, cls, 0, 0}; api->process_event(uiCDO, fnCreate, &c); return c.ret; }
inline uintptr_t add(uintptr_t to, uintptr_t w) { struct { uintptr_t w, slot; } a = {w, 0}; api->process_event(to, fnAdd, &a); return a.slot; }
inline void show(uintptr_t w, bool on) { uint8_t v = on ? SHOWN : COLLAPSED; if (w) api->process_event(w, fnVis, &v); }
inline void text(uintptr_t block, const wchar_t* t) {
    if (!block) return;
    unsigned char p[0x60] = {0};
    int n = (int)wcslen(t) + 1;
    struct { const wchar_t* d; int num, max; } s = {t, n, n};
    memcpy(p + txtIn, &s, sizeof s);
    api->process_event(txtCDO, fnToText, p);
    api->process_event(block, fnText, p + txtRet);
}
struct XY { double x = 0, y = 0; };
inline XY ask(uintptr_t fn, uintptr_t ctx) { struct { uintptr_t ctx; XY ret; } c = {ctx, {}}; api->process_event(layoutCDO, fn, &c); return c.ret; }
inline void turn(uintptr_t w, double deg) { float a = (float)deg; if (w) api->process_event(w, fnAngle, &a); }
struct Click {  // a button, polled
    uintptr_t b = 0; bool held = false; DWORD next = 0;
    bool down() { unsigned char p[0x10] = {0}; if (!b) return false; api->process_event(b, fnPressed, p); return p[0] != 0; }
    bool up() { bool d = down(), u = held && !d; held = d; return u; }  // true once, when it is let go
    bool step(DWORD now) {  // true when it goes down, then again and again while it is held
        bool d = down(), first = d && !held; held = d;
        if (!first && !(d && (int)(now - next) >= 0)) return false;
        next = now + (first ? 400 : 60);
        return true;
    }
};
struct Row {  // a setting with positions 0..top; id is the plugin's own
    uintptr_t value = 0, bar = 0; Click reset, minus, plus; int top = 1, id = 0; std::wstring shown;
    int pos() const { float v = get<float>(bar + oBar); return !(v > 0) ? 0 : v >= 1 ? top : (int)(v * top + 0.5f); }
    void set(int p) { float v = (float)(p < 0 ? 0 : p > top ? top : p) / top; api->process_event(bar, fnSetBar, &v); }
    void say(const wchar_t* t) { if (shown != t) { text(value, t); shown = t; } }  // each text made leaks a little: only on a change
    void buttons(DWORD now, int stock) { if (reset.up()) set(stock); if (minus.step(now)) set(pos() - 1); if (plus.step(now)) set(pos() + 1); }
};
inline const float LIT[4] = {9, 3.2f, 0.4f, 1}, UNLIT[4] = {1, 1, 1, 1};  // over the buttons' own dark grey
inline void tint(uintptr_t b, const float* c) { float t[4]; memcpy(t, c, sizeof t); if (b) api->process_event(b, fnTint, t); }
inline void rgb(unsigned hex, float (&c)[4]) { for (int i = 0; i < 3; i++) c[i] = powf(((hex >> (16 - 8 * i)) & 255) / 255.0f, 2.2f); c[3] = 1; }
struct Choice {  // one of a few buttons, or an on/off switch: one button that flips
    int id = 0, on = -1; uintptr_t flip = 0; Click b[8];  // flip: the switch's own text
    void set(int i) { if (i == on) return; if (flip) { on = i; text(flip, i ? L"On" : L"Off"); tint(b[0].b, i ? LIT : UNLIT); return; } if (on >= 0) tint(b[on].b, UNLIT); on = i; if (on >= 0 && on < 8) tint(b[on].b, LIT); }
    int hit() { int h = -1; for (int i = 0; i < 8; i++) if (b[i].up()) h = i; return h == 0 && flip ? !on : h; }  // the one pressed, or -1; a switch: what it becomes
};
struct Swatches {  // one colour; place 0 is "none"
    int id = 0, on = -1; bool none = false; uintptr_t value = 0, ring[13] = {}, cell[13] = {}; Click b[13];
    void set(int i, const wchar_t* name) { if (i == on) return; if (on >= 0) show(ring[on], false); on = i; show(ring[on], true); text(value, name); }
    int hit() { int h = -1; for (int i = 0; i < 13; i++) if (b[i].up()) h = i; return h; }
};
enum View { FRONT, TOP, SIDE, PARTS, PARTSTOP, VIEWS };
struct Card {
    uintptr_t rows = 0, w = 0, view[VIEWS] = {}, wheel[2] = {}, wheelTop[2] = {}, axis = 0; Click copy, paste; std::vector<Row> row; std::vector<Choice> choice; std::vector<Swatches> swatch;
    // Degrees; sink = how far the tyre is in the ground, in pixels. The leaned wheel stays on the road: its lowest corner,
    // not its middle (59 high and 20.6 wide from the hub, as drawn in panel_widgets.cpp).
    void pose(double camber, double toe, double caster, double sink) {
        double r = fabs(camber) * 3.14159265358979 / 180, t[2] = {0, 59 - (59 * cos(r) + 20.6 * sin(r)) + sink};
        for (int i = 0; i < 2; i++) {
            turn(wheel[i], i ? camber : -camber); turn(wheelTop[i], i ? -toe : toe);
            if (wheel[i]) api->process_event(wheel[i], fnShift, t);
        }
        turn(axis, -caster);
    }
    uintptr_t img[2][13] = {};  // the parts drawing's images, looked up once each
    void parts(const Setup& s, const Setup& stock, bool above, Lit lit) {
        if (!view[above ? PARTSTOP : PARTS]) return;
        Parts p = layParts(s, stock, above, lit);
        auto image = [&](int i, const char* n) { uintptr_t& o = img[above][i]; if (!o) o = part(w, (std::string(n) + (above ? "T" : "F")).c_str()); return o; };
        auto ink = [](uintptr_t o, const float* c) { float t[4]; memcpy(t, c, sizeof t); api->process_event(o, fnImage, t); };
        auto at = [](uintptr_t slot, double x, double y) { XY to{x, y}; api->process_event(slot, fnPlace, &to); };
        for (int i = 0; i < 6; i++) {
            const Seg& q = p.seg[i];
            uintptr_t o = image(i, q.name), slot = o ? get<uintptr_t>(o + oSlot) : 0;
            if (!slot) continue;
            show(o, q.on);
            if (!q.on) continue;
            at(slot, (q.x0 + q.x1) / 2, (q.y0 + q.y1) / 2);
            XY size{q.w, lengthOf(q)}; api->process_event(slot, fnBox, &size);
            turn(o, tiltOf(q)); ink(o, q.lit ? P_LIT : i == 5 ? P_COIL : P_BAR);
        }
        for (int i = 0; i < 7; i++) {
            const Dot& q = p.dot[i];
            uintptr_t o = image(6 + i, q.name), slot = o ? get<uintptr_t>(o + oSlot) : 0;
            if (!slot) continue;
            show(o, q.on);
            if (!q.on) continue;
            at(slot, q.x, q.y); ink(o, i == 0 ? P_GHOST : q.lit ? P_LIT : P_DOT);
        }
    }
};
inline std::wstring carName(uintptr_t v) {
    std::string c = objName(classOf(v));
    if (c.size() > 2 && c.compare(c.size() - 2, 2, "_C") == 0) c.resize(c.size() - 2);
    return std::wstring(c.begin(), c.end());
}
struct Panel {
    uintptr_t w = 0, range = 0, scroll = 0, ctx = 0, cards = 0, frame = 0, slot = 0, toggleText = 0, tabsBox = 0, confirm = 0, menu = 0; uint8_t menuVis = 0;
    Click back, left, right, drag, toggle, resetAll, yes, no, tab[6]; std::vector<Card> card; int first = 0, tabs = 0, at = 0, view = FRONT;
    XY pos, grab; bool placed = false, moved = false;  // moved: it was dragged and let go, pos is worth saving
    static constexpr float CARD = 384;  // a card and its gap; four fit
    bool open(uintptr_t context, const wchar_t* title, const wchar_t* sub, XY where) {  // where.x < 0: centred at the top
        *this = Panel{};
        ctx = context; w = make(ctx, cPanel); pos = where;
        cards = part(w, "Cards"); back.b = part(w, "Back"); left.b = part(w, "Left"); right.b = part(w, "Right");
        range = part(w, "Range"); scroll = part(w, "CardsScroll"); frame = part(w, "Frame"); drag.b = part(w, "Drag");
        toggle.b = part(w, "Toggle"); toggleText = part(w, "ToggleLabel"); slot = frame ? get<uintptr_t>(frame + oSlot) : 0;
        resetAll.b = part(w, "ResetAll"); yes.b = part(w, "Yes"); no.b = part(w, "No"); tabsBox = part(w, "Tabs"); confirm = part(w, "Confirm");
        if (!w || !cards || !back.b || !slot) { w = 0; return false; }
        text(part(w, "Title"), title); text(part(w, "Subtitle"), sub);
        return true;
    }
    void addTab(const wchar_t* label) {
        if (tabs >= 6) return;
        std::string n = "Tab" + std::to_string(tabs);
        tab[tabs].b = part(w, n.c_str()); text(part(w, (n + "Label").c_str()), label); show(tab[tabs++].b, true);
    }
    void lit(int t) { at = t; for (int i = 0; i < tabs; i++) tint(tab[i].b, i == t ? LIT : UNLIT); }
    void pick(int t) {  // lights the tab and empties the cards: the plugin adds that tab's rows
        lit(t);
        for (auto& c : card) { api->process_event(c.rows, fnClear, nullptr); c.row.clear(); }
        look(FRONT);
    }
    void clear() { api->process_event(cards, fnClear, nullptr); card.clear(); }  // no cards at all: the plugin adds the tab's own
    Card* addBox(const wchar_t* title, float width) {  // a plain card
        uintptr_t c = make(ctx, cCard);
        Card k; k.rows = part(c, "Rows");
        if (!k.rows) return nullptr;
        uintptr_t s = add(cards, c), z = part(c, "Size");
        float pad[4] = {card.empty() ? 0.f : 12.f, 0, 0, 0};
        if (s) api->process_event(s, fnPad, pad);
        if (z) api->process_event(z, fnWidth, &width);
        text(part(c, "Title"), title);
        card.push_back(k);
        return &card.back();
    }
    Choice makeChoice(uintptr_t to, int id, const wchar_t* label, const std::vector<const wchar_t*>& names, uintptr_t* first = nullptr) {
        uintptr_t c = make(ctx, cChoice), s = c ? add(to, c) : 0;
        Choice o; o.id = id;
        float pad[4] = {0, 3, 0, 9};
        if (s) api->process_event(s, fnPadV, pad);
        text(part(c, "Label"), label);
        for (int i = 0; i < 8 && i < (int)names.size(); i++) {
            std::string n = "C" + std::to_string(i);
            o.b[i].b = part(c, n.c_str()); text(part(c, (n + "Label").c_str()), names[i]); show(o.b[i].b, true);
        }
        if (first) *first = part(c, "C0Label");
        return o;
    }
    Choice makeSwitch(uintptr_t to, int id, const wchar_t* label) {
        uintptr_t name = 0;
        Choice o = makeChoice(to, id, label, {L"Off"}, &name);
        o.flip = name;
        return o;
    }
    Swatches makeSwatches(uintptr_t to, int id, const wchar_t* label, const std::vector<unsigned>& colours, bool none) {
        uintptr_t c = make(ctx, cSwatches);
        if (c) add(to, c);
        Swatches o; o.id = id; o.none = none; o.value = part(c, "Value");
        text(part(c, "Label"), label);
        for (int i = 0; i < 13; i++) {
            std::string n = std::to_string(i);
            o.b[i].b = part(c, ("S" + n).c_str()); o.ring[i] = part(c, ("M" + n).c_str()); o.cell[i] = part(c, ("O" + n).c_str());
            if (i ? i > (int)colours.size() : !none) { show(o.cell[i], false); continue; }
            if (i) { float t[4]; rgb(colours[i - 1], t); tint(o.b[i].b, t); }
        }
        return o;
    }
    // The game's own menu panel goes away while this one is open. W_GarageTuning: SizeBox > Overlay (background, ScrollBox >
    // the menu box). The size box is the whole left panel.
    void hideMenu(uintptr_t box) {
        uintptr_t p = box;
        for (int i = 0; i < 4 && p && objName(classOf(p)) != "SizeBox"; i++) { uintptr_t up = 0; api->process_event(p, fnParent, &up); p = up; }
        menu = p && objName(classOf(p)) == "SizeBox" ? p : box;
        menuVis = get<uint8_t>(menu + oVis);
        show(menu, false);
    }
    void ask(bool on) { show(tabsBox, !on); show(resetAll.b, !on); show(confirm, on); }  // the "are you sure" line, where the tabs are
    bool sure() {  // true once: Reset all was pressed and then confirmed
        if (resetAll.up()) ask(true);
        if (no.up()) ask(false);
        if (!yes.up()) return false;
        ask(false);
        return true;
    }
    void look(int v) {
        if (!card.empty() && !card[0].view[v]) v = FRONT;  // a pak from before the parts drawing
        view = v; for (auto& c : card) for (int i = 0; i < VIEWS; i++) show(c.view[i], i == v);
    }
    Card* addCard(const wchar_t* title, const wchar_t* tag) {
        uintptr_t c = make(ctx, cAxle);
        Card k; k.rows = part(c, "Rows");
        if (!k.rows) return nullptr;
        uintptr_t s = add(cards, c);
        float pad[4] = {card.empty() ? 0.f : 12.f, 0, 0, 0};
        if (s) api->process_event(s, fnPad, pad);
        text(part(c, "Title"), title); text(part(c, "Tag"), tag);
        k.view[0] = part(c, "ViewFront"); k.view[1] = part(c, "ViewTop"); k.view[2] = part(c, "ViewSide"); k.axis = part(c, "Axis");
        k.w = c; k.view[PARTS] = part(c, "ViewParts"); k.view[PARTSTOP] = part(c, "ViewPartsTop");
        k.wheel[0] = part(c, "WheelL"); k.wheel[1] = part(c, "WheelR"); k.wheelTop[0] = part(c, "WheelTL"); k.wheelTop[1] = part(c, "WheelTR");
        k.copy.b = part(c, "Copy"); k.paste.b = part(c, "Paste");
        card.push_back(k);
        return &card.back();
    }
    bool addRow(Card& c, int id, const wchar_t* label, int top, int p) {
        uintptr_t r = make(ctx, cRow);
        Row o; o.value = part(r, "Value"); o.bar = part(r, "Bar"); o.reset.b = part(r, "Reset"); o.minus.b = part(r, "Minus"); o.plus.b = part(r, "Plus");
        o.top = top < 1 ? 1 : top; o.id = id;
        if (!o.value || !o.bar) return false;
        add(c.rows, r); text(part(r, "Label"), label); o.set(p);
        c.row.push_back(o);
        return true;
    }
    void put() {
        int z = 100; api->process_event(w, fnViewport, &z);
        for (uintptr_t x : {left.b, range, right.b}) show(x, card.size() > 4);
        first = -1;
    }
    bool inView(int a) const { return a >= first && a <= first + 4; }  // only these can be clicked
    void place(XY to, XY size) {  // kept on the screen; all in the game's UI units
        XY v = qx::ask(fnView, ctx);
        struct { uintptr_t ctx; float ret; } s = {ctx, 0}; api->process_event(layoutCDO, fnScale, &s);
        if (!(s.ret > 0) || !(v.x > 0)) return;
        auto in = [](double x, double room) { return x > room ? (room > 0 ? room : 0) : x < 0 ? 0 : x; };
        double w0 = v.x / s.ret - size.x, h0 = v.y / s.ret - size.y;
        if (to.x < 0) to = {w0 / 2, 30};
        pos = {in(to.x, w0), in(to.y, h0)};
        api->process_event(slot, fnPlace, &pos);
        placed = true;
    }
    bool tick() {  // false: Back was pressed
        XY size; api->process_event(frame, fnSize, &size);
        if (!placed && size.x > 1) place(pos, size);  // its size is known a frame after it opens; off the screen until then
        bool was = drag.held; drag.held = drag.down();
        if (drag.held) {
            XY m = qx::ask(fnMouse, ctx);
            if (!was) grab = {pos.x - m.x, pos.y - m.y};
            XY to = {grab.x + m.x, grab.y + m.y};
            if (to.x < 0) to.x = 0;  // below 0 means centred
            if (to.x != pos.x || to.y != pos.y) place(to, size);
        } else if (was) moved = true;
        if (card.size() > 4 && scroll) {
            float o = 0; api->process_event(scroll, fnGetScroll, &o);
            int f = (int)(o / CARD + 0.5f), last = (int)card.size() - 4, go = f + (right.up() ? 4 : 0) - (left.up() ? 4 : 0);
            go = go < 0 ? 0 : go > last ? last : go;
            if (go != f) { float to = go * CARD; api->process_event(scroll, fnScroll, &to); f = go; }
            if (f != first) { first = f; wchar_t t[48]; swprintf_s(t, L"Axles %d-%d of %d", f + 1, f + 4, (int)card.size()); text(range, t); }
        } else first = 0;
        return !back.up();
    }
    void close(bool alive = true) {  // alive = false: the game's screen went (a level change), and every widget with it
        if (alive && w) api->process_event(w, fnRemove, nullptr);
        if (alive && menu) api->process_event(menu, fnVis, &menuVis);
        *this = Panel{};
    }
    void remember(const wchar_t* ini, const wchar_t* sec) {  // where it was dragged to
        if (!moved) return;
        moved = false;
        iniSet(ini, sec, L"PanelX", std::to_wstring((int)pos.x).c_str(), true); iniSet(ini, sec, L"PanelY", std::to_wstring((int)pos.y).c_str(), true);
    }
    static XY where(const wchar_t* ini, const wchar_t* sec) { return {(double)iniInt(ini, sec, L"PanelX", -1), (double)iniInt(ini, sec, L"PanelY", 30)}; }
};
}  // namespace qx
