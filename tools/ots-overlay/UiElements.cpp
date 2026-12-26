#include "UiElements.h"

#include <RmlUi/Core/Context.h>
#include <RmlUi/Core/ElementDocument.h>
#include <RmlUi/Core/ElementInstancer.h>
#include <RmlUi/Core/Factory.h>
#include <RmlUi/Core/Geometry.h>
#include <RmlUi/Core/Mesh.h>
#include <RmlUi/Core/RenderManager.h>

#include <algorithm>
#include <cmath>

namespace ots {
namespace {

constexpr float kPi = 3.14159265f;

Rml::ColourbPremultiplied Col(const Rgb& c, float a = 1) {
    auto b = [](float v) { return Rml::byte(std::clamp(int(std::lround(v * 255)), 0, 255)); };
    return Rml::Colourb(b(c.r), b(c.g), b(c.b), b(a)).ToPremultiplied();
}

// The context's dp ratio: the custom elements lay out and draw in dp, like the stylesheet, so the UI
// looks the same at any render resolution.
float DpRatio(const Rml::Element* e) {
    const Rml::Context* ctx = e->GetContext();
    return ctx ? ctx->GetDensityIndependentPixelRatio() : 1.0f;
}

// Collects flat-colored triangles in element-local dp; vertices are scaled to pixels by `k`.
class MeshBuilder {
public:
    explicit MeshBuilder(float k) : k_(k) {}
    void Quad(Rml::Vector2f a, Rml::Vector2f b, Rml::Vector2f c, Rml::Vector2f d, Rml::ColourbPremultiplied col) {
        const int base = int(mesh_.vertices.size());
        for (auto p : {a, b, c, d}) Vertex(p, col);
        for (int i : {0, 1, 2, 0, 2, 3}) mesh_.indices.push_back(base + i);
    }
    void Rect(float x, float y, float w, float h, Rml::ColourbPremultiplied col) { Quad({x, y}, {x + w, y}, {x + w, y + h}, {x, y + h}, col); }
    void Line(Rml::Vector2f a, Rml::Vector2f b, float width, Rml::ColourbPremultiplied col) {
        Rml::Vector2f d = b - a;
        const float len = std::sqrt(d.x * d.x + d.y * d.y);
        if (len < 1e-3f) return;
        const Rml::Vector2f n = Rml::Vector2f(-d.y, d.x) * (0.5f * width / len);
        const Rml::Vector2f e = d * (0.35f * width / len); // small overlap so joints do not crack
        Quad(a - e + n, b + e + n, b + e - n, a - e - n, col);
    }
    // Dashed when dash > 0 (dash and gap of that length, continuing across segments).
    void Polyline(const std::vector<Rml::Vector2f>& pts, float width, Rml::ColourbPremultiplied col, float dash = 0) {
        float phase = 0;
        for (size_t i = 1; i < pts.size(); ++i) {
            const Rml::Vector2f a = pts[i - 1], b = pts[i];
            if (dash <= 0) {
                Line(a, b, width, col);
                continue;
            }
            const Rml::Vector2f d = b - a;
            const float len = std::sqrt(d.x * d.x + d.y * d.y);
            float s = 0;
            while (s < len) {
                const float cycle = std::fmod(phase, 2 * dash);
                const float step = std::min(len - s, (cycle < dash ? dash : 2 * dash) - cycle);
                if (cycle < dash && len > 0) Line(a + d * (s / len), a + d * ((s + step) / len), width, col);
                s += step;
                phase += step;
            }
        }
    }
    void Circle(Rml::Vector2f c, float r, Rml::ColourbPremultiplied col) {
        const int n = 24, base = int(mesh_.vertices.size());
        Vertex(c, col);
        for (int i = 0; i < n; ++i) {
            const float a = 2 * kPi * i / n;
            Vertex(c + Rml::Vector2f(std::cos(a), std::sin(a)) * r, col);
        }
        for (int i = 0; i < n; ++i) mesh_.indices.insert(mesh_.indices.end(), {base, base + 1 + i, base + 1 + (i + 1) % n});
    }
    void Ring(Rml::Vector2f c, float r, float width, Rml::ColourbPremultiplied col) {
        const int n = 32;
        for (int i = 0; i < n; ++i) {
            const float a0 = 2 * kPi * i / n, a1 = 2 * kPi * (i + 1) / n;
            const Rml::Vector2f u0(std::cos(a0), std::sin(a0)), u1(std::cos(a1), std::sin(a1));
            Quad(c + u0 * (r - width / 2), c + u0 * (r + width / 2), c + u1 * (r + width / 2), c + u1 * (r - width / 2), col);
        }
    }
    void Render(Rml::RenderManager& rm, Rml::Vector2f offset) {
        if (mesh_.indices.empty()) return;
        Rml::Geometry g = rm.MakeGeometry(std::move(mesh_));
        g.Render(offset);
        mesh_ = {};
    }

private:
    void Vertex(Rml::Vector2f p, Rml::ColourbPremultiplied col) { mesh_.vertices.push_back({p * k_, col, {0, 0}}); }

    float k_;
    Rml::Mesh mesh_;
};

float Dist(const Vec3& a, const Vec3& b) { return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z)); }

// ---------------------------------------------------------------------------------------------
// <lanegraph>: one lane per device. Both lines are the distance (cm) from the device's average
// corrected position over the window, so a fly-away in any direction shows up; the gap between
// them is shaded and a thin strip on top marks correction / loss.
class ElementLaneGraph : public Rml::Element {
public:
    using Rml::Element::Element;

protected:
    void OnRender() override {
        const UiScene& sc = Scene();
        const float dp = DpRatio(this);
        const Rml::Vector2f size = GetBox().GetSize(Rml::BoxArea::Content) / dp;
        const Rml::Vector2f origin = GetAbsoluteOffset(Rml::BoxArea::Content);
        const size_t n = sc.lanes.size();
        if (n == 0 || size.x < 50 || size.y < 20) return;
        const SceneColors& c = sc.colors;
        constexpr float kMaxCm = 40;
        const float laneH = size.y / float(n);
        const float strip = laneH > 45 ? 9.0f : 5.0f, margin = laneH > 45 ? 10.0f : 6.0f;
        const double t0 = sc.now - sc.span;
        auto X = [&](double t) { return std::clamp(float((t - t0) / sc.span), 0.0f, 1.0f) * size.x; };

        MeshBuilder mb(dp);
        for (size_t li = 0; li < n; ++li) {
            const LaneSeries& lane = sc.lanes[li];
            const float top = li * laneH, bottom = top + laneH - margin, plotTop = top + strip + 7;
            auto Y = [&](float cm) { return bottom - std::min(cm, kMaxCm) / kMaxCm * (bottom - plotTop); };
            mb.Rect(0, bottom, size.x, 1, Col(c.line));
            if (!lane.samples) continue;

            // Visible samples and the anchor (mean corrected position).
            std::vector<const TraceSample*> vis;
            Vec3 mean;
            for (const auto& s : *lane.samples)
                if (s.t >= t0 && s.t <= sc.now + 0.05) {
                    vis.push_back(&s);
                    mean.x += s.out.x, mean.y += s.out.y, mean.z += s.out.z;
                }
            if (vis.size() < 2) continue;
            mean.x /= vis.size(), mean.y /= vis.size(), mean.z /= vis.size();

            // Shaded gap + state strip per run of non-tracking samples.
            for (size_t i = 0; i < vis.size();) {
                if (vis[i]->state == 'T') { ++i; continue; }
                const bool lost = vis[i]->state == 'L';
                size_t j = i;
                while (j < vis.size() && vis[j]->state != 'T' && (vis[j]->state == 'L') == lost) ++j;
                const float x0 = X(vis[i]->t), x1 = X(vis[j - 1]->t);
                const Rgb& sc0 = lost ? c.lost : c.hold;
                const float stripA = lost ? 1.0f : vis[i]->state == 'H' ? 1.0f : vis[i]->state == 'P' ? 0.55f : 0.3f;
                mb.Rect(x0, top + strip, std::max(2.0f, x1 - x0), 3, Col(sc0, stripA));
                for (size_t k = i + 1; k < j; ++k) {
                    const auto* a = vis[k - 1];
                    const auto* b = vis[k];
                    if (!a->rawValid || !b->rawValid) continue;
                    const float ya = Y(Dist(a->raw, mean) * 100), yb = Y(Dist(b->raw, mean) * 100);
                    const float oa = Y(Dist(a->out, mean) * 100), ob = Y(Dist(b->out, mean) * 100);
                    mb.Quad({X(a->t), ya}, {X(b->t), yb}, {X(b->t), ob}, {X(a->t), oa}, Col(sc0, 0.22f));
                }
                i = j;
            }

            // Raw (dashed, broken where the driver sent nothing) and corrected (solid) lines.
            std::vector<Rml::Vector2f> raw, out;
            for (const auto* s : vis) {
                out.push_back({X(s->t), Y(Dist(s->out, mean) * 100)});
                if (s->rawValid) {
                    raw.push_back({X(s->t), Y(Dist(s->raw, mean) * 100)});
                } else {
                    mb.Polyline(raw, 1, Col(lane.corrected ? c.dim : c.lost), 3);
                    raw.clear();
                }
            }
            mb.Polyline(raw, 1, Col(lane.corrected ? c.dim : c.lost), 3);
            mb.Polyline(out, 1.4f, Col(c.accent));
        }
        mb.Render(*GetRenderManager(), origin);
    }
};

// ---------------------------------------------------------------------------------------------
// <mapview>
class ElementMapView : public Rml::Element, public Rml::EventListener {
public:
    using Rml::Element::Element;
    ~ElementMapView() override {
        RemoveEventListener(Rml::EventId::Mousedown, this);
        RemoveEventListener(Rml::EventId::Mousemove, this);
        RemoveEventListener(Rml::EventId::Mouseup, this);
        RemoveEventListener(Rml::EventId::Mousescroll, this);
    }

protected:
    void OnChildAdd(Rml::Element* child) override {
        Rml::Element::OnChildAdd(child);
        if (child == this) {
            AddEventListener(Rml::EventId::Mousedown, this);
            AddEventListener(Rml::EventId::Mousemove, this);
            AddEventListener(Rml::EventId::Mouseup, this);
            AddEventListener(Rml::EventId::Mousescroll, this);
        }
    }

    void ProcessEvent(Rml::Event& ev) override {
        UiScene& sc = Scene();
        if (sc.mapMode != MapMode::ThreeD) return;
        const Rml::Vector2f mouse = Rml::Vector2f(ev.GetParameter("mouse_x", 0.0f), ev.GetParameter("mouse_y", 0.0f)) / DpRatio(this);
        switch (ev.GetId()) {
        case Rml::EventId::Mousedown:
            dragging_ = true;
            panning_ = sc.mapPan || ev.GetParameter("button", 0) != 0;
            last_ = mouse;
            break;
        case Rml::EventId::Mousemove:
            // The drag lasts while the button is held, wherever the pointer went in between (RmlUi keeps
            // the pressed element "active" until the button comes up, even outside it).
            if (dragging_ && !IsPseudoClassSet("active")) dragging_ = false;
            if (dragging_) {
                const float dx = mouse.x - last_.x, dy = mouse.y - last_.y;
                if (panning_) Pan(sc, dx, dy);
                else {
                    sc.camYaw -= dx * 0.008f;
                    sc.camPitch = std::clamp(sc.camPitch + dy * 0.006f, 0.05f, 1.5f);
                }
                sc.cameraChanged = true;
                last_ = mouse;
            }
            break;
        case Rml::EventId::Mouseup:
            dragging_ = false;
            break;
        case Rml::EventId::Mousescroll: {
            const float d = ev.GetParameter("wheel_delta_y", 0.0f);
            if (d != 0) {
                sc.camDistance = std::clamp(sc.camDistance * (d > 0 ? 1.1f : 1 / 1.1f), 1.5f, 25.0f);
                sc.cameraChanged = true;
            }
            ev.StopPropagation();
            break;
        }
        default:
            break;
        }
    }

    // Moves the orbit target so the floor follows the pointer (at the target's depth).
    void Pan(UiScene& sc, float dx, float dy) {
        const float k = sc.camDistance / std::max(1.0f, GetBox().GetSize().y / DpRatio(this) * 0.95f); // metres per dp, as Build3D's focal
        const float sy = std::sin(sc.camYaw), cy = std::cos(sc.camYaw), sp = std::sin(sc.camPitch), cp = std::cos(sc.camPitch);
        const Vec3 right{cy, 0, -sy}, up{-sp * sy, cp, -sp * cy};
        Vec3& t = sc.camTarget;
        t.x = std::clamp(t.x - (right.x * dx - up.x * dy) * k, -15.0f, 15.0f);
        t.y = std::clamp(t.y - (right.y * dx - up.y * dy) * k, -2.0f, 5.0f);
        t.z = std::clamp(t.z - (right.z * dx - up.z * dy) * k, -15.0f, 15.0f);
    }

    void OnUpdate() override {
        Build();
        SetClass("orbit", Scene().mapMode == MapMode::ThreeD && !Scene().mapPan);
        SetClass("pan", Scene().mapMode == MapMode::ThreeD && Scene().mapPan);
        // Labels are child elements so they use the UI font; reuse them between frames.
        while (int(labels_.size()) < int(texts_.size())) {
            Rml::ElementPtr e = GetOwnerDocument()->CreateElement("span");
            e->SetClass("label", true);
            e->SetProperty("display", "none");
            labels_.push_back(AppendChild(std::move(e)));
            shown_.push_back({});
        }
        for (size_t i = 0; i < labels_.size(); ++i) {
            Rml::Element* e = labels_[i];
            // Only what changed: setting a property lays the document out again even when it is the same.
            Text& was = shown_[i];
            const Text now = i < texts_.size() ? Text{{std::round(texts_[i].pos.x), std::round(texts_[i].pos.y)}, texts_[i].text, texts_[i].color} : Text{};
            if (now.text.empty() != was.text.empty()) e->SetProperty("display", now.text.empty() ? "none" : "inline-block");
            if (now.text != was.text) e->SetInnerRML(now.text);
            if (now.color != was.color && !now.color.empty()) e->SetProperty("color", now.color);
            if (now.pos != was.pos) {
                e->SetProperty("left", Rml::ToString(now.pos.x) + "dp");
                e->SetProperty("top", Rml::ToString(now.pos.y) + "dp");
            }
            was = now;
        }
    }

    void OnRender() override {
        const Rml::Vector2f origin = GetAbsoluteOffset(Rml::BoxArea::Content);
        MeshBuilder mb(DpRatio(this));
        for (const Prim& p : prims_) {
            switch (p.kind) {
            case Prim::LineK: mb.Polyline(p.pts, p.width, p.color, p.dash); break;
            case Prim::DotK: mb.Circle(p.pts[0], p.width, p.color); break;
            case Prim::RingK: mb.Ring(p.pts[0], p.width, 1.4f, p.color); break;
            case Prim::SquareK: mb.Rect(p.pts[0].x - 3.5f, p.pts[0].y - 3.5f, 7, 7, p.color); break;
            }
        }
        mb.Render(*GetRenderManager(), origin);
    }

private:
    struct Prim {
        enum Kind { LineK, DotK, RingK, SquareK } kind;
        std::vector<Rml::Vector2f> pts;
        Rml::ColourbPremultiplied color;
        float width = 1;
        float dash = 0;
    };
    struct Text {
        Rml::Vector2f pos;
        std::string text, color;
    };

    static std::string Css(const Rgb& c) {
        char buf[16];
        std::snprintf(buf, sizeof(buf), "#%02x%02x%02x", int(c.r * 255 + 0.5f), int(c.g * 255 + 0.5f), int(c.b * 255 + 0.5f));
        return buf;
    }
    Rgb StateColor(char s) const {
        const SceneColors& c = Scene().colors;
        return s == 'T' ? c.ok : s == 'L' ? c.lost : c.hold;
    }

    void Line(std::vector<Rml::Vector2f> pts, const Rgb& c, float a, float w, float dash = 0) {
        prims_.push_back({Prim::LineK, std::move(pts), Col(c, a), w, dash});
    }
    void Device(const MapItem& it, Rml::Vector2f p, Rml::Vector2f* rawP) {
        const SceneColors& c = Scene().colors;
        constexpr float r = 3.2f;
        if (rawP) {
            Line({p, *rawP}, c.lost, 0.8f, 1, 3);
            prims_.push_back({Prim::RingK, {*rawP}, Col(c.lost), r, 0});
        }
        if (it.state != 'T' && it.state != 'L') prims_.push_back({Prim::RingK, {p}, Col(c.hold), r + 3, 0});
        prims_.push_back({Prim::DotK, {p}, Col(StateColor(it.state)), r, 0});
        Label(p, it.label, c.text);
    }

    // 12 dp text on an 18 dp line (app.rcss); PlaceLabels moves it beside the point.
    void Label(Rml::Vector2f p, const std::string& text, const Rgb& color) { texts_.push_back({p, text, Css(color)}); }
    // Rough width: ASCII about 7 dp, Japanese (3 bytes a glyph) about 12 dp.
    static float Width(const std::string& s) {
        float w = 0;
        for (unsigned char ch : s) w += ch < 0x80 ? 7.0f : 4.0f;
        return w;
    }

    void Build() {
        prims_.clear();
        texts_.clear();
        const UiScene& sc = Scene();
        const Rml::Vector2f size = GetBox().GetSize(Rml::BoxArea::Content) / DpRatio(this);
        if (size.x < 50 || size.y < 50) return;
        if (sc.mapMode == MapMode::ThreeD) Build3D(sc, size);
        else Build2D(sc, size, sc.mapMode == MapMode::Side);
        PlaceLabels();
    }

    // Devices bunch up on a body: each label takes the first free place around its point, clear of the
    // other points and of the labels placed before it. With none free it is left out.
    void PlaceLabels() {
        struct Box {
            float x, y, w, h;
        };
        std::vector<Box> taken;
        for (const Text& t : texts_) taken.push_back({t.pos.x - 3, t.pos.y - 3, 6, 6});
        std::vector<Text> placed;
        for (const Text& t : texts_) {
            if (t.text.empty()) continue;
            const float w = Width(t.text), right = t.pos.x + 9, left = t.pos.x - 9 - w, mid = t.pos.x - w / 2;
            for (const Rml::Vector2f at : {Rml::Vector2f(right, t.pos.y - 9), Rml::Vector2f(left, t.pos.y - 9), Rml::Vector2f(right, t.pos.y - 18),
                                           Rml::Vector2f(left, t.pos.y - 18), Rml::Vector2f(right, t.pos.y), Rml::Vector2f(left, t.pos.y),
                                           Rml::Vector2f(mid, t.pos.y - 24), Rml::Vector2f(mid, t.pos.y + 6)}) {
                const Box b{at.x, at.y + 3, w, 12}; // the glyphs within the 18 dp line
                bool clear = true;
                for (const Box& o : taken) clear = clear && !(b.x < o.x + o.w && o.x < b.x + b.w && b.y < o.y + o.h && o.y < b.y + b.h);
                if (!clear) continue;
                taken.push_back(b);
                placed.push_back({at, t.text, t.color});
                break;
            }
        }
        texts_ = std::move(placed);
    }

    void Build2D(const UiScene& sc, Rml::Vector2f size, bool side) {
        const SceneColors& c = sc.colors;
        auto vert = [&](const Vec3& p) { return side ? -p.y : p.z; };
        float minH = -1, maxH = 1, minV = -1, maxV = 1;
        auto ext = [&](const Vec3& p) {
            minH = std::min(minH, p.x), maxH = std::max(maxH, p.x), minV = std::min(minV, vert(p)), maxV = std::max(maxV, vert(p));
        };
        for (const Vec3& p : sc.playArea) ext(p);
        for (const MapItem& it : sc.map) ext(it.pos);
        if (side) minV = std::min(minV, 0.0f), maxV = std::max(maxV, 0.0f);
        minH -= 0.6f, maxH += 0.6f, minV -= 0.6f, maxV += 0.6f;
        const float plotH = size.y;
        const float scale = std::min(size.x / (maxH - minH), plotH / (maxV - minV));
        const float cx = size.x / 2, cy = plotH / 2, mh = (minH + maxH) / 2, mv = (minV + maxV) / 2;
        auto S = [&](float h, float v) { return Rml::Vector2f(cx + (h - mh) * scale, cy + (v - mv) * scale); };

        // The grid and the floor fill the view, whichever way round it is limited.
        minH = mh - cx / scale, maxH = mh + cx / scale, minV = mv - cy / scale, maxV = mv + cy / scale;
        for (int g = int(std::floor(minH)); g <= maxH; ++g) Line({S(float(g), minV), S(float(g), maxV)}, c.text, 0.08f, 1);
        for (int g = int(std::floor(minV)); g <= maxV; ++g) Line({S(minH, float(g)), S(maxH, float(g))}, c.text, 0.08f, 1);
        if (side) {
            Line({S(minH, 0), S(maxH, 0)}, c.text, 0.4f, 1);
        } else if (sc.playArea.size() == 4) {
            std::vector<Rml::Vector2f> pa;
            for (const Vec3& p : sc.playArea) pa.push_back(S(p.x, p.z));
            pa.push_back(pa.front());
            Line(pa, c.accent, 0.9f, 1.2f);
        }
        for (const MapItem& it : sc.map) {
            if (it.kind != MapItem::BaseStation) continue;
            const Rml::Vector2f p = S(it.pos.x, vert(it.pos));
            const float fh = it.forward.x, fv = side ? -it.forward.y : it.forward.z;
            const Rgb& col = it.sleeping ? c.dim : c.beacon;
            const float len = std::sqrt(fh * fh + fv * fv);
            if (len > 1e-3f) Line({p, p + Rml::Vector2f(fh, fv) * (24 / len)}, col, 0.9f, 1.4f);
            prims_.push_back({Prim::SquareK, {p}, Col(col)});
            Label(p, it.label, c.dim);
        }
        for (const Skeleton& k : sc.skeletons) {
            std::vector<Rml::Vector2f> pts;
            for (const Vec3& j : k.joints) pts.push_back(S(j.x, vert(j)));
            Line(pts, k.estimating ? c.hold : c.dim, 0.9f, 1.4f);
        }
        for (const MapItem& it : sc.map) {
            if (it.kind != MapItem::Device) continue;
            const Rml::Vector2f p = S(it.pos.x, vert(it.pos));
            Rml::Vector2f raw = S(it.raw.x, vert(it.raw));
            Device(it, p, it.showRaw ? &raw : nullptr);
        }
    }

    void Build3D(const UiScene& sc, Rml::Vector2f size) {
        const SceneColors& c = sc.colors;
        struct V3 {
            float x, y, z;
        };
        auto sub = [](V3 a, V3 b) { return V3{a.x - b.x, a.y - b.y, a.z - b.z}; };
        auto add = [](V3 a, V3 b) { return V3{a.x + b.x, a.y + b.y, a.z + b.z}; };
        auto mul = [](V3 a, float k) { return V3{a.x * k, a.y * k, a.z * k}; };
        auto dot = [](V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; };
        auto cross = [](V3 a, V3 b) { return V3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; };
        auto norm = [&](V3 a) {
            const float l = std::sqrt(dot(a, a));
            return l > 1e-6f ? mul(a, 1 / l) : a;
        };
        auto v3 = [](const Vec3& p) { return V3{p.x, p.y, p.z}; };

        const V3 target = v3(sc.camTarget);
        const float cp = std::cos(sc.camPitch);
        const V3 eye = add(target, mul(V3{cp * std::sin(sc.camYaw), std::sin(sc.camPitch), cp * std::cos(sc.camYaw)}, sc.camDistance));
        const V3 fwd = norm(sub(target, eye)), right = norm(cross(fwd, V3{0, 1, 0})), up = cross(right, fwd);
        const float focal = size.y * 0.95f, cx = size.x / 2, cy = size.y / 2, kNear = 0.1f;
        auto view = [&](V3 p) {
            const V3 d = sub(p, eye);
            return V3{dot(d, right), dot(d, up), dot(d, fwd)};
        };
        auto proj = [&](V3 v) { return Rml::Vector2f(cx + v.x / v.z * focal, cy - v.y / v.z * focal); };
        auto line = [&](V3 a, V3 b, const Rgb& col, float w, float alpha) {
            V3 va = view(a), vb = view(b);
            if (va.z < kNear && vb.z < kNear) return;
            if (va.z < kNear) va = add(va, mul(sub(vb, va), (kNear - va.z) / (vb.z - va.z)));
            if (vb.z < kNear) vb = add(vb, mul(sub(va, vb), (kNear - vb.z) / (va.z - vb.z)));
            Line({proj(va), proj(vb)}, col, alpha, w);
        };

        for (int i = -4; i <= 4; ++i) {
            line({float(i), 0, -4}, {float(i), 0, 4}, c.text, 1, 0.10f);
            line({-4, 0, float(i)}, {4, 0, float(i)}, c.text, 1, 0.10f);
        }
        if (sc.playArea.size() == 4) {
            std::vector<Rml::Vector2f> pa;
            bool ok = true;
            for (const Vec3& p : sc.playArea) {
                const V3 v = view(v3(p));
                ok = ok && v.z > kNear;
                pa.push_back(ok ? proj(v) : Rml::Vector2f());
            }
            if (ok) {
                pa.push_back(pa.front());
                Line(pa, c.accent, 0.9f, 1.2f);
            }
        }
        for (const MapItem& it : sc.map) {
            if (it.kind != MapItem::BaseStation) continue;
            const V3 apex = v3(it.pos), f = norm(v3(it.forward));
            const Rgb& col = it.sleeping ? c.dim : c.beacon;
            line(apex, add(apex, mul(f, 0.5f)), col, 1.4f, 0.9f);
            const V3 v = view(apex);
            if (v.z > kNear) {
                const Rml::Vector2f p = proj(v);
                prims_.push_back({Prim::SquareK, {p}, Col(col)});
                Label(p, it.label, c.dim);
            }
        }
        for (const Skeleton& k : sc.skeletons)
            for (size_t i = 0; i + 1 < k.joints.size(); ++i) line(v3(k.joints[i]), v3(k.joints[i + 1]), k.estimating ? c.hold : c.dim, 1.4f, 0.9f);
        std::vector<std::pair<float, const MapItem*>> order;
        for (const MapItem& it : sc.map)
            if (it.kind == MapItem::Device) {
                const V3 v = view(v3(it.pos));
                if (v.z > kNear) order.push_back({v.z, &it});
            }
        std::sort(order.begin(), order.end(), [](auto& a, auto& b) { return a.first > b.first; }); // far first
        for (auto [z, it] : order) {
            const Rml::Vector2f p = proj(view(v3(it->pos)));
            const V3 rv = view(v3(it->raw));
            Rml::Vector2f raw = rv.z > kNear ? proj(rv) : p;
            Device(*it, p, it->showRaw && rv.z > kNear ? &raw : nullptr);
        }
    }

    std::vector<Prim> prims_;
    std::vector<Text> texts_;
    std::vector<Rml::Element*> labels_;
    std::vector<Text> shown_; // what each label shows now
    bool dragging_ = false, panning_ = false;
    Rml::Vector2f last_;
};

} // namespace

UiScene& Scene() {
    static UiScene scene;
    return scene;
}

void RegisterUiElements() {
    static Rml::ElementInstancerGeneric<ElementLaneGraph> lanes;
    static Rml::ElementInstancerGeneric<ElementMapView> map;
    Rml::Factory::RegisterElementInstancer("lanegraph", &lanes);
    Rml::Factory::RegisterElementInstancer("mapview", &map);
}

} // namespace ots
