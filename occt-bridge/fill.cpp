#include "fill.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <ElSLib.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <Geom2d_Curve.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pnt2d.hxx>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <utility>

namespace fill {
namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kSame = 1e-5; // millimetres: points that are meant to be the same

struct P2 {
  double x = 0, y = 0;
};
P2 operator+(P2 a, P2 b) { return {a.x + b.x, a.y + b.y}; }
P2 operator-(P2 a, P2 b) { return {a.x - b.x, a.y - b.y}; }
P2 operator*(P2 a, double s) { return {a.x * s, a.y * s}; }
bool operator==(P2 a, P2 b) { return a.x == b.x && a.y == b.y; }
bool before(P2 a, P2 b) { return a.x != b.x ? a.x < b.x : a.y < b.y; } // from left to right, never equal for two places
double cross(P2 a, P2 b) { return a.x * b.y - a.y * b.x; }
double cross(P2 a, P2 b, P2 c) { return cross(b - a, c - a); }
double length(P2 a) { return std::hypot(a.x, a.y); }

struct Corner {
  P2 at; // on the surface: its parameters times the scale, so that both directions are about millimetres
  gp_Pnt place;
};
using Loop = std::vector<Corner>;

double area(const Loop& l) {
  double a = 0;
  for (size_t i = 0; i < l.size(); ++i)
    a += cross(l[i].at, l[(i + 1) % l.size()].at);
  return a / 2;
}

bool inside(const Loop& l, P2 p) {
  bool in = false;
  for (size_t i = 0, j = l.size() - 1; i < l.size(); j = i++) {
    const P2 a = l[i].at, b = l[j].at;
    if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x)
      in = !in;
  }
  return in;
}

double distance(const Loop& l, P2 p) {
  double least = kInfinity;
  for (size_t i = 0; i < l.size(); ++i) {
    const P2 a = l[i].at, d = l[(i + 1) % l.size()].at - a, q = p - a;
    const double dd = d.x * d.x + d.y * d.y, t = dd > 0 ? std::clamp((q.x * d.x + q.y * d.y) / dd, 0.0, 1.0) : 0;
    least = std::min(least, length(q - d * t));
  }
  return least;
}

// ---- Triangles between the loops ----

// Cuts off one ear after the other, the one with the shortest new side first: a long strip becomes a zigzag and not a fan.
// The triangles reach every edge exactly once in any case.
class Ears {
public:
  explicit Ears(const std::vector<Corner>& all) : all_(all) {}

  void add(size_t first, size_t count) { // the outline, then each hole, those furthest to the right first
    std::vector<size_t> loop(count);
    for (size_t i = 0; i < count; ++i)
      loop[i] = first + i;
    if (ring_.empty())
      ring_ = std::move(loop);
    else
      join(loop);
  }

  std::vector<size_t> cut() {
    std::vector<size_t> out;
    const size_t n = ring_.size();
    if (n < 3)
      return out;
    before_.resize(n), after_.resize(n), stamp_.assign(n, 0);
    for (size_t i = 0; i < n; ++i)
      before_[i] = (i + n - 1) % n, after_[i] = (i + 1) % n;
    for (size_t i = 0; i < n; ++i)
      if (!bulges(i))
        hollow_.push_back(i);
    size_t left = n, at = 0;
    // First without the points of straight edges: in space three of them can be half a turn apart.
    for (const double flat : {1e-7, 0.0})
      for (bool more = true; more && left > 3;) {
        more = false;
        for (size_t k = 0, i = at; k < left; ++k, i = after_[i])
          offer(i);
        while (!next_.empty() && left > 3) {
          const Offer o = next_.top();
          next_.pop();
          if (o.stamp != stamp_[o.at] || !ear(before_[o.at], o.at, after_[o.at], flat))
            continue;
          const size_t a = before_[o.at], c = after_[o.at];
          take(out, o.at), --left, at = a, more = true;
          offer(a), offer(c);
        }
        next_ = {};
        std::erase_if(hollow_, [&](size_t i) { return stamp_[i] == kGone || bulges(i); });
      }
    if (left > 3 && left <= kShort) { // the edges cross here
      std::vector<size_t> rest;
      for (size_t k = 0; k < left; ++k, at = after_[at])
        rest.push_back(ring_[at]);
      least(rest, out);
      return out;
    }
    for (; left > 3; --left) {
      size_t best = at;
      double cheapest = kInfinity;
      for (size_t k = 0, i = at; k < left; ++k, i = after_[i]) {
        const double t = cross(p(before_[i]), p(i), p(after_[i])), cost = t >= 0 ? t : -t * 1e3;
        if (cost < cheapest)
          cheapest = cost, best = i;
      }
      at = before_[best];
      take(out, best);
    }
    take(out, at);
    return out;
  }

  std::vector<size_t> least() const {
    std::vector<size_t> out;
    if (ring_.size() >= 3 && ring_.size() <= kShort)
      least(ring_, out);
    return out;
  }

private:
  static constexpr size_t kShort = 600;
  static constexpr uint32_t kGone = UINT32_MAX;
  struct Offer {
    double side;
    size_t at;
    uint32_t stamp; // not the last one for this point: its neighbours are no longer the same
    bool operator<(const Offer& o) const { return side > o.side; }
  };

  void offer(size_t b) { next_.push({length(p(after_[b]) - p(before_[b])), b, ++stamp_[b]}); }
  bool bulges(size_t i) const { return cross(p(before_[i]), p(i), p(after_[i])) > 0; }

  P2 p(size_t i) const { return all_[ring_[i]].at; }

  // The triangles with the least area altogether. Without crossing edges that is the only way without folds. Where the edges
  // of a narrow face cross, they stay between them, while ears may cover what the edges enclose.
  void least(const std::vector<size_t>& ring, std::vector<size_t>& out) const {
    const size_t n = ring.size();
    const auto at = [&](size_t i) { return all_[ring[i]].at; };
    std::vector<double> cost(n * n);
    std::vector<uint16_t> by(n * n);
    for (size_t wide = 2; wide < n; ++wide)
      for (size_t i = 0; i + wide < n; ++i) {
        const size_t j = i + wide;
        double best = kInfinity;
        for (size_t k = i + 1; k < j; ++k) {
          const double c = cost[i * n + k] + cost[k * n + j] + std::abs(cross(at(i), at(k), at(j)));
          if (c < best)
            best = c, by[i * n + j] = static_cast<uint16_t>(k);
        }
        cost[i * n + j] = best;
      }
    std::vector<std::pair<size_t, size_t>> todo{{0, n - 1}};
    while (!todo.empty()) {
      const auto [i, j] = todo.back();
      todo.pop_back();
      if (j - i < 2)
        continue;
      const size_t k = by[i * n + j];
      out.insert(out.end(), {ring[i], ring[k], ring[j]});
      todo.push_back({i, k}), todo.push_back({k, j});
    }
  }

  void take(std::vector<size_t>& out, size_t b) {
    const size_t a = before_[b], c = after_[b];
    out.insert(out.end(), {ring_[a], ring_[b], ring_[c]});
    after_[a] = c, before_[c] = a;
    stamp_[b] = kGone;
  }

  bool ear(size_t a, size_t b, size_t c, double flat) const {
    const P2 A = p(a), B = p(b), C = p(c);
    if (cross(A, B, C) <= flat * length(B - A) * length(C - B))
      return false;
    const double lx = std::min({A.x, B.x, C.x}), hx = std::max({A.x, B.x, C.x});
    const double ly = std::min({A.y, B.y, C.y}), hy = std::max({A.y, B.y, C.y});
    for (const size_t i : hollow_) { // when anything lies inside, then one of these too
      const P2 q = p(i);
      if (q.x < lx || q.x > hx || q.y < ly || q.y > hy || q == A || q == B || q == C || stamp_[i] == kGone)
        continue;
      if (cross(A, B, q) >= 0 && cross(B, C, q) >= 0 && cross(C, A, q) >= 0)
        return false;
    }
    return true;
  }

  // Connects a hole with the rest through two points that see each other. The one on the rest is further to the right:
  // the holes that are still to come are not there.
  void join(const std::vector<size_t>& hole) {
    const auto at = [&](size_t i) { return all_[i].at; };
    size_t from = 0;
    for (size_t i = 1; i < hole.size(); ++i)
      if (before(at(hole[from]), at(hole[i])))
        from = i;
    const P2 h = at(hole[from]);
    std::vector<std::pair<double, size_t>> near;
    for (size_t i = 0; i < ring_.size(); ++i)
      near.push_back({length(at(ring_[i]) - h), i});
    std::sort(near.begin(), near.end());
    std::stable_partition(near.begin(), near.end(), [&](const auto& n) { return !before(at(ring_[n.second]), h); });
    const P2 next = at(hole[(from + 1) % hole.size()]);
    size_t to = near[0].second;
    for (const auto& [distance, i] : near)
      if (distance < 10 * kSame && in_corner(i, next)) { // the hole touches the rest here
        connect(hole, from, i);
        return;
      }
    for (const auto& [distance, i] : near) {
      if (!in_corner(i, h))
        continue;
      // Is anything between them?
      const P2 q = at(ring_[i]);
      const auto blocked = [&](const std::vector<size_t>& ring) {
        for (size_t k = 0; k < ring.size(); ++k) {
          const P2 u = at(ring[k]), v = at(ring[(k + 1) % ring.size()]);
          if (u == q || v == q || u == h || v == h)
            continue;
          if ((cross(h, q, u) > 0) != (cross(h, q, v) > 0) && (cross(u, v, h) > 0) != (cross(u, v, q) > 0))
            return true;
        }
        return false;
      };
      if (blocked(ring_) || blocked(hole))
        continue;
      to = i;
      break;
    }
    connect(hole, from, to);
  }

  bool in_corner(size_t i, P2 h) const { // does `h` lie on the inner side at this point of the ring?
    const size_t n = ring_.size();
    const P2 a = p((i + n - 1) % n), q = p(i), c = p((i + 1) % n);
    const bool past_first = cross(a, q, h) > 0, past_second = cross(q, c, h) > 0;
    return cross(a, q, c) > 0 ? past_first && past_second : past_first || past_second;
  }

  void connect(const std::vector<size_t>& hole, size_t from, size_t to) {
    std::vector<size_t> all(ring_.begin(), ring_.begin() + static_cast<ptrdiff_t>(to) + 1);
    for (size_t k = 0; k <= hole.size(); ++k)
      all.push_back(hole[(from + k) % hole.size()]);
    all.insert(all.end(), ring_.begin() + static_cast<ptrdiff_t>(to), ring_.end());
    ring_ = std::move(all);
  }

  const std::vector<Corner>& all_;
  std::vector<size_t> ring_, before_, after_, hollow_; // hollow: the corners that point inwards
  std::vector<uint32_t> stamp_;
  std::priority_queue<Offer> next_;
};

// ---- Better triangles, and more of them where the surface is bent ----

class Net {
public:
  Net(std::vector<Corner>& all, const std::vector<size_t>& triangles, const BRepAdaptor_Surface& surface, P2 scale, double deflection)
      : all_(all), surface_(surface), scale_(scale), most_(deflection) {
    for (const Corner& c : all_)
      corners_.push_back({surface_.GetType() == GeomAbs_Plane ? 0 : on(c.at).Distance(c.place), normal(c.at)});
    for (size_t i = 0; i + 2 < triangles.size(); i += 3)
      t_.push_back({{triangles[i], triangles[i + 1], triangles[i + 2]}, {kNone, kNone, kNone}});
    std::unordered_map<uint64_t, std::pair<size_t, int>> open;
    for (size_t t = 0; t < t_.size(); ++t)
      for (int k = 0; k < 3; ++k) {
        const uint64_t a = t_[t].v[(k + 1) % 3], b = t_[t].v[(k + 2) % 3];
        if (const auto other = open.find(b << 32 | a); other != open.end()) {
          t_[t].n[k] = other->second.first;
          t_[other->second.first].n[other->second.second] = t;
          open.erase(other);
        } else {
          open[a << 32 | b] = {t, k};
        }
      }
  }

  void improve() {
    for (size_t t = 0; t < t_.size(); ++t)
      again(t);
    flip();
    if (surface_.GetType() == GeomAbs_Plane)
      return;
    for (int round = 0; round < 14 && all_.size() < kMost; ++round) {
      bool more = false;
      std::vector<char> touched(t_.size());
      const size_t n = t_.size();
      for (size_t t = 0; t < n; ++t)
        for (int k = 0; k < 3 && !touched[t]; ++k) {
          const size_t o = t_[t].n[k];
          if (o == kNone || o < t || o >= n || touched[o])
            continue;
          const size_t a = t_[t].v[(k + 1) % 3], b = t_[t].v[(k + 2) % 3];
          if (near(a, b))
            continue;
          touched[t] = touched[o] = 1;
          const P2 m = (at(a) + at(b)) * 0.5;
          split(t, k, {m, on(m)});
          more = true;
        }
      for (size_t t = 0; t < n && !more; ++t) { // all edges fit, but the middle may not
        const Corner &a = all_[t_[t].v[0]], &b = all_[t_[t].v[1]], &c = all_[t_[t].v[2]];
        if (cross(a.at, b.at, c.at) <= 0)
          continue;
        const P2 m = (a.at + b.at + c.at) * (1.0 / 3);
        const gp_Pnt there = on(m);
        if (there.Distance(gp_Pnt((a.place.XYZ() + b.place.XYZ() + c.place.XYZ()) / 3.0)) <= most_ + std::max({corners_[t_[t].v[0]].off, corners_[t_[t].v[1]].off, corners_[t_[t].v[2]].off}))
          continue;
        touched[t] = 1;
      }
      if (!more)
        for (size_t t = 0; t < n; ++t)
          if (touched[t]) {
            const P2 m = (all_[t_[t].v[0]].at + all_[t_[t].v[1]].at + all_[t_[t].v[2]].at) * (1.0 / 3);
            middle(t, {m, on(m)});
            more = true;
          }
      if (!more)
        break;
      flip();
    }
  }

  template <class Fn>
  void each(const Fn& fn) const {
    for (const T& t : t_)
      fn(t.v[0], t.v[1], t.v[2]);
  }

private:
  static constexpr size_t kMost = 200'000, kNone = SIZE_MAX;
  static constexpr double kStraight = 0.95; // the cosine of 18 degrees
  struct T {
    size_t v[3], n[3]; // n[k] lies across from v[k]
  };

  P2 at(size_t v) const { return all_[v].at; }
  gp_Pnt on(P2 p) const { return surface_.Value(p.x / scale_.x, p.y / scale_.y); }
  gp_Vec normal(P2 p) const { // without length where there is none, like at the tip of a cone
    if (surface_.GetType() == GeomAbs_Plane)
      return {};
    gp_Pnt place;
    gp_Vec u, v;
    surface_.D1(p.x / scale_.x, p.y / scale_.y, place, u, v);
    const gp_Vec n = u.Crossed(v);
    return n.Magnitude() > 1e-9 * u.Magnitude() * v.Magnitude() ? n.Normalized() : gp_Vec();
  }
  // Is the straight line between two points close enough to the surface, and the surface not turned much between them?
  bool near(size_t a, size_t b) const {
    const gp_Pnt &A = all_[a].place, &B = all_[b].place;
    const double off = most_ + std::max(corners_[a].off, corners_[b].off); // the edges of the file are not always on its surface
    for (const double t : {0.5, 0.25, 0.75}) // three places: a surface that swings to both sides is right in the middle
      if (on(at(a) * (1 - t) + at(b) * t).Distance(gp_Pnt(A.XYZ() * (1 - t) + B.XYZ() * t)) > off)
        return false;
    if (A.Distance(B) < most_ || off > 2 * most_)
      return true; // too small to look angular, or the surface is somewhere else
    const gp_Vec m = normal((at(a) + at(b)) * 0.5);
    const auto turned = [&](const gp_Vec& n) { return n.SquareMagnitude() > 0 && m.SquareMagnitude() > 0 && n.Dot(m) < kStraight; };
    return !turned(corners_[a].normal) && !turned(corners_[b].normal);
  }
  int side(size_t t, size_t a, size_t b) const { // the one that goes from a to b: two triangles may have more than one in common
    for (int k = 0; k < 3; ++k)
      if (t_[t].v[(k + 1) % 3] == a && t_[t].v[(k + 2) % 3] == b)
        return k;
    return 0;
  }
  void meet(size_t t, size_t a, size_t b, size_t to) { // the triangle behind this side of `t` has a new number
    if (t != kNone)
      t_[t].n[side(t, a, b)] = to;
  }
  void again(size_t t) {
    for (int k = 0; k < 3; ++k)
      todo_.push_back({t, k});
  }

  void flip() { // until no point lies inside the circle of another triangle
    for (; !todo_.empty() && flips_; --flips_) {
      const auto [t, k] = todo_.back();
      todo_.pop_back();
      const size_t o = t_[t].n[k];
      if (o == kNone || o == t)
        continue;
      const size_t c = t_[t].v[k], a = t_[t].v[(k + 1) % 3], b = t_[t].v[(k + 2) % 3];
      const int j = side(o, b, a);
      const size_t d = t_[o].v[j];
      if (c == d)
        continue;
      const P2 A = at(a), B = at(b), C = at(c), D = at(d);
      const double now_t = cross(C, A, B), now_o = cross(D, B, A);
      if (cross(C, A, D) <= 0 || cross(C, D, B) <= 0)
        continue;
      if (now_t > 0 && now_o > 0) {
        const P2 u = A - D, v = B - D, w = C - D;
        const double uu = u.x * u.x + u.y * u.y, vv = v.x * v.x + v.y * v.y, ww = w.x * w.x + w.y * w.y;
        if (uu * cross(v, w) - vv * cross(u, w) + ww * cross(u, v) <= 1e-10 * (uu + vv) * (now_t + now_o))
          continue;
      }
      const size_t bc = t_[t].n[(k + 1) % 3], ca = t_[t].n[(k + 2) % 3], ad = t_[o].n[(j + 1) % 3], db = t_[o].n[(j + 2) % 3];
      t_[t] = {{c, a, d}, {ad, o, ca}};
      t_[o] = {{c, d, b}, {db, bc, t}};
      meet(ad, d, a, t), meet(bc, c, b, o);
      again(t), again(o);
    }
    todo_.clear();
  }

  void split(size_t t, int k, const Corner& m) { // the side across from corner k, and the triangle behind it
    const size_t o = t_[t].n[k];
    const size_t c = t_[t].v[k], a = t_[t].v[(k + 1) % 3], b = t_[t].v[(k + 2) % 3];
    const int j = side(o, b, a);
    const size_t d = t_[o].v[j];
    const size_t bc = t_[t].n[(k + 1) % 3], ca = t_[t].n[(k + 2) % 3], ad = t_[o].n[(j + 1) % 3], db = t_[o].n[(j + 2) % 3];
    const size_t x = all_.size(), p = t_.size(), q = p + 1;
    all_.push_back(m), corners_.push_back({0, normal(m.at)});
    t_[t] = {{c, a, x}, {o, p, ca}};
    t_[o] = {{d, x, a}, {t, ad, q}};
    t_.push_back({{c, x, b}, {q, bc, t}});
    t_.push_back({{d, b, x}, {p, o, db}});
    meet(bc, c, b, p), meet(db, b, d, q);
    again(t), again(o), again(p), again(q);
  }

  void middle(size_t t, const Corner& m) {
    const T old = t_[t];
    const size_t x = all_.size(), p = t_.size(), q = p + 1;
    all_.push_back(m), corners_.push_back({0, normal(m.at)});
    t_[t] = {{old.v[0], old.v[1], x}, {p, q, old.n[2]}};
    t_.push_back({{old.v[1], old.v[2], x}, {q, t, old.n[0]}});
    t_.push_back({{old.v[2], old.v[0], x}, {t, p, old.n[1]}});
    meet(old.n[0], old.v[2], old.v[1], p), meet(old.n[1], old.v[0], old.v[2], q);
    again(t), again(p), again(q);
  }

  struct More { // about a point of `all_`
    double off; // how far it is from the surface
    gp_Vec normal;
  };

  std::vector<Corner>& all_;
  std::vector<More> corners_;
  const BRepAdaptor_Surface& surface_;
  P2 scale_;
  double most_;
  std::vector<T> t_;
  std::vector<std::pair<size_t, int>> todo_;
  size_t flips_ = 10'000'000; // it always comes to an end, but rounding could make it go round in circles
};

// ---- The edges as loops on the surface ----

struct Line { // one edge, in the direction in which the face has it
  TopoDS_Edge edge;
  std::vector<gp_Pnt2d> uv;
  std::vector<gp_Pnt> points;
  void turn() { std::reverse(uv.begin(), uv.end()), std::reverse(points.begin(), points.end()); }
};
using Lines = std::vector<Line>;

bool counts(const TopoDS_Shape& edge) { return edge.Orientation() == TopAbs_FORWARD || edge.Orientation() == TopAbs_REVERSED; }

std::vector<TopoDS_Edge> in_order(const TopoDS_Wire& wire, const TopoDS_Face& face) {
  std::vector<TopoDS_Edge> listed, walked;
  for (TopExp_Explorer e(wire, TopAbs_EDGE); e.More(); e.Next())
    if (counts(e.Current()))
      listed.push_back(TopoDS::Edge(e.Current()));
  for (BRepTools_WireExplorer e(wire, face); e.More() && walked.size() <= listed.size(); e.Next())
    walked.push_back(e.Current());
  return walked.size() == listed.size() ? walked : listed;
}

bool read(const TopoDS_Face& face, const BRepAdaptor_Surface& surface, Rims& rims, std::vector<Lines>& wires) {
  for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next()) {
    Lines lines;
    for (const TopoDS_Edge& edge : in_order(TopoDS::Wire(w.Current()), face)) {
      double first = 0, last = 0;
      const occ::handle<Geom2d_Curve> curve = BRep_Tool::CurveOnSurface(edge, face, first, last);
      if (curve.IsNull())
        return false;
      Line line{edge, {}, {}};
      if (BRep_Tool::Degenerated(edge)) { // a point of the part that is a line on the surface
        const TopoDS_Vertex a = TopExp::FirstVertex(edge);
        const gp_Pnt2d start = curve->Value(first);
        const gp_Pnt place = a.IsNull() ? surface.Value(start.X(), start.Y()) : BRep_Tool::Pnt(a);
        for (int i = 0; i <= 16; ++i)
          line.uv.push_back(curve->Value(first + (last - first) * i / 16)), line.points.push_back(place);
      } else {
        const Rim& rim = rims.of(edge);
        if (rim.at.size() < 2)
          return false;
        for (const double t : rim.at)
          line.uv.push_back(curve->Value(std::clamp(t, first, last)));
        line.points = rim.points;
      }
      if (edge.Orientation() == TopAbs_REVERSED)
        line.turn();
      lines.push_back(std::move(line));
    }
    if (!lines.empty())
      wires.push_back(std::move(lines));
  }
  return !wires.empty();
}

// How long one step of each parameter is, about.
P2 scale_of(const std::vector<Lines>& wires, const BRepAdaptor_Surface& surface) {
  double du = 0, dv = 0;
  int n = 0;
  for (const Lines& lines : wires)
    for (const Line& line : lines)
      for (size_t i = 0; i < line.uv.size(); i += std::max<size_t>(line.uv.size() / 6, 1)) {
        gp_Pnt p;
        gp_Vec u, v;
        surface.D1(line.uv[i].X(), line.uv[i].Y(), p, u, v);
        du += u.Magnitude(), dv += v.Magnitude(), ++n;
      }
  const auto sane = [](double d) { return std::isfinite(d) && d > 1e-12 ? d : 1.0; };
  return {sane(du / n), sane(dv / n)};
}

double whole_turns(double from, double to, double period) { return period > 0 ? std::round((from - to) / period) * period : 0; }

struct Frame {
  const BRepAdaptor_Surface& surface;
  P2 scale, turn; // turn: once around, 0 where the surface does not close
  double deflection;

  Frame(const BRepAdaptor_Surface& s, P2 by, double most)
      : surface(s), scale(by), turn{s.IsUPeriodic() ? s.UPeriod() * by.x : 0, s.IsVPeriodic() ? s.VPeriod() * by.y : 0}, deflection(most) {}
  gp_Pnt on(P2 p) const { return surface.Value(p.x / scale.x, p.y / scale.y); }
  double touching() const { return std::max(deflection * 0.2, 1e-6); }
  // Adds points to the loop so that the first one is as near as possible to the end of the loop.
  void go_on(Loop& loop, const std::vector<gp_Pnt2d>& uv, const std::vector<gp_Pnt>& points) const {
    P2 shift;
    for (size_t i = 0; i < uv.size(); ++i) {
      P2 p{uv[i].X() * scale.x, uv[i].Y() * scale.y};
      if (i == 0 && !loop.empty())
        shift = {whole_turns(loop.back().at.x, p.x, turn.x), whole_turns(loop.back().at.y, p.y, turn.y)};
      p = p + shift;
      if (i == 0 && !loop.empty() && same(loop.back(), {p, points[i]}))
        continue; // the end of the line before
      loop.push_back({p, points[i]});
    }
  }
  bool same(const Corner& a, const Corner& b) const { return a.place.SquareDistance(b.place) < 1e-10 && length(a.at - b.at) < touching(); }
};

// Two loops that go once around the surface, or one and the tip of a cone or the pole of a sphere, as one loop:
// cut open where the first one starts.
Loop cut_open(std::vector<Loop> around, const Frame& f) {
  if (around.empty() || around.size() > 2)
    return {};
  Loop all = around[0];
  const P2 way = all.back().at - all.front().at;
  const bool along_u = std::abs(way.x) > std::abs(way.y);
  Loop other; // goes the opposite way and starts across from the end of `all`
  if (around.size() == 2) {
    Loop& b = around[1];
    const P2 back = b.back().at - b.front().at;
    if (along_u ? back.x * way.x >= 0 : back.y * way.y >= 0)
      return {};
    b.pop_back();
    size_t start = 0;
    double least = kInfinity;
    P2 move;
    for (size_t i = 0; i < b.size(); ++i) {
      const P2 s = along_u ? P2{whole_turns(all.back().at.x, b[i].at.x, f.turn.x), 0} : P2{0, whole_turns(all.back().at.y, b[i].at.y, f.turn.y)};
      const P2 d = all.back().at - b[i].at - s;
      const double off = along_u ? std::abs(d.x) : std::abs(d.y);
      if (off < least)
        least = off, start = i, move = s;
    }
    for (size_t i = 0; i <= b.size(); ++i) {
      const size_t k = start + i;
      const Corner& c = b[k % b.size()];
      other.push_back({c.at + move + back * static_cast<double>(k / b.size()), c.place});
    }
  } else {
    const bool up = way.x > 0; // the face lies on the left
    double v = 0;
    if (along_u && f.surface.GetType() == GeomAbs_Sphere)
      v = up ? 1.5707963267948966 : -1.5707963267948966;
    else if (along_u && f.surface.GetType() == GeomAbs_Cone)
      v = -f.surface.Cone().RefRadius() / std::sin(f.surface.Cone().SemiAngle());
    else
      return {};
    if ((v * f.scale.y > all.front().at.y) != up)
      return {};
    const gp_Pnt place = f.surface.Value(0, v);
    for (int i = 0; i <= 16; ++i)
      other.push_back({{all.back().at.x - way.x * i / 16, v * f.scale.y}, place});
  }
  Loop between; // the cut, the same points on both of its sides
  const Corner from = all.back(), to = other.front();
  const P2 one = to.at - from.at;
  for (int n = 1; n <= 64; n *= 2) {
    between.clear();
    double worst = 0;
    for (int i = 0; i < n; ++i) {
      const P2 p = from.at + one * (static_cast<double>(i) / n), q = from.at + one * (static_cast<double>(i + 1) / n);
      worst = std::max(worst, f.on((p + q) * 0.5).Distance(gp_Pnt((f.on(p).XYZ() + f.on(q).XYZ()) * 0.5)));
      if (i)
        between.push_back({p, f.on(p)});
    }
    if (worst <= f.deflection)
      break;
  }
  all.insert(all.end(), between.begin(), between.end());
  all.insert(all.end(), other.begin(), other.end());
  for (size_t i = between.size(); i-- > 0;)
    all.push_back({between[i].at - way, between[i].place});
  return all;
}

// A loop within another one is a hole, one within a hole is a piece of its own. The direction that the file gives them is
// not used: it is wrong in some files.
Made between(std::vector<Loop> loops, const Frame& f) {
  std::sort(loops.begin(), loops.end(), [](const Loop& a, const Loop& b) { return std::abs(area(a)) > std::abs(area(b)); });
  Made out;
  out.reversed = !loops.empty() && area(loops[0]) < 0;
  std::vector<size_t> depth(loops.size()), within(loops.size());
  for (size_t i = 0; i < loops.size(); ++i) {
    for (size_t j = i; j-- > 0 && !depth[i];) // the smallest one around it
      for (int k = 0; k < 9; ++k) {           // it may be written one turn further on
        const int u = k % 3 == 2 ? -1 : k % 3, v = k / 3 == 2 ? -1 : k / 3;
        if ((u && !(f.turn.x > 0)) || (v && !(f.turn.y > 0)))
          continue;
        const P2 s{u * f.turn.x, v * f.turn.y};
        size_t in = 0;
        for (const Corner& c : loops[i])
          in += inside(loops[j], c.at + s);
        // Two edges that lie on each other are a ring without width.
        if (in * 2 <= loops[i].size() && !(std::abs(area(loops[i])) > 0.9 * std::abs(area(loops[j])) &&
                                           std::all_of(loops[i].begin(), loops[i].end(), [&](const Corner& c) { return distance(loops[j], c.at + s) < f.touching(); })))
          continue;
        for (Corner& c : loops[i])
          c.at = c.at + s;
        depth[i] = depth[j] + 1, within[i] = j;
        break;
      }
    if ((area(loops[i]) < 0) != (depth[i] % 2 == 1))
      std::reverse(loops[i].begin(), loops[i].end());
  }

  std::vector<Corner> corners;
  std::vector<size_t> triangles;
  for (size_t o = 0; o < loops.size(); ++o) {
    if (depth[o] % 2)
      continue;
    std::vector<std::pair<P2, size_t>> holes; // and their points furthest to the right
    for (size_t h = o + 1; h < loops.size(); ++h)
      if (depth[h] == depth[o] + 1 && within[h] == o) {
        P2 right = loops[h][0].at;
        for (const Corner& c : loops[h])
          right = before(right, c.at) ? c.at : right;
        holes.push_back({right, h});
      }
    std::sort(holes.begin(), holes.end(), [](const auto& a, const auto& b) { return before(b.first, a.first); });
    std::vector<Corner> here = loops[o];
    for (const auto& [right, h] : holes)
      here.insert(here.end(), loops[h].begin(), loops[h].end());
    Ears ears(here);
    ears.add(0, loops[o].size());
    size_t first = loops[o].size();
    for (const auto& [right, h] : holes)
      ears.add(first, loops[h].size()), first += loops[h].size();
    std::vector<size_t> cut = ears.cut();
    double upright = 0, folded = 0;
    for (size_t i = 0; i < cut.size(); i += 3) {
      const double s = cross(here[cut[i]].at, here[cut[i + 1]].at, here[cut[i + 2]].at);
      (s > 0 ? upright : folded) += std::abs(s);
    }
    if (folded > 1e-3 * upright)
      if (std::vector<size_t> least = ears.least(); !least.empty())
        cut = std::move(least);
    Net net(here, cut, f.surface, f.scale, f.deflection);
    net.improve();
    const size_t base = corners.size();
    net.each([&](size_t a, size_t b, size_t c) {
      const gp_Pnt &A = here[a].place, &B = here[b].place, &C = here[c].place;
      if (A.SquareDistance(B) == 0 || B.SquareDistance(C) == 0 || C.SquareDistance(A) == 0)
        return;
      triangles.insert(triangles.end(), {base + a, base + b, base + c});
      out.area += 0.5 * gp_Vec(A, B).Crossed(gp_Vec(A, C)).Magnitude();
      const double s = 0.5 * cross(here[a].at, here[b].at, here[c].at);
      out.folded += std::max(-s, 0.0);
    });
    corners.insert(corners.end(), here.begin(), here.end());
  }
  for (const Loop& l : loops)
    for (size_t i = 0; i < l.size(); ++i)
      out.rim += l[i].place.Distance(l[(i + 1) % l.size()].place);
  if (triangles.empty()) { // the edges lie on each other: nothing is open
    out.triangles = new Poly_Triangulation();
    return out;
  }
  out.triangles = new Poly_Triangulation(static_cast<int>(corners.size()), static_cast<int>(triangles.size() / 3), true);
  for (size_t i = 0; i < corners.size(); ++i) {
    out.triangles->SetNode(static_cast<int>(i) + 1, corners[i].place);
    out.triangles->SetUVNode(static_cast<int>(i) + 1, gp_Pnt2d(corners[i].at.x / f.scale.x, corners[i].at.y / f.scale.y));
  }
  const auto number = [&](size_t i) { return static_cast<int>(triangles[i]) + 1; };
  for (size_t i = 0; i < triangles.size(); i += 3)
    out.triangles->SetTriangle(static_cast<int>(i / 3) + 1, Poly_Triangle(number(i), number(i + 1), number(i + 2)));
  return out;
}

} // namespace

const Rim& Rims::of(const TopoDS_Edge& edge) {
  if (const Rim* r = known_.Seek(edge))
    return *r;
  TopoDS_Vertex a, b;
  TopExp::Vertices(TopoDS::Edge(edge.Oriented(TopAbs_FORWARD)), a, b);
  const auto off = [](const TopoDS_Vertex& corner, const gp_Pnt& p) { return !corner.IsNull() && BRep_Tool::Pnt(corner).Distance(p) > kSame; };
  Rim rim;
  if (const NCollection_List<TopoDS_Shape>* faces = faces_.Seek(edge))
    for (const TopoDS_Shape& f : *faces) {
      rim = on(edge, TopoDS::Face(f));
      // BRepMesh moves the end of an edge to another corner where a face would cross itself, but not on the face next to it.
      if (rim.at.size() >= 2 && !off(a, rim.points.front()) && !off(b, rim.points.back()))
        break;
      rim = {};
    }
  if (rim.at.empty() && !BRep_Tool::Degenerated(edge)) {
    const BRepAdaptor_Curve curve(edge);
    const GCPnts_TangentialDeflection points(curve, angle_, deflection_, 2);
    for (int i = 1; i <= points.NbPoints(); ++i)
      rim.at.push_back(points.Parameter(i)), rim.points.push_back(points.Value(i));
    if (rim.points.size() >= 2 && !a.IsNull() && !b.IsNull())
      rim.points.front() = BRep_Tool::Pnt(a), rim.points.back() = BRep_Tool::Pnt(b);
  }
  known_.Bind(edge, std::move(rim));
  return known_.Find(edge);
}

Rim Rims::on(const TopoDS_Edge& edge, const TopoDS_Face& face) {
  Rim rim;
  TopLoc_Location where;
  const occ::handle<Poly_Triangulation> t = BRep_Tool::Triangulation(face, where);
  if (t.IsNull())
    return rim;
  const occ::handle<Poly_PolygonOnTriangulation> line = BRep_Tool::PolygonOnTriangulation(edge, t, where);
  if (line.IsNull() || !line->HasParameters() || line->NbNodes() < 2)
    return rim;
  const gp_Trsf to = where.Transformation();
  for (int i = 1; i <= line->NbNodes(); ++i) {
    rim.at.push_back(line->Parameter(i));
    rim.points.push_back(t->Node(line->Node(i)).Transformed(to));
  }
  if (rim.at.front() > rim.at.back())
    std::reverse(rim.at.begin(), rim.at.end()), std::reverse(rim.points.begin(), rim.points.end());
  return rim;
}

bool whole(const TopoDS_Face& face, Rims& rims) {
  TopLoc_Location where;
  const occ::handle<Poly_Triangulation> triangles = BRep_Tool::Triangulation(face, where);
  if (triangles.IsNull() || !triangles->NbTriangles())
    return false;
  const auto key = [](int a, int b) { return static_cast<uint64_t>(a) << 32 | static_cast<uint64_t>(b); };
  const auto same_place = [&](int a, int b) { return triangles->Node(a).SquareDistance(triangles->Node(b)) == 0; };
  std::vector<uint64_t> sides, rim;
  sides.reserve(static_cast<size_t>(triangles->NbTriangles()) * 3);
  double one_way = 0, other_way = 0;
  for (int t = 1; t <= triangles->NbTriangles(); ++t) {
    int v[3];
    triangles->Triangle(t).Get(v[0], v[1], v[2]);
    for (int k = 0; k < 3; ++k)
      sides.push_back(key(v[k], v[(k + 1) % 3]));
    if (triangles->HasUVNodes()) {
      const gp_Pnt2d a = triangles->UVNode(v[0]), b = triangles->UVNode(v[1]), c = triangles->UVNode(v[2]);
      const double s = cross({a.X(), a.Y()}, {b.X(), b.Y()}, {c.X(), c.Y()});
      (s > 0 ? one_way : other_way) += std::abs(s);
    }
  }
  if (std::min(one_way, other_way) > 1e-3 * (one_way + other_way))
    return false; // folded
  std::sort(sides.begin(), sides.end());
  for (TopExp_Explorer e(face.Oriented(TopAbs_FORWARD), TopAbs_EDGE); e.More(); e.Next()) {
    const TopoDS_Edge& edge = TopoDS::Edge(e.Current());
    if (!counts(edge) || BRep_Tool::Degenerated(edge))
      continue;
    const occ::handle<Poly_PolygonOnTriangulation> line = BRep_Tool::PolygonOnTriangulation(edge, triangles, where);
    if (line.IsNull())
      return false;
    for (int i = 1; i < line->NbNodes(); ++i) {
      const int a = std::min(line->Node(i), line->Node(i + 1)), b = std::max(line->Node(i), line->Node(i + 1));
      if (a != b && !same_place(a, b))
        rim.push_back(key(a, b));
    }
    // The face next to it must have the same points.
    const Rim here = Rims::on(edge, face), &there = rims.of(edge);
    if (here.points.size() != there.points.size())
      return false;
    for (size_t i = 0; i < here.points.size(); ++i)
      if (here.points[i].Distance(there.points[i]) > kSame)
        return false;
  }
  std::sort(rim.begin(), rim.end());
  size_t single = 0;
  for (size_t i = 0; i < sides.size(); ++i) {
    const int a = static_cast<int>(sides[i] >> 32), b = static_cast<int>(sides[i] & 0xffffffffu);
    if (i && sides[i] == sides[i - 1])
      return false; // two triangles on the same side of it
    if (std::binary_search(sides.begin(), sides.end(), key(b, a)) || same_place(a, b))
      continue;
    ++single;
    if (!std::binary_search(rim.begin(), rim.end(), key(std::min(a, b), std::max(a, b))))
      return false;
  }
  return single == rim.size();
}

Made face(const TopoDS_Face& any, Rims& rims, double deflection) {
  const TopoDS_Face face = TopoDS::Face(any.Oriented(TopAbs_FORWARD));
  const BRepAdaptor_Surface surface(face, false);
  std::vector<Lines> wires;
  if (!read(face, surface, rims, wires))
    return {};
  const Frame f(surface, scale_of(wires, surface), deflection);
  std::vector<Loop> loops, around; // around: once around the surface, like the rim of a pipe without a seam
  for (const Lines& lines : wires) {
    Loop loop;
    for (const Line& line : lines)
      f.go_on(loop, line.uv, line.points);
    if (loop.size() < 2)
      continue;
    const P2 gap = loop.back().at - loop.front().at;
    if ((f.turn.x > 0 && std::abs(std::abs(gap.x) - f.turn.x) < 0.01 * f.turn.x) || (f.turn.y > 0 && std::abs(std::abs(gap.y) - f.turn.y) < 0.01 * f.turn.y)) {
      around.push_back(std::move(loop));
      continue;
    }
    if (f.same(loop.back(), loop.front()))
      loop.pop_back();
    if (loop.size() >= 3)
      loops.push_back(std::move(loop));
  }
  if (!around.empty()) {
    Loop all = cut_open(std::move(around), f);
    if (all.empty())
      return {};
    loops.push_back(std::move(all));
  }
  return between(std::move(loops), f);
}

Made pair(const TopoDS_Face& one, const TopoDS_Face& two, Rims& rims, double deflection) {
  const TopoDS_Face a = TopoDS::Face(one.Oriented(TopAbs_FORWARD)), b = TopoDS::Face(two.Oriented(TopAbs_FORWARD));
  const BRepAdaptor_Surface surface(a, false), other(b, false);
  if (surface.GetType() != GeomAbs_Cylinder && surface.GetType() != GeomAbs_Cone)
    return {};
  std::vector<Lines> first, second;
  if (!read(a, surface, rims, first) || !read(b, other, rims, second) || first.size() != 1 || second.size() != 1)
    return {};
  const Frame f(surface, scale_of(first, surface), deflection);
  // What is left without the edges that both have, from one end to the other
  const auto rest = [](const Lines& mine, const Lines& theirs) {
    const auto common = [&](const Line& l) { return std::any_of(theirs.begin(), theirs.end(), [&](const Line& t) { return t.edge.IsSame(l.edge); }); };
    Lines out;
    size_t starts = 0, from = 0;
    for (size_t i = 0; i < mine.size(); ++i)
      if (common(mine[i]) && !common(mine[(i + 1) % mine.size()]))
        ++starts, from = i + 1;
    for (size_t i = 0; starts == 1 && i < mine.size() && !common(mine[(from + i) % mine.size()]); ++i)
      out.push_back(mine[(from + i) % mine.size()]);
    return out;
  };
  const Lines mine = rest(first[0], second[0]);
  Lines theirs = rest(second[0], first[0]);
  if (mine.empty() || theirs.empty())
    return {};
  const auto meet = [](const gp_Pnt& p, const gp_Pnt& q) { return p.Distance(q) <= kSame; };
  if (!meet(theirs.front().points.front(), mine.back().points.back())) {
    std::reverse(theirs.begin(), theirs.end());
    for (Line& line : theirs)
      line.turn();
  }
  if (!meet(theirs.front().points.front(), mine.back().points.back()) || !meet(theirs.back().points.back(), mine.front().points.front()))
    return {};
  Loop loop;
  for (const Line& line : mine)
    f.go_on(loop, line.uv, line.points);
  for (Line& line : theirs) {
    for (size_t i = 0; i < line.points.size(); ++i) { // where they are on the first surface
      double u = 0, v = 0;
      if (surface.GetType() == GeomAbs_Cylinder)
        ElSLib::Parameters(surface.Cylinder(), line.points[i], u, v);
      else
        ElSLib::Parameters(surface.Cone(), line.points[i], u, v);
      if (i)
        u += whole_turns(line.uv[i - 1].X(), u, surface.UPeriod());
      line.uv[i] = gp_Pnt2d(u, v);
    }
    f.go_on(loop, line.uv, line.points);
  }
  if (loop.size() < 4 || !f.same(loop.back(), loop.front()))
    return {}; // also not closed together
  loop.pop_back();
  std::vector<Loop> loops;
  loops.push_back(std::move(loop));
  Made out = between(std::move(loops), f);
  return out.folded > 0.01 * out.area ? Made{} : out;
}

} // namespace fill
