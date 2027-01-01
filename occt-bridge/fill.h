// A second way to make triangles for one face, for those that Open CASCADE leaves empty, half done or folded.
// It starts from the points that the neighbouring faces have on the common edges, so that nothing is open between them.
#pragma once

#include <NCollection_DataMap.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_List.hxx>
#include <Poly_Triangulation.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt.hxx>

#include <vector>

namespace fill {

struct Rim { // the points of an edge, in the direction of its curve
  std::vector<double> at;
  std::vector<gp_Pnt> points;
};

using Neighbours = NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>;

// The points of the edges of one part. Where no face has usable ones, they are made here, once for both faces.
class Rims {
public:
  Rims(const Neighbours& faces, double deflection, double angle) : faces_(faces), deflection_(deflection), angle_(angle) {}
  const Rim& of(const TopoDS_Edge& edge);
  static Rim on(const TopoDS_Edge& edge, const TopoDS_Face& face); // those that this face has

private:
  const Neighbours& faces_;
  double deflection_, angle_;
  NCollection_DataMap<TopoDS_Shape, Rim, TopTools_ShapeMapHasher> known_;
};

// Do the triangles that the face has reach all its edges and nothing else, without folds and with the right points?
bool whole(const TopoDS_Face& face, Rims& rims);

struct Made {
  occ::handle<Poly_Triangulation> triangles; // null: not possible; without triangles: nothing is open between the edges
  double area = 0, rim = 0, folded = 0;      // rim: the length of all edges, folded: what lies on other triangles
  bool reversed = false; // the edges go round the other way than the face says: its neighbours follow the edges
};

// The points include the location of the face.
Made face(const TopoDS_Face& face, Rims& rims, double deflection);

// Some programs divide a strip that winds around a cylinder, like the top of a thread, into two faces of which each goes
// once around and is open at its other side. Only both together enclose something. The triangles are on the first one.
Made pair(const TopoDS_Face& a, const TopoDS_Face& b, Rims& rims, double deflection);

} // namespace fill
