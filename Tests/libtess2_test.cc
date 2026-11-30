#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <set>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "tesselator.h"

namespace {

constexpr int kComponentCount = 2;
constexpr int kNumTriangleVertices = 3;
constexpr float kAreaEps = 1e-5f;

struct Vector2f {
  float x;
  float y;
};

void* HeapAlloc(void* user_data, unsigned int size) { return malloc(size); }
void* HeapRealloc(void* user_data, void* ptr, unsigned int size) {
  return realloc(ptr, size);
}
void HeapFree(void* user_data, void* ptr) { free(ptr); }

// Adds a polygon with a hole to the tessellator.
//
// a = outer loop
// b = inner loop
// x = interior
// o = exterior
//
// +aaaaaaaaaaaaaa+
// a xx | xx | xx a
// a xx | xx | xx a
// a----+bbbb+----a
// a xx b oo b xx a
// a xx b oo b xx a
// a----+bbbb+----a
// a xx | xx | xx a
// a xx | xx | xx a
// +aaaaaaaaaaaaaa+
//
// This should tessellate to 8 triangles.
void AddPolygonWithHole(TESStesselator* tess) {
  std::vector<Vector2f> outer_loop = {
      {0, 0},
      {3, 0},
      {3, 3},
      {0, 3},
  };
  std::vector<Vector2f> inner_hole = {
      {1, 1},
      {2, 1},
      {2, 2},
      {1, 2},
  };

  tessSetOption(tess, TESS_REVERSE_CONTOURS, 0);
  tessAddContour(tess, kComponentCount, outer_loop.data(),
                 kComponentCount * sizeof(TESSreal), outer_loop.size());
  tessSetOption(tess, TESS_REVERSE_CONTOURS, 1);
  tessAddContour(tess, kComponentCount, inner_hole.data(),
                 kComponentCount * sizeof(TESSreal), inner_hole.size());
}

// Outer rectangle (0,0)-(6,5) with two disjoint 1x1 holes. The filled area is
// 30 - 2 = 28.
void AddPolygonWithTwoHoles(TESStesselator* tess) {
  std::vector<Vector2f> outer_loop = {
      {0, 0}, {6, 0}, {6, 5}, {0, 5},
  };
  std::vector<Vector2f> first_hole = {
      {1, 1}, {2, 1}, {2, 2}, {1, 2},
  };
  std::vector<Vector2f> second_hole = {
      {4, 3}, {5, 3}, {5, 4}, {4, 4},
  };

  tessSetOption(tess, TESS_REVERSE_CONTOURS, 0);
  tessAddContour(tess, kComponentCount, outer_loop.data(),
                 kComponentCount * sizeof(TESSreal), outer_loop.size());
  tessSetOption(tess, TESS_REVERSE_CONTOURS, 1);
  tessAddContour(tess, kComponentCount, first_hole.data(),
                 kComponentCount * sizeof(TESSreal), first_hole.size());
  tessAddContour(tess, kComponentCount, second_hole.data(),
                 kComponentCount * sizeof(TESSreal), second_hole.size());
}

void AddPolyline(TESStesselator* tess, const std::vector<Vector2f>& polyline) {
  tessAddContour(tess, kComponentCount, polyline.data(),
                 kComponentCount * sizeof(TESSreal), polyline.size());
}

class Libtess2Test : public testing::Test {
 protected:
  Libtess2Test(TESSalloc* alloc) { tess = tessNewTess(alloc); }

  Libtess2Test() : Libtess2Test(nullptr) {}

  ~Libtess2Test() {
    if (tess != nullptr) {
      tessDeleteTess(tess);
    }
  }

  void SetUp() override { ASSERT_NE(tess, nullptr); }

  TESStesselator* tess;
};

static TESSalloc custom_alloc{
    HeapAlloc,
    HeapRealloc,
    HeapFree,
    /*user_data=*/nullptr,
    /*meshEdgeBucketSize=*/512,
    /*meshVertexBucketSize=*/512,
    /*meshFaceBucketSize=*/256,
    /*dictNodeBucketSize=*/512,
    /*regionBucketSize=*/256,
    /*extraVertices=*/0,
};

class Libtess2CustomAllocTest : public Libtess2Test {
 protected:
  Libtess2CustomAllocTest() : Libtess2Test(&custom_alloc) {}
};

// Tests that tessellation succeeds when the default allocator is used.
TEST_F(Libtess2Test, DefaultAllocSuccess) {
  // Add the polygon and tessellate it.
  AddPolygonWithHole(tess);
  EXPECT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);

  // It should take 8 triangles to represent the polygon with the hole.
  EXPECT_EQ(tessGetElementCount(tess), 8);
}

TEST_F(Libtess2CustomAllocTest, CustomAllocSuccess) {
  // Add the polygon and tessellate it.
  AddPolygonWithHole(tess);
  EXPECT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);

  // It should take 8 triangles to represent the polygon with the hole.
  EXPECT_EQ(tessGetElementCount(tess), 8);
}

TEST_F(Libtess2Test, EmptyPolyline) {
  AddPolyline(tess, {});
  EXPECT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
  EXPECT_EQ(tessGetElementCount(tess), 0);
}

TEST_F(Libtess2Test, SingleLine) {
  AddPolyline(tess, {{0, 0}, {0, 1}});
  EXPECT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
  EXPECT_EQ(tessGetElementCount(tess), 0);
}

TEST_F(Libtess2Test, SingleTriangle) {
  AddPolyline(tess, {{0, 0}, {0, 1}, {1, 0}});
  EXPECT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
  EXPECT_EQ(tessGetElementCount(tess), 1);
}

TEST_F(Libtess2Test, UnitQuad) {
  AddPolyline(tess, {{0, 0}, {0, 1}, {1, 1}, {1, 0}});
  EXPECT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
  EXPECT_EQ(tessGetElementCount(tess), 2);
}

TEST_F(Libtess2Test, GetStatusInvalidInput) {
  AddPolyline(tess, {{-2e+37f, 0.f}, {0, 5}, {1e37f, -5}});
  EXPECT_EQ(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
  EXPECT_EQ(tessGetStatus(tess), TESS_STATUS_INVALID_INPUT);
}

TEST_F(Libtess2Test, GetStatusOk) {
  AddPolyline(tess, {{0, 0}, {0, 1}, {1, 1}, {1, 0}});
  EXPECT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
  EXPECT_EQ(tessGetStatus(tess), TESS_STATUS_OK);
}

TEST_F(Libtess2Test, FloatOverflowQuad) {
  constexpr float kFloatMin = std::numeric_limits<float>::min();
  constexpr float kFloatMax = std::numeric_limits<float>::max();

  // Add the polygon and tessellate it.
  AddPolyline(tess, {{kFloatMin, kFloatMin},
                     {kFloatMin, kFloatMax},
                     {kFloatMax, kFloatMax},
                     {kFloatMax, kFloatMin}});
  EXPECT_EQ(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
}

TEST_F(Libtess2Test, SingularityQuad) {
  AddPolyline(tess, {{0, 0}, {0, 0}, {0, 0}, {0, 0}});
  EXPECT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
  EXPECT_EQ(tessGetElementCount(tess), 0);
}

TEST_F(Libtess2Test, DegenerateQuad) {
  // A quad that's extremely close to a giant triangle, with an extra sliver.
  // Caused a segfault previously.
  AddPolyline(tess, {{0.f, 3.40282347e+38f},
                     {0.64113313f, -1.f},
                     {-0.f, -0.f},
                     {-3.40282347e+38f, 1.f}});
  EXPECT_EQ(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
}

TEST_F(Libtess2Test, WidthOverflowsTri) {
  AddPolyline(tess, {{-2e+38f, 0}, {0, 0}, {2e+38f, -1}});
  EXPECT_EQ(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
}

TEST_F(Libtess2Test, HeightOverflowsTri) {
  AddPolyline(tess, {{0, 0}, {0, 2e+38f}, {-1, -2e+38f}});
  EXPECT_EQ(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
}

TEST_F(Libtess2Test, AreaOverflowsTri) {
  AddPolyline(tess, {{-2e+37f, 0.f}, {0, 5}, {1e37f, -5}});
  EXPECT_EQ(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
}

TEST_F(Libtess2Test, NanQuad) {
  AddPolyline(tess, {{std::nanf(""), std::nanf("")},
                     {std::nanf(""), std::nanf("")},
                     {std::nanf(""), std::nanf("")},
                     {std::nanf(""), std::nanf("")}});
  EXPECT_EQ(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
  EXPECT_EQ(tessGetElementCount(tess), 0);
}

TEST_F(Libtess2Test, AvoidsCrashWhileFindingIntersection) {
  // Previously, this failed an assert while finding an intersection because
  // that fell back to taking a midpoint between two coordinates in a way that
  // could get the wrong answer because of the sum overflowing max float.
  AddPolyline(tess, {{-1.f, 0.f},
                     {0.868218958f, 0.f},
                     {0.902460039f, 0.0649746507f},
                     {-0.f, 0.854620099f},
                     {-1.f, 0.784999669f},
                     {0.f, 0.f},
                     {-1.f, 1.f},
                     {1.f, 1.f},
                     {0.f, -1.f},
                     {3.40282347e+38f, 3.40282347e+38f},
                     {-1.f, -1.f},
                     {-0.f, 0.442898333f},
                     {0.33078745f, -0.f},
                     {-0.f, 1.f},
                     {-1.f, 0.f},
                     {1.f, -0.f},
                     {0.f, 0.186138511f},
                     {0.212649569f, 0.886535764f},
                     {1.f, 0.34795785f},
                     {0.f, 0.788870096f},
                     {0.853441715f, -1.f},
                     {-1.f, 1.f},
                     {1.f, -0.994903505f},
                     {1.f, 0.105880626f},
                     {3.40282347e+38f, 3.40282347e+38f},
                     {-1.f, 3.40282347e+38f},
                     {-0.f, 0.34419331f},
                     {1.f, 1.f}});
  EXPECT_EQ(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
}

TEST_F(Libtess2Test, AvoidsCrashInAddRightEdges) {
  AddPolyline(tess, {{{-0.5f, 1.f},
                      {3.40282347e+38f, 0.f},
                      {0.349171013f, 1.f},
                      {1.f, 0.f},
                      {1.f, -0.f},
                      {0.594775498f, -0.f},
                      {0.f, -0.f},
                      {-0.f, 1.f},
                      {0.f, 1.f},
                      {2.20929384f, 1.f},
                      {1.f, 1.f},
                      {-0.f, -0.f},
                      {3.40282347e+38f, -0.f},
                      {-1.f, 0.f},
                      {1.70141173e+38f, 0.391036272f},
                      {3.40282347e+38f, 0.371295959f},
                      {3.40282347e+38f, -0.f},
                      {0.f, 0.234747186f},
                      {-1.f, 1.f},
                      {-1.f, -0.f},
                      {3.40282347e+38f, 1.f},
                      {-0.f, -0.f},
                      {3.40282347e+38f, 1.f},
                      {0.434241712f, 0.f},
                      {1.f, 0.211511821f},
                      {3.40282347e+38f, 1.f}}});
  EXPECT_EQ(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
}

// ---------------------------------------------------------------------------
// Connected-polygon mesh tests.
//
// A TESS_CONNECTED_POLYGONS element stores polySize vertex indices followed by
// polySize neighbour indices. Slot i of the neighbour block therefore belongs
// to the directed edge vertex[i] -> vertex[(i+1) % faceSize] of the face:
//
//   * TESS_UNDEF means that directed edge lies on a region boundary;
//   * anything else is the index of the face on the other side, and the
//     neighbour's reverse directed edge must point back at this exact slot.
//
// Unused fixed-length slots (faces with fewer than polySize vertices) use the
// very same TESS_UNDEF value. The helpers below parse that layout and verify
// the slot-to-edge correspondence geometrically, instead of trusting face
// counts or total area.
// ---------------------------------------------------------------------------

struct ConnectedMesh {
  int poly_size = 0;
  std::vector<Vector2f> vertices;
  // Per face: the vertex indices of its directed edges (CCW order).
  std::vector<std::vector<TESSindex>> face_vertices;
  // Per face, one neighbour entry per directed edge (TESS_UNDEF on boundary).
  std::vector<std::vector<TESSindex>> face_neighbours;
};

// A directed half-edge identified by the face it belongs to and the slot of
// its origin vertex inside that face.
struct FaceSlot {
  int face;
  int slot;
};

float EdgeLengthSquared(const Vector2f& a, const Vector2f& b) {
  const float dx = a.x - b.x;
  const float dy = a.y - b.y;
  return dx * dx + dy * dy;
}

// Twice the signed area of a polygon (positive for CCW loops).
double SignedArea2(const std::vector<Vector2f>& points,
                   const std::vector<TESSindex>& loop) {
  double area2 = 0.0;
  for (int i = 0; i < static_cast<int>(loop.size()); ++i) {
    const Vector2f& a = points[loop[i]];
    const Vector2f& b = points[loop[(i + 1) % loop.size()]];
    area2 += static_cast<double>(a.x) * b.y - static_cast<double>(b.x) * a.y;
  }
  return area2;
}

// Parses TESS_CONNECTED_POLYGONS output and checks the bookkeeping that any
// well-formed result must satisfy. Returns an empty string on success,
// otherwise a description of the first violation found.
std::string ParseAndCheckStructure(const ConnectedMesh& mesh) {
  const int face_count = static_cast<int>(mesh.face_vertices.size());
  for (int f = 0; f < face_count; ++f) {
    const auto& verts = mesh.face_vertices[f];
    const auto& neighbours = mesh.face_neighbours[f];
    if (verts.empty() || verts.size() > static_cast<size_t>(mesh.poly_size))
      return "face has invalid vertex count";
    if (neighbours.size() != verts.size())
      return "neighbour block does not line up with face edges";

    for (int slot = 0; slot < mesh.poly_size; ++slot) {
      const bool unused_slot = slot >= static_cast<int>(verts.size());
      // Unused fixed-length slots and boundary edges share TESS_UNDEF. The
      // vertex and neighbour blocks must become undefined at the same slot.
      if (unused_slot) {
        if (slot < static_cast<int>(neighbours.size()) &&
            neighbours[slot] != TESS_UNDEF)
          return "unused neighbour slot is not TESS_UNDEF";
        continue;
      }
      if (verts[slot] == TESS_UNDEF)
        return "vertex slot inside a face is TESS_UNDEF";
      if (verts[slot] < 0 ||
          verts[slot] >= static_cast<TESSindex>(mesh.vertices.size()))
        return "face references an out-of-range vertex";
      const TESSindex neighbour = neighbours[slot];
      if (neighbour != TESS_UNDEF &&
          (neighbour < 0 || neighbour >= face_count))
        return "neighbour index out of range";
    }

    if (verts.size() < 3) return "face has fewer than three vertices";
    for (int slot = 0; slot < static_cast<int>(verts.size()); ++slot) {
      if (verts[slot] == verts[(slot + 1) % verts.size()])
        return "face contains a zero-length edge";
    }
  }
  return "";
}

// Verifies that every neighbour entry corresponds to the geometrically reverse
// directed edge of the neighbour face. This is the check that fails when the
// neighbour block is shifted by one slot even though every pair of faces still
// references each other and the summed area is unchanged.
std::string CheckNeighbourEdgeCorrespondence(const ConnectedMesh& mesh) {
  for (int f = 0; f < static_cast<int>(mesh.face_vertices.size()); ++f) {
    const auto& verts = mesh.face_vertices[f];
    for (int slot = 0; slot < static_cast<int>(verts.size()); ++slot) {
      const TESSindex neighbour = mesh.face_neighbours[f][slot];
      const TESSindex org = verts[slot];
      const TESSindex dst = verts[(slot + 1) % verts.size()];
      if (neighbour == TESS_UNDEF) continue;

      const auto& neighbour_verts = mesh.face_vertices[neighbour];
      bool found_reverse = false;
      int reverse_slot = -1;
      for (int n_slot = 0;
           n_slot < static_cast<int>(neighbour_verts.size()); ++n_slot) {
        if (neighbour_verts[n_slot] == dst &&
            neighbour_verts[(n_slot + 1) % neighbour_verts.size()] == org) {
          found_reverse = true;
          reverse_slot = n_slot;
          break;
        }
      }
      if (!found_reverse)
        return "neighbour face does not contain the reverse directed edge";

      // The neighbour's reverse-edge slot must point straight back at this
      // face, proving the two blocks are aligned rather than merely symmetric.
      if (mesh.face_neighbours[neighbour][reverse_slot] != f)
        return "neighbour does not reference the face through the reverse edge";
    }
  }
  return "";
}

// Returns the directed boundary edges (slots whose neighbour is TESS_UNDEF).
std::vector<FaceSlot> BoundarySlots(const ConnectedMesh& mesh) {
  std::vector<FaceSlot> boundary;
  for (int f = 0; f < static_cast<int>(mesh.face_vertices.size()); ++f) {
    for (int slot = 0;
         slot < static_cast<int>(mesh.face_vertices[f].size()); ++slot) {
      if (mesh.face_neighbours[f][slot] == TESS_UNDEF)
        boundary.push_back({f, slot});
    }
  }
  return boundary;
}

using DirectedEdge = std::pair<TESSindex, TESSindex>;

// Walks the TESS_UNDEF slots into closed directed loops by chaining edges
// through their shared vertices, restarting whenever a loop closes. Each
// returned loop is a list of vertex indices. A malformed boundary (a reused or
// dangling edge) yields an empty result.
std::vector<std::vector<TESSindex>> WalkBoundaryLoops(
    const ConnectedMesh& mesh) {
  std::map<TESSindex, DirectedEdge> outgoing;
  std::set<DirectedEdge> unvisited;
  for (const FaceSlot& fs : BoundarySlots(mesh)) {
    const auto& verts = mesh.face_vertices[fs.face];
    const DirectedEdge edge = {
        verts[fs.slot],
        verts[(fs.slot + 1) % verts.size()]};
    outgoing.emplace(edge.first, edge);
    unvisited.insert(edge);
  }

  std::vector<std::vector<TESSindex>> loops;
  while (!unvisited.empty()) {
    const DirectedEdge start = *unvisited.begin();
    std::vector<TESSindex> loop;
    DirectedEdge edge = start;
    do {
      if (unvisited.erase(edge) == 0)
        return {};  // Edge reused before the loop closed: malformed topology.
      loop.push_back(edge.first);
      auto next = outgoing.find(edge.second);
      if (next == outgoing.end()) return {};
      edge = next->second;
    } while (edge != start);
    loops.push_back(loop);
  }
  return loops;
}

// Undirected geometric edge, keyed by coordinates so meshes with independent
// vertex numbering (triangle output vs. merged-convex output) can be compared.
using CoordinateEdge = std::pair<std::pair<float, float>,
                                 std::pair<float, float>>;

CoordinateEdge MakeCoordinateEdge(const Vector2f& a, const Vector2f& b) {
  auto key_a = std::make_pair(a.x, a.y);
  auto key_b = std::make_pair(b.x, b.y);
  return key_a < key_b ? std::make_pair(key_a, key_b)
                       : std::make_pair(key_b, key_a);
}

std::set<CoordinateEdge> BoundaryCoordinateEdges(
    const ConnectedMesh& mesh) {
  std::set<CoordinateEdge> edges;
  for (const FaceSlot& fs : BoundarySlots(mesh)) {
    const auto& verts = mesh.face_vertices[fs.face];
    edges.insert(MakeCoordinateEdge(
        mesh.vertices[verts[fs.slot]],
        mesh.vertices[verts[(fs.slot + 1) % verts.size()]]));
  }
  return edges;
}

ConnectedMesh ReadConnectedMesh(TESStesselator* tessellator, int poly_size) {
  ConnectedMesh mesh;
  mesh.poly_size = poly_size;
  const int vertex_count = tessGetVertexCount(tessellator);
  const TESSreal* coords = tessGetVertices(tessellator);
  mesh.vertices.reserve(vertex_count);
  for (int v = 0; v < vertex_count; ++v) {
    mesh.vertices.push_back({coords[v * 2], coords[v * 2 + 1]});
  }

  const int face_count = tessGetElementCount(tessellator);
  const TESSindex* elements = tessGetElements(tessellator);
  for (int f = 0; f < face_count; ++f) {
    const TESSindex* element =
        &elements[static_cast<size_t>(f) * poly_size * 2];
    std::vector<TESSindex> verts;
    std::vector<TESSindex> neighbours;
    for (int slot = 0; slot < poly_size; ++slot) {
      if (element[slot] == TESS_UNDEF) break;
      verts.push_back(element[slot]);
      neighbours.push_back(element[poly_size + slot]);
    }
    mesh.face_vertices.push_back(std::move(verts));
    mesh.face_neighbours.push_back(std::move(neighbours));
  }
  return mesh;
}

double TotalFaceArea2(const ConnectedMesh& mesh) {
  double total = 0.0;
  for (const auto& face : mesh.face_vertices)
    total += SignedArea2(mesh.vertices, face);
  return total;
}

// Runs every structural, adjacency-alignment and topology check against a
// connected-polygon mesh and reports the first failure as a gtest failure.
void ExpectValidConnectedMesh(const ConnectedMesh& mesh,
                              int expected_outer_loop_count,
                              int expected_hole_loop_count,
                              double expected_area) {
  EXPECT_EQ(ParseAndCheckStructure(mesh), "");
  EXPECT_EQ(CheckNeighbourEdgeCorrespondence(mesh), "");

  const auto loops = WalkBoundaryLoops(mesh);
  ASSERT_FALSE(loops.empty());
  int outer_loops = 0;
  int hole_loops = 0;
  for (const auto& loop : loops) {
    ASSERT_GE(loop.size(), 3u);
    const double area2 = SignedArea2(mesh.vertices, loop);
    if (area2 > 0.0) {
      ++outer_loops;
    } else {
      ++hole_loops;
      // Hole boundaries are walked clockwise around the filled region.
      EXPECT_LT(area2, 0.0);
    }
    for (int i = 0; i < static_cast<int>(loop.size()); ++i) {
      const Vector2f& a = mesh.vertices[loop[i]];
      const Vector2f& b = mesh.vertices[loop[(i + 1) % loop.size()]];
      EXPECT_GT(EdgeLengthSquared(a, b), 0.0f);
    }
  }
  EXPECT_EQ(outer_loops, expected_outer_loop_count);
  EXPECT_EQ(hole_loops, expected_hole_loop_count);

  // Interior edges appear twice (once per side), boundary edges once: the
  // directed-edge count must match the faces' edge totals exactly.
  size_t boundary_edge_count = BoundarySlots(mesh).size();
  size_t all_edge_count = 0;
  for (const auto& face : mesh.face_vertices) all_edge_count += face.size();
  size_t interior_edge_count = all_edge_count - boundary_edge_count;
  EXPECT_EQ(interior_edge_count % 2, 0u);

  EXPECT_NEAR(TotalFaceArea2(mesh), 2.0 * expected_area, kAreaEps);
}

// TESS_CONNECTED_POLYGONS with triangles: every neighbour slot must identify
// the face across the exact reverse directed edge, and the hole boundary must
// be recoverable from the TESS_UNDEF slots.
TEST_F(Libtess2Test, ConnectedPolygonsHoleTriangleAdjacency) {
  AddPolygonWithHole(tess);
  ASSERT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE,
                          TESS_CONNECTED_POLYGONS, kNumTriangleVertices,
                          kComponentCount, nullptr),
            0);

  const ConnectedMesh mesh = ReadConnectedMesh(tess, kNumTriangleVertices);
  EXPECT_EQ(mesh.face_vertices.size(), 8u);
  ExpectValidConnectedMesh(mesh, /*expected_outer_loop_count=*/1,
                           /*expected_hole_loop_count=*/1,
                           /*expected_area=*/8.0);
}

// After convex-face merging the same region is emitted as fewer, larger faces
// with unused fixed-length slots. The slot-to-edge correspondence and the
// recovered outer/hole boundaries must still hold.
TEST_F(Libtess2Test, ConnectedPolygonsHoleMergedConvexFaces) {
  constexpr int kPolySize = 5;
  AddPolygonWithHole(tess);
  ASSERT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE,
                          TESS_CONNECTED_POLYGONS, kPolySize,
                          kComponentCount, nullptr),
            0);

  const ConnectedMesh mesh = ReadConnectedMesh(tess, kPolySize);
  // Merging the 8 triangles of the square-with-hole shape yields 4 quads.
  EXPECT_LT(mesh.face_vertices.size(), 8u);
  EXPECT_TRUE(std::all_of(mesh.face_vertices.begin(),
                          mesh.face_vertices.end(),
                          [](const std::vector<TESSindex>& face) {
                            return face.size() < 5u;
                          }));

  // TESS_UNDEF plays two roles in the fixed-length element record: a vertex
  // slot past the end of a short polygon, and a neighbour slot whose directed
  // edge lies on a boundary. Both blocks must use that single sentinel value,
  // while boundary markers may legitimately appear inside the face's own edge
  // range.
  const TESSindex* elements = tessGetElements(tess);
  for (int f = 0; f < tessGetElementCount(tess); ++f) {
    const TESSindex* element =
        &elements[static_cast<size_t>(f) * kPolySize * 2];
    bool face_ended = false;
    for (int slot = 0; slot < kPolySize; ++slot) {
      if (element[slot] == TESS_UNDEF) face_ended = true;
      if (face_ended) {
        // Once the polygon ends, every remaining slot in both blocks is the
        // shared unused-slot sentinel.
        EXPECT_EQ(element[slot], TESS_UNDEF);
        EXPECT_EQ(element[kPolySize + slot], TESS_UNDEF);
      } else {
        // Inside the face every neighbour value is either another face or the
        // same sentinel marking a boundary directed edge.
        const TESSindex neighbour = element[kPolySize + slot];
        EXPECT_TRUE(neighbour == TESS_UNDEF ||
                    (neighbour >= 0 && neighbour < tessGetElementCount(tess)));
      }
    }
  }

  ExpectValidConnectedMesh(mesh, /*expected_outer_loop_count=*/1,
                           /*expected_hole_loop_count=*/1,
                           /*expected_area=*/8.0);
}

// Triangle output and merged-convex output may number faces and vertices
// differently; the boundary recovered from both sides of every shared edge
// must nevertheless enclose identical outer and hole polygons.
TEST_F(Libtess2Test, TriangleAndConvexOutputsShareBoundaryGeometry) {
  AddPolygonWithHole(tess);
  ASSERT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE,
                          TESS_CONNECTED_POLYGONS, kNumTriangleVertices,
                          kComponentCount, nullptr),
            0);
  const ConnectedMesh triangle_mesh =
      ReadConnectedMesh(tess, kNumTriangleVertices);

  TESStesselator* merged_tess = tessNewTess(nullptr);
  ASSERT_NE(merged_tess, nullptr);
  AddPolygonWithHole(merged_tess);
  ASSERT_NE(tessTesselate(merged_tess, TESS_WINDING_POSITIVE,
                          TESS_CONNECTED_POLYGONS, /*polySize=*/5,
                          kComponentCount, nullptr),
            0);
  const ConnectedMesh convex_mesh = ReadConnectedMesh(merged_tess, 5);
  tessDeleteTess(merged_tess);

  ExpectValidConnectedMesh(triangle_mesh, 1, 1, 8.0);
  ExpectValidConnectedMesh(convex_mesh, 1, 1, 8.0);

  // Different internal subdivisions, identical boundary geometry.
  EXPECT_EQ(BoundaryCoordinateEdges(triangle_mesh),
            BoundaryCoordinateEdges(convex_mesh));

  // The outer square (12 units of edge) and the unit-square hole (4 units) are
  // both fully present as boundary edges.
  const auto edges = BoundaryCoordinateEdges(triangle_mesh);
  double boundary_length = 0.0;
  for (const auto& edge : edges) {
    const Vector2f a = {edge.first.first, edge.first.second};
    const Vector2f b = {edge.second.first, edge.second.second};
    boundary_length += std::sqrt(EdgeLengthSquared(a, b));
  }
  EXPECT_NEAR(boundary_length, 12.0 + 4.0, 1e-4);
}

// A shape with two holes exercises multiple independent clockwise boundary
// loops after convex merging.
TEST_F(Libtess2Test, ConnectedPolygonsTwoHolesMerged) {
  constexpr int kPolySize = 5;
  AddPolygonWithTwoHoles(tess);
  ASSERT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE,
                          TESS_CONNECTED_POLYGONS, kPolySize,
                          kComponentCount, nullptr),
            0);

  const ConnectedMesh mesh = ReadConnectedMesh(tess, kPolySize);
  ExpectValidConnectedMesh(mesh, /*expected_outer_loop_count=*/1,
                           /*expected_hole_loop_count=*/2,
                           /*expected_area=*/28.0);

  // Each hole is a unit square, so the boundary covers the 22-unit outer
  // rectangle plus 8 units of hole edges.
  const auto edges = BoundaryCoordinateEdges(mesh);
  double boundary_length = 0.0;
  for (const auto& edge : edges) {
    const Vector2f a = {edge.first.first, edge.first.second};
    const Vector2f b = {edge.second.first, edge.second.second};
    boundary_length += std::sqrt(EdgeLengthSquared(a, b));
  }
  EXPECT_NEAR(boundary_length, 22.0 + 8.0, 1e-4);
}

// Rotates the neighbour block of every face by one slot. Every face pair still
// references each other and the geometry/area is untouched, yet the neighbour
// entries no longer sit on the directed edges they describe -- the adjacency
// correspondence check must reject it.
TEST_F(Libtess2Test, ShiftedNeighbourSlotsAreDetected) {
  constexpr int kPolySize = 5;
  AddPolygonWithHole(tess);
  ASSERT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE,
                          TESS_CONNECTED_POLYGONS, kPolySize,
                          kComponentCount, nullptr),
            0);
  ConnectedMesh mesh = ReadConnectedMesh(tess, kPolySize);
  ASSERT_EQ(ParseAndCheckStructure(mesh), "");
  ASSERT_EQ(CheckNeighbourEdgeCorrespondence(mesh), "");

  // Rotate each face's neighbour entries one slot around its edge cycle.
  std::vector<std::set<DirectedEdge>> original_boundary_edges;
  for (const FaceSlot& fs : BoundarySlots(mesh)) {
    const auto& verts = mesh.face_vertices[fs.face];
    if (static_cast<int>(original_boundary_edges.size()) <= fs.face)
      original_boundary_edges.resize(mesh.face_vertices.size());
    original_boundary_edges[fs.face].insert(
        {verts[fs.slot], verts[(fs.slot + 1) % verts.size()]});
  }
  for (auto& neighbours : mesh.face_neighbours) {
    if (neighbours.size() < 2) continue;
    std::rotate(neighbours.begin(), neighbours.end() - 1, neighbours.end());
  }

  // The bookkeeping stays plausible: valid indices, same faces, same area.
  EXPECT_EQ(ParseAndCheckStructure(mesh), "");
  EXPECT_NEAR(TotalFaceArea2(mesh), 2.0 * 8.0, kAreaEps);

  // But the slot-to-directed-edge correspondence is now broken: every pair of
  // faces still references each other somewhere, yet the references no longer
  // sit across the geometrically reverse edge. This is exactly the off-by-one
  // adjacency layout the test exists to catch.
  EXPECT_NE(CheckNeighbourEdgeCorrespondence(mesh), "");

  // The boundary TESS_UNDEF markers have also moved onto different directed
  // edges: the recovered boundary no longer matches the true outer/hole loops.
  bool boundary_changed = false;
  for (int f = 0; f < static_cast<int>(mesh.face_vertices.size()); ++f) {
    std::set<DirectedEdge> shifted_boundary;
    for (int slot = 0;
         slot < static_cast<int>(mesh.face_vertices[f].size()); ++slot) {
      if (mesh.face_neighbours[f][slot] != TESS_UNDEF) continue;
      const auto& verts = mesh.face_vertices[f];
      shifted_boundary.insert(
          {verts[slot], verts[(slot + 1) % verts.size()]});
    }
    if (shifted_boundary != original_boundary_edges[f]) boundary_changed = true;
  }
  EXPECT_TRUE(boundary_changed);
}

// Plain TESS_POLYGONS output has no neighbour block: unused polygon slots still
// use the shared TESS_UNDEF sentinel, which consumers rely on to find the end
// of a short polygon.
TEST_F(Libtess2Test, PolygonOutputUnusedSlotsUseSharedSentinel) {
  constexpr int kPolySize = 5;
  AddPolygonWithHole(tess);
  ASSERT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kPolySize, kComponentCount, nullptr),
            0);

  const TESSindex* elements = tessGetElements(tess);
  bool saw_short_polygon = false;
  for (int f = 0; f < tessGetElementCount(tess); ++f) {
    const TESSindex* polygon =
        &elements[static_cast<size_t>(f) * kPolySize];
    bool reached_end = false;
    for (int slot = 0; slot < kPolySize; ++slot) {
      if (polygon[slot] == TESS_UNDEF) {
        reached_end = true;
        // Everything after the first sentinel must be the same sentinel.
        for (int tail = slot; tail < kPolySize; ++tail)
          EXPECT_EQ(polygon[tail], TESS_UNDEF);
        break;
      }
    }
    if (reached_end) saw_short_polygon = true;
  }
  EXPECT_TRUE(saw_short_polygon);
}

}  // namespace
