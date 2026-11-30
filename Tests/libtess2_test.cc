#include <algorithm>
#include <array>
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

// ===========================================================================
// Constrained Delaunay edge-flip local criterion regression tests.
//
// The CDT pass (tessMeshRefineDelaunay) pops each internal edge and calls
// tesedgeIsLocallyDelaunay(), an in-circle predicate: the edge is kept when
// the opposite vertex is strictly outside the circumcircle and flipped
// otherwise. Only internal edges (edges with an "inside" face on both sides)
// may be flipped, so a boundary or constraint edge can never disappear, and
// flips must preserve the geometric cover and remain locally consistent with
// the reported face adjacency.
//
// These tests drive only the public API and re-derive every expectation from
// the input coordinates with an independent double-precision in-circle
// predicate, so the flip decision is checked against geometry rather than
// against a hard-coded index dump.
// ===========================================================================

namespace {

using Point2d = std::pair<double, double>;
using InputEdge = std::pair<int, int>;

InputEdge MakeEdge(int a, int b) {
  return a < b ? InputEdge(a, b) : InputEdge(b, a);
}

// Independent in-circle predicate evaluated in double precision.
// For a counter-clockwise triangle (a, b, c), a positive result means that d
// lies strictly inside the circumcircle of (a, b, c), i.e. the diagonal of
// the quadrilateral opposite d is not locally Delaunay and must be flipped.
double InCircle(const Point2d& d, const Point2d& a, const Point2d& b,
                const Point2d& c) {
  const double adx = a.first - d.first;
  const double ady = a.second - d.second;
  const double bdx = b.first - d.first;
  const double bdy = b.second - d.second;
  const double cdx = c.first - d.first;
  const double cdy = c.second - d.second;
  const double ab_det = adx * bdy - bdx * ady;
  const double bc_det = bdx * cdy - cdx * bdy;
  const double ca_det = cdx * ady - adx * cdy;
  const double a_lift = adx * adx + ady * ady;
  const double b_lift = bdx * bdx + bdy * bdy;
  const double c_lift = cdx * cdx + cdy * cdy;
  return a_lift * bc_det + b_lift * ca_det + c_lift * ab_det;
}

double SignedArea2(const Point2d& a, const Point2d& b, const Point2d& c) {
  return (b.first - a.first) * (c.second - a.second) -
         (b.second - a.second) * (c.first - a.first);
}

// A snapshot of a triangle mesh returned by the tessellator, expressed in
// input-contour vertex indices (tessGetVertexIndices maps output vertices
// back to the indices assigned in tessAddContour order).
struct TriangleMesh {
  bool ok = false;
  // Coordinates looked up by input-contour vertex index. The tests use a
  // single intersection-free contour, so every input index is represented.
  std::vector<Point2d> input_points;
  // Each triangle is three input-contour vertex indices.
  std::vector<std::array<int, 3>> triangles;
  // For each triangle, the neighbour face index per edge (or TESS_UNDEF);
  // neighbour[k] is the face across the edge from triangle[k] to
  // triangle[(k+1) % 3].
  std::vector<std::array<int, 3>> neighbors;
};

class ConstrainedDelaunayTest : public Libtess2Test {
 protected:
  // Tessellates a single contour as triangles. When |connected| is true the
  // output is requested as TESS_CONNECTED_POLYGONS so the neighbour table is
  // populated; otherwise plain TESS_POLYGONS is used.
  TriangleMesh Tessellate(const std::vector<Vector2f>& contour,
                          bool constrained_delaunay,
                          bool connected = true) {
    if (constrained_delaunay) {
      tessSetOption(tess, TESS_CONSTRAINED_DELAUNAY_TRIANGULATION, 1);
    }
    AddPolyline(tess, contour);
    const int element_type =
        connected ? TESS_CONNECTED_POLYGONS : TESS_POLYGONS;
    TriangleMesh mesh;
    mesh.input_points.reserve(contour.size());
    for (const Vector2f& point : contour) {
      mesh.input_points.push_back(
          {static_cast<double>(point.x), static_cast<double>(point.y)});
    }
    mesh.ok = tessTesselate(tess, TESS_WINDING_POSITIVE, element_type,
                            kNumTriangleVertices, kComponentCount,
                            nullptr) != 0;
    if (!mesh.ok) {
      return mesh;
    }

    const int vertex_count = tessGetVertexCount(tess);
    const TESSindex* vertex_indices = tessGetVertexIndices(tess);
    for (int i = 0; i < vertex_count; ++i) {
      // The tests use simple contours without intersections, so every output
      // vertex must map back to a defined input vertex.
      EXPECT_NE(vertex_indices[i], TESS_UNDEF);
    }

    const int face_count = tessGetElementCount(tess);
    const int stride = connected ? 2 * kNumTriangleVertices
                                 : kNumTriangleVertices;
    const TESSindex* elements = tessGetElements(tess);
    mesh.triangles.resize(face_count);
    mesh.neighbors.resize(face_count);
    for (int face = 0; face < face_count; ++face) {
      const TESSindex* element = elements + face * stride;
      for (int k = 0; k < kNumTriangleVertices; ++k) {
        if (element[k] == TESS_UNDEF) {
          ADD_FAILURE();
          return mesh;
        }
        mesh.triangles[face][k] = vertex_indices[element[k]];
        mesh.neighbors[face][k] =
            connected ? element[kNumTriangleVertices + k] : TESS_UNDEF;
      }
    }
    return mesh;
  }

  // All undirected edges used by the triangles, each mapped to the faces that
  // share it (one face for a boundary edge, two for an internal edge).
  std::map<InputEdge, std::vector<int>> EdgeFaces(
      const TriangleMesh& mesh) const {
    std::map<InputEdge, std::vector<int>> edge_faces;
    for (int face = 0; face < static_cast<int>(mesh.triangles.size());
         ++face) {
      const auto& triangle = mesh.triangles[face];
      for (int k = 0; k < kNumTriangleVertices; ++k) {
        edge_faces[MakeEdge(triangle[k],
                            triangle[(k + 1) % kNumTriangleVertices])]
            .push_back(face);
      }
    }
    return edge_faces;
  }

  std::set<InputEdge> InternalEdges(const TriangleMesh& mesh) const {
    std::set<InputEdge> edges;
    for (const auto& entry : EdgeFaces(mesh)) {
      if (entry.second.size() == 2) {
        edges.insert(entry.first);
      }
    }
    return edges;
  }

  std::set<InputEdge> BoundaryEdges(const TriangleMesh& mesh) const {
    std::set<InputEdge> edges;
    for (const auto& entry : EdgeFaces(mesh)) {
      if (entry.second.size() == 1) {
        edges.insert(entry.first);
      }
    }
    return edges;
  }

  // The unique internal diagonal of a two-triangle quadrilateral, i.e. the
  // edge shared by both triangles.
  InputEdge SharedDiagonal(const TriangleMesh& mesh) const {
    EXPECT_EQ(mesh.triangles.size(), 2u);
    const std::set<InputEdge> internal = InternalEdges(mesh);
    EXPECT_EQ(internal.size(), 1u);
    return internal.empty() ? InputEdge(-1, -1) : *internal.begin();
  }

  // Sum of the unsigned triangle areas, which must equal the input polygon
  // area for any conforming triangulation (flips only reassign diagonals).
  // Triangle entries are input-contour indices, so coordinates are taken from
  // the input lookup rather than from the output vertex ordering.
  double TriangleAreaSum(const TriangleMesh& mesh) const {
    double total = 0.0;
    for (const auto& triangle : mesh.triangles) {
      const Point2d& a = mesh.input_points[triangle[0]];
      const Point2d& b = mesh.input_points[triangle[1]];
      const Point2d& c = mesh.input_points[triangle[2]];
      total += std::fabs(SignedArea2(a, b, c)) * 0.5;
    }
    return total;
  }

  double PolygonArea(const std::vector<Vector2f>& contour) const {
    double twice_area = 0.0;
    for (int i = 0; i < static_cast<int>(contour.size()); ++i) {
      const int j = (i + 1) % static_cast<int>(contour.size());
      twice_area += static_cast<double>(contour[i].x) * contour[j].y -
                    static_cast<double>(contour[j].x) * contour[i].y;
    }
    return std::fabs(twice_area) * 0.5;
  }

  std::set<InputEdge> ContourEdges(
      const std::vector<Vector2f>& contour) const {
    std::set<InputEdge> edges;
    for (int i = 0; i < static_cast<int>(contour.size()); ++i) {
      edges.insert(MakeEdge(i, (i + 1) % static_cast<int>(contour.size())));
    }
    return edges;
  }

  // Checks that every reported neighbour is reciprocated across the matching
  // edge of the neighbouring face, and that boundary edges report TESS_UNDEF.
  void ExpectAdjacencyIsConsistent(const TriangleMesh& mesh) const {
    const auto edge_faces = EdgeFaces(mesh);
    for (int face = 0; face < static_cast<int>(mesh.triangles.size());
         ++face) {
      const auto& triangle = mesh.triangles[face];
      for (int k = 0; k < kNumTriangleVertices; ++k) {
        const InputEdge edge =
            MakeEdge(triangle[k], triangle[(k + 1) % kNumTriangleVertices]);
        const int neighbor = mesh.neighbors[face][k];
        const auto found = edge_faces.find(edge);
        ASSERT_NE(found, edge_faces.end());
        if (found->second.size() == 1) {
          EXPECT_EQ(neighbor, TESS_UNDEF);
          continue;
        }
        ASSERT_EQ(found->second.size(), 2u);
        ASSERT_NE(neighbor, TESS_UNDEF);
        // The reported neighbour must be the other face on this edge.
        const int other = found->second[0] == face ? found->second[1]
                                                   : found->second[0];
        EXPECT_EQ(neighbor, other);
        // And that neighbour must point back at this face.
        const auto& neighbor_triangle = mesh.triangles[neighbor];
        bool points_back = false;
        for (int m = 0; m < kNumTriangleVertices; ++m) {
          if (mesh.neighbors[neighbor][m] == face &&
              MakeEdge(neighbor_triangle[m],
                       neighbor_triangle[(m + 1) % kNumTriangleVertices]) ==
                  edge) {
            points_back = true;
          }
        }
        EXPECT_TRUE(points_back);
      }
    }
  }

  void ExpectCoverageMatchesPolygon(const TriangleMesh& mesh,
                                    const std::vector<Vector2f>& contour) const {
    ASSERT_TRUE(mesh.ok);
    // For a triangulation of a simple n-gon, face count is n - 2 and the
    // internal-edge count is n - 3.
    const std::set<InputEdge> internal = InternalEdges(mesh);
    const std::set<InputEdge> boundary = BoundaryEdges(mesh);
    EXPECT_EQ(mesh.triangles.size(), contour.size() - 2);
    EXPECT_EQ(internal.size(), contour.size() - 3);
    EXPECT_EQ(boundary.size(), contour.size());
    // The boundary of the triangle union is exactly the input contour: no
    // constraint edge may have been flipped away.
    EXPECT_EQ(boundary, ContourEdges(contour));
    // Geometric cover is preserved.
    EXPECT_NEAR(TriangleAreaSum(mesh), PolygonArea(contour), 1e-6);
  }
};

// The initial sweep triangulation of this skinny convex quadrilateral uses
// the diagonal between input vertices 0 and 2. The fourth vertex (3) is
// inside the circumcircle of triangle (0, 2, 1), so the CDT pass must flip
// that diagonal to the edge (1, 3). This is the positive local-criterion
// case: a flippable internal edge is actually flipped.
TEST_F(ConstrainedDelaunayTest, FlipsIllegalDiagonalOfSkinnyQuad) {
  // Input order: A=0 (0,0), B=1 (0,1), C=2 (1,1), D=3 (0.2,0.2).
  const std::vector<Vector2f> contour = {
      {0.f, 0.f}, {0.f, 1.f}, {1.f, 1.f}, {0.2f, 0.2f}};

  const TriangleMesh baseline = Tessellate(contour, /*cdt=*/false);
  const TriangleMesh refined = Tessellate(contour, /*cdt=*/true);
  ASSERT_TRUE(baseline.ok);
  ASSERT_TRUE(refined.ok);

  const InputEdge baseline_diagonal = SharedDiagonal(baseline);
  const InputEdge refined_diagonal = SharedDiagonal(refined);
  EXPECT_EQ(baseline_diagonal, MakeEdge(0, 2));
  EXPECT_EQ(refined_diagonal, MakeEdge(1, 3));

  // Independent confirmation of the predicate: with the CCW triangle
  // (A, C, B) = (0, 2, 1), vertex D = 3 is inside its circumcircle, so the
  // A-C diagonal is illegal and B-D is the Delaunay choice.
  const Point2d a = {0.0, 0.0};
  const Point2d b = {0.0, 1.0};
  const Point2d c = {1.0, 1.0};
  const Point2d d = {0.2, 0.2};
  EXPECT_GT(SignedArea2(a, c, b), 0.0);
  EXPECT_GT(InCircle(d, a, c, b), 0.0);

  // Flipping changes only the diagonal: both meshes cover the same polygon,
  // keep every contour edge, and report self-consistent adjacency.
  ExpectCoverageMatchesPolygon(baseline, contour);
  ExpectCoverageMatchesPolygon(refined, contour);
  ExpectAdjacencyIsConsistent(baseline);
  ExpectAdjacencyIsConsistent(refined);
}

// Near-cocircular quadrilateral with the fourth vertex just inside the
// circumcircle: the non-robust float predicate must still resolve the sign
// deterministically and flip to the Delaunay diagonal. This guards the
// boundary of the in-circle test where the predicate value is tiny.
TEST_F(ConstrainedDelaunayTest, NearCocircularInsideFlipsDiagonal) {
  // A=0, B=1, C=2 lie on the unit circle; D=3 is nudged inward so the
  // in-circle value is small but strictly positive in double precision.
  const std::vector<Vector2f> contour = {
      {0.f, 0.f}, {0.f, 1.f}, {1.f, 1.f}, {0.9999f, 0.0001f}};

  const TriangleMesh baseline = Tessellate(contour, false);
  const TriangleMesh refined = Tessellate(contour, true);
  ASSERT_TRUE(baseline.ok);
  ASSERT_TRUE(refined.ok);
  EXPECT_EQ(SharedDiagonal(baseline), MakeEdge(0, 2));
  EXPECT_EQ(SharedDiagonal(refined), MakeEdge(1, 3));

  const Point2d a = {0.0, 0.0};
  const Point2d b = {0.0, 1.0};
  const Point2d c = {1.0, 1.0};
  const Point2d d = {0.9999, 0.0001};
  EXPECT_GT(InCircle(d, a, c, b), 0.0);

  ExpectCoverageMatchesPolygon(refined, contour);
  ExpectAdjacencyIsConsistent(refined);
}

// Near-cocircular quadrilateral with the fourth vertex just outside the
// circumcircle: the predicate is negative, the initial diagonal is already
// locally Delaunay and must be retained. Together with the inside variant
// this pins both sides of the zero (cocircular) decision boundary.
TEST_F(ConstrainedDelaunayTest, NearCocircularOutsideKeepsDiagonal) {
  const std::vector<Vector2f> contour = {
      {0.f, 0.f}, {0.f, 1.f}, {1.f, 1.f}, {1.0001f, -0.0001f}};

  const TriangleMesh baseline = Tessellate(contour, false);
  const TriangleMesh refined = Tessellate(contour, true);
  ASSERT_TRUE(baseline.ok);
  ASSERT_TRUE(refined.ok);
  EXPECT_EQ(SharedDiagonal(baseline), MakeEdge(0, 2));
  EXPECT_EQ(SharedDiagonal(refined), MakeEdge(0, 2));

  const Point2d a = {0.0, 0.0};
  const Point2d b = {0.0, 1.0};
  const Point2d c = {1.0, 1.0};
  const Point2d d = {1.0001, -0.0001};
  EXPECT_LT(InCircle(d, a, c, b), 0.0);

  ExpectCoverageMatchesPolygon(refined, contour);
  ExpectAdjacencyIsConsistent(refined);
}

// Single-precision mirror of the library in-circle expression, so the tests
// can pin the exact float value the non-robust predicate works with.
float InCircleFloat(const Vector2f& d, const Vector2f& a, const Vector2f& b,
                    const Vector2f& c) {
  const float adx = a.x - d.x;
  const float ady = a.y - d.y;
  const float bdx = b.x - d.x;
  const float bdy = b.y - d.y;
  const float cdx = c.x - d.x;
  const float cdy = c.y - d.y;
  const float ab_det = adx * bdy - bdx * ady;
  const float bc_det = bdx * cdy - cdx * bdy;
  const float ca_det = cdx * ady - adx * cdy;
  const float a_lift = adx * adx + ady * ady;
  const float b_lift = bdx * bdx + bdy * bdy;
  const float c_lift = cdx * cdx + cdy * cdy;
  return a_lift * bc_det + b_lift * ca_det + c_lift * ab_det;
}

// An exactly cocircular quadrilateral evaluates to an exact zero in the
// single-precision in-circle expression. tesedgeIsLocallyDelaunay keeps an
// edge only when the predicate is strictly negative, so a zero result is
// treated as "not locally Delaunay" and the diagonal IS flipped. This locks
// in the strict-inequality boundary of the non-robust predicate: cocircular
// quads are not left on the sweep diagonal, unlike what a <= convention or
// an epsilon guard would do.
TEST_F(ConstrainedDelaunayTest, ExactCocircularQuadFlipsOnZeroPredicate) {
  const std::vector<Vector2f> contour = {
      {0.f, 0.f}, {0.f, 1.f}, {1.f, 1.f}, {1.f, 0.f}};

  const TriangleMesh baseline = Tessellate(contour, false);
  const TriangleMesh refined = Tessellate(contour, true);
  ASSERT_TRUE(baseline.ok);
  ASSERT_TRUE(refined.ok);
  // The sweep starts on diagonal 0-2; the zero predicate flips it to 1-3.
  EXPECT_EQ(SharedDiagonal(baseline), MakeEdge(0, 2));
  EXPECT_EQ(SharedDiagonal(refined), MakeEdge(1, 3));

  // The single-precision predicate really is zero on this input, while the
  // double-precision re-derivation agrees that the points are cocircular.
  const Vector2f a = {0.f, 0.f};
  const Vector2f b = {0.f, 1.f};
  const Vector2f c = {1.f, 1.f};
  const Vector2f d = {1.f, 0.f};
  EXPECT_FLOAT_EQ(InCircleFloat(d, a, c, b), 0.0f);
  const Point2d da = {0.0, 0.0};
  const Point2d db = {0.0, 1.0};
  const Point2d dc = {1.0, 1.0};
  const Point2d dd = {1.0, 0.0};
  EXPECT_DOUBLE_EQ(InCircle(dd, da, dc, db), 0.0);

  // Both triangulations remain valid covers of the same square.
  ExpectCoverageMatchesPolygon(baseline, contour);
  ExpectCoverageMatchesPolygon(refined, contour);
  ExpectAdjacencyIsConsistent(baseline);
  ExpectAdjacencyIsConsistent(refined);
}

// A concave quadrilateral has only one legal internal diagonal: the one
// incident to the reflex vertex (2). The alternative diagonal would lie
// outside the polygon. Even though the in-circle value is positive here, the
// edge is not flippable because its other side is an exterior face, so the
// CDT pass must leave the triangulation unchanged.
TEST_F(ConstrainedDelaunayTest, ConcaveQuadKeepsReflexDiagonal) {
  // Vertex 2 (0.5, 0.5) is the reflex notch of the CCW contour.
  const std::vector<Vector2f> contour = {
      {0.f, 0.f}, {2.f, 0.f}, {0.5f, 0.5f}, {0.f, 2.f}};

  const TriangleMesh baseline = Tessellate(contour, false);
  const TriangleMesh refined = Tessellate(contour, true);
  ASSERT_TRUE(baseline.ok);
  ASSERT_TRUE(refined.ok);

  // The only internal diagonal joins the reflex vertex to vertex 0.
  EXPECT_EQ(SharedDiagonal(baseline), MakeEdge(0, 2));
  EXPECT_EQ(SharedDiagonal(refined), MakeEdge(0, 2));
  // The illegal exterior diagonal must not appear in either triangulation.
  for (const auto& edge : InternalEdges(refined)) {
    EXPECT_NE(edge, MakeEdge(1, 3));
  }

  ExpectCoverageMatchesPolygon(baseline, contour);
  ExpectCoverageMatchesPolygon(refined, contour);
  ExpectAdjacencyIsConsistent(baseline);
  ExpectAdjacencyIsConsistent(refined);
}

// A concave L-shaped contour with more than one internal edge: the CDT pass
// is allowed to flip a genuinely flippable edge (here edge 1-5 is replaced
// by 0-3), but every boundary/constraint edge of the input contour must
// survive, the face count and total area must be unchanged, and the reported
// neighbour table must remain valid after the flip.
TEST_F(ConstrainedDelaunayTest, ConcaveLShapeFlipsInternalsOnly) {
  // CCW L-shape: 2x2 square with the top-right 1x1 corner removed.
  const std::vector<Vector2f> contour = {{0.f, 0.f}, {2.f, 0.f}, {2.f, 1.f},
                                         {1.f, 1.f}, {1.f, 2.f}, {0.f, 2.f}};

  const TriangleMesh baseline = Tessellate(contour, false);
  const TriangleMesh refined = Tessellate(contour, true);
  ASSERT_TRUE(baseline.ok);
  ASSERT_TRUE(refined.ok);

  const std::set<InputEdge> baseline_internal = InternalEdges(baseline);
  const std::set<InputEdge> refined_internal = InternalEdges(refined);
  // One internal diagonal is flipped: 1-5 disappears, 0-3 takes its place.
  EXPECT_TRUE(baseline_internal.count(MakeEdge(1, 5)));
  EXPECT_FALSE(refined_internal.count(MakeEdge(1, 5)));
  EXPECT_FALSE(baseline_internal.count(MakeEdge(0, 3)));
  EXPECT_TRUE(refined_internal.count(MakeEdge(0, 3)));
  // The other internal edges survive the pass.
  EXPECT_TRUE(refined_internal.count(MakeEdge(1, 3)));
  EXPECT_TRUE(refined_internal.count(MakeEdge(3, 5)));
  EXPECT_EQ(baseline_internal.size(), refined_internal.size());

  // Constraint edges: the full input contour remains the triangle boundary
  // in both meshes, so no contour edge was removed by the refinement.
  ExpectCoverageMatchesPolygon(baseline, contour);
  ExpectCoverageMatchesPolygon(refined, contour);
  EXPECT_EQ(BoundaryEdges(baseline), ContourEdges(contour));
  EXPECT_EQ(BoundaryEdges(refined), ContourEdges(contour));
  ExpectAdjacencyIsConsistent(baseline);
  ExpectAdjacencyIsConsistent(refined);
}

// The same geometry tessellated without the neighbour table must produce the
// same topology: this keeps the flip tests honest against TESS_POLYGONS
// output as well, ensuring the diagonal choice is not an artifact of
// requesting TESS_CONNECTED_POLYGONS.
TEST_F(ConstrainedDelaunayTest, FlipDecisionMatchesWithoutNeighbourTable) {
  const std::vector<Vector2f> contour = {
      {0.f, 0.f}, {0.f, 1.f}, {1.f, 1.f}, {0.2f, 0.2f}};

  const TriangleMesh plain = Tessellate(contour, true, /*connected=*/false);
  ASSERT_TRUE(plain.ok);
  EXPECT_EQ(SharedDiagonal(plain), MakeEdge(1, 3));
  ExpectCoverageMatchesPolygon(plain, contour);
}

}  // namespace

}  // namespace
