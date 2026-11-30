#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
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

// ---------------------------------------------------------------------------
// Nearly-parallel contour edges ("sliver overlap") integration tests.
//
// Scene: an axis-aligned rectangle and a thin triangle whose long edge is
// nearly parallel to the rectangle's top edge (slope 1/1024). Depending on
// the y coordinate of the triangle tip the two contours either
//   * touch at a single endpoint (zero-area overlap), or
//   * genuinely cross near that endpoint, enclosing a thin lens-shaped
//     overlap region with winding number 2.
// All offsets are dyadic fractions so every input coordinate is exactly
// representable in float and the two configurations remain distinguishable.
// The tests link the geometry of the intersection points to the faces
// covered by the final triangle mesh: intersection vertices must lie on both
// finite input segments, and per-region probe points verify that each region
// (rectangle only, sliver only, lens overlap, exterior) is covered exactly as
// often as the winding rule demands -- so a sliver that is left unfilled or
// covered twice is reported with the name of the offending region even when
// the total area still matches.
// ---------------------------------------------------------------------------

constexpr float kSliverDip = 1.0f / 1024.0f;  // tip dip below the rect top edge
constexpr float kSliverRise = 1.0f / 512.0f;  // rise of the nearly parallel edge
constexpr float kSliverHeight = 0.25f;        // height of the sliver triangle

// Analytic areas; exact for the dyadic coordinates used here.
constexpr double kRectArea = 8.0;
constexpr double kSliverAreaTouching = kSliverHeight;              // 1/4
constexpr double kSliverAreaCrossing = kSliverHeight + kSliverDip;  // 257/1024
// The lens is the triangle (tip, P, Q) with base |PQ| = 2/3 on y=2 and height
// kSliverDip: edge AB crosses y=2 at t = kDip/(kDip+kRise) = 1/3, i.e. at
// P = (5/3, 2), and edge AC is the vertical segment x=1, crossing at Q = (1, 2).
constexpr double kLensAreaCrossing = 1.0 / 3072.0;  // 0.5 * (2/3) * kSliverDip

// Tolerances: well above float rounding at this coordinate scale (~1e-7) and
// well below the lens area (~3.3e-4), so a missing or duplicated sliver can
// never hide within the tolerance.
constexpr double kOnSegmentTol = 1e-4;
constexpr double kAreaTol = 2e-5;
constexpr double kPointInTriangleEps = 1e-9;

struct Vec2d {
  double x;
  double y;
};

double Cross(const Vec2d& o, const Vec2d& a, const Vec2d& b) {
  return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

double TriangleArea(const Vec2d& a, const Vec2d& b, const Vec2d& c) {
  return 0.5 * std::fabs(Cross(a, b, c));
}

// Distance from p to the *finite* segment a-b (not the infinite line).
double DistPointToSegment(const Vec2d& p, const Vec2d& a, const Vec2d& b) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  double t = 0.0;
  if (len2 > 0.0) {
    t = ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2;
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
  }
  return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

double MinDistToContourEdges(const Vec2d& p,
                             const std::vector<Vector2f>& contour) {
  double best = std::numeric_limits<double>::max();
  for (size_t i = 0; i < contour.size(); ++i) {
    const Vector2f& a = contour[i];
    const Vector2f& b = contour[(i + 1) % contour.size()];
    best = std::min(best,
                    DistPointToSegment(p, {a.x, a.y}, {b.x, b.y}));
  }
  return best;
}

bool PointInTriangle(const Vec2d& p, const Vec2d& a, const Vec2d& b,
                     const Vec2d& c) {
  const double d1 = Cross(a, b, p);
  const double d2 = Cross(b, c, p);
  const double d3 = Cross(c, a, p);
  const bool has_neg = d1 < -kPointInTriangleEps ||
                       d2 < -kPointInTriangleEps || d3 < -kPointInTriangleEps;
  const bool has_pos = d1 > kPointInTriangleEps || d2 > kPointInTriangleEps ||
                       d3 > kPointInTriangleEps;
  return !(has_neg && has_pos);
}

struct Triangle {
  Vec2d a, b, c;
};

struct MeshResult {
  std::vector<Vec2d> vertices;
  // tessGetVertexIndices(): TESS_UNDEF marks vertices generated at crossings.
  std::vector<TESSindex> vertex_indices;
  std::vector<Triangle> triangles;
};

void Tesselate(const std::vector<std::vector<Vector2f>>& contours,
               int winding_rule, MeshResult* out) {
  TESStesselator* tess = tessNewTess(nullptr);
  ASSERT_NE(tess, nullptr);
  for (const auto& contour : contours) {
    tessAddContour(tess, kComponentCount, contour.data(),
                   kComponentCount * sizeof(TESSreal),
                   static_cast<int>(contour.size()));
  }
  ASSERT_NE(tessTesselate(tess, winding_rule, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
  const TESSreal* verts = tessGetVertices(tess);
  const TESSindex* vindices = tessGetVertexIndices(tess);
  const TESSindex* elems = tessGetElements(tess);
  const int vertex_count = tessGetVertexCount(tess);
  const int element_count = tessGetElementCount(tess);
  for (int i = 0; i < vertex_count; ++i) {
    out->vertices.push_back({verts[2 * i], verts[2 * i + 1]});
    out->vertex_indices.push_back(vindices[i]);
  }
  for (int i = 0; i < element_count; ++i) {
    Triangle tri;
    Vec2d* pts[3] = {&tri.a, &tri.b, &tri.c};
    for (int j = 0; j < 3; ++j) {
      const TESSindex idx = elems[3 * i + j];
      ASSERT_NE(idx, TESS_UNDEF);
      *pts[j] = out->vertices[idx];
    }
    out->triangles.push_back(tri);
  }
  tessDeleteTess(tess);
}

double TotalArea(const MeshResult& mesh) {
  double area = 0.0;
  for (const Triangle& tri : mesh.triangles) {
    area += TriangleArea(tri.a, tri.b, tri.c);
  }
  return area;
}

// Number of output triangles covering p; a correctly tessellated region is
// covered exactly once.
int CoverageCount(const MeshResult& mesh, const Vec2d& p) {
  int count = 0;
  for (const Triangle& tri : mesh.triangles) {
    if (PointInTriangle(p, tri.a, tri.b, tri.c)) ++count;
  }
  return count;
}

// How often a region with the given winding number must be covered by the
// output mesh under the given rule.
int ExpectedCoverage(int winding, int rule) {
  const int aw = winding < 0 ? -winding : winding;
  switch (rule) {
    case TESS_WINDING_ODD:
      return aw % 2;
    case TESS_WINDING_NONZERO:
    case TESS_WINDING_POSITIVE:
    case TESS_WINDING_NEGATIVE:
      return aw >= 1 ? 1 : 0;
    case TESS_WINDING_ABS_GEQ_TWO:
      return aw >= 2 ? 1 : 0;
    default:
      return -1;
  }
}

// Equivalent scenes: swapping the axes mirrors the geometry, reversing the
// contours flips every orientation. Both flip the winding sign, so the union
// rule has to follow; the triangulation itself may be any equivalent one.
enum class ContourTransform {
  kIdentity,
  kSwapAxes,
  kReverseContours,
};

Vec2d TransformPoint(const Vec2d& p, ContourTransform transform) {
  return transform == ContourTransform::kSwapAxes ? Vec2d{p.y, p.x} : p;
}

std::vector<Vector2f> TransformContour(const std::vector<Vector2f>& contour,
                                       ContourTransform transform) {
  std::vector<Vector2f> out;
  out.reserve(contour.size());
  for (const Vector2f& p : contour) {
    out.push_back(transform == ContourTransform::kSwapAxes ? Vector2f{p.y, p.x}
                                                           : p);
  }
  if (transform == ContourTransform::kReverseContours) {
    std::reverse(out.begin(), out.end());
  }
  return out;
}

// Rectangle [0,4]x[0,2], counter-clockwise.
std::vector<Vector2f> RectContour() {
  return {{0.f, 0.f}, {4.f, 0.f}, {4.f, 2.f}, {0.f, 2.f}};
}

// Thin triangle whose long edge A->B is nearly parallel to the rectangle's
// top edge y=2 (slope kSliverRise/2 = 1/1024).
//
// crossing == true:  tip A=(1, 2-kSliverDip) sits just below the edge, so
//                    edges AB and AC genuinely cross it near the endpoint.
// crossing == false: tip A=(1, 2) lies exactly on the edge; the contours only
//                    touch at that single endpoint (zero-area overlap).
std::vector<Vector2f> SliverContour(bool crossing) {
  const float ay = crossing ? 2.0f - kSliverDip : 2.0f;
  return {{1.f, ay}, {3.f, 2.f + kSliverRise}, {1.f, 2.f + kSliverHeight}};
}

struct RegionProbe {
  const char* name;
  Vec2d point;
  int winding;  // winding number of the region containing `point`
};

bool FindGeneratedVertex(const MeshResult& mesh, const Vec2d& expected,
                         double tol, Vec2d* found) {
  for (size_t i = 0; i < mesh.vertices.size(); ++i) {
    if (mesh.vertex_indices[i] != TESS_UNDEF) continue;
    if (std::hypot(mesh.vertices[i].x - expected.x,
                   mesh.vertices[i].y - expected.y) <= tol) {
      *found = mesh.vertices[i];
      return true;
    }
  }
  return false;
}

void CheckMeshCoverage(const MeshResult& mesh, double expected_area,
                       const std::vector<RegionProbe>& probes, int rule,
                       const char* rule_name) {
  EXPECT_NEAR(TotalArea(mesh), expected_area, kAreaTol)
      << "rule: " << rule_name;
  for (const RegionProbe& probe : probes) {
    const int expected = ExpectedCoverage(probe.winding, rule);
    const int actual = CoverageCount(mesh, probe.point);
    EXPECT_EQ(actual, expected)
        << "rule: " << rule_name << ", region \"" << probe.name
        << "\", probe (" << probe.point.x << ", " << probe.point.y << "): "
        << (actual < expected ? "region left unfilled"
                              : "region covered more than once");
  }
}

void RunSliverCase(bool crossing, ContourTransform transform) {
  const std::vector<Vector2f> rect = TransformContour(RectContour(), transform);
  const std::vector<Vector2f> sliver =
      TransformContour(SliverContour(crossing), transform);
  const std::vector<std::vector<Vector2f>> contours = {rect, sliver};

  // libtess2 normalizes the orientation when the normal is computed
  // automatically (CheckOrientation in tess.c flips the t-axis so that the
  // total signed area is non-negative), so the union is selected with
  // TESS_WINDING_POSITIVE no matter how the input contours are oriented, and
  // mirrored or reversed inputs must yield an equivalent triangulation.
  const int union_rule = TESS_WINDING_POSITIVE;

  const double sliver_area =
      crossing ? kSliverAreaCrossing : kSliverAreaTouching;
  const double lens_area = crossing ? kLensAreaCrossing : 0.0;

  MeshResult union_mesh;
  Tesselate(contours, union_rule, &union_mesh);

  // Vertices created at edge crossings are tagged TESS_UNDEF. Each must lie
  // on one finite edge segment of *both* contours (within tolerance).
  for (size_t i = 0; i < union_mesh.vertices.size(); ++i) {
    if (union_mesh.vertex_indices[i] != TESS_UNDEF) continue;
    const Vec2d& v = union_mesh.vertices[i];
    EXPECT_LE(MinDistToContourEdges(v, rect), kOnSegmentTol)
        << "intersection vertex (" << v.x << ", " << v.y
        << ") is not on any rectangle edge segment";
    EXPECT_LE(MinDistToContourEdges(v, sliver), kOnSegmentTol)
        << "intersection vertex (" << v.x << ", " << v.y
        << ") is not on any sliver edge segment";
  }

  // Probe at the heart of the narrow overlap (or, when only touching, just
  // below the touch point, inside the rectangle only).
  Vec2d lens_probe;
  if (crossing) {
    // The sliver edges AB and AC cross the rectangle's top edge at the
    // analytically known points P=(5/3, 2) and Q=(1, 2) (base frame).
    const Vec2d p_expected = TransformPoint({5.0 / 3.0, 2.0}, transform);
    const Vec2d q_expected = TransformPoint({1.0, 2.0}, transform);
    Vec2d p_actual, q_actual;
    ASSERT_TRUE(FindGeneratedVertex(union_mesh, p_expected, kOnSegmentTol,
                                    &p_actual))
        << "no intersection vertex near P=(" << p_expected.x << ", "
        << p_expected.y << ")";
    ASSERT_TRUE(FindGeneratedVertex(union_mesh, q_expected, kOnSegmentTol,
                                    &q_actual))
        << "no intersection vertex near Q=(" << q_expected.x << ", "
        << q_expected.y << ")";
    // Link the intersection geometry to the covered faces: probe the centroid
    // of the lens triangle formed by the tip and the two crossings actually
    // produced by the tessellator.
    const Vec2d tip = TransformPoint({1.0, 2.0 - kSliverDip}, transform);
    lens_probe = {(tip.x + p_actual.x + q_actual.x) / 3.0,
                  (tip.y + p_actual.y + q_actual.y) / 3.0};
  } else {
    // No genuine crossings; any generated vertex may only be a degenerate
    // split at the shared endpoint A=(1, 2).
    const Vec2d touch = TransformPoint({1.0, 2.0}, transform);
    for (size_t i = 0; i < union_mesh.vertices.size(); ++i) {
      if (union_mesh.vertex_indices[i] != TESS_UNDEF) continue;
      const Vec2d& v = union_mesh.vertices[i];
      EXPECT_LE(std::hypot(v.x - touch.x, v.y - touch.y), kOnSegmentTol)
          << "unexpected intersection vertex (" << v.x << ", " << v.y
          << ") away from the touch point";
    }
    lens_probe = TransformPoint({11.0 / 9.0, 2.0 - 1.0 / 3072.0}, transform);
  }

  // Centroid of the sliver triangle: always inside it and above the
  // rectangle's top edge, i.e. winding 1 in both configurations.
  Vec2d sliver_centroid{0.0, 0.0};
  for (const Vector2f& p : sliver) {
    sliver_centroid.x += p.x;
    sliver_centroid.y += p.y;
  }
  sliver_centroid.x /= sliver.size();
  sliver_centroid.y /= sliver.size();

  const std::vector<RegionProbe> probes = {
      // Deliberately off any "round" line through the input vertices so the
      // probe cannot sit exactly on a triangle edge of an equivalent
      // triangulation (e.g. the edge from (0,0) to (1,2) passes through
      // (0.5, 1) exactly).
      {"rectangle_only", TransformPoint({0.5, 0.9}, transform), 1},
      {"sliver_only", sliver_centroid, 1},
      {crossing ? "lens_overlap" : "below_touch_point", lens_probe,
       crossing ? 2 : 1},
      {"exterior", TransformPoint({5.0, 5.0}, transform), 0},
  };

  CheckMeshCoverage(union_mesh, kRectArea + sliver_area - lens_area, probes,
                    union_rule, "union");

  // Only the doubly-wound lens survives this rule: the sliver's inside/outside
  // membership is decided purely by winding number.
  MeshResult overlap_mesh;
  Tesselate(contours, TESS_WINDING_ABS_GEQ_TWO, &overlap_mesh);
  CheckMeshCoverage(overlap_mesh, lens_area, probes, TESS_WINDING_ABS_GEQ_TWO,
                    "abs_geq_two");

  // Symmetric difference: the lens (winding 2) must be excluded again.
  MeshResult odd_mesh;
  Tesselate(contours, TESS_WINDING_ODD, &odd_mesh);
  CheckMeshCoverage(odd_mesh, kRectArea + sliver_area - 2.0 * lens_area,
                    probes, TESS_WINDING_ODD, "odd");
}

TEST_F(Libtess2Test, NearlyParallelEdgesEndpointTouching) {
  RunSliverCase(/*crossing=*/false, ContourTransform::kIdentity);
}

TEST_F(Libtess2Test, NearlyParallelEdgesEndpointCrossing) {
  RunSliverCase(/*crossing=*/true, ContourTransform::kIdentity);
}

TEST_F(Libtess2Test, NearlyParallelEdgesTouchingSwappedAxes) {
  RunSliverCase(/*crossing=*/false, ContourTransform::kSwapAxes);
}

TEST_F(Libtess2Test, NearlyParallelEdgesCrossingSwappedAxes) {
  RunSliverCase(/*crossing=*/true, ContourTransform::kSwapAxes);
}

TEST_F(Libtess2Test, NearlyParallelEdgesTouchingReversedContours) {
  RunSliverCase(/*crossing=*/false, ContourTransform::kReverseContours);
}

TEST_F(Libtess2Test, NearlyParallelEdgesCrossingReversedContours) {
  RunSliverCase(/*crossing=*/true, ContourTransform::kReverseContours);
}

}  // namespace
