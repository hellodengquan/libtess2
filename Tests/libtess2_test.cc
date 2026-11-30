#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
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

// ---------------------------------------------------------------------------
// Slanted-plane normal orientation.
//
// These tests exercise the 3D output winding contract: when the caller passes a
// normal, the emitted polygons must face along that normal no matter how the
// contours were ordered or traced, and the projection direction must be
// reproducible so results do not drift between runs.
// ---------------------------------------------------------------------------

constexpr int kComponentCount3 = 3;

struct Vec3 {
  float x, y, z;
};

Vec3 Cross(const Vec3& a, const Vec3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
float Dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 Normalized(const Vec3& v) {
  const float len = std::sqrt(Dot(v, v));
  return {v.x / len, v.y / len, v.z / len};
}

// Builds a right-handed in-plane basis (u, w) with Cross(u, w) parallel to n.
// Coordinates in the 2D polygon are mapped as u*x + w*y, so a 2D CCW polygon
// produces faces whose 3D normal points along `n`.
std::pair<Vec3, Vec3> PlaneBasis(const Vec3& n_in) {
  const Vec3 n = Normalized(n_in);
  const Vec3 helper = (std::fabs(n.z) > 0.9f) ? Vec3{1, 0, 0} : Vec3{0, 0, 1};
  Vec3 u = Normalized(Cross(n, helper));
  Vec3 w = Normalized(Cross(n, u));
  if (Dot(Cross(u, w), n) < 0) {
    w = {-w.x, -w.y, -w.z};
  }
  return {u, w};
}

std::vector<Vec3> MapToPlane(const Vec3& n, const std::vector<Vector2f>& poly2d,
                             bool reverse) {
  const auto basis = PlaneBasis(n);
  std::vector<Vec3> out;
  out.reserve(poly2d.size());
  for (size_t i = 0; i < poly2d.size(); ++i) {
    const Vector2f& p = poly2d[reverse ? (poly2d.size() - 1 - i) : i];
    out.push_back({basis.first.x * p.x + basis.second.x * p.y,
                   basis.first.y * p.x + basis.second.y * p.y,
                   basis.first.z * p.x + basis.second.z * p.y});
  }
  return out;
}

// Sum of (0.5 * cross product) over all output polygons with `polySize` slots,
// dotted with `normal`. Positive means the output faces along `normal`.
float OutputAreaAlongNormal(const std::vector<Vec3>& verts,
                            const TESSindex* elements, int element_count,
                            int polySize, const Vec3& normal) {
  Vec3 sum{0, 0, 0};
  for (int i = 0; i < element_count; ++i) {
    const TESSindex* poly = &elements[i * polySize];
    int n = 0;
    while (n < polySize && poly[n] != TESS_UNDEF) ++n;
    for (int j = 0; j < n; ++j) {
      const Vec3& a = verts[poly[j]];
      const Vec3& b = verts[poly[(j + 1) % n]];
      const Vec3 cr{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
                    a.x * b.y - a.y * b.x};
      sum.x += 0.5f * cr.x;
      sum.y += 0.5f * cr.y;
      sum.z += 0.5f * cr.z;
    }
  }
  return Dot(sum, normal);
}

std::vector<Vec3> ReadVertices(TESStesselator* tess) {
  const TESSreal* v = tessGetVertices(tess);
  std::vector<Vec3> out(tessGetVertexCount(tess));
  for (int i = 0; i < tessGetVertexCount(tess); ++i) {
    out[i] = {v[i * kComponentCount3], v[i * kComponentCount3 + 1],
              v[i * kComponentCount3 + 2]};
  }
  return out;
}

void AddContour3(TESStesselator* tess, const std::vector<Vec3>& pts) {
  tessAddContour(tess, kComponentCount3, pts.data(),
                 kComponentCount3 * sizeof(TESSreal), pts.size());
}

const Vec3 kSlantedNormal = Normalized(Vec3{1, -2, 3});
const std::vector<Vector2f> kSlantedOuter = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
const std::vector<Vector2f> kSlantedHole = {{-0.4f, -0.4f}, {0.4f, -0.4f},
                                           {0.4f, 0.4f}, {-0.4f, 0.4f}};

// Adds the slanted-plane polygon with a hole. Contour order and traversal
// direction are both configurable so the same geometry can be supplied in
// different orders and directions.
void AddSlantedPolygonWithHole(TESStesselator* tess, bool hole_first,
                               bool reverse_outer, bool reverse_hole) {
  std::vector<Vec3> outer =
      MapToPlane(kSlantedNormal, kSlantedOuter, reverse_outer);
  // A hole is traced opposite to the outer ring so it subtracts with the
  // NONZERO rule regardless of which direction the outer ring uses.
  std::vector<Vec3> hole =
      MapToPlane(kSlantedNormal, kSlantedHole, !reverse_hole);

  if (hole_first) {
    AddContour3(tess, hole);
    AddContour3(tess, outer);
  } else {
    AddContour3(tess, outer);
    AddContour3(tess, hole);
  }
}

// When the caller passes a normal, reordering the contours must not flip the
// 3D output away from that normal.
TEST_F(Libtess2Test, ReorderedContoursFaceCallerNormal) {
  for (bool hole_first : {false, true}) {
    for (bool reverse_outer : {false, true}) {
      TESStesselator* local = tessNewTess(nullptr);
      ASSERT_NE(local, nullptr);
      AddSlantedPolygonWithHole(local, hole_first, reverse_outer, false);
      ASSERT_NE(tessTesselate(local, TESS_WINDING_NONZERO, TESS_POLYGONS,
                              kNumTriangleVertices, kComponentCount3,
                              &kSlantedNormal.x),
                0);
      ASSERT_GT(tessGetElementCount(local), 0);
      const std::vector<Vec3> verts = ReadVertices(local);
      const float area = OutputAreaAlongNormal(
          verts, tessGetElements(local), tessGetElementCount(local),
          kNumTriangleVertices, kSlantedNormal);
      EXPECT_GT(area, 0.f) << "hole_first=" << hole_first
                           << " reverse_outer=" << reverse_outer;
      tessDeleteTess(local);
    }
  }
}

// Reversing the contour traversal direction must not flip the output either.
TEST_F(Libtess2Test, ReversedContoursFaceCallerNormal) {
  for (bool reverse_all : {false, true}) {
    TESStesselator* local = tessNewTess(nullptr);
    ASSERT_NE(local, nullptr);
    AddSlantedPolygonWithHole(local, false, reverse_all, reverse_all);
    ASSERT_NE(tessTesselate(local, TESS_WINDING_NONZERO, TESS_POLYGONS,
                            kNumTriangleVertices, kComponentCount3,
                            &kSlantedNormal.x),
              0);
    ASSERT_GT(tessGetElementCount(local), 0);
    const std::vector<Vec3> verts = ReadVertices(local);
    const float area = OutputAreaAlongNormal(
        verts, tessGetElements(local), tessGetElementCount(local),
        kNumTriangleVertices, kSlantedNormal);
    EXPECT_GT(area, 0.f) << "reverse_all=" << reverse_all;
    tessDeleteTess(local);
  }
}

// A caller normal that is strongly tilted off the fitted plane still pins the
// output facing. The default axis-aligned projection is only guaranteed to
// agree with the fitted normal, so an oblique caller normal used to yield
// polygons wound away from it; this guards the output orientation pass.
TEST_F(Libtess2Test, TiltedCallerNormalProducesFrontFacingOutput) {
  // Caller normal tilted well away from the slanted plane's true normal.
  const Vec3 tilted = Normalized(Vec3{-0.5872f, -0.5712f, 0.5735f});
  // An L-shaped outline that exposes the mis-orientation on the axis-aligned
  // projection instead of a symmetric square that can mask it.
  const std::vector<Vector2f> l_shape = {
      {0, 0}, {2, 0}, {2, 0.5f}, {0.5f, 0.5f}, {0.5f, 2}, {0, 2}};
  for (bool reverse : {false, true}) {
    TESStesselator* local = tessNewTess(nullptr);
    ASSERT_NE(local, nullptr);
    AddContour3(local, MapToPlane(kSlantedNormal, l_shape, reverse));
    ASSERT_NE(tessTesselate(local, TESS_WINDING_ODD, TESS_POLYGONS,
                            kNumTriangleVertices, kComponentCount3, &tilted.x),
              0);
    ASSERT_GT(tessGetElementCount(local), 0);
    const std::vector<Vec3> verts = ReadVertices(local);
    const float area = OutputAreaAlongNormal(
        verts, tessGetElements(local), tessGetElementCount(local),
        kNumTriangleVertices, tilted);
    EXPECT_GT(area, 0.f) << "reverse=" << reverse;
    tessDeleteTess(local);
  }
}

// The deterministic projection derives the sweep basis purely from the normal,
// so the reported s/t basis lies in the plane, is reproducible across contour
// directions, and differs from the legact coordinate-axis projection. This
// pins the projection direction to the normal rather than to a coordinate axis.
TEST_F(Libtess2Test, DeterministicProjectionIsReproducible) {
  const std::vector<Vector2f> poly = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
  TESSreal ref_s[3], ref_t[3];

  // Reference: legacy axis-aligned projection (no option) for this normal.
  TESSreal axis_s[3], axis_t[3];
  {
    TESStesselator* local = tessNewTess(nullptr);
    ASSERT_NE(local, nullptr);
    AddContour3(local, MapToPlane(kSlantedNormal, poly, false));
    ASSERT_NE(tessTesselate(local, TESS_WINDING_ODD, TESS_POLYGONS,
                            kNumTriangleVertices, kComponentCount3,
                            &kSlantedNormal.x),
              0);
    ASSERT_EQ(tessGetProjectionBasis(local, axis_s, axis_t, nullptr), 1);
    tessDeleteTess(local);
  }

  for (bool reverse : {false, true}) {
    TESStesselator* local = tessNewTess(nullptr);
    ASSERT_NE(local, nullptr);
    tessSetOption(local, TESS_DETERMINISTIC_PROJECTION, 1);
    AddContour3(local, MapToPlane(kSlantedNormal, poly, reverse));
    ASSERT_NE(tessTesselate(local, TESS_WINDING_ODD, TESS_POLYGONS,
                            kNumTriangleVertices, kComponentCount3,
                            &kSlantedNormal.x),
              0);
    TESSreal s[3], t[3], n[3];
    ASSERT_EQ(tessGetProjectionBasis(local, s, t, n), 1);
    const Vec3 s_vec{s[0], s[1], s[2]};
    const Vec3 t_vec{t[0], t[1], t[2]};
    // Basis is in-plane and right-handed around the supplied normal.
    EXPECT_NEAR(Dot(s_vec, kSlantedNormal), 0.f, 1e-5f);
    EXPECT_NEAR(Dot(t_vec, kSlantedNormal), 0.f, 1e-5f);
    EXPECT_NEAR(Dot(Cross(s_vec, t_vec), kSlantedNormal), 1.f, 1e-4f);
    // The deterministic basis must not coincide with the axis-aligned one.
    Vec3 axis_s_vec{axis_s[0], axis_s[1], axis_s[2]};
    EXPECT_LT(std::fabs(Dot(s_vec, axis_s_vec)), 0.999f);
    if (!reverse) {
      std::copy(s, s + 3, ref_s);
      std::copy(t, t + 3, ref_t);
    } else {
      // Same normal, hence the same basis regardless of contour direction.
      for (int k = 0; k < 3; ++k) {
        EXPECT_NEAR(ref_s[k], s[k], 1e-5f);
        EXPECT_NEAR(ref_t[k], t[k], 1e-5f);
      }
    }
    const std::vector<Vec3> verts = ReadVertices(local);
    const float area = OutputAreaAlongNormal(
        verts, tessGetElements(local), tessGetElementCount(local),
        kNumTriangleVertices, kSlantedNormal);
    EXPECT_GT(area, 0.f) << "reverse=" << reverse;
    tessDeleteTess(local);
  }
}

// An explicit projection basis supplied by the caller must be honoured (it
// pins s/t) and, being fixed, must yield the same projected layout for reversed
// contours.
TEST_F(Libtess2Test, ExplicitProjectionBasisIsReproducible) {
  const Vec3 s_dir = Normalized(Vec3{0, 1, 0});
  const Vec3 t_dir = Normalized(Vec3{1, 0, 0});
  std::vector<Vec3> first;
  for (bool reverse : {false, true}) {
    TESStesselator* local = tessNewTess(nullptr);
    ASSERT_NE(local, nullptr);
    tessSetProjectionBasis(local, &s_dir.x, &t_dir.x);
    AddContour3(local, MapToPlane(kSlantedNormal, kSlantedOuter, reverse));
    ASSERT_NE(tessTesselate(local, TESS_WINDING_ODD, TESS_POLYGONS,
                            kNumTriangleVertices, kComponentCount3,
                            &kSlantedNormal.x),
              0);
    // The reported s axis must be the requested direction projected onto the
    // plane and renormalized; this pins the projection direction to the
    // caller's choice rather than to a coordinate axis.
    TESSreal s[3], t[3], reportedNormal[3];
    ASSERT_EQ(tessGetProjectionBasis(local, s, t, reportedNormal), 1);
    Vec3 s_vec{s[0], s[1], s[2]};
    const float along = Dot(s_dir, kSlantedNormal);
    Vec3 expected = Normalized(Vec3{s_dir.x - along * kSlantedNormal.x,
                                     s_dir.y - along * kSlantedNormal.y,
                                     s_dir.z - along * kSlantedNormal.z});
    EXPECT_NEAR(Dot(s_vec, kSlantedNormal), 0.f, 1e-5f);
    EXPECT_NEAR(Dot(s_vec, expected), 1.f, 1e-4f);
    std::vector<Vec3> verts = ReadVertices(local);
    std::sort(verts.begin(), verts.end(), [](const Vec3& a, const Vec3& b) {
      if (a.x != b.x) return a.x < b.x;
      if (a.y != b.y) return a.y < b.y;
      return a.z < b.z;
    });
    if (first.empty()) {
      first = verts;
    } else {
      ASSERT_EQ(first.size(), verts.size());
      for (size_t i = 0; i < verts.size(); ++i) {
        EXPECT_NEAR(first[i].x, verts[i].x, 1e-5f);
        EXPECT_NEAR(first[i].y, verts[i].y, 1e-5f);
        EXPECT_NEAR(first[i].z, verts[i].z, 1e-5f);
      }
    }
    tessDeleteTess(local);
  }
}

// Boundary contour output must also be wound to face the caller normal. A
// strongly tilted caller normal (not just the fitted plane normal) is used so
// that the per-loop orientation pass is actually exercised.
TEST_F(Libtess2Test, BoundaryContoursFaceCallerNormal) {
  const Vec3 tilted = Normalized(Vec3{-0.5872f, -0.5712f, 0.5735f});
  for (bool reverse : {false, true}) {
    TESStesselator* local = tessNewTess(nullptr);
    ASSERT_NE(local, nullptr);
    AddContour3(local, MapToPlane(kSlantedNormal, kSlantedOuter, reverse));
    ASSERT_NE(tessTesselate(local, TESS_WINDING_ODD, TESS_BOUNDARY_CONTOURS,
                            kNumTriangleVertices, kComponentCount3, &tilted.x),
              0);
    ASSERT_EQ(tessGetElementCount(local), 1);
    const TESSindex* elems = tessGetElements(local);
    const std::vector<Vec3> verts = ReadVertices(local);
    const int base = elems[0];
    const int count = elems[1];
    Vec3 sum{0, 0, 0};
    for (int j = 0; j < count; ++j) {
      const Vec3& a = verts[base + j];
      const Vec3& b = verts[base + (j + 1) % count];
      const Vec3 cr{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
                    a.x * b.y - a.y * b.x};
      sum.x += 0.5f * cr.x;
      sum.y += 0.5f * cr.y;
      sum.z += 0.5f * cr.z;
    }
    EXPECT_GT(Dot(sum, tilted), 0.f) << "reverse=" << reverse;
    tessDeleteTess(local);
  }
}

}  // namespace
