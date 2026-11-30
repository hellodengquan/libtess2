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
// Vertex provenance tests.
//
// For every output vertex tessGetVertexOrigins() returns four original input
// vertex indices (upper branch org/dst, lower branch org/dst) and
// tessGetVertexWeights() returns the matching pair of weights, each pair
// summing to one. A vertex that came straight from an input contour maps onto
// itself (all four indices equal its tessGetVertexIndices() value, weights
// {1,0,1,0}). A vertex generated at the intersection of two input segments
// carries the four endpoint indices of the two crossing segments, so a client
// can rebuild an attribute (e.g. a texture coordinate) along each branch.
// ---------------------------------------------------------------------------

// Fetches the four source indices of output vertex i.
void GetOrigins(TESStesselator* tess, int i, TESSindex out[4]) {
  const TESSindex* origins = tessGetVertexOrigins(tess);
  for (int k = 0; k < 4; ++k) out[k] = origins[i * 4 + k];
}

// Fetches the four weights of output vertex i.
void GetWeights(TESStesselator* tess, int i, TESSreal out[4]) {
  const TESSreal* weights = tessGetVertexWeights(tess);
  for (int k = 0; k < 4; ++k) out[k] = weights[i * 4 + k];
}

TEST_F(Libtess2Test, InputVerticesMapToThemselves) {
  AddPolyline(tess, {{0, 0}, {0, 1}, {1, 1}, {1, 0}});
  ASSERT_NE(tessTesselate(tess, TESS_WINDING_POSITIVE, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);

  const int nverts = tessGetVertexCount(tess);
  const TESSindex* indices = tessGetVertexIndices(tess);
  ASSERT_NE(tessGetVertexOrigins(tess), nullptr);
  ASSERT_NE(tessGetVertexWeights(tess), nullptr);
  for (int i = 0; i < nverts; ++i) {
    ASSERT_NE(indices[i], TESS_UNDEF);
    TESSindex origins[4];
    TESSreal weights[4];
    GetOrigins(tess, i, origins);
    GetWeights(tess, i, weights);
    for (int k = 0; k < 4; ++k) {
      EXPECT_EQ(origins[k], indices[i]);
    }
    EXPECT_FLOAT_EQ(weights[0], 1);
    EXPECT_FLOAT_EQ(weights[1], 0);
    EXPECT_FLOAT_EQ(weights[2], 1);
    EXPECT_FLOAT_EQ(weights[3], 0);
  }
}

TEST_F(Libtess2Test, SelfIntersectionCarriesBothSegments) {
  // A bowtie whose two diagonals cross at the centre (0.5, 0.5). The crossing
  // vertex is the only generated vertex; its two branches are the two
  // diagonals {0,2} and {1,3} of the input contour.
  const std::vector<Vector2f> bowtie = {{0, 0}, {1, 1}, {1, 0}, {0, 1}};
  AddPolyline(tess, bowtie);
  ASSERT_NE(tessTesselate(tess, TESS_WINDING_ODD, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);

  const int nverts = tessGetVertexCount(tess);
  const TESSindex* indices = tessGetVertexIndices(tess);
  const TESSreal* verts = tessGetVertices(tess);

  int found = 0;
  for (int i = 0; i < nverts; ++i) {
    if (indices[i] != TESS_UNDEF) continue;
    ++found;
    EXPECT_NEAR(verts[i * 2], 0.5f, 1e-5f);
    EXPECT_NEAR(verts[i * 2 + 1], 0.5f, 1e-5f);

    TESSindex origins[4];
    TESSreal weights[4];
    GetOrigins(tess, i, origins);
    GetWeights(tess, i, weights);

    // The two crossing segments of this contour are the diagonals {0,1} and
    // {2,3}; each branch must identify one of them (in either orientation).
    int matchedDiagonal01 = 0;
    int matchedDiagonal23 = 0;
    for (int b = 0; b < 2; ++b) {
      const TESSindex a = origins[b * 2];
      const TESSindex c = origins[b * 2 + 1];
      ASSERT_GE(a, 0);
      ASSERT_LT(a, static_cast<int>(bowtie.size()));
      ASSERT_GE(c, 0);
      ASSERT_LT(c, static_cast<int>(bowtie.size()));
      EXPECT_NEAR(weights[b * 2] + weights[b * 2 + 1], 1.0f, 1e-5f);
      // The crossing lies exactly halfway along each diagonal.
      EXPECT_NEAR(weights[b * 2], 0.5f, 1e-5f);
      if ((a == 0 && c == 1) || (a == 1 && c == 0)) ++matchedDiagonal01;
      if ((a == 2 && c == 3) || (a == 3 && c == 2)) ++matchedDiagonal23;
    }
    EXPECT_EQ(matchedDiagonal01, 1);
    EXPECT_EQ(matchedDiagonal23, 1);
  }
  EXPECT_EQ(found, 1);
}

TEST_F(Libtess2Test, WeightsReconstructPositionAlongEachBranch) {
  // Two overlapping squares produce several intersection vertices, including
  // one where a crossing edge ends at a previously generated vertex. Verify
  // that weighted combination of the original endpoints reproduces the output
  // position along BOTH branches for every generated vertex, which is exactly
  // what is needed to interpolate per-branch attributes such as texture
  // coordinates.
  const std::vector<Vector2f> points = {
      {0, 0}, {2, 0}, {2, 2}, {0, 2}, {1, 1}, {3, 1}, {3, 3}, {1, 3},
  };
  AddPolyline(tess, points);
  ASSERT_NE(tessTesselate(tess, TESS_WINDING_ODD, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);

  const int nverts = tessGetVertexCount(tess);
  const TESSindex* indices = tessGetVertexIndices(tess);
  const TESSreal* verts = tessGetVertices(tess);

  int generated = 0;
  for (int i = 0; i < nverts; ++i) {
    if (indices[i] != TESS_UNDEF) continue;
    ++generated;

    TESSindex origins[4];
    TESSreal weights[4];
    GetOrigins(tess, i, origins);
    GetWeights(tess, i, weights);

    for (int b = 0; b < 2; ++b) {
      const TESSindex a = origins[b * 2];
      const TESSindex c = origins[b * 2 + 1];
      ASSERT_GE(a, 0);
      ASSERT_LT(a, static_cast<int>(points.size()));
      ASSERT_GE(c, 0);
      ASSERT_LT(c, static_cast<int>(points.size()));

      const TESSreal w0 = weights[b * 2];
      const TESSreal w1 = weights[b * 2 + 1];
      EXPECT_NEAR(w0 + w1, 1.0f, 1e-4f);
      EXPECT_GE(w0, 0.0f);
      EXPECT_LE(w0, 1.0f);

      const float rx = w0 * points[a].x + w1 * points[c].x;
      const float ry = w0 * points[a].y + w1 * points[c].y;
      EXPECT_NEAR(rx, verts[i * 2], 1e-3f);
      EXPECT_NEAR(ry, verts[i * 2 + 1], 1e-3f);
    }
  }
  EXPECT_GT(generated, 0);
}

TEST_F(Libtess2Test, ProvenanceAvailableForBoundaryContours) {
  const std::vector<Vector2f> bowtie = {{0, 0}, {1, 1}, {1, 0}, {0, 1}};
  AddPolyline(tess, bowtie);
  ASSERT_NE(tessTesselate(tess, TESS_WINDING_ODD, TESS_BOUNDARY_CONTOURS, 0,
                          kComponentCount, nullptr),
            0);

  const int nverts = tessGetVertexCount(tess);
  const TESSindex* indices = tessGetVertexIndices(tess);
  ASSERT_NE(tessGetVertexOrigins(tess), nullptr);
  ASSERT_NE(tessGetVertexWeights(tess), nullptr);
  int generated = 0;
  for (int i = 0; i < nverts; ++i) {
    TESSindex origins[4];
    TESSreal weights[4];
    GetOrigins(tess, i, origins);
    GetWeights(tess, i, weights);
    EXPECT_NEAR(weights[0] + weights[1], 1.0f, 1e-5f);
    EXPECT_NEAR(weights[2] + weights[3], 1.0f, 1e-5f);
    if (indices[i] == TESS_UNDEF) {
      ++generated;
      for (int k = 0; k < 4; ++k) {
        EXPECT_NE(origins[k], TESS_UNDEF);
      }
    }
  }
  EXPECT_GE(generated, 1);
}

}  // namespace
