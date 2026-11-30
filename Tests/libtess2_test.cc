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
// Containment hierarchy of TESS_BOUNDARY_CONTOURS output.
//
// The boundary-contour output returns one loop per filled-component boundary.
// tessGetContours() describes how those loops nest: a counter-clockwise loop
// is an outer ring (isHole == 0), a clockwise loop is a hole (isHole == 1).
// Every loop is linked to the immediately enclosing loop (parent) and to the
// loops it immediately encloses (firstChild/nextSibling). The hierarchy must
// be recovered from the sweep geometry alone, so it has to stay correct when
// rings touch, share edges, or are reordered in the input.
//
// The helpers below re-derive the expected parent/child links from the loop
// geometry with an independent point-in-polygon test, so a wrong link cannot
// pass just because it matches a hard-coded index.
// ---------------------------------------------------------------------------
namespace {

struct ContourSnapshot {
  bool ok = false;
  // Per contour: its vertices, exactly as returned in tessGetVertices().
  std::vector<std::vector<Vector2f>> loops;
  // Twice the signed area of each loop (positive = outer, negative = hole).
  std::vector<double> area2;
  std::vector<TESScontour> info;
  int component_count = 0;
};

double LoopArea2(const std::vector<Vector2f>& loop) {
  double area = 0;
  const size_t n = loop.size();
  for (size_t i = 0; i < n; ++i) {
    const Vector2f& a = loop[i];
    const Vector2f& b = loop[(i + 1) % n];
    area += static_cast<double>(a.x) * b.y - static_cast<double>(b.x) * a.y;
  }
  return area;
}

// Independent double-precision point-in-polygon test. Returns 1 inside,
// 0 outside, and -1 if the point lies exactly on an edge.
int PointInLoop(const std::vector<Vector2f>& loop,
                const Vector2f& p) {
  int inside = 0;
  const size_t n = loop.size();
  for (size_t i = 0; i < n; ++i) {
    const double ax = loop[i].x, ay = loop[i].y;
    const double bx = loop[(i + 1) % n].x, by = loop[(i + 1) % n].y;
    const double cross = (bx - ax) * (p.y - ay) - (by - ay) * (p.x - ax);
    if (cross == 0.0 && p.x >= std::min(ax, bx) && p.x <= std::max(ax, bx) &&
        p.y >= std::min(ay, by) && p.y <= std::max(ay, by)) {
      return -1;
    }
  }
  for (size_t i = 0; i < n; ++i) {
    const double ax = loop[i].x, ay = loop[i].y;
    const double bx = loop[(i + 1) % n].x, by = loop[(i + 1) % n].y;
    if ((ay > p.y) != (by > p.y)) {
      const double xint = ax + (p.y - ay) * (bx - ax) / (by - ay);
      if (p.x < xint) inside = !inside;
    }
  }
  return inside;
}

bool LoopInsideLoop(const std::vector<Vector2f>& child,
                    const std::vector<Vector2f>& parent) {
  for (const Vector2f& v : child) {
    const int r = PointInLoop(parent, v);
    if (r >= 0) return r == 1;
  }
  for (size_t i = 0; i < child.size(); ++i) {
    const Vector2f& a = child[i];
    const Vector2f& b = child[(i + 1) % child.size()];
    const Vector2f mid{(a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f};
    const int r = PointInLoop(parent, mid);
    if (r >= 0) return r == 1;
  }
  return false;
}

class BoundaryContourTest : public Libtess2Test {
 protected:
  void AddRing(const std::vector<Vector2f>& ring, bool reverse) {
    tessSetOption(tess, TESS_REVERSE_CONTOURS, reverse ? 1 : 0);
    tessAddContour(tess, kComponentCount, ring.data(),
                   kComponentCount * sizeof(TESSreal), ring.size());
  }

  ContourSnapshot TessellateContours(int winding_rule) {
    ContourSnapshot s;
    s.ok = tessTesselate(tess, winding_rule, TESS_BOUNDARY_CONTOURS, 0,
                         kComponentCount, nullptr) != 0;
    if (!s.ok) return s;
    const int n = tessGetContourCount(tess);
    EXPECT_EQ(n, tessGetElementCount(tess)) << "contour count must match";
    s.component_count = tessGetContourComponentCount(tess);
    const TESScontour* contours = tessGetContours(tess);
    if (n > 0 && contours == nullptr) {
      ADD_FAILURE() << "tessGetContours() must be non-null after output";
      return s;
    }
    if (n > 0) {
      s.info.assign(contours, contours + n);
    }
    const TESSindex* elems = tessGetElements(tess);
    const TESSreal* verts = tessGetVertices(tess);
    s.loops.resize(n);
    s.area2.resize(n);
    for (int i = 0; i < n; ++i) {
      const TESSindex base = elems[i * 2];
      const TESSindex count = elems[i * 2 + 1];
      EXPECT_EQ(base, s.info[i].base);
      EXPECT_EQ(count, s.info[i].count);
      for (TESSindex j = 0; j < count; ++j) {
        s.loops[i].push_back(
            {verts[(base + j) * kComponentCount],
             verts[(base + j) * kComponentCount + 1]});
      }
      s.area2[i] = LoopArea2(s.loops[i]);
    }
    return s;
  }

  // Verify the recorded parent of every contour is exactly the smallest loop
  // that geometrically contains it.
  void ExpectParentLinksMatchGeometry(const ContourSnapshot& s) {
    const int n = static_cast<int>(s.info.size());
    for (int i = 0; i < n; ++i) {
      int expected = TESS_UNDEF;
      double expected_area = 0;
      for (int j = 0; j < n; ++j) {
        if (i == j) continue;
        const double a = std::fabs(s.area2[j]);
        if (a <= std::fabs(s.area2[i])) continue;
        if (!LoopInsideLoop(s.loops[i], s.loops[j])) continue;
        if (expected == TESS_UNDEF || a < expected_area) {
          expected = j;
          expected_area = a;
        }
      }
      EXPECT_EQ(s.info[i].parent, expected)
          << "contour " << i << " parent should match geometric enclosure";
    }
  }

  // Verify depth, isHole, the child/sibling list, and component grouping are
  // all consistent with the parent links.
  void ExpectTreeConsistent(const ContourSnapshot& s) {
    const int n = static_cast<int>(s.info.size());
    std::vector<int> child_count(n, 0);
    for (int i = 0; i < n; ++i) {
      const TESScontour& c = s.info[i];
      EXPECT_EQ(c.isHole, s.area2[i] < 0 ? 1 : 0)
          << "isHole must match loop orientation for contour " << i;
      if (c.parent == TESS_UNDEF) {
        EXPECT_EQ(c.depth, 0) << "outermost contour must have depth 0";
      } else {
        ASSERT_GE(c.parent, 0);
        ASSERT_LT(c.parent, n);
        EXPECT_EQ(c.depth, s.info[c.parent].depth + 1)
            << "depth must be parent depth + 1";
        child_count[c.parent]++;
        // Siblings walk must reach this contour exactly once.
        bool found = false;
        for (int sib = s.info[c.parent].firstChild; sib != TESS_UNDEF;
             sib = s.info[sib].nextSibling) {
          ASSERT_GE(sib, 0);
          ASSERT_LT(sib, n);
          if (sib == i) found = true;
        }
        EXPECT_TRUE(found) << "contour " << i
                           << " missing from its parent's child list";
      }
    }
    for (int i = 0; i < n; ++i) {
      int listed = 0;
      for (int sib = s.info[i].firstChild; sib != TESS_UNDEF;
           sib = s.info[sib].nextSibling) {
        EXPECT_EQ(s.info[sib].parent, i);
        listed++;
      }
      EXPECT_EQ(listed, child_count[i]) << "child list of contour " << i
                                        << " must contain every child once";
    }
    // Components: every outer ring starts its own component, and every hole
    // shares the component of the nearest enclosing outer ring. Islands in a
    // hole are outer rings and therefore get a fresh component.
    for (int i = 0; i < n; ++i) {
      if (!s.info[i].isHole) {
        EXPECT_GE(s.info[i].component, 0)
            << "outer ring " << i << " must belong to a component";
      } else {
        int p = s.info[i].parent;
        while (p != TESS_UNDEF && s.info[p].isHole) p = s.info[p].parent;
        ASSERT_NE(p, TESS_UNDEF) << "hole " << i << " has no outer ring above";
        EXPECT_EQ(s.info[i].component, s.info[p].component)
            << "hole " << i << " must share its enclosing outer ring's "
            << "component";
      }
    }
    // Distinct outer rings have distinct component indices, and the number of
    // components equals the number of outer rings counted by the library.
    std::vector<int> outer_components;
    for (int i = 0; i < n; ++i) {
      if (!s.info[i].isHole) outer_components.push_back(s.info[i].component);
    }
    std::sort(outer_components.begin(), outer_components.end());
    EXPECT_EQ(std::adjacent_find(outer_components.begin(),
                                 outer_components.end()),
              outer_components.end())
        << "each outer ring must have a distinct component index";
    outer_components.erase(
        std::unique(outer_components.begin(), outer_components.end()),
        outer_components.end());
    EXPECT_EQ(static_cast<int>(outer_components.size()), s.component_count);
  }
};

std::vector<Vector2f> Rect(float x0, float y0, float x1, float y1) {
  return {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
}

}  // namespace

// A single outer ring plus one hole: one component, two contours, the hole is
// the child of the outer ring.
TEST_F(BoundaryContourTest, OuterRingWithHole) {
  AddRing(Rect(0, 0, 10, 10), false);
  AddRing(Rect(2, 2, 8, 8), true);
  const ContourSnapshot s = TessellateContours(TESS_WINDING_ODD);
  ASSERT_TRUE(s.ok);
  ASSERT_EQ(s.info.size(), 2u);
  EXPECT_EQ(s.component_count, 1);
  ExpectParentLinksMatchGeometry(s);
  ExpectTreeConsistent(s);

  int outer = -1, hole = -1;
  for (int i = 0; i < 2; ++i) {
    (s.info[i].isHole ? hole : outer) = i;
  }
  ASSERT_NE(outer, -1);
  ASSERT_NE(hole, -1);
  EXPECT_EQ(s.info[outer].parent, TESS_UNDEF);
  EXPECT_EQ(s.info[outer].depth, 0);
  EXPECT_EQ(s.info[hole].parent, outer);
  EXPECT_EQ(s.info[hole].depth, 1);
  EXPECT_EQ(s.info[outer].firstChild, hole);
  EXPECT_EQ(s.info[outer].component, s.info[hole].component);
}

// An island inside the hole creates a second filled component nested two
// levels deep.
TEST_F(BoundaryContourTest, IslandInsideHole) {
  AddRing(Rect(0, 0, 10, 10), false);
  AddRing(Rect(2, 2, 8, 8), true);
  AddRing(Rect(4, 4, 6, 6), false);
  const ContourSnapshot s = TessellateContours(TESS_WINDING_ODD);
  ASSERT_TRUE(s.ok);
  ASSERT_EQ(s.info.size(), 3u);
  EXPECT_EQ(s.component_count, 2);
  ExpectParentLinksMatchGeometry(s);
  ExpectTreeConsistent(s);

  // Components: {outer, hole} and {island}.
  int outer = -1, hole = -1, island = -1;
  for (int i = 0; i < 3; ++i) {
    if (s.info[i].depth == 0) outer = i;
    else if (s.info[i].depth == 1) hole = i;
    else island = i;
  }
  ASSERT_NE(outer, -1);
  ASSERT_NE(hole, -1);
  ASSERT_NE(island, -1);
  EXPECT_EQ(s.info[island].parent, hole);
  EXPECT_EQ(s.info[hole].firstChild, island);
  EXPECT_NE(s.info[island].component, s.info[outer].component);
  EXPECT_EQ(s.info[island].depth, 2);
}

// Four nested rings: outer, hole, island, hole-in-island. This exercises a
// chain deeper than one level in the tree.
TEST_F(BoundaryContourTest, DeepNesting) {
  AddRing(Rect(0, 0, 20, 20), false);
  AddRing(Rect(1, 1, 19, 19), true);
  AddRing(Rect(2, 2, 18, 18), false);
  AddRing(Rect(3, 3, 17, 17), true);
  const ContourSnapshot s = TessellateContours(TESS_WINDING_ODD);
  ASSERT_TRUE(s.ok);
  ASSERT_EQ(s.info.size(), 4u);
  EXPECT_EQ(s.component_count, 2);
  ExpectParentLinksMatchGeometry(s);
  ExpectTreeConsistent(s);
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(s.info[i].depth, i);
  }
}

// The hierarchy must not depend on input contour order. Adding the same rings
// in a different order yields the same parent/child relations (up to the new
// contour indices).
TEST_F(BoundaryContourTest, InputRingOrderDoesNotChangeHierarchy) {
  // hole, island, outer, in that order.
  AddRing(Rect(2, 2, 8, 8), true);
  AddRing(Rect(4, 4, 6, 6), false);
  AddRing(Rect(0, 0, 10, 10), false);
  const ContourSnapshot s = TessellateContours(TESS_WINDING_ODD);
  ASSERT_TRUE(s.ok);
  ASSERT_EQ(s.info.size(), 3u);
  EXPECT_EQ(s.component_count, 2);
  ExpectParentLinksMatchGeometry(s);
  ExpectTreeConsistent(s);

  // Recover the depth per ring from geometry: outer depth 0, hole depth 1,
  // island depth 2, regardless of input order.
  std::vector<int> depths;
  for (const TESScontour& c : s.info) depths.push_back(c.depth);
  std::sort(depths.begin(), depths.end());
  EXPECT_EQ(depths, (std::vector<int>{0, 1, 2}));
}

// A hole tangent to the outer ring at one vertex is merged into a single
// boundary loop by the sweep; no separate hole contour should be emitted, and
// the remaining loop is a single component.
TEST_F(BoundaryContourTest, HoleTangentToOuterRingFusesLoops) {
  AddRing(Rect(0, 0, 10, 10), false);
  // Triangle hole whose apex (0,5) lies on the outer ring's left edge.
  AddRing({{0, 5}, {3, 3}, {3, 7}}, true);
  const ContourSnapshot s = TessellateContours(TESS_WINDING_ODD);
  ASSERT_TRUE(s.ok);
  ASSERT_EQ(s.info.size(), 1u);
  EXPECT_EQ(s.component_count, 1);
  ExpectParentLinksMatchGeometry(s);
  ExpectTreeConsistent(s);
  EXPECT_EQ(s.info[0].parent, TESS_UNDEF);
  EXPECT_EQ(s.info[0].isHole, 0);
}

// An island touching the hole boundary at a single vertex still has to be
// recognised as a separate filled component nested inside the hole.
TEST_F(BoundaryContourTest, IslandTouchingHoleVertex) {
  AddRing(Rect(0, 0, 10, 10), false);
  AddRing(Rect(2, 2, 8, 8), true);
  // Island touching the hole corner at (8,8).
  AddRing({{8, 8}, {6, 7}, {7, 6}}, false);
  const ContourSnapshot s = TessellateContours(TESS_WINDING_ODD);
  ASSERT_TRUE(s.ok);
  ASSERT_EQ(s.info.size(), 3u);
  EXPECT_EQ(s.component_count, 2);
  ExpectParentLinksMatchGeometry(s);
  ExpectTreeConsistent(s);

  int island = -1;
  for (int i = 0; i < 3; ++i) {
    if (s.info[i].depth == 2) island = i;
  }
  ASSERT_NE(island, -1);
  EXPECT_EQ(s.info[s.info[island].parent].depth, 1);
}

// A hole sharing a whole edge with the outer ring is also fused into the
// outer loop; the hierarchy stays a single ring.
TEST_F(BoundaryContourTest, HoleSharingOuterEdgeFusesLoops) {
  AddRing(Rect(0, 0, 10, 10), false);
  // Square hole lying on the outer ring's bottom edge segment [0,2]x{0}.
  AddRing({{0, 0}, {2, 0}, {2, 2}, {0, 2}}, true);
  const ContourSnapshot s = TessellateContours(TESS_WINDING_ODD);
  ASSERT_TRUE(s.ok);
  ASSERT_EQ(s.info.size(), 1u);
  EXPECT_EQ(s.component_count, 1);
  ExpectParentLinksMatchGeometry(s);
  ExpectTreeConsistent(s);
}

// Two islands touching the same hole at a shared vertex stay two separate
// components, both children of the same hole.
TEST_F(BoundaryContourTest, TwoIslandsTouchingAtVertex) {
  AddRing(Rect(0, 0, 12, 12), false);
  AddRing(Rect(1, 1, 11, 11), true);
  AddRing(Rect(3, 3, 6, 6), false);
  AddRing(Rect(6, 6, 9, 9), false);
  const ContourSnapshot s = TessellateContours(TESS_WINDING_ODD);
  ASSERT_TRUE(s.ok);
  ASSERT_EQ(s.info.size(), 4u);
  EXPECT_EQ(s.component_count, 3);
  ExpectParentLinksMatchGeometry(s);
  ExpectTreeConsistent(s);
}

// A channel-shaped hole reaching through the outer ring splits the filled area
// into separate components, each of which must be numbered independently.
TEST_F(BoundaryContourTest, HoleSplittingIntoMultipleComponents) {
  AddRing(Rect(0, 0, 10, 10), false);
  // Horizontal channel crossing the whole outer ring.
  AddRing({{-1, 4}, {11, 4}, {11, 6}, {-1, 6}}, true);
  const ContourSnapshot s = TessellateContours(TESS_WINDING_ODD);
  ASSERT_TRUE(s.ok);
  ExpectParentLinksMatchGeometry(s);
  ExpectTreeConsistent(s);
  // Every emitted contour is an outer ring of its own component here.
  for (const TESScontour& c : s.info) {
    EXPECT_EQ(c.parent, TESS_UNDEF);
    EXPECT_EQ(c.isHole, 0);
  }
  EXPECT_EQ(s.component_count, static_cast<int>(s.info.size()));
}

// The hierarchy is only meaningful for boundary-contour output; other element
// types must report no contour data.
TEST_F(BoundaryContourTest, HierarchyUnavailableForPolygonOutput) {
  AddRing(Rect(0, 0, 10, 10), false);
  AddRing(Rect(2, 2, 8, 8), true);
  ASSERT_NE(tessTesselate(tess, TESS_WINDING_ODD, TESS_POLYGONS,
                          kNumTriangleVertices, kComponentCount, nullptr),
            0);
  EXPECT_EQ(tessGetContourCount(tess), 0);
  EXPECT_EQ(tessGetContours(tess), nullptr);
  EXPECT_EQ(tessGetContourComponentCount(tess), 0);
}

namespace {

struct AllocStats {
  int allocs = 0;
  int frees = 0;
  long long bytes_out = 0;
};

void* CountingAlloc(void* user_data, unsigned int size) {
  auto* stats = static_cast<AllocStats*>(user_data);
  stats->allocs++;
  stats->bytes_out += size;
  return malloc(size);
}

void* CountingRealloc(void* user_data, void* ptr, unsigned int size) {
  (void)user_data;
  return realloc(ptr, size);
}

void CountingFree(void* user_data, void* ptr) {
  auto* stats = static_cast<AllocStats*>(user_data);
  if (ptr != nullptr) stats->frees++;
  free(ptr);
}

}  // namespace

// The contour hierarchy buffer must be allocated and released through the
// caller supplied allocator, so a client using a preallocated arena can rely
// on it. Every allocation made while tessellating must be released by
// tessDeleteTess.
TEST(BoundaryContourAllocTest, ContourBufferUsesCustomAllocator) {
  AllocStats stats;
  TESSalloc alloc{
      CountingAlloc,   CountingRealloc, CountingFree,   &stats,
      /*meshEdgeBucketSize=*/512, /*meshVertexBucketSize=*/512,
      /*meshFaceBucketSize=*/256, /*dictNodeBucketSize=*/512,
      /*regionBucketSize=*/256,   /*extraVertices=*/0,
  };

  TESStesselator* tess = tessNewTess(&alloc);
  ASSERT_NE(tess, nullptr);

  const std::vector<Vector2f> outer = {{0, 0}, {10, 0}, {10, 10}, {0, 10}};
  const std::vector<Vector2f> hole = {{2, 2}, {8, 2}, {8, 8}, {2, 8}};
  tessSetOption(tess, TESS_REVERSE_CONTOURS, 0);
  tessAddContour(tess, kComponentCount, outer.data(),
                 kComponentCount * sizeof(TESSreal), outer.size());
  tessSetOption(tess, TESS_REVERSE_CONTOURS, 1);
  tessAddContour(tess, kComponentCount, hole.data(),
                 kComponentCount * sizeof(TESSreal), hole.size());

  ASSERT_NE(tessTesselate(tess, TESS_WINDING_ODD, TESS_BOUNDARY_CONTOURS, 0,
                          kComponentCount, nullptr),
            0);
  ASSERT_EQ(tessGetContourCount(tess), 2);
  const TESScontour* contours = tessGetContours(tess);
  ASSERT_NE(contours, nullptr);
  // At least the contour record array must have come from our allocator.
  EXPECT_GE(stats.allocs, 1);

  tessDeleteTess(tess);
  // All client-visible allocations (vertices, elements, indices, contours)
  // were released; the buckets are freed through the same allocator.
  EXPECT_EQ(stats.allocs, stats.frees);
}

}  // namespace
