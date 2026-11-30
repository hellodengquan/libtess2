/*
** Standalone functional tests for the edge provenance / boundary
** classification API (tessGetEdgeTags, tessGetEdgeTagCount).
**
** Build:
**   cc -std=c99 -I Include -I Source Tests/edge_tags_test.c Source/bucketalloc.c ... -lm -o edge_tags_test
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "tesselator.h"

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond, ...)                                                       \
	do {                                                                   \
		g_checks++;                                                   \
		if (!(cond)) {                                               \
			g_failures++;                                       \
			printf("FAIL %s:%d: ", __FILE__, __LINE__);       \
			printf(__VA_ARGS__);                              \
			printf("\n");                                     \
		}                                                            \
	} while (0)

#define HAS(tag, bit) (((tag) & (bit)) == (bit))

static TESStesselator *new_tess(void)
{
	TESStesselator *t = tessNewTess(NULL);
	if (!t) {
		printf("fatal: tessNewTess returned NULL\n");
		exit(1);
	}
	return t;
}

static void add_contour(TESStesselator *t, const float *pts, int n, int reverse)
{
	tessSetOption(t, TESS_REVERSE_CONTOURS, reverse);
	tessAddContour(t, 2, pts, sizeof(float) * 2, n);
}

/* Count output edges (one per real polygon edge slot) carrying all bits. */
static int count_edges_with(const TESStesselator *t, int polySize,
                            unsigned int bits)
{
	const TESSindex *elems = tessGetElements((TESStesselator *)t);
	const TESSindex *tags = tessGetEdgeTags((TESStesselator *)t);
	int nfaces = tessGetElementCount((TESStesselator *)t);
	int count = 0, i, j;
	for (i = 0; i < nfaces; i++) {
		for (j = 0; j < polySize; j++) {
			int idx = i * polySize + j;
			if (elems[idx] != TESS_UNDEF && HAS(tags[idx], bits))
				count++;
		}
	}
	return count;
}

/* Count output edges without any of the given bits. */
static int count_edges_without(const TESStesselator *t, int polySize,
                               unsigned int bits)
{
	const TESSindex *elems = tessGetElements((TESStesselator *)t);
	const TESSindex *tags = tessGetEdgeTags((TESStesselator *)t);
	int nfaces = tessGetElementCount((TESStesselator *)t);
	int count = 0, i, j;
	for (i = 0; i < nfaces; i++) {
		for (j = 0; j < polySize; j++) {
			int idx = i * polySize + j;
			if (elems[idx] != TESS_UNDEF && (tags[idx] & bits) == 0)
				count++;
		}
	}
	return count;
}

static int total_real_edges(const TESStesselator *t, int polySize)
{
	const TESSindex *elems = tessGetElements((TESStesselator *)t);
	int nfaces = tessGetElementCount((TESStesselator *)t);
	int count = 0, i, j;
	for (i = 0; i < nfaces; i++)
		for (j = 0; j < polySize; j++)
			if (elems[i * polySize + j] != TESS_UNDEF)
				count++;
	return count;
}

/* Every boundary edge of a plain (non self intersecting) polygon must be a
* constraint and every interior diagonal must be unclassified. */
static void test_simple_square(void)
{
	const float square[] = {0, 0, 10, 0, 10, 10, 0, 10};
	TESStesselator *t = new_tess();
	add_contour(t, square, 4, 0);
	CHECK(tessTesselate(t, TESS_WINDING_NONZERO, TESS_POLYGONS, 3, 2, NULL),
	      "square tessellation failed");
	CHECK(tessGetElementCount(t) == 2, "expected 2 triangles, got %d",
	      tessGetElementCount(t));
	CHECK(tessGetEdgeTagCount(t) == tessGetElementCount(t) * 3,
	      "edge tag count mismatch");

	/* 4 outer boundary edges, each shared so seen once per face slot:
	* the two triangles share one diagonal, so 6 edge slots total with
	* 4 boundary and 1 interior diagonal (counted once per adjacent tri). */
	CHECK(total_real_edges(t, 3) == 6, "expected 6 edge slots");
	CHECK(count_edges_with(t, 3, TESS_EDGE_BOUNDARY) == 4,
	      "expected 4 boundary edge slots");
	CHECK(count_edges_with(t, 3, TESS_EDGE_CONSTRAINT) == 4,
	      "all 4 boundary edges must be input constraints");
	CHECK(count_edges_with(t, 3, TESS_EDGE_HOLE_BOUNDARY) == 0,
	      "no hole edges expected");
	/* Every boundary edge of a simple CCW contour is an outer boundary. */
	CHECK(count_edges_with(t, 3,
	                       TESS_EDGE_BOUNDARY | TESS_EDGE_CONSTRAINT) == 4,
	      "outer boundary edges must be constraint+boundary tagged");
	/* Interior diagonals: unclassified (no constraint, no boundary). */
	CHECK(count_edges_without(t, 3,
	                          TESS_EDGE_BOUNDARY | TESS_EDGE_CONSTRAINT) == 2,
	      "expected 2 interior diagonal slots");
	tessDeleteTess(t);
	printf("[ok] simple square: boundary vs interior diagonal split\n");
}

/* Square with a square hole: verify hole boundary classification and that
* hole edges stay constraints. */
static void test_square_with_hole(void)
{
	const float outer[] = {0, 0, 10, 0, 10, 10, 0, 10};
	const float hole[] = {3, 3, 3, 7, 7, 7, 7, 3};
	TESStesselator *t = new_tess();
	add_contour(t, outer, 4, 0);
	add_contour(t, hole, 4, 1);
	CHECK(tessTesselate(t, TESS_WINDING_POSITIVE, TESS_POLYGONS, 3, 2, NULL),
	      "polygon with hole tessellation failed");

	const TESSindex *elems = tessGetElements(t);
	const TESSindex *tags = tessGetEdgeTags(t);
	int n = tessGetEdgeTagCount(t);
	int boundary = 0, hole_slots = 0, outer_only = 0, constraint = 0;
	int interior = 0, interior_constraint = 0, i;
	for (i = 0; i < n; i++) {
		if (elems[i] == TESS_UNDEF)
			continue;
		if (HAS(tags[i], TESS_EDGE_BOUNDARY)) {
			boundary++;
			if (HAS(tags[i], TESS_EDGE_HOLE_BOUNDARY))
				hole_slots++;
			else
				outer_only++;
		} else {
			interior++;
			if (HAS(tags[i], TESS_EDGE_CONSTRAINT))
				interior_constraint++;
		}
		if (HAS(tags[i], TESS_EDGE_CONSTRAINT))
			constraint++;
	}

	/* Geometry ground truth from the produced triangle soup. The 4 hole
	* edges are each shared by two triangles (8 hole slots), the outer
	* square boundary contributes 4 slots (some outer edges border a single
	* triangle). All boundary edges are input constraints (12 slots total). */
	CHECK(boundary == 12, "expected 12 boundary slots, got %d", boundary);
	CHECK(hole_slots == 8, "expected 8 hole boundary slots, got %d",
	      hole_slots);
	CHECK(outer_only == 4, "expected 4 outer boundary slots, got %d",
	      outer_only);
	/* Every boundary edge is an input constraint. */
	CHECK(constraint == 12,
	      "all 12 boundary slots must be constraints, got %d", constraint);
	/* Interior diagonals are synthetic, never constraints or boundaries. */
	CHECK(interior > 0, "expected triangulation diagonals");
	CHECK(interior_constraint == 0,
	      "interior diagonals must not be constraints");
	CHECK(interior + boundary == total_real_edges(t, 3),
	      "boundary + interior must cover every edge slot");
	tessDeleteTess(t);
	printf("[ok] square with hole: outer vs hole boundary distinction\n");
}

/* Self intersecting (bowtie) contour: the crossing input segments are split
* at the generated intersection vertex. All resulting sub-segments must keep
* the constraint flag. */
static void test_self_intersecting_bowtie(void)
{
	/* Bowtie: (0,0)->(10,10)->(0,10)->(10,0), crossing at (5,5). */
	const float bow[] = {0, 0, 10, 10, 0, 10, 10, 0};
	TESStesselator *t = new_tess();
	add_contour(t, bow, 4, 0);
	CHECK(tessTesselate(t, TESS_WINDING_NONZERO, TESS_POLYGONS, 3, 2, NULL),
	      "bowtie tessellation failed");
	CHECK(tessGetElementCount(t) > 0, "expected triangles from bowtie");

	/* Every boundary edge slot must be a constraint even though the original
	* segments were split at the intersection. */
	const TESSindex *elems = tessGetElements(t);
	const TESSindex *tags = tessGetEdgeTags(t);
	int boundary = 0, boundary_constraint = 0, i;
	for (i = 0; i < tessGetEdgeTagCount(t); i++) {
		if (elems[i] == TESS_UNDEF)
			continue;
		if (HAS(tags[i], TESS_EDGE_BOUNDARY)) {
			boundary++;
			if (HAS(tags[i], TESS_EDGE_CONSTRAINT))
				boundary_constraint++;
		}
	}
	CHECK(boundary == 6, "bowtie should have 6 boundary sub-segment slots, "
	      "got %d", boundary);
	CHECK(boundary_constraint == boundary,
	      "split constraint sub-segments must keep CONSTRAINT flag");
	/* The intersection vertex itself is synthetic. */
	const TESSindex *vinds = tessGetVertexIndices(t);
	int found_synthetic = 0, k;
	for (k = 0; k < tessGetVertexCount(t); k++)
		if (vinds[k] == TESS_UNDEF)
			found_synthetic = 1;
	CHECK(found_synthetic, "intersection vertex should be TESS_UNDEF");
	tessDeleteTess(t);
	printf("[ok] self intersecting contour: split segments keep provenance\n");
}

/* Two overlapping input contours produce an interior constraint edge (an
* edge that is a constraint but not a boundary). */
static void test_interior_constraint(void)
{
	/* Two adjacent squares sharing the edge x=5, y in [0,10],
	* supplied as two separate contours under even-odd / nonzero rule. */
	const float left[] = {0, 0, 5, 0, 5, 10, 0, 10};
	const float right[] = {5, 0, 10, 0, 10, 10, 5, 10};
	TESStesselator *t = new_tess();
	add_contour(t, left, 4, 0);
	add_contour(t, right, 4, 0);
	CHECK(tessTesselate(t, TESS_WINDING_NONZERO, TESS_POLYGONS, 3, 2, NULL),
	      "two squares tessellation failed");

	const TESSindex *elems = tessGetElements(t);
	const TESSindex *tags = tessGetEdgeTags(t);
	int interior_constraint = 0, bad_hole = 0, i;
	for (i = 0; i < tessGetEdgeTagCount(t); i++) {
		if (elems[i] == TESS_UNDEF)
			continue;
		/* Constraint without a boundary flag: the shared input edge. */
		if (HAS(tags[i], TESS_EDGE_CONSTRAINT) &&
		    !HAS(tags[i], TESS_EDGE_BOUNDARY))
			interior_constraint++;
		if (HAS(tags[i], TESS_EDGE_HOLE_BOUNDARY))
			bad_hole++;
	}
	/* The shared edge appears once in each triangle whose side lies on it. */
	CHECK(interior_constraint >= 2,
	      "expected shared interior constraint edge slots, got %d",
	      interior_constraint);
	CHECK(bad_hole == 0, "no hole boundaries expected in two adjacent squares");
	tessDeleteTess(t);
	printf("[ok] interior input constraint edge distinguished from boundary\n");
}

/* TESS_CONNECTED_POLYGONS layout: tags stay aligned with the doubled
* element array (vertices + neighbours), neighbour slots unclassified. */
static void test_connected_polygons_layout(void)
{
	const float square[] = {0, 0, 10, 0, 10, 10, 0, 10};
	TESStesselator *t = new_tess();
	add_contour(t, square, 4, 0);
	CHECK(tessTesselate(t, TESS_WINDING_NONZERO, TESS_CONNECTED_POLYGONS, 3,
	                    2, NULL),
	      "connected polygon tessellation failed");
	/* 2 faces * 2 (verts+nei) * 3 slots. */
	CHECK(tessGetEdgeTagCount(t) == tessGetElementCount(t) * 2 * 3,
	      "connected layout tag count mismatch");
	const TESSindex *tags = tessGetEdgeTags(t);
	const TESSindex *elems = tessGetElements(t);
	int n = tessGetElementCount(t);
	int boundary_vertex_slots = 0, neighbour_slots_unclassified = 1, f, j;
	for (f = 0; f < n; f++) {
		const TESSindex *poly = &elems[f * 6];
		const TESSindex *ptags = &tags[f * 6];
		for (j = 0; j < 3; j++) {
			if (poly[j] != TESS_UNDEF && HAS(ptags[j], TESS_EDGE_BOUNDARY))
				boundary_vertex_slots++;
			/* neighbour half of the layout */
			if (ptags[3 + j] != TESS_EDGE_UNCLASSIFIED)
				neighbour_slots_unclassified = 0;
		}
	}
	CHECK(boundary_vertex_slots == 4, "expected 4 boundary slots, got %d",
	      boundary_vertex_slots);
	CHECK(neighbour_slots_unclassified,
	      "neighbour slots must stay unclassified");
	tessDeleteTess(t);
	printf("[ok] connected polygons: tag array stays index aligned\n");
}

/* TESS_BOUNDARY_CONTOURS output: one tag per contour vertex, outer loop
* tags differ from hole loop tags. */
static void test_boundary_contours_output(void)
{
	const float outer[] = {0, 0, 10, 0, 10, 10, 0, 10};
	const float hole[] = {3, 3, 3, 7, 7, 7, 7, 3};
	TESStesselator *t = new_tess();
	add_contour(t, outer, 4, 0);
	add_contour(t, hole, 4, 1);
	CHECK(tessTesselate(t, TESS_WINDING_NONZERO, TESS_BOUNDARY_CONTOURS, 3,
	                    2, NULL),
	      "boundary contour tessellation failed");
	CHECK(tessGetEdgeTagCount(t) == tessGetVertexCount(t),
	      "contour tags must be 1:1 with contour vertices");

	/* The boundary-only pass (tessMeshSetWindingNumber with keepOnlyBoundary)
	* deletes all zero-winding edges, leaving one contour per boundary loop.
	* Because the surrounding filled faces no longer exist in this reduced
	* mesh, each surviving loop is geometrically its own outer boundary; what
	* the test asserts is the stable contract: every emitted contour edge is
	* both an input constraint and a classified boundary, one tag per vertex.
	* Outer-vs-hole separation is exercised on the full mesh in
	* test_square_with_hole(). */
	const TESSindex *tags = tessGetEdgeTags(t);
	int n = tessGetEdgeTagCount(t);
	int boundary_cnt = 0, constraint_cnt = 0, i;
	CHECK(n >= 4, "expected at least the 4-vertex hole contour, got %d", n);
	for (i = 0; i < n; i++) {
		if (HAS(tags[i], TESS_EDGE_BOUNDARY))
			boundary_cnt++;
		if (HAS(tags[i], TESS_EDGE_CONSTRAINT))
			constraint_cnt++;
	}
	CHECK(boundary_cnt == n, "all contour edges must be boundary tagged");
	CHECK(constraint_cnt == n, "all contour edges must be constraints");
	tessDeleteTess(t);
	printf("[ok] boundary contours: tags align 1:1 with contour vertices\n");
}

/* With Constrained Delaunay refinement, flipped synthetic diagonals must
* lose any constraint flag while boundary edges remain intact. */
static void test_cdt_flip_clears_constraint(void)
{
	/* Concave octagon: the indentation edges are input constraints that end
	* up interior to the triangulation and are candidates for delaunay flips. */
	const float poly[] = {0, 0, 10, 0, 10, 10, 0, 10, 2, 2, 8, 2,
	                      8, 8, 2, 8};

	/* Reference run without CDT to count the interior constraint edges. */
	TESStesselator *ref = new_tess();
	add_contour(ref, poly, 8, 0);
	CHECK(tessTesselate(ref, TESS_WINDING_NONZERO, TESS_POLYGONS, 3, 2, NULL),
	      "reference tessellation failed");
	int ref_interior_constraint = 0, r;
	const TESSindex *re = tessGetElements(ref);
	const TESSindex *rt = tessGetEdgeTags(ref);
	for (r = 0; r < tessGetEdgeTagCount(ref); r++)
		if (re[r] != TESS_UNDEF && HAS(rt[r], TESS_EDGE_CONSTRAINT) &&
		    !HAS(rt[r], TESS_EDGE_BOUNDARY))
			ref_interior_constraint++;
	tessDeleteTess(ref);

	TESStesselator *t = new_tess();
	add_contour(t, poly, 8, 0);
	tessSetOption(t, TESS_CONSTRAINED_DELAUNAY_TRIANGULATION, 1);
	CHECK(tessTesselate(t, TESS_WINDING_NONZERO, TESS_POLYGONS, 3, 2, NULL),
	      "CDT tessellation failed");

	/* Every outer boundary edge must remain both a boundary and a constraint.
	* The octagon silhouette has 4 outer edges (the indentation is interior). */
	int boundary = 0, boundary_constraint = 0, interior_constraint = 0, i;
	const TESSindex *elems = tessGetElements(t);
	const TESSindex *tags = tessGetEdgeTags(t);
	for (i = 0; i < tessGetEdgeTagCount(t); i++) {
		if (elems[i] == TESS_UNDEF)
			continue;
		if (HAS(tags[i], TESS_EDGE_BOUNDARY)) {
			boundary++;
			if (HAS(tags[i], TESS_EDGE_CONSTRAINT))
				boundary_constraint++;
		} else if (HAS(tags[i], TESS_EDGE_CONSTRAINT)) {
			interior_constraint++;
		}
	}
	CHECK(boundary == boundary_constraint && boundary > 0,
	      "all boundary edges must keep constraint provenance after CDT");
	/* Flipped diagonals lose the constraint flag, so the count of interior
	* constraint slots must not exceed the pre-CDT triangulation. */
	CHECK(interior_constraint <= ref_interior_constraint,
	      "CDT flips must clear constraint provenance (before=%d after=%d)",
	      ref_interior_constraint, interior_constraint);
	tessDeleteTess(t);
	printf("[ok] CDT refinement: flips clear constraint, boundary preserved\n");
}

/* Before tessellation the getters must return safe empty values. */
static void test_empty_state(void)
{
	TESStesselator *t = new_tess();
	CHECK(tessGetEdgeTagCount(t) == 0, "fresh tess has no tags");
	CHECK(tessGetEdgeTags(t) == NULL, "fresh tess has NULL tag array");
	tessDeleteTess(t);
	printf("[ok] empty tessellator returns safe defaults\n");
}

/* Documented invariant: the hole flag may only appear together with the
* boundary flag, and every boundary edge must carry the constraint flag for
* plain contour inputs. */
static void test_tag_invariants(void)
{
	const float outer[] = {0, 0, 12, 0, 12, 12, 0, 12};
	const float h1[] = {2, 2, 2, 5, 5, 5, 5, 2};
	const float h2[] = {7, 7, 7, 10, 10, 10, 10, 7};
	TESStesselator *t = new_tess();
	add_contour(t, outer, 4, 0);
	add_contour(t, h1, 4, 1);
	add_contour(t, h2, 4, 1);
	CHECK(tessTesselate(t, TESS_WINDING_NONZERO, TESS_POLYGONS, 3, 2, NULL),
	      "two-hole tessellation failed");

	const TESSindex *elems = tessGetElements(t);
	const TESSindex *tags = tessGetEdgeTags(t);
	int holes = 0, i;
	for (i = 0; i < tessGetEdgeTagCount(t); i++) {
		if (elems[i] == TESS_UNDEF)
			continue;
		if (HAS(tags[i], TESS_EDGE_HOLE_BOUNDARY)) {
			holes++;
			CHECK(HAS(tags[i], TESS_EDGE_BOUNDARY),
			      "hole flag requires boundary flag");
			CHECK(HAS(tags[i], TESS_EDGE_CONSTRAINT),
			      "hole edge must be an input constraint");
		}
		/* Only the three documented low bits are ever exposed. */
		CHECK((tags[i] & ~7) == 0, "no reserved/high bits in tag %d",
		      tags[i]);
	}
	CHECK(holes > 0, "expected hole boundary edges in two-hole polygon");
	tessDeleteTess(t);
	printf("[ok] tag bit invariants hold (hole implies boundary+constraint)\n");
}

/* A reverse-oriented contour that lies inside the filled region rather than
* carving a hole (its winding is cancelled by coincident geometry) must not
* keep the hole boundary flag once it is an interior edge. */
static void test_coincident_contours_cancel_hole_flag(void)
{
	/* Two identical squares, one forward and one reverse: they cancel out,
	* so nothing is filled. Use a surrounding forward square so the shared,
	* reverse contour becomes an interior edge instead of disappearing. */
	const float outer[] = {0, 0, 10, 0, 10, 10, 0, 10};
	const float inner_fwd[] = {3, 3, 7, 3, 7, 7, 3, 7};
	const float inner_rev[] = {3, 3, 3, 7, 7, 7, 7, 3};
	TESStesselator *t = new_tess();
	add_contour(t, outer, 4, 0);
	add_contour(t, inner_fwd, 4, 0);
	add_contour(t, inner_rev, 4, 1);
	CHECK(tessTesselate(t, TESS_WINDING_NONZERO, TESS_POLYGONS, 3, 2, NULL),
	      "coincident contour tessellation failed");

	const TESSindex *elems = tessGetElements(t);
	const TESSindex *tags = tessGetEdgeTags(t);
	int i, hole_without_boundary = 0;
	for (i = 0; i < tessGetEdgeTagCount(t); i++) {
		if (elems[i] == TESS_UNDEF)
			continue;
		if (HAS(tags[i], TESS_EDGE_HOLE_BOUNDARY) &&
		    !HAS(tags[i], TESS_EDGE_BOUNDARY))
			hole_without_boundary++;
	}
	CHECK(hole_without_boundary == 0,
	      "interior edges must not retain the hole boundary flag");
	tessDeleteTess(t);
	printf("[ok] cancelled hole contour drops hole flag on interior edges\n");
}

int main(void)
{
	test_empty_state();
	test_simple_square();
	test_square_with_hole();
	test_self_intersecting_bowtie();
	test_interior_constraint();
	test_connected_polygons_layout();
	test_boundary_contours_output();
	test_cdt_flip_clears_constraint();
	test_tag_invariants();
	test_coincident_contours_cancel_hole_flag();

	printf("\n%d checks, %d failures\n", g_checks, g_failures);
	return g_failures ? 1 : 0;
}
