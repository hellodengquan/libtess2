/* Minimal reproducible case for the degenerate-input assertion discussed in
 * scan-event-sectors.md §5.2/§6: a triangle and a zero-area collinear quad that
 * partially overlaps one of its edges, both with TESS_REVERSE_CONTOURS=1.
 * In an NDEBUG build tessTesselate() returns 0; in a debug build AddRightEdges
 * trips assert( VertLeq( e->Org, e->Dst ) ) at Source/sweep.c:350. */
#include <stdio.h>
#include "tess.h"
int main(void){
  TESStesselator *t = tessNewTess(NULL);
  float tri[] = {3,1, 0,3, 0,4};
  float quad[] = {4,0, 3,1, 2,2, 1,3};
  tessSetOption(t, TESS_REVERSE_CONTOURS, 1);
  tessAddContour(t, 2, tri, 2*sizeof(TESSreal), 3);
  tessSetOption(t, TESS_REVERSE_CONTOURS, 1);
  tessAddContour(t, 2, quad, 2*sizeof(TESSreal), 4);
  int ok = tessTesselate(t, TESS_WINDING_ODD, TESS_POLYGONS, 3, 2, NULL);
  printf("ok=%d status=%d\n", ok, tessGetStatus(t));
  tessDeleteTess(t);
  return 0;
}
