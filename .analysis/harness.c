#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "tesselator.h"

static void add(TESStesselator *t, const float *p, int n, int reverse) {
  tessSetOption(t, TESS_REVERSE_CONTOURS, reverse);
  tessAddContour(t, 2, p, 2*sizeof(TESSreal), n);
}

static void run(const char *name, int winding, int elemType) {
  printf("=== %s winding=%d elem=%d ===\n", name, winding, elemType);
  TESStesselator *t = tessNewTess(NULL);
  if (!t) { printf("no tess\n"); return; }

  if (!strcmp(name, "diag-squares")) {
    float a[] = {0,0, 1,0, 1,1, 0,1};
    float b[] = {1,1, 2,1, 2,2, 1,2};
    add(t,a,4,0); add(t,b,4,0);
  } else if (!strcmp(name, "side-squares")) {
    float a[] = {0,0, 1,0, 1,1, 0,1};
    float b[] = {1,0, 2,0, 2,1, 1,1};
    add(t,a,4,0); add(t,b,4,0);
  } else if (!strcmp(name, "quadrants")) {
    float a[] = {0,0, 1,0, 1,1, 0,1};
    float b[] = {0,0, 0,-1, 1,-1, 1,0};
    float c[] = {0,0, -1,0, -1,-1, 0,-1};
    float d[] = {0,0, -1,0, -1,1, 0,1};
    add(t,a,4,0); add(t,b,4,0); add(t,c,4,0); add(t,d,4,0);
  } else if (!strcmp(name, "hole-touching-corner")) {
    float o[] = {0,0, 4,0, 4,4, 0,4};
    float h[] = {0,0, 0,2, 2,2, 2,0};
    add(t,o,4,0); add(t,h,4,0);  /* hole CCW -> natural -1? no: CCW gives +1; use reverse */
  } else if (!strcmp(name, "hole-touching-corner-fixed")) {
    float o[] = {0,0, 4,0, 4,4, 0,4};
    float h[] = {0,0, 0,2, 2,2, 2,0};
    add(t,o,4,0); add(t,h,4,1);  /* CCW hole flipped to -1 */
  } else if (!strcmp(name, "hole-touching-vertex")) {
    float o[] = {0,0, 4,0, 4,4, 0,4};
    float h[] = {2,0, 2,1, 3,1, 3,0};
    add(t,o,4,0); add(t,h,4,1);
  } else if (!strcmp(name, "two-CCW-squares-hole")) {
    float o[] = {0,0, 4,0, 4,4, 0,4};
    float h[] = {1,1, 3,1, 3,3, 1,3};
    add(t,o,4,0); add(t,h,4,1);
  } else if (!strcmp(name, "bowtie")) {
    float a[] = {0,0, 2,2, 2,0, 0,2};
    add(t,a,4,0);
  } else if (!strcmp(name, "two-triangles-corner")) {
    float a[] = {0,0, 2,0, 0,2};
    float b[] = {0,0, -2,0, 0,-2};
    add(t,a,3,0); add(t,b,3,0);
  } else if (!strcmp(name, "tri-cross-vertex")) {
    float a[] = {0,0, 2,0, 0,2};
    float b[] = {0,0, -2,0, 0,-2};
    float c[] = {0,0, 2,0, 0,-2};
    add(t,a,3,0); add(t,b,3,0); add(t,c,3,0);
  } else if (!strcmp(name, "tri-cross-vertex-opp")) {
    float a[] = {0,0, 2,0, 0,2};
    float b[] = {0,0, -2,0, 0,-2};
    float c[] = {0,0, -2,0, 0,2};   /* opposite sector to a */
    add(t,a,3,0); add(t,b,3,0); add(t,c,3,0);
  } else {
    printf("unknown\n"); tessDeleteTess(t); return;
  }

  int ok = tessTesselate(t, winding, elemType, 3, 2, NULL);
  printf("ok=%d status=%d vc=%d ec=%d\n", ok, tessGetStatus(t), tessGetVertexCount(t), tessGetElementCount(t));
  if (!ok) { tessDeleteTess(t); return; }
  const TESSreal *v = tessGetVertices(t);
  const TESSindex *idx = tessGetVertexIndices(t);
  int vc = tessGetVertexCount(t);
  for (int i=0;i<vc;i++) printf("  v%-2d = (%g,%g) idx=%d\n", i, v[i*2], v[i*2+1], idx[i]);
  const TESSindex *e = tessGetElements(t);
  int ec = tessGetElementCount(t);
  if (elemType == TESS_BOUNDARY_CONTOURS) {
    for (int i=0;i<ec;i++) {
      int base=e[i*2], count=e[i*2+1];
      printf("  contour %d: base=%d count=%d :", i, base, count);
      for (int j=0;j<count;j++) printf(" %d(%g,%g)", base+j, v[(base+j)*2], v[(base+j)*2+1]);
      printf("\n");
    }
  } else {
    double area = 0;
    for (int i=0;i<ec;i++) {
      int a=e[i*3], b=e[i*3+1], c=e[i*3+2];
      printf("  tri %d: %d %d %d\n", i,a,b,c);
      if (a==TESS_UNDEF||b==TESS_UNDEF||c==TESS_UNDEF) continue;
      double ax=v[a*2], ay=v[a*2+1], bx=v[b*2], by=v[b*2+1], cx=v[c*2], cy=v[c*2+1];
      area += 0.5*((bx-ax)*(cy-ay)-(cx-ax)*(by-ay));
    }
    printf("  signed area = %g\n", area);
  }
  tessDeleteTess(t);
}

int main(void) {
  const char *names[] = {
    "diag-squares","side-squares","quadrants",
    "hole-touching-corner","hole-touching-corner-fixed","hole-touching-vertex",
    "two-CCW-squares-hole","bowtie","two-triangles-corner",
    "tri-cross-vertex","tri-cross-vertex-opp"};
  for (unsigned i=0;i<sizeof(names)/sizeof(names[0]);i++) {
    int winds[] = {TESS_WINDING_ODD, TESS_WINDING_POSITIVE, TESS_WINDING_NONZERO};
    for (int w=0;w<3;w++) {
      run(names[i], winds[w], TESS_POLYGONS);
      if (w==1) run(names[i], winds[w], TESS_BOUNDARY_CONTOURS);
    }
  }
  return 0;
}
