#include <stdio.h>
#include <stdlib.h>
#include "tess.h"
int main(void){
  /* read 4 contours from stdin: first line n rev, then n "x,y" tokens */
  TESStesselator*t=tessNewTess(NULL);
  /* hardcode the failing case */
  float c0[]={1,2, 2,1, 1,2, 1,1};
  float c1[]={3,1 ,2,2 ,3,3 ,4,3 ,4,2 ,4,1 ,4,0 ,4,1 ,4,0 ,4,0 ,4,0 ,3,0 ,4,0 ,4,0 ,3,1 ,2,2 ,1,2 ,1,1 ,2,0 ,1,1 ,0,2 ,0,3 ,0,4};
  float c2[]={4,0 ,4,0 ,3,0 ,3,1 ,4,1 ,3,2 ,4,1 ,3,0 ,3,0 ,3,0 ,3,1 ,2,2 ,1,3};
  float c3[]={2,4 ,2,4 ,3,3 ,4,2 ,4,1 ,4,2 ,4,3 ,3,4 ,2,3 ,3,4 ,3,3 ,2,3 ,3,2 ,2,3 ,3,2};
  int n0=4,n1=23,n2=13,n3=15;
  tessSetOption(t,TESS_REVERSE_CONTOURS,1);
  tessAddContour(t,2,c0,2*sizeof(TESSreal),n0);
  tessSetOption(t,TESS_REVERSE_CONTOURS,1);
  tessAddContour(t,2,c1,2*sizeof(TESSreal),n1);
  tessSetOption(t,TESS_REVERSE_CONTOURS,1);
  tessAddContour(t,2,c2,2*sizeof(TESSreal),n2);
  tessSetOption(t,TESS_REVERSE_CONTOURS,1);
  tessAddContour(t,2,c3,2*sizeof(TESSreal),n3);
  int ok=tessTesselate(t,TESS_WINDING_ODD,TESS_POLYGONS,3,2,NULL);
  printf("ok=%d status=%d vc=%d ec=%d\n",ok,tessGetStatus(t),tessGetVertexCount(t),tessGetElementCount(t));
  tessDeleteTess(t);
  return 0;
}
