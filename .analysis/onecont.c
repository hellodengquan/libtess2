#include <stdio.h>
#include <stdlib.h>
#include "tess.h"
int main(int argc,char**argv){
  /* usage: onecont rule rev x0 y0 x1 y1 ... */
  int rule=atoi(argv[1]), rev=atoi(argv[2]);
  int n=(argc-3)/2;
  float *p=malloc(sizeof(float)*2*n);
  for(int i=0;i<n;i++){ p[i*2]=atof(argv[3+i*2]); p[i*2+1]=atof(argv[4+i*2]); }
  TESStesselator*t=tessNewTess(NULL);
  tessSetOption(t,TESS_REVERSE_CONTOURS,rev);
  tessAddContour(t,2,p,2*sizeof(TESSreal),n);
  int ok=tessTesselate(t,rule,TESS_POLYGONS,3,2,NULL);
  printf("ok=%d vc=%d ec=%d\n",ok,tessGetVertexCount(t),tessGetElementCount(t));
  if(ok){
    const TESSreal*v=tessGetVertices(t); const TESSindex*e=tessGetElements(t);
    int vc=tessGetVertexCount(t),ec=tessGetElementCount(t);
    for(int i=0;i<vc;i++)printf(" v%d=(%g,%g)\n",i,v[i*2],v[i*2+1]);
    double area=0;
    for(int i=0;i<ec;i++){int a=e[i*3],b=e[i*3+1],c=e[i*3+2];
      printf(" tri %d: %d %d %d\n",i,a,b,c);
      if(a==TESS_UNDEF)continue;
      double ax=v[a*2],ay=v[a*2+1],bx=v[b*2],by=v[b*2+1],cx=v[c*2],cy=v[c*2+1];
      area+=0.5*((bx-ax)*(cy-ay)-(cx-ax)*(by-ay));}
    printf(" area=%g\n",area);
  }
  return 0;
}
