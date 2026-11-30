#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "tesselator.h"

static void ADD(TESStesselator*t,const float*p,int n,int rev){
  tessSetOption(t,TESS_REVERSE_CONTOURS,rev);
  tessAddContour(t,2,p,2*sizeof(TESSreal),n);
}

int main(int argc, char**argv){
  const char *name = argc>1?argv[1]:"tri-cross-vertex";
  int winding = argc>2?atoi(argv[2]):TESS_WINDING_ODD;
  int elem = argc>3?atoi(argv[3]):TESS_POLYGONS;
  TESStesselator *t = tessNewTess(NULL);
  if(!strcmp(name,"tri-cross-vertex")){
    float a[]={0,0, 2,0, 0,2}; float b[]={0,0, -2,0, 0,-2}; float c[]={0,0, 2,0, 0,-2};
    ADD(t,a,3,0); ADD(t,b,3,0); ADD(t,c,3,0);
  } else if(!strcmp(name,"two-triangles-corner")){
    float a[]={0,0, 2,0, 0,2}; float b[]={0,0, -2,0, 0,-2};
    ADD(t,a,3,0); ADD(t,b,3,0);
  } else if(!strcmp(name,"quadrants")){
    float a[]={0,0, 1,0, 1,1, 0,1}; float b[]={0,0, 0,-1, 1,-1, 1,0};
    float c[]={0,0, -1,0, -1,-1, 0,-1}; float d[]={0,0, 0,1, -1,1, -1,0};
    ADD(t,a,4,0); ADD(t,b,4,0); ADD(t,c,4,0); ADD(t,d,4,0);
  } else if(!strcmp(name,"side-squares")){
    float a[]={0,0, 1,0, 1,1, 0,1}; float b[]={1,0, 2,0, 2,1, 1,1};
    ADD(t,a,4,0); ADD(t,b,4,0);
  } else if(!strcmp(name,"diag-squares")){
    float a[]={0,0, 1,0, 1,1, 0,1}; float b[]={1,1, 2,1, 2,2, 1,2};
    ADD(t,a,4,0); ADD(t,b,4,0);
  } else if(!strcmp(name,"hole-corner")){      /* hole CW, coincident rays at (0,0) */
    float o[]={0,0, 4,0, 4,4, 0,4}; float h[]={0,0, 0,2, 2,2, 2,0};
    ADD(t,o,4,0); ADD(t,h,4,0);
  } else if(!strcmp(name,"hole-corner-same")){ /* hole CCW, same winding as outer */
    float o[]={0,0, 4,0, 4,4, 0,4}; float h[]={0,0, 0,2, 2,2, 2,0};
    ADD(t,o,4,0); ADD(t,h,4,1);
  } else if(!strcmp(name,"hole-vertex")){      /* hole edge lies on outer edge */
    float o[]={0,0, 4,0, 4,4, 0,4}; float h[]={2,0, 2,1, 3,1, 3,0};
    ADD(t,o,4,0); ADD(t,h,4,1);
  } else if(!strcmp(name,"M1-mixed-lr")){
    float a[]={-2,1, -2,-1, 0,0};
    float b[]={0,0, 2,-1, 2,1};
    ADD(t,a,3,0); ADD(t,b,3,0);
  } else if(!strcmp(name,"M2-4tri")){
    float a[]={0,0, 2,-1, 2,1}; float b[]={0,0, -2,1, -2,-1};
    float c[]={0,0, 1,2, -1,2}; float d[]={0,0, -1,-2, 1,-2};
    ADD(t,a,3,0); ADD(t,b,3,0); ADD(t,c,3,0); ADD(t,d,3,0);
  } else if(!strcmp(name,"M3")){
    float o[]={0,0, 4,0, 4,4, 0,4};
    float h[]={2,0, 1,1, 2,2, 3,1};
    ADD(t,o,4,0); ADD(t,h,4,1);
  } else if(!strcmp(name,"diag")){
    float a[]={0,0, 1,0, 1,1, 0,1};
    float b[]={1,1, 2,1, 2,2, 1,2};
    ADD(t,a,4,0); ADD(t,b,4,0);
  } else if(!strcmp(name,"quadrants2")){
    float a[]={0,0, 1,0, 1,1, 0,1};
    float b[]={0,0, 0,-1, 1,-1, 1,0};
    float c[]={0,0, -1,0, -1,-1, 0,-1};
    float d[]={0,0, 0,1, -1,1, -1,0};
    ADD(t,a,4,0); ADD(t,b,4,0); ADD(t,c,4,0); ADD(t,d,4,0);
  } else if(!strcmp(name,"two-holes-touch")){
    float o[]={0,0, 10,0, 10,10, 0,10};
    float h1[]={3,3, 3,5, 5,5, 5,3};
    float h2[]={5,5, 7,5, 7,7, 5,7};
    ADD(t,o,4,0); ADD(t,h1,4,1); ADD(t,h2,4,1);
  } else if(!strcmp(name,"one-hole")){
    float o[]={0,0, 10,0, 10,10, 0,10};
    float h1[]={3,3, 3,5, 5,5, 5,3};
    ADD(t,o,4,0); ADD(t,h1,4,1);
  } else if(!strcmp(name,"lr-corner")){
    /* two left lobes + two right lobes, all CCW, meeting only at (0,0) */
    float a[]={-2,1, 0,0, -2,-1};
    float b[]={-4,1.5, 0,0, -4,-1.5};
    float c[]={0,0, 2,1, 2,-1};
    float d[]={0,0, 4,1.5, 4,-1.5};
    ADD(t,a,3,0); ADD(t,b,3,0); ADD(t,c,3,0); ADD(t,d,3,0);
  } else if(!strcmp(name,"two-sq-corner")){
    float a[]={0,0, 1,0, 1,1, 0,1};
    float b[]={0,0, -1,0, -1,-1, 0,-1};
    ADD(t,a,4,0); ADD(t,b,4,0);
  } else if(!strcmp(name,"annulus-clean")){
    /* outer CCW, inner hole CW, no reverseContours flag at all */
    float o[]={0,0, 10,0, 10,10, 0,10};
    float h[]={3,3, 3,7, 7,7, 7,3};          /* CW geometrically */
    tessSetOption(t,TESS_REVERSE_CONTOURS,0);
    tessAddContour(t,2,o,2*sizeof(TESSreal),4);
    tessAddContour(t,2,h,2*sizeof(TESSreal),4);
    goto done;
  } else if(!strcmp(name,"two-holes-clean")){
    float o[]={0,0, 10,0, 10,10, 0,10};
    float h1[]={2,2, 2,5, 5,5, 5,2};         /* CW, square [2,5]^2 */
    float h2[]={5,5, 5,8, 8,8, 8,5};         /* CW, square [5,8]^2, touches at (5,5) */
    tessSetOption(t,TESS_REVERSE_CONTOURS,0);
    tessAddContour(t,2,o,2*sizeof(TESSreal),4);
    tessAddContour(t,2,h1,2*sizeof(TESSreal),4);
    tessAddContour(t,2,h2,2*sizeof(TESSreal),4);
    goto done;
  } else if(!strcmp(name,"hole-vtx-clean")){
    float o[]={0,0, 4,0, 4,4, 0,4};
    float h[]={2,0, 1,1, 2,2, 3,1};       /* CW diamond, left tip on bottom edge */
    tessSetOption(t,TESS_REVERSE_CONTOURS,0);
    tessAddContour(t,2,o,2*sizeof(TESSreal),4);
    tessAddContour(t,2,h,2*sizeof(TESSreal),4);
    goto done;
  } else if(!strcmp(name,"hole-corner-clean")){
    float o[]={0,0, 4,0, 4,4, 0,4};
    float h[]={0,0, 0,2, 2,2, 2,0};       /* CW hole sharing corner (0,0) */
    tessSetOption(t,TESS_REVERSE_CONTOURS,0);
    tessAddContour(t,2,o,2*sizeof(TESSreal),4);
    tessAddContour(t,2,h,2*sizeof(TESSreal),4);
    goto done;
  } else if(!strcmp(name,"bowtie")){
    float a[]={0,0, 2,2, 2,0, 0,2};
    ADD(t,a,4,0);
  } else if(!strcmp(name,"pinch-c")){      /* one contour with a right-directed notch tip */
    float a[]={0,0, 4,0, 4,1, 2,1, 2,3, 4,3, 4,4, 0,4};
    ADD(t,a,8,0);
  } else { printf("unknown\n"); return 1; }
done:
  int ok=tessTesselate(t,winding,elem,3,2,NULL);
  printf("RESULT ok=%d status=%d vc=%d ec=%d\n", ok, tessGetStatus(t), tessGetVertexCount(t), tessGetElementCount(t));
  const TESSreal*v=tessGetVertices(t); const TESSindex*e=tessGetElements(t);
  int vc=tessGetVertexCount(t), ec=tessGetElementCount(t);
  if(ok){
    if(elem==TESS_BOUNDARY_CONTOURS){
      for(int i=0;i<ec;i++){int b=e[i*2],c=e[i*2+1];printf(" contour %d:",i);for(int j=0;j<c;j++)printf(" %d(%g,%g)",b+j,v[(b+j)*2],v[(b+j)*2+1]);printf("\n");}
    } else {
      double area=0;
      for(int i=0;i<ec;i++){int a=e[i*3],b=e[i*3+1],c=e[i*3+2];printf(" tri %d: %d %d %d\n",i,a,b,c);
        if(a==TESS_UNDEF||b==TESS_UNDEF||c==TESS_UNDEF)continue;
        double ax=v[a*2],ay=v[a*2+1],bx=v[b*2],by=v[b*2+1],cx=v[c*2],cy=v[c*2+1];
        area+=0.5*((bx-ax)*(cy-ay)-(cx-ax)*(by-ay));}
      printf(" signed area = %g\n",area);
    }
  }
  tessDeleteTess(t); return 0;
}
