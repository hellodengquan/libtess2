/* Dumps the planar arrangement produced by tessComputeInterior: faces,
   boundary half-edges, and the winding stored on each half-edge, without
   triangulating.  This lets us see which regions the sweep declares inside. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tess.h"
#include "mesh.h"
#include "sweep.h"
#include "geom.h"

extern void tessProjectPolygon( TESStesselator *tess );

static void ADD(TESStesselator*t,const float*p,int n,int rev){
  tessSetOption(t,TESS_REVERSE_CONTOURS,rev);
  tessAddContour(t,2,p,2*sizeof(TESSreal),n);
}

static int cmpv(const void*a,const void*b){
  const TESSvertex*x=*(const TESSvertex**)a,*y=*(const TESSvertex**)b;
  return x->idx - y->idx;
}

int main(int argc,char**argv){
  const char *name = argc>1?argv[1]:"quadrants";
  TESStesselator *t = tessNewTess(NULL);
  if(!strcmp(name,"quadrants")){
    float a[]={0,0, 1,0, 1,1, 0,1}; float b[]={0,0, 0,-1, 1,-1, 1,0};
    float c[]={0,0, -1,0, -1,-1, 0,-1}; float d[]={0,0, 0,1, -1,1, -1,0};
    ADD(t,a,4,0); ADD(t,b,4,0); ADD(t,c,4,0); ADD(t,d,4,0);
  } else if(!strcmp(name,"bowtie")){
    float a[]={0,0, 2,2, 2,0, 0,2}; ADD(t,a,4,0);
  } else if(!strcmp(name,"tri-cross-vertex")){
    float a[]={0,0, 2,0, 0,2}; float b[]={0,0, -2,0, 0,-2}; float c[]={0,0, 2,0, 0,-2};
    ADD(t,a,3,0); ADD(t,b,3,0); ADD(t,c,3,0);
  } else if(!strcmp(name,"two-triangles-corner")){
    float a[]={0,0, 2,0, 0,2}; float b[]={0,0, -2,0, 0,-2}; ADD(t,a,3,0); ADD(t,b,3,0);
  } else { printf("unknown\n"); return 1; }
  t->windingRule = argc>2?atoi(argv[2]):TESS_WINDING_ODD;
  tessProjectPolygon(t);
  if(!tessComputeInterior(t)){ printf("computeInterior failed\n"); return 1; }
  printf("=== arrangement for %s, rule=%d ===\n", name, t->windingRule);
  /* vertices */
  printf("vertices:\n");
  TESSvertex *v;
  for(v=t->mesh->vHead.next; v!=&t->mesh->vHead; v=v->next){
    printf("  v idx=%d s=%g t=%g anEdgeDst(one of them)\n", v->idx,(double)v->s,(double)v->t);
  }
  /* edges: print each unique edge once with winding and face inside flags */
  printf("edges (Org->Dst, winding on that half-edge, Lface.inside, Rface.inside):\n");
  TESShalfEdge *e;
  for(e=t->mesh->eHead.next; e!=&t->mesh->eHead; e=e->next){
    if(e->Org==NULL||e->Dst==NULL) continue;
    printf("  e %d(%g,%g) -> %d(%g,%g)  w=%d L.inside=%d R.inside=%d\n",
      e->Org->idx,(double)e->Org->s,(double)e->Org->t,
      e->Dst->idx,(double)e->Dst->s,(double)e->Dst->t,
      e->winding, e->Lface?e->Lface->inside:-1, e->Rface?e->Rface->inside:-1);
  }
  /* faces */
  printf("faces:\n");
  TESSface *f;
  int fi=0;
  for(f=t->mesh->fHead.next; f!=&t->mesh->fHead; f=f->next, fi++){
    printf("  face %d inside=%d loop:", fi, f->inside);
    e=f->anEdge; int guard=0;
    do{
      printf(" %d->%d", e->Org->idx, e->Dst->idx);
      e=e->Lnext; guard++;
    }while(e!=f->anEdge && guard<64);
    printf("\n");
  }
  return 0;
}
