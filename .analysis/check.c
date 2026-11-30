/* Sector checker for the sweep arrangement.
 *
 * For every processed vertex v, walk the Onext ring (the fan of half-edges
 * leaving v).  Sector i is the angular wedge between e_i and e_i->Onext and
 * belongs to face e_i->Lface.  Group the cyclic sector list into maximal
 * runs of equal face.  A well-formed arrangement has exactly one run per
 * face incident to v.  If some face occupies two or more disjoint runs at v,
 * the face boundary passes through v twice ("pinch").  If that face is
 * marked inside, two interior pieces have been stitched together at v even
 * though they share only the point v -> misconnection.
 *
 * Also checks the monotone-region invariant for every inside face.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "tess.h"
#include "mesh.h"
#include "sweep.h"
#include "geom.h"
void tessProjectPolygon( TESStesselator *tess );

static void ADD(TESStesselator*t,const float*p,int n,int rev){
  tessSetOption(t,TESS_REVERSE_CONTOURS,rev);
  tessAddContour(t,2,p,2*sizeof(TESSreal),n);
}
static int build(TESStesselator*t,const char*name){
  if(!strcmp(name,"quadrants")){
    float a[]={0,0, 1,0, 1,1, 0,1};
    float b[]={0,0, 0,-1, 1,-1, 1,0};
    float c[]={0,0, -1,0, -1,-1, 0,-1};
    float d[]={0,0, 0,1, -1,1, -1,0};
    ADD(t,a,4,0); ADD(t,b,4,0); ADD(t,c,4,0); ADD(t,d,4,0);
  } else if(!strcmp(name,"three-squares-gap")){
    float a[]={0,0, 1,0, 1,1, 0,1};
    float b[]={0,0, 0,-1, 1,-1, 1,0};
    float c[]={0,0, -1,0, -1,-1, 0,-1};
    ADD(t,a,4,0); ADD(t,b,4,0); ADD(t,c,4,0);
  } else if(!strcmp(name,"two-squares-corner")){
    float a[]={0,0, 1,0, 1,1, 0,1};
    float b[]={0,0, -1,0, -1,-1, 0,-1};
    ADD(t,a,4,0); ADD(t,b,4,0);
  } else if(!strcmp(name,"M2-4tri")){
    float a[]={0,0, 2,-1, 2,1};
    float b[]={0,0, -2,1, -2,-1};
    float c[]={0,0, 1,2, -1,2};
    float d[]={0,0, -1,-2, 1,-2};
    ADD(t,a,3,0); ADD(t,b,3,0); ADD(t,c,3,0); ADD(t,d,3,0);
  } else if(!strcmp(name,"M6-touch-edge-inside")){
    float a[]={0,0, 4,0, 4,4, 0,4};
    float b[]={2,0, 3,-2, 1,-2};
    ADD(t,a,4,0); ADD(t,b,3,0);
  } else if(!strcmp(name,"M3-hole-vertex-touch")){
    float o[]={0,0, 4,0, 4,4, 0,4};
    float h[]={2,0, 1,1, 2,2, 3,1};
    ADD(t,o,4,0); ADD(t,h,4,1);
  } else if(!strcmp(name,"M4-hole-edge-touch")){
    float o[]={0,0, 6,0, 6,6, 0,6};
    float h[]={3,0, 2,1, 3,2, 4,1};
    ADD(t,o,4,0); ADD(t,h,4,1);
  } else if(!strcmp(name,"diag-squares")){
    float a[]={0,0, 1,0, 1,1, 0,1};
    float b[]={1,1, 2,1, 2,2, 1,2};
    ADD(t,a,4,0); ADD(t,b,4,0);
  } else if(!strcmp(name,"side-squares")){
    float a[]={0,0, 1,0, 1,1, 0,1};
    float b[]={1,0, 2,0, 2,1, 1,1};
    ADD(t,a,4,0); ADD(t,b,4,0);
  } else if(!strcmp(name,"bowtie")){
    float a[]={0,0, 2,2, 2,0, 0,2};
    ADD(t,a,4,0);
  } else if(!strcmp(name,"pinch-c")){
    float a[]={0,0, 4,0, 4,1, 2,1, 2,3, 4,3, 4,4, 0,4};
    ADD(t,a,8,0);
  } else if(!strcmp(name,"hole-touch-corner-2cw")){
    /* outer CCW, hole CW but shares corner (0,0) with outer */
    float o[]={0,0, 4,0, 4,4, 0,4};
    float h[]={0,0, 0,2, 2,2, 2,0};
    ADD(t,o,4,0); ADD(t,h,4,1);
  } else if(!strcmp(name,"hole-touch-corner-bad")){
    /* hole not reversed: winding adds, both CCW, share corner */
    float o[]={0,0, 4,0, 4,4, 0,4};
    float h[]={0,0, 0,2, 2,2, 2,0};
    ADD(t,o,4,0); ADD(t,h,4,0);
  } else if(!strcmp(name,"fig8-double")){
    /* one contour that goes twice around each lobe: winding 2 per lobe */
    float a[]={0,0, 2,0, 0,2, 0,0, 2,0, 0,2, 0,0, -2,0, 0,-2, 0,0, -2,0, 0,-2};
    ADD(t,a,12,0);
  } else if(!strcmp(name,"fig8-single")){
    float a[]={0,0, 2,0, 0,2, 0,0, -2,0, 0,-2};
    ADD(t,a,6,0);
  } else if(!strcmp(name,"fig8-opposite")){
    /* lobe A CCW (winding +1), lobe B traversed CW (winding -1) */
    float a[]={0,0, 2,0, 0,2, 0,0, 0,-2, -2,0};
    ADD(t,a,6,0);
  } else if(!strcmp(name,"fig8-opposite2")){
    float a[]={0,0, 2,0, 0,2, 0,0, -2,0, 0,-2};
    ADD(t,a,6,0);
  } else if(!strcmp(name,"fig8-doubleA-singleB")){
    /* twice around A (winding 2), once around B (winding 1) */
    float a[]={0,0, 2,0, 0,2, 0,0, 2,0, 0,2, 0,0, -2,0, 0,-2};
    ADD(t,a,9,0);
  } else if(!strcmp(name,"fig8-doubleA-singleB-cw")){
    float a[]={0,0, 2,0, 0,2, 0,0, 2,0, 0,2, 0,0, 0,-2, -2,0};
    ADD(t,a,9,0);
  } else if(!strcmp(name,"zerolen-inside")){
    float a[]={0,0, 4,0, 4,4, 2,2, 2,2, 0,4};
    ADD(t,a,6,0);
  } else if(!strcmp(name,"slit-inside")){
    float a[]={0,0, 4,0, 4,4, 2,2, 2,3, 2,2, 0,4};
    ADD(t,a,7,0);
  } else if(!strcmp(name,"notch-touch")){
    /* C shape whose two tips coincide at (2,2), same orientation */
    float a[]={0,0, 4,0, 4,4, 2,2, 3,3, 3,1, 1,1, 1,3, 2,2, 0,4};
    ADD(t,a,10,0);
  } else if(!strcmp(name,"island-touch-hole")){
    /* outer CCW, hole diamond CW, island triangle CCW touching hole's right vertex (7,5) */
    float o[]={0,0, 10,0, 10,10, 0,10};
    float h[]={3,5, 5,3, 7,5, 5,7};
    float i[]={7,5, 8,4, 8,6};
    ADD(t,o,4,0); ADD(t,h,4,1); ADD(t,i,3,0);
  } else if(!strcmp(name,"island-touch-hole-edge")){
    /* island touches hole boundary along an edge (7,5)-(8,6) shared? no, at a point on the edge */
    float o[]={0,0, 10,0, 10,10, 0,10};
    float h[]={3,5, 5,3, 7,5, 5,7};
    float i[]={6,6, 8,6, 8,8, 6,8};
    ADD(t,o,4,0); ADD(t,h,4,1); ADD(t,i,4,0);
  } else if(!strcmp(name,"two-holes-touch")){
    float o[]={0,0, 10,0, 10,10, 0,10};
    float h1[]={3,3, 3,5, 5,5, 5,3};
    float h2[]={5,5, 7,5, 7,7, 5,7};
    ADD(t,o,4,0); ADD(t,h1,4,1); ADD(t,h2,4,1);
  } else if(!strcmp(name,"spike-tri")){
    float a[]={0,0, 4,0, 2,2, 3,3, 2,2};
    ADD(t,a,5,0);
  } else if(!strcmp(name,"spike-square-in")){
    float a[]={0,0, 4,0, 4,4, 2,2, 3,2, 2,2, 0,4};
    ADD(t,a,7,0);
  } else if(!strcmp(name,"dup-square")){
    float a[]={0,0, 4,0, 4,4, 0,4};
    ADD(t,a,4,0); ADD(t,a,4,0);
  } else if(!strcmp(name,"two-squares-overlap")){
    float a[]={0,0, 2,0, 2,2, 0,2};
    float b[]={1,1, 3,1, 3,3, 1,3};
    ADD(t,a,4,0); ADD(t,b,4,0);
  } else return 0;
  return 1;
}

typedef struct { TESSface *f; int inside; } Sec;

static int is_sentinel(TESStesselator*t,TESSvertex*v){
  return v->s < t->bmin[0]-0.5 || v->s > t->bmax[0]+0.5 ||
         v->t < t->bmin[1]-0.5 || v->t > t->bmax[1]+0.5;
}

static int face_visits(TESSface*f,TESSvertex*v){
  TESShalfEdge*e=f->anEdge; int n=0,g=0;
  do{ if(e->Org==v)n++; e=e->Lnext; g++; }while(e!=f->anEdge&&g<1000);
  return n;
}

/* Monotone check: split loop at leftmost/rightmost vertices and require
   each chain to be monotone in s. We approximate: walk Lnext from the
   leftmost vertex, s must be non-decreasing until the rightmost, then
   non-increasing. */
static int face_is_monotone(TESSface*f){
  TESShalfEdge*e=f->anEdge,*start=e,*right=e; int g=0;
  /* find rightmost origin */
  do{ if(VertLeq(right->Org,e->Org)) right=e; e=e->Lnext; g++; }while(e!=start&&g<1000);
  /* walk from rightmost along Lnext; s must be non-increasing until leftmost */
  TESShalfEdge*u=right; int up=0;
  while(u->Lnext!=u && up<1000){
    if(VertLeq(u->Dst,u->Org)) break; /* reached left side */
    u=u->Lnext; up++;
  }
  /* simpler: check both chains in the canonical sense used by tess.c:
     for upper chain, VertLeq(Dst,Org) must hold along it; same for lower. */
  int nUp=0,nLo=0;
  e=right;
  /* upper chain: from right vertex follow Lnext while edges go left */
  while(EdgeGoesLeft(e) && nUp<1000){ e=e->Lnext; nUp++; }
  /* the rest should be the lower chain (edges go right when traversed Lnext) */
  TESShalfEdge*lo=e; g=0;
  while(e!=right && g<1000){ if(EdgeGoesLeft(e)) return 0; e=e->Lnext; g++; nLo++; }
  return 1;
}

static void analyze(TESStesselator*t,const char*name,int rule){
  printf("##### %s rule=%d\n",name,rule);
  int pinch_inside=0, pinch_outside=0, nonmono=0, visited_twice=0;
  TESSvertex*v;
  for(v=t->mesh->vHead.next;v!=&t->mesh->vHead;v=v->next){
    if(!v->anEdge||is_sentinel(t,v))continue;
    TESShalfEdge*e=v->anEdge; Sec secs[64]; TESShalfEdge*eds[64]; int k=0;
    do{ secs[k].f=e->Lface; secs[k].inside=e->Lface?e->Lface->inside:-1; eds[k]=e; e=e->Onext; k++; }
    while(e!=v->anEdge && k<64);
    /* count maximal runs per face (cyclic) */
    int seen[64]={0}; int runs[64]={0}; int m=0; TESSface*fl[64];
    for(int i=0;i<k;i++){ int fnd=-1; for(int j=0;j<m;j++) if(fl[j]==secs[i].f){fnd=j;break;}
      if(fnd<0){fl[m]=secs[i].f;m++;fnd=m-1;} runs[fnd]++; (void)seen; }
    int pinched=0;
    for(int j=0;j<m;j++) if(runs[j]>1){ pinched=1;
      printf("  PINCH v(%g,%g) face#%d inside=%d runs=%d/%d sectors\n",
        (double)v->s,(double)v->t,j, fl[j]?fl[j]->inside:-1, runs[j], k);
      int vis = fl[j]?face_visits(fl[j],v):-1;
      if(vis>1) visited_twice++;
      if(fl[j]&&fl[j]->inside) pinch_inside++; else pinch_outside++;
    }
    if(pinched || k>2){
      printf("  v(%g,%g) deg=%d sectors:",(double)v->s,(double)v->t,k);
      for(int i=0;i<k;i++) printf(" %s%d", secs[i].inside?"IN":"out", i);
      printf("  runs:");
      for(int j=0;j<m;j++) printf(" f%d:%d",j,runs[j]);
      printf("\n");
    }
  }
  TESSface*f;
  for(f=t->mesh->fHead.next;f!=&t->mesh->fHead;f=f->next){
    if(!f->inside)continue;
    if(!face_is_monotone(f)){ nonmono++; printf("  NON-MONOTONE inside face\n"); }
  }
  printf("  summary: pinch_inside=%d pinch_outside=%d nonmono=%d\n",pinch_inside,pinch_outside,nonmono);
}

int main(int argc,char**argv){
  const char*names[]={"quadrants","three-squares-gap","two-squares-corner","M2-4tri",
    "M6-touch-edge-inside","M3-hole-vertex-touch","M4-hole-edge-touch","diag-squares",
    "side-squares","bowtie","pinch-c","hole-touch-corner-2cw","hole-touch-corner-bad",
    "fig8-double","fig8-single","two-squares-overlap",
    "fig8-opposite","fig8-opposite2","fig8-doubleA-singleB","fig8-doubleA-singleB-cw",
    "spike-tri","spike-square-in","dup-square",
    "island-touch-hole","island-touch-hole-edge","two-holes-touch",
    "zerolen-inside","slit-inside","notch-touch"};
  int rules[]={TESS_WINDING_ODD,TESS_WINDING_POSITIVE,TESS_WINDING_NONZERO,TESS_WINDING_ABS_GEQ_TWO};
  int only=-1; if(argc>1) for(unsigned i=0;i<sizeof(names)/sizeof(*names);i++) if(!strcmp(names[i],argv[1])) only=i;
  for(unsigned i=0;i<sizeof(names)/sizeof(*names);i++){
    if(only>=0&&(int)i!=only)continue;
    for(int r=0;r<4;r++){
      TESStesselator*t=tessNewTess(NULL);
      if(!build(t,names[i]))continue;
      t->windingRule=rules[r]; tessProjectPolygon(t);
      if(!tessComputeInterior(t)){printf("%s: computeInterior failed\n",names[i]);tessDeleteTess(t);continue;}
      analyze(t,names[i],rules[r]);
      tessDeleteTess(t);
    }
  }
  return 0;
}
