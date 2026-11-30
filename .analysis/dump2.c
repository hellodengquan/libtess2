/* Dumps the planar arrangement and, for each vertex, the sector (wedge)
   structure of the incident half-edge ring: sector i sits between e_i and
   e_i->Onext, and its face is e_i->Lface.  Used to test whether two
   interior regions have been glued into one face at a multi-sector vertex. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tess.h"
#include "mesh.h"
#include "sweep.h"
#include "geom.h"
void tessProjectPolygon( TESStesselator *tess );

static void ADD(TESStesselator*t,const float*p,int n,int rev){
  tessSetOption(t,TESS_REVERSE_CONTOURS,rev);
  tessAddContour(t,2,p,2*sizeof(TESSreal),n);
}
static void ADD2(TESStesselator*t,const float*p,int n,int rev){
  tessSetOption(t,TESS_REVERSE_CONTOURS,rev);
  tessAddContour(t,2,p,2*sizeof(TESSreal),n);
}
static void build(TESStesselator*t,const char*name){
  if(!strcmp(name,"quadrants")){
    float a[]={0,0, 1,0, 1,1, 0,1};
    float b[]={0,0, 0,-1, 1,-1, 1,0};
    float c[]={0,0, -1,0, -1,-1, 0,-1};
    float d[]={0,0, 0,1, -1,1, -1,0};
    ADD2(t,a,4,0); ADD2(t,b,4,0); ADD2(t,c,4,0); ADD2(t,d,4,0);
  } else if(!strcmp(name,"two-squares-corner")){
    float a[]={0,0, 1,0, 1,1, 0,1};
    float b[]={0,0, -1,0, -1,-1, 0,-1};
    ADD2(t,a,4,0); ADD2(t,b,4,0);
  } else if(!strcmp(name,"three-squares-gap")){
    float a[]={0,0, 1,0, 1,1, 0,1};
    float b[]={0,0, 0,-1, 1,-1, 1,0};
    float c[]={0,0, -1,0, -1,-1, 0,-1};
    ADD2(t,a,4,0); ADD2(t,b,4,0); ADD2(t,c,4,0);
  } else if(!strcmp(name,"self-touch-two-tri")){
    float a[]={0,0, 2,0, 0,2, 0,0, 0,-2, -2,0};
    ADD2(t,a,6,0);
  } else if(!strcmp(name,"self-touch-two-tri-opp")){
    float a[]={0,0, 2,0, 0,2, 0,0, -2,0, 0,-2};
    ADD2(t,a,6,0);
  } else if(!strcmp(name,"two-tri-corner")){
    float a[]={0,0, 2,0, 0,2}; float b[]={0,0, -2,0, 0,-2};
    ADD2(t,a,3,0); ADD2(t,b,3,0);
  } else if(!strcmp(name,"two-tri-corner-opp")){
    float a[]={0,0, 2,0, 0,2}; float b[]={0,0, 0,-2, -2,0};
    ADD2(t,a,3,0); ADD2(t,b,3,0);
  } else if(!strcmp(name,"hole-vertex-touch")){
    float o[]={0,0, 4,0, 4,4, 0,4};
    float h[]={2,0, 1,1, 2,2, 3,1};
    ADD2(t,o,4,0); ADD2(t,h,4,1);
  } else if(!strcmp(name,"hole-vertex-touch2")){
    float o[]={0,0, 4,0, 4,4, 0,4};
    float h[]={0,0, 2,1, 1,2};
    ADD2(t,o,4,0); ADD2(t,h,3,1);
  } else { printf("unknown\n"); exit(1); }
}

int main(int argc,char**argv){
  const char *name=argc>1?argv[1]:"quadrants";
  int rule=argc>2?atoi(argv[2]):TESS_WINDING_ODD;
  TESStesselator *t=tessNewTess(NULL);
  build(t,name);
  t->windingRule=rule;
  tessProjectPolygon(t);
  if(!tessComputeInterior(t)){printf("computeInterior failed\n");return 1;}
  printf("=== %s rule=%d ===\n",name,rule);
  /* face ids */
  printf("faces:\n");
  TESSface *f; int fi=0;
  for(f=t->mesh->fHead.next; f!=&t->mesh->fHead; f=f->next, fi++){
    printf("  F%d inside=%d loop:",fi,f->inside);
    TESShalfEdge *e=f->anEdge; int g=0;
    do{ printf(" %d(%g,%g)",e->Org->idx,(double)e->Org->s,(double)e->Org->t); e=e->Lnext; g++; }while(e!=f->anEdge&&g<64);
    printf("\n");
  }
  printf("vertices and sector rings (sector i between e_i and e_i->Onext; face=e_i->Lface):\n");
  TESSvertex *v;
  for(v=t->mesh->vHead.next; v!=&t->mesh->vHead; v=v->next){
    if(!v->anEdge) continue;
    if(v->s>3.0||v->t>3.0) continue; /* skip sentinels */
    printf("  v%d (%g,%g):\n",v->idx,(double)v->s,(double)v->t);
    TESShalfEdge *e=v->anEdge; int k=0;
    do{
      TESShalfEdge *nx=e->Onext;
      /* find face id of e->Lface */
      int fid=-1, j=0; TESSface *g2;
      for(g2=t->mesh->fHead.next; g2!=&t->mesh->fHead; g2=g2->next,j++) if(g2==e->Lface){fid=j;break;}
      printf("    sector %d: edge %d(%g,%g)->%d(%g,%g) w=%d face=F%d inside=%d | next=D%d\n",
        k, e->Org->idx,(double)e->Org->s,(double)e->Org->t,
        e->Dst->idx,(double)e->Dst->s,(double)e->Dst->t,
        e->winding, fid, e->Lface?e->Lface->inside:-1,
        nx->Dst->idx);
      e=nx; k++;
    }while(e!=v->anEdge && k<40);
  }
  printf("edges:\n");
  TESShalfEdge *e;
  for(e=t->mesh->eHead.next; e!=&t->mesh->eHead; e=e->next){
    if(!e->Org||!e->Dst) continue;
    if(e->Org->s>3.0||e->Org->t>3.0) continue;
    printf("  e %d(%g,%g)->%d(%g,%g) w=%d L.inside=%d R.inside=%d\n",
      e->Org->idx,(double)e->Org->s,(double)e->Org->t,
      e->Dst->idx,(double)e->Dst->s,(double)e->Dst->t,
      e->winding, e->Lface?e->Lface->inside:-1, e->Rface?e->Rface->inside:-1);
  }
  return 0;
}
