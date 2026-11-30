/* Multi-sector experiment driver: builds configurations where several
   sectors meet at one vertex / sweep event, prints the arrangement
   (faces, per-vertex sector rings, half-edge winding/inside) and the
   triangulated output area, without instrumented tracing. */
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
  if(!strcmp(name,"M1-mixed-lr")){          /* A rightmost at v, B leftmost at v */
    float a[]={-2,1, -2,-1, 0,0};
    float b[]={0,0, 2,-1, 2,1};
    ADD(t,a,3,0); ADD(t,b,3,0);
  } else if(!strcmp(name,"M2-4tri")){       /* four CCW triangles sharing v */
    float a[]={0,0, 2,-1, 2,1};             /* right  */
    float b[]={0,0, -2,1, -2,-1};           /* left   */
    float c[]={0,0, 1,2, -1,2};             /* up     */
    float d[]={0,0, -1,-2, 1,-2};           /* down   */
    ADD(t,a,3,0); ADD(t,b,3,0); ADD(t,c,3,0); ADD(t,d,3,0);
  } else if(!strcmp(name,"M3-hole-vertex-touch")){ /* hole touches outer edge at inner vertex */
    float o[]={0,0, 4,0, 4,4, 0,4};
    float h[]={2,0, 1,1, 2,2, 3,1};         /* CW after rev=1 */
    ADD(t,o,4,0); ADD(t,h,4,1);
  } else if(!strcmp(name,"M4-hole-edge-touch")){ /* hole vertex lies on outer edge, not a vertex */
    float o[]={0,0, 6,0, 6,6, 0,6};
    float h[]={3,0, 2,1, 3,2, 4,1};         /* CW after rev=1 */
    ADD(t,o,4,0); ADD(t,h,4,1);
  } else if(!strcmp(name,"M5-cross-at-vertex")){ /* two CCW squares crossing exactly at a vertex of each */
    float a[]={0,0, 2,0, 2,2, 0,2};
    float b[]={1,-1, 3,-1, 3,1, 1,1};       /* (1,1) is a vertex of b and lies on edge of a? */
    ADD(t,a,4,0); ADD(t,b,4,0);
  } else if(!strcmp(name,"M6-touch-edge-inside")){ /* vertex of B lies in the interior of A's edge */
    float a[]={0,0, 4,0, 4,4, 0,4};
    float b[]={2,0, 3,-2, 1,-2};            /* vertex (2,0) touches A's bottom edge */
    ADD(t,a,4,0); ADD(t,b,3,0);
  } else if(!strcmp(name,"M7-self-touch")){ /* single contour pinched at (0,0) */
    float a[]={0,0, 2,0, 0,2, 0,0, -2,0, 0,-2};
    ADD(t,a,6,0);
  } else return 0;
  return 1;
}
static int faceId(TESSmesh*m,TESSface*f){int i=0;TESSface*g;for(g=m->fHead.next;g!=&m->fHead;g=g->next,i++)if(g==f)return i;return -1;}
static void dump(TESStesselator*t,const char*name,int rule){
  printf("\n##### %s rule=%d #####\n",name,rule);
  if(!tessComputeInterior(t)){printf("computeInterior failed\n");return;}
  printf("faces:\n"); TESSface*f;int fi=0;
  for(f=t->mesh->fHead.next;f!=&t->mesh->fHead;f=f->next,fi++){
    printf("  F%d inside=%d loop:",fi,f->inside);
    TESShalfEdge*e=f->anEdge;int g=0;
    do{printf(" %d(%g,%g)",e->Org->idx,(double)e->Org->s,(double)e->Org->t);e=e->Lnext;g++;}while(e!=f->anEdge&&g<80);
    printf("\n");
  }
  printf("vertices:\n"); TESSvertex*v;
  for(v=t->mesh->vHead.next;v!=&t->mesh->vHead;v=v->next){
    if(!v->anEdge)continue; if(v->s>5.0||v->t>5.0)continue;
    printf("  v%d (%g,%g):\n",v->idx,(double)v->s,(double)v->t);
    TESShalfEdge*e=v->anEdge;int k=0;
    do{
      printf("    sec%d: %d(%g,%g)->%d(%g,%g) w=%d F%d in=%d\n",k,
        e->Org->idx,(double)e->Org->s,(double)e->Org->t,
        e->Dst->idx,(double)e->Dst->s,(double)e->Dst->t,
        e->winding, faceId(t->mesh,e->Lface), e->Lface?e->Lface->inside:-1);
      e=e->Onext;k++;
    }while(e!=v->anEdge&&k<40);
  }
}
int main(int argc,char**argv){
  const char*name=argv[1]; int rule=argc>2?atoi(argv[2]):TESS_WINDING_ODD;
  TESStesselator*t=tessNewTess(NULL); if(!build(t,name)){printf("unknown\n");return 1;}
  t->windingRule=rule; tessProjectPolygon(t); dump(t,name,rule);
  return 0;
}
