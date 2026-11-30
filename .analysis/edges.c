/* Print faces (with loop) and every edge with both-side face/inside/winding,
   flagging seams (Lface==Rface) and edges with winding 0 whose two sides are
   both inside.  No triangulation. */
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
static int build(TESStesselator*t,const char*name){
  if(!strcmp(name,"quadrants")){
    float a[]={0,0,1,0,1,1,0,1}, b[]={0,0,0,-1,1,-1,1,0};
    float c[]={0,0,-1,0,-1,-1,0,-1}, d[]={0,0,0,1,-1,1,-1,0};
    ADD(t,a,4,0);ADD(t,b,4,0);ADD(t,c,4,0);ADD(t,d,4,0);
  } else if(!strcmp(name,"side-squares")){
    float a[]={0,0,1,0,1,1,0,1}, b[]={1,0,2,0,2,1,1,1};
    ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"diag-squares")){
    float a[]={0,0,1,0,1,1,0,1}, b[]={1,1,2,1,2,2,1,2};
    ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"bowtie")){
    float a[]={0,0,2,2,2,0,0,2}; ADD(t,a,4,0);
  } else if(!strcmp(name,"M3-hole-vertex-touch")){
    float o[]={0,0,4,0,4,4,0,4}, h[]={2,0,3,1,2,2,1,1};
    ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"M4-hole-edge-touch")){
    float o[]={0,0,6,0,6,6,0,6}, h[]={3,0,4,1,3,2,2,1};
    ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"notch-touch")){
    float a[]={0,0,4,0,4,4,2,2,3,3,3,1,1,1,1,3,2,2,0,4}; ADD(t,a,10,0);
  } else if(!strcmp(name,"two-left-lobes")){
    float o[]={0,0,10,0,10,10,0,10}, h1[]={3,3,3,5,5,5,5,3}, h2[]={5,5,7,5,7,7,5,7};
    ADD(t,o,4,0);ADD(t,h1,4,1);ADD(t,h2,4,1);
  } else if(!strcmp(name,"island-in-hole")){
    float o[]={0,0,10,0,10,10,0,10}, h[]={2,2,8,2,8,8,2,8}, i[]={4,4,6,4,5,6};
    ADD(t,o,4,0);ADD(t,h,4,1);ADD(t,i,3,0);
  } else if(!strcmp(name,"two-left-lobes")){
    float a[]={-2,1, 0,0, -2,2};
    float b[]={-2,0, -2,-1, 0,0};
    ADD(t,a,3,0);ADD(t,b,3,0);
  } else if(!strcmp(name,"two-sq-corner")){
    float a[]={0,0,1,0,1,1,0,1}, b[]={0,0,-1,0,-1,-1,0,-1};
    ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"nested-ccw")){
    float a[]={0,0,6,0,6,6,0,6}, b[]={2,2,4,2,4,4,2,4};
    ADD(t,a,4,0);ADD(t,b,4,0);       /* both CCW: windings 1 and 2 */
  } else if(!strcmp(name,"annulus")){
    float o[]={0,0,6,0,6,6,0,6}, h[]={2,2,4,2,4,4,2,4};
    ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"hole-corner-2cw")){
    float o[]={0,0,4,0,4,4,0,4}, h[]={0,0,2,0,2,2,0,2};
    ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"hole-corner-bad")){
    float o[]={0,0,4,0,4,4,0,4}, h[]={0,0,0,2,2,2,2,0};
    ADD(t,o,4,0);ADD(t,h,4,0);
  } else return 0;
  return 1;
}
static int fid(TESSmesh*m,TESSface*f){int i=0;TESSface*g;for(g=m->fHead.next;g!=&m->fHead;g=g->next,i++)if(g==f)return i;return -1;}
int main(int argc,char**argv){
  const char*name=argv[1]; int rule=argc>2?atoi(argv[2]):0;
  TESStesselator*t=tessNewTess(NULL); if(!build(t,name)){printf("unknown\n");return 1;}
  t->windingRule=rule; tessProjectPolygon(t);
  if(!tessComputeInterior(t)){printf("failed\n");return 1;}
  printf("=== %s rule=%d ===\nfaces:\n",name,rule);
  TESSface*f;int i=0;
  for(f=t->mesh->fHead.next;f!=&t->mesh->fHead;f=f->next,i++){
    printf("  F%d inside=%d cnt=%d loop:",i,f->inside,({int c=0;TESShalfEdge*e=f->anEdge;do{c++;e=e->Lnext;}while(e!=f->anEdge);c;}));
    TESShalfEdge*e=f->anEdge;int g=0;
    do{printf(" %d(%g,%g)",e->Org->idx,(double)e->Org->s,(double)e->Org->t);e=e->Lnext;g++;}while(e!=f->anEdge&&g<80);
    printf("\n");
  }
  printf("edges:\n");
  TESShalfEdge*e;
  for(e=t->mesh->eHead.next;e!=&t->mesh->eHead;e=e->next){
    if(!e->Org||!e->Dst)continue;
    if(e->Org->s>7||e->Dst->s>7||e->Org->t>9||e->Dst->t>9)continue;
    int lf=fid(t->mesh,e->Lface), rf=fid(t->mesh,e->Rface);
    printf("  e %d(%g,%g)->%d(%g,%g) w=%d/%d L=F%d(%d) R=F%d(%d)%s%s\n",
      e->Org->idx,(double)e->Org->s,(double)e->Org->t,e->Dst->idx,(double)e->Dst->s,(double)e->Dst->t,
      e->winding,e->Sym->winding,lf,e->Lface?e->Lface->inside:-1,rf,e->Rface?e->Rface->inside:-1,
      (e->Lface==e->Rface)?" SEAM":"",
      (e->Lface&&e->Rface&&e->Lface->inside&&e->Rface->inside)?" BOTH-IN":"");
  }
  return 0;
}
