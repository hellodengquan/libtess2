/* Correct sector-run checker.
 *
 * Around a processed vertex v the incident half-edges form a cyclic fan.
 * Sector i is the wedge between e_i and e_i->Onext; it belongs to face
 * e_i->Lface.  Collapse the cyclic list into maximal runs of equal face
 * (merging the wrap-around run).  A face with >= 2 disjoint runs at v is
 * "pinched" at v.  For an inside face a pinch means two interior wedges
 * that are not adjacent in the fan are stored in the same loop, i.e. two
 * interior regions have been joined through the single point v.
 */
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
  } else if(!strcmp(name,"two-sq-corner")){
    float a[]={0,0,1,0,1,1,0,1}, b[]={0,0,-1,0,-1,-1,0,-1};
    ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"two-sq-side")){
    float a[]={0,0,1,0,1,1,0,1}, b[]={1,0,2,0,2,1,1,1};
    ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"two-sq-diag")){
    float a[]={0,0,1,0,1,1,0,1}, b[]={1,1,2,1,2,2,1,2};
    ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"4tri-shared-v")){
    float a[]={0,0,2,-1,2,1}, b[]={0,0,-2,1,-2,-1}, c[]={0,0,1,2,-1,2}, d[]={0,0,-1,-2,1,-2};
    ADD(t,a,3,0);ADD(t,b,3,0);ADD(t,c,3,0);ADD(t,d,3,0);
  } else if(!strcmp(name,"fig8-single")){
    float a[]={0,0,2,0,0,2,0,0,-2,0,0,-2}; ADD(t,a,6,0);
  } else if(!strcmp(name,"bowtie")){
    float a[]={0,0,2,2,2,0,0,2}; ADD(t,a,4,0);
  } else if(!strcmp(name,"hole-vertex")){
    float o[]={0,0,4,0,4,4,0,4}, h[]={2,0,3,1,2,2,1,1}; ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"hole-edge")){
    float o[]={0,0,6,0,6,6,0,6}, h[]={3,0,4,1,3,2,2,1}; ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"hole-corner")){
    float o[]={0,0,4,0,4,4,0,4}, h[]={0,0,2,0,2,2,0,2}; ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"two-holes-touch")){
    float o[]={0,0,10,0,10,10,0,10}, h1[]={3,3,5,3,5,5,3,5}, h2[]={5,5,7,5,7,7,5,7};
    ADD(t,o,4,0);ADD(t,h1,4,1);ADD(t,h2,4,1);
  } else if(!strcmp(name,"island-touch-hole")){
    float o[]={0,0,10,0,10,10,0,10}, h[]={3,5,7,5,5,7,5,3}, i[]={7,5,8,4,8,6};
    ADD(t,o,4,0);ADD(t,h,4,1);ADD(t,i,3,0);
  } else if(!strcmp(name,"overlap-sq")){
    float a[]={0,0,2,0,2,2,0,2}, b[]={1,1,3,1,3,3,1,3}; ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"notch-touch")){
    float a[]={0,0,4,0,4,4,2,2,3,3,3,1,1,1,1,3,2,2,0,4}; ADD(t,a,10,0);
  } else if(!strcmp(name,"slit")){
    float a[]={0,0,4,0,4,4,2,2,2,3,2,2,0,4}; ADD(t,a,7,0);
  } else if(!strcmp(name,"annulus")){
    float o[]={0,0,6,0,6,6,0,6}, h[]={2,2,4,2,4,4,2,4}; ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"island-free")){
    /* outer CCW, hole CW, island CCW strictly inside the hole, no contact */
    float o[]={0,0,12,0,12,12,0,12};
    float h[]={2,2,10,2,10,10,2,10};
    float i[]={5,5,7,5,6,7};
    ADD(t,o,4,0);ADD(t,h,4,1);ADD(t,i,3,0);
  } else if(!strcmp(name,"island-touch-hole-vtx")){
    /* same, but island's tip touches the hole's left edge at (2,6) */
    float o[]={0,0,12,0,12,12,0,12};
    float h[]={2,2,10,2,10,10,2,10};
    float i[]={2,6,5,5,5,7};
    ADD(t,o,4,0);ADD(t,h,4,1);ADD(t,i,3,0);
  } else if(!strcmp(name,"island-touch-hole-holevtx")){
    /* island tip touches a vertex of the hole at (2,10) */
    float o[]={0,0,12,0,12,12,0,12};
    float h[]={2,2,10,2,10,10,2,10};
    float i[]={2,10,4,8,4,11};
    ADD(t,o,4,0);ADD(t,h,4,1);ADD(t,i,3,0);
  } else if(!strcmp(name,"two-left-lobes")){
    /* two CCW triangles, both with rightmost vertex v=(0,0); no right-going edges from v */
    float a[]={-2,1, 0,0, -2,2};
    float b[]={-2,0, -2,-1, 0,0};
    ADD(t,a,3,0);ADD(t,b,3,0);
  } else if(!strcmp(name,"two-right-lobes")){
    /* two CCW triangles, both with leftmost vertex v=(0,0) */
    float a[]={0,0, 2,1, 2,0};
    float b[]={0,0, 2,-1, 2,0};
    ADD(t,a,3,0);ADD(t,b,3,0);
  } else if(!strcmp(name,"two-right-lobes-gap")){
    float a[]={0,0, 2,1, 2,0.5};
    float b[]={0,0, 2,-1, 2,-0.5};
    ADD(t,a,3,0);ADD(t,b,3,0);
  } else if(!strcmp(name,"coincident-contours")){
    float a[]={0,0,4,0,4,4,0,4}; ADD(t,a,4,0); ADD(t,a,4,0);
  } else return 0;
  return 1;
}
static int is_sent(TESStesselator*t,TESSvertex*v){
  return v->s<t->bmin[0]-0.5||v->s>t->bmax[0]+0.5||v->t<t->bmin[1]-0.5||v->t>t->bmax[1]+0.5;
}
static int fid(TESSmesh*m,TESSface*f){int i=0;TESSface*g;for(g=m->fHead.next;g!=&m->fHead;g=g->next,i++)if(g==f)return i;return -1;}
static void analyze(const char*name,int rule,int verbose){
  TESStesselator*t=tessNewTess(NULL); if(!build(t,name)){printf("unknown %s\n",name);tessDeleteTess(t);return;}
  t->windingRule=rule; tessProjectPolygon(t);
  if(!tessComputeInterior(t)){printf("%-18s r=%d FAILED\n",name,rule);tessDeleteTess(t);return;}
  int pinch_in=0,pinch_out=0,degSectors=0;
  TESSvertex*v;
  for(v=t->mesh->vHead.next;v!=&t->mesh->vHead;v=v->next){
    if(!v->anEdge||is_sent(t,v))continue;
    TESShalfEdge*e=v->anEdge; TESSface*seq[256]; TESShalfEdge*eds[256]; int k=0;
    do{ seq[k]=e->Lface; eds[k]=e; e=e->Onext;k++; }while(e!=v->anEdge&&k<256);
    if(k>2)degSectors++;
    if(k>2&&verbose){
      printf("  v(%g,%g) deg=%d:",(double)v->s,(double)v->t,k);
      for(int i=0;i<k;i++){
        TESSface*prev=seq[(i+k-1)%k];
        printf(" %s%s%d",(seq[i]&&seq[i]->inside)?"IN":"out",(seq[i]!=prev)?"|":"",fid(t->mesh,seq[i]));
      }
      printf("\n");
    }
    /* cyclic runs: mark boundaries where face changes */
    int starts[256],nr=0;
    for(int i=0;i<k;i++){
      TESSface*prev=seq[(i+k-1)%k];
      if(seq[i]!=prev) starts[nr++]=i;
    }
    if(nr==0) nr=1; /* all same face */
    /* count runs per face */
    for(int r=0;r<nr;r++){
      TESSface*f=seq[starts[r]];
      int cnt=1,occ=0;
      for(int r2=0;r2<nr;r2++) if(seq[starts[r2]]==f) occ++;
      if(occ<2) continue;
      /* this face appears in >=2 distinct runs */
      if(f&&f->inside){
        pinch_in++;
        printf("  IN-PINCH v(%g,%g) deg=%d face F%d runs=%d\n",(double)v->s,(double)v->t,k,fid(t->mesh,f),occ);
        if(verbose){
          printf("    fan:");
          for(int i=0;i<k;i++) printf(" %s%d",seq[i]&&seq[i]->inside?"IN":"out",i);
          printf("\n    edges:");
          for(int i=0;i<k;i++) printf(" [%d:(%g,%g)->(%g,%g) w=%d]",i,(double)eds[i]->Org->s,(double)eds[i]->Org->t,(double)eds[i]->Dst->s,(double)eds[i]->Dst->t,eds[i]->winding);
          printf("\n");
        }
      } else { pinch_out++; if(verbose&&f) printf("  out-pinch v(%g,%g) deg=%d face F%d runs=%d\n",(double)v->s,(double)v->t,k,fid(t->mesh,f),occ); }
    }
  }
  printf("%-18s r=%d deg>2:%2d INpinch:%d OUTpinch:%d\n",name,rule,degSectors,pinch_in,pinch_out);
  tessDeleteTess(t);
}
int main(int argc,char**argv){
  const char*names[]={"quadrants","two-sq-corner","two-sq-side","two-sq-diag","4tri-shared-v",
    "fig8-single","bowtie","hole-vertex","hole-edge","hole-corner","two-holes-touch",
    "island-touch-hole","overlap-sq","notch-touch","slit","annulus","coincident-contours",
    "two-left-lobes","two-right-lobes","two-right-lobes-gap",
    "island-free","island-touch-hole-vtx","island-touch-hole-holevtx"};
  int verbose = argc>2 && !strcmp(argv[2],"-v");
  int rules[]={TESS_WINDING_ODD,TESS_WINDING_POSITIVE,TESS_WINDING_NONZERO,TESS_WINDING_ABS_GEQ_TWO};
  for(unsigned i=0;i<sizeof(names)/sizeof(*names);i++){
    if(argc>1&&strcmp(argv[1],names[i]))continue;
    for(int r=0;r<4;r++) analyze(names[i],rules[r],verbose);
  }
  return 0;
}
