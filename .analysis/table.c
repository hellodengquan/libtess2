/* Summary table: for each configuration and winding rule, count vertices by
   sector degree, inside faces, pinched-inside faces (face occurring in >1
   disjoint sector run at some vertex), pinched-exterior faces, inside faces
   whose boundary loop repeats a vertex, and non-monotone inside faces. */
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
typedef struct { const char *name; int kind; } Case;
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
    float o[]={0,0,4,0,4,4,0,4}, h[]={2,0,1,1,2,2,3,1}; ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"hole-edge")){
    float o[]={0,0,6,0,6,6,0,6}, h[]={3,0,2,1,3,2,4,1}; ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"hole-corner")){
    float o[]={0,0,4,0,4,4,0,4}, h[]={0,0,0,2,2,2,2,0}; ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"two-holes-touch")){
    float o[]={0,0,10,0,10,10,0,10}, h1[]={3,3,3,5,5,5,5,3}, h2[]={5,5,7,5,7,7,5,7};
    ADD(t,o,4,0);ADD(t,h1,4,1);ADD(t,h2,4,1);
  } else if(!strcmp(name,"island-touch-hole")){
    float o[]={0,0,10,0,10,10,0,10}, h[]={3,5,5,3,7,5,5,7}, i[]={7,5,8,4,8,6};
    ADD(t,o,4,0);ADD(t,h,4,1);ADD(t,i,3,0);
  } else if(!strcmp(name,"corner-joined-same")){
    /* one contour: square [0,2]^2 and square [2,4]x[2,4] joined at (2,2), same CCW orientation */
    float a[]={0,0, 2,0, 2,2, 4,2, 4,4, 2,4, 2,2, 0,2};
    ADD(t,a,8,0);
  } else if(!strcmp(name,"corner-joined-opp")){
    /* second square oriented CW: contour revisits (2,2) then sweeps the second square backwards */
    float a[]={0,0, 2,0, 2,2, 2,4, 4,4, 4,2, 2,2, 0,2};
    ADD(t,a,8,0);
  } else if(!strcmp(name,"corner-joined-same-4")){
    /* four squares joined at a point by a single contour, all CCW */
    float a[]={0,0, 1,0, 1,1, 2,1, 2,2, 1,2, 1,1, 0,1};
    ADD(t,a,8,0);
  } else if(!strcmp(name,"annulus-2ccw")){
    float o[]={0,0, 6,0, 6,6, 0,6}, h[]={2,2, 4,2, 4,4, 2,4};
    ADD(t,o,4,0);ADD(t,h,4,1);   /* hole reversed -> winding -1 => annulus inside for NONZERO=2/- */
    float o2[]={0,0, 6,0, 6,6, 0,6};
    (void)o2;
  } else if(!strcmp(name,"zerolen-inside")){
    float a[]={0,0, 4,0, 4,4, 2,2, 2,2, 0,4}; ADD(t,a,6,0);
  } else if(!strcmp(name,"slit-inside")){
    float a[]={0,0, 4,0, 4,4, 2,2, 2,3, 2,2, 0,4}; ADD(t,a,7,0);
  } else if(!strcmp(name,"notch-touch")){
    float a[]={0,0, 4,0, 4,4, 2,2, 3,3, 3,1, 1,1, 1,3, 2,2, 0,4}; ADD(t,a,10,0);
  } else if(!strcmp(name,"overlap-sq")){
    float a[]={0,0,2,0,2,2,0,2}, b[]={1,1,3,1,3,3,1,3}; ADD(t,a,4,0);ADD(t,b,4,0);
  } else return 0;
  return 1;
}
static int is_sent(TESStesselator*t,TESSvertex*v){
  return v->s<t->bmin[0]-0.5||v->s>t->bmax[0]+0.5||v->t<t->bmin[1]-0.5||v->t>t->bmax[1]+0.5;
}
static int loop_visits(TESSface*f,TESSvertex*v){
  TESShalfEdge*e=f->anEdge;int n=0,g=0;
  do{if(e->Org==v)n++;e=e->Lnext;g++;}while(e!=f->anEdge&&g<4000);
  return n;
}
static int mono(TESSface*f){
  /* find leftmost and rightmost origins; walk each chain; require exactly two
     x-monotone chains (edges non-decreasing then non-increasing in s). */
  TESShalfEdge*e=f->anEdge,*right=e,*left=e,*p;int g=0;
  do{ if(VertLeq(right->Org,e->Org)) right=e; if(VertLeq(e->Org,left->Org)) left=e; e=e->Lnext; g++; }while(e!=f->anEdge&&g<4000);
  /* upper chain from left->Lnext to right: VertLeq? use EdgeGoesRight along Lnext from left */
  int up=0,down=0;
  for(e=left;e!=right&&up<4000;e=e->Lnext) up++;
  for(p=right;p!=left&&down<4000;p=p->Lnext) down++;
  (void)up;(void)down;
  /* strict check: upper chain (left->right along Lnext) must satisfy VertLeq(prev,next)? */
  e=left; int steps=0;
  while(e!=right&&steps<4000){ if(!VertLeq(e->Org,e->Dst)) return 0; e=e->Lnext; steps++; }
  e=right; steps=0;
  while(e!=left&&steps<4000){ if(!VertLeq(e->Dst,e->Org)) return 0; e=e->Lnext; steps++; }
  return 1;
}
static void run(const char*name,int rule){
  TESStesselator*t=tessNewTess(NULL); if(!build(t,name)) return;
  t->windingRule=rule; tessProjectPolygon(t);
  if(!tessComputeInterior(t)){printf("%-16s r=%d FAILED\n",name,rule);tessDeleteTess(t);return;}
  int maxdeg=0,multi=0,inside_faces=0,outside_faces=0;
  int pinch_in=0,pinch_out=0,invis2=0,nonmono=0;
  /* faces */
  TESSface*f; int fidx=0; int in_repeat=0, out_repeat=0;
  for(f=t->mesh->fHead.next;f!=&t->mesh->fHead;f=f->next,fidx++){
    if(f->inside){inside_faces++;
      if(!mono(f)) nonmono++;
      /* count repeated vertices in the loop */
      TESShalfEdge*e=f->anEdge; int g=0; int rep=0;
      do{
        TESShalfEdge*q=f->anEdge; int h=0;
        do{ if(q!=e && q->Org==e->Org) rep=1; q=q->Lnext; h++; }while(q!=f->anEdge&&h<4000);
        e=e->Lnext; g++;
      }while(e!=f->anEdge&&g<4000);
      if(rep) in_repeat++;
    }
    else outside_faces++;
  }
  /* vertices */
  TESSvertex*v;
  for(v=t->mesh->vHead.next;v!=&t->mesh->vHead;v=v->next){
    if(!v->anEdge||is_sent(t,v))continue;
    TESShalfEdge*e=v->anEdge; TESSface*fl[128]; int k=0;
    do{ fl[k++]=e->Lface; e=e->Onext; }while(e!=v->anEdge&&k<128);
    if(k>maxdeg)maxdeg=k;
    if(k>2)multi++;
    int runs[128]={0},m=0; TESSface*uf[128];
    for(int i=0;i<k;i++){int j;for(j=0;j<m;j++)if(uf[j]==fl[i])break;if(j==m){uf[m]=fl[i];m++;}runs[j]++;}
    for(int j=0;j<m;j++) if(runs[j]>1){
      if(uf[j]&&uf[j]->inside){ pinch_in++; if(loop_visits(uf[j],v)>1) invis2++; }
      else pinch_out++;
    }
  }
  printf("%-21s r=%d  V>=3:%2d maxdeg:%d IN:%2d OUT:%2d pinchIN:%d pinchOUT:%d repeatVtxIN:%d nonmono:%d\n",
    name,rule,multi,maxdeg,inside_faces,outside_faces,pinch_in,pinch_out,in_repeat,nonmono);
  tessDeleteTess(t);
}
int main(void){
  const char*names[]={"quadrants","two-sq-corner","two-sq-side","two-sq-diag","4tri-shared-v",
    "fig8-single","bowtie","hole-vertex","hole-edge","hole-corner","two-holes-touch",
    "island-touch-hole","overlap-sq","corner-joined-same","corner-joined-opp","corner-joined-same-4",
    "zerolen-inside","slit-inside","notch-touch","annulus-2ccw"};
  int rules[]={TESS_WINDING_ODD,TESS_WINDING_POSITIVE,TESS_WINDING_NONZERO,TESS_WINDING_ABS_GEQ_TWO};
  for(unsigned i=0;i<sizeof(names)/sizeof(*names);i++)
    for(int r=0;r<4;r++) run(names[i],rules[r]);
  return 0;
}
