/* Random-contour fuzz: run the sweep (tessComputeInterior), then look for
   (a) an inside face that is "pinched" at some vertex (same face in >=2
   disjoint sector runs), and (b) an inside face loop that repeats a vertex.
   Both would mean two interior regions were joined through a single point.
   Prints the first repro of each class. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tess.h"
#include "mesh.h"
#include "sweep.h"
#include "geom.h"
void tessProjectPolygon( TESStesselator *tess );

static unsigned long long s_seed=12345;
static int rnd(int n){ s_seed = s_seed*6364136223846793005ULL + 1442695040888963407ULL; return (int)((s_seed>>33)%(unsigned)n); }

static int is_sent(TESStesselator*t,TESSvertex*v){
  return v->s<t->bmin[0]-0.5||v->s>t->bmax[0]+0.5||v->t<t->bmin[1]-0.5||v->t>t->bmax[1]+0.5;
}

typedef struct { int grid; int ncont; int maxverts; } Cfg;
static float pts[8][12]; static int nv[8]; static int rev[8]; static int ncont;

static void gen(Cfg c){
  static const int dirs[8][2]={{1,0},{1,1},{0,1},{-1,1},{-1,0},{-1,-1},{0,-1},{1,-1}};
  int mode = rnd(2);
  int nc=1+rnd(c.ncont);
  ncont=nc;
  for(int k=0;k<nc;k++){
    int n=3+rnd(c.maxverts-2);
    if(n>12)n=12;
    int x=rnd(c.grid), y=rnd(c.grid);
    float poly[12][2]; int m=0;
    int steps=0;
    if(mode==0){
      /* random walk on grid, keeping vertices distinct */
      while(m<n && steps<200){
        int ok=1; for(int j=0;j<m;j++) if((int)poly[j][0]==x&&(int)poly[j][1]==y) ok=0;
        if(ok){ poly[m][0]=x; poly[m][1]=y; m++; }
        int d=rnd(8); x+=dirs[d][0]; y+=dirs[d][1];
        if(x<0)x=0; if(y<0)y=0; if(x>=c.grid)x=c.grid-1; if(y>=c.grid)y=c.grid-1;
        steps++;
      }
    } else {
      /* deliberately self-touching walk: allow revisits of earlier vertices */
      x=rnd(c.grid); y=rnd(c.grid);
      while(m<n && steps<200){
        poly[m][0]=x; poly[m][1]=y; m++;
        int d=rnd(8); x+=dirs[d][0]; y+=dirs[d][1];
        if(x<0)x=0; if(y<0)y=0; if(x>=c.grid)x=c.grid-1; if(y>=c.grid)y=c.grid-1;
        steps++;
      }
      /* force a revisit of vertex 0 as the last point */
      if(m>=4){ poly[m-1][0]=poly[0][0]; poly[m-1][1]=poly[0][1]; }
    }
    if(m<3){k--;continue;}
    nv[k]=m;
    for(int j=0;j<m;j++){ pts[k][j*2]=poly[j][0]; pts[k][j*2+1]=poly[j][1]; }
    rev[k]=rnd(2);
  }
  ncont=nc;
}

static int insidePinch(TESStesselator*t,int*which,float*wx,float*wy){
  TESSvertex*v;
  for(v=t->mesh->vHead.next;v!=&t->mesh->vHead;v=v->next){
    if(!v->anEdge||is_sent(t,v))continue;
    TESShalfEdge*e=v->anEdge; TESSface*seq[256]; int k=0;
    do{ seq[k++]=e->Lface; e=e->Onext; }while(e!=v->anEdge&&k<256);
    if(k<4) continue; /* need at least 3 sectors to have a non-adjacent repeat */
    int starts[256],nr=0;
    for(int i=0;i<k;i++) if(seq[i]!=seq[(i+k-1)%k]) starts[nr++]=i;
    if(nr==0) nr=1;
    for(int r=0;r<nr;r++){
      TESSface*f=seq[starts[r]];
      if(!f||!f->inside)continue;
      int occ=0; for(int r2=0;r2<nr;r2++) if(seq[starts[r2]]==f) occ++;
      if(occ>=2){ *which=k; *wx=v->s; *wy=v->t; return 1; }
    }
  }
  return 0;
}
static int insideLoopRepeat(TESStesselator*t,float*wx,float*wy){
  TESSface*f;
  for(f=t->mesh->fHead.next;f!=&t->mesh->fHead;f=f->next){
    if(!f->inside)continue;
    TESShalfEdge*e=f->anEdge; int g=0;
    do{
      TESShalfEdge*q=f->anEdge; int h=0;
      do{ if(q!=e&&q->Org==e->Org){ *wx=e->Org->s; *wy=e->Org->t; return 1; } q=q->Lnext; h++; }while(q!=f->anEdge&&h<2000);
      e=e->Lnext;g++;
    }while(e!=f->anEdge&&g<2000);
  }
  return 0;
}
static void printcase(Cfg c){
  printf("  case: ctrs=%d\n",ncont);
  for(int k=0;k<ncont;k++){
    printf("   ["); for(int j=0;j<nv[k];j++) printf("%s%g,%g", j?", ":"",(double)pts[k][j*2],(double)pts[k][j*2+1]);
    printf("] rev=%d\n",rev[k]);
  }
}
int main(int argc,char**argv){
  int iters = argc>1?atoi(argv[1]):20000;
  int seed = argc>2?atoi(argv[2]):12345;
  s_seed=seed|1ULL<<40;
  int pinch=0,repeat=0;
  Cfg c={6,4,7};
  for(int it=0; it<iters; it++){
    TESStesselator*t=tessNewTess(NULL);
    gen(c);
    for(int k=0;k<ncont;k++){
      tessSetOption(t,TESS_REVERSE_CONTOURS,rev[k]);
      tessAddContour(t,2,pts[k],2*sizeof(TESSreal),nv[k]);
    }
    int rule=rnd(4);
    t->windingRule = rule==0?TESS_WINDING_ODD: rule==1?TESS_WINDING_POSITIVE: rule==2?TESS_WINDING_NONZERO:TESS_WINDING_ABS_GEQ_TWO;
    tessProjectPolygon(t);
    if(tessComputeInterior(t)){
      float wx,wy; int w;
      if(!pinch && insidePinch(t,&w,&wx,&wy)){ pinch=1; printf("FOUND inside-pinch at (%g,%g) deg=%d rule=%d\n",(double)wx,(double)wy,w,t->windingRule); printcase(c); }
      if(!repeat && insideLoopRepeat(t,&wx,&wy)){ repeat=1; printf("FOUND inside-loop-repeat at (%g,%g) rule=%d\n",(double)wx,(double)wy,t->windingRule); printcase(c); }
    }
    tessDeleteTess(t);
    if(pinch&&repeat){ printf("both found at iter %d seed=%d\n",it,seed); return 0; }
  }
  printf("done %d iters seed=%d pinch=%d repeat=%d\n",iters,seed,pinch,repeat);
  return 0;
}
