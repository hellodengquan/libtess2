/* End-to-end validation of the sector handling:
   generate random integer-coordinate contours (allowing shared vertices),
   then
     (1) compute, for a lattice of sample points, the winding number from the
         raw input contours and the inside/outside verdict under the rule;
     (2) tessellate with TESS_POLYGONS and test whether some output triangle
         contains the sample point;
   and report any disagreement.  A mis-connection of two interior regions at
   a shared vertex would show up as samples in the "gap" being wrongly
   covered (or interior samples not covered).  Also checks for inside-face
   pinches as in runs.c.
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

static unsigned long long S;
static int rnd(int n){ S = S*6364136223846793005ULL + 1442695040888963407ULL; return (int)((S>>33)%(unsigned)n); }

#define MAXC 6
#define MAXV 10
static float P[MAXC][MAXV*2]; static int N[MAXC]; static int REV[MAXC]; static int NC;

static void gen(int grid){
  NC=1+rnd(4);
  for(int k=0;k<NC;k++){
    int n=3+rnd(MAXV-2);
    /* random walk allowing revisits of previous vertices (self-touch) */
    int x=rnd(grid), y=rnd(grid);
    for(int j=0;j<n;j++){
      P[k][j*2]=x; P[k][j*2+1]=y;
      if(j+1<n){
        static const int d[8][2]={{1,0},{1,1},{0,1},{-1,1},{-1,0},{-1,-1},{0,-1},{1,-1}};
        int r=rnd(8); x+=d[r][0]; y+=d[r][1];
        if(x<0)x=0; if(y<0)y=0; if(x>=grid)x=grid-1; if(y>=grid)y=grid-1;
      }
    }
    N[k]=n; REV[k]=rnd(2);
  }
}

/* winding number of point (px,py) w.r.t. all contours as added */
static int windingAt(double px,double py){
  int w=0;
  for(int k=0;k<NC;k++){
    int n=N[k];
    for(int j=0;j<n;j++){
      double ax=P[k][(j)*2], ay=P[k][(j)*2+1];
      double bx=P[k][((j+1)%n)*2], by=P[k][((j+1)%n)*2+1];
      /* standard winding: upward crossing to the left of point counts +1, downward -1 */
      if(ay<=py && by>py){ /* upward */
        double cross=(bx-ax)*(py-ay)-(by-ay)*(px-ax);
        if(cross>0) w+=1;
      } else if(by<=py && ay>py){ /* downward */
        double cross=(bx-ax)*(py-ay)-(by-ay)*(px-ax);
        if(cross<0) w-=1;
      }
    }
    if(REV[k]) w=-w; /* not right per-contour; handled below */
  }
  return w;
}
/* per-contour winding, applying REV per contour */
static int windingAt2(double px,double py){
  int w=0;
  for(int k=0;k<NC;k++){
    int n=N[k]; int wk=0;
    for(int j=0;j<n;j++){
      double ax=P[k][j*2], ay=P[k][j*2+1];
      double bx=P[k][((j+1)%n)*2], by=P[k][((j+1)%n)*2+1];
      if(ay<=py && by>py){ double cross=(bx-ax)*(py-ay)-(by-ay)*(px-ax); if(cross>0) wk+=1; }
      else if(by<=py && ay>py){ double cross=(bx-ax)*(py-ay)-(by-ay)*(px-ax); if(cross<0) wk-=1; }
    }
    w += REV[k]? -wk : wk;
  }
  return w;
}
static int insideRule(int w,int rule){
  switch(rule){
    case TESS_WINDING_ODD: return (w&1)!=0;
    case TESS_WINDING_NONZERO: return w!=0;
    case TESS_WINDING_POSITIVE: return w>0;
    case TESS_WINDING_NEGATIVE: return w<0;
    case TESS_WINDING_ABS_GEQ_TWO: return w>=2||w<=-2;
  }
  return 0;
}
static double distseg(double px,double py,double ax,double ay,double bx,double by){
  double dx=bx-ax, dy=by-ay; double L=dx*dx+dy*dy;
  double t = L>0 ? ((px-ax)*dx+(py-ay)*dy)/L : 0; if(t<0)t=0; if(t>1)t=1;
  double qx=ax+t*dx, qy=ay+t*dy; return hypot(px-qx,py-qy);
}
static int nearEdge(double px,double py){
  for(int k=0;k<NC;k++)for(int j=0;j<N[k];j++){
    double ax=P[k][j*2],ay=P[k][j*2+1],bx=P[k][((j+1)%N[k])*2],by=P[k][((j+1)%N[k])*2+1];
    if(distseg(px,py,ax,ay,bx,by)<0.05) return 1;
  }
  return 0;
}
/* returns 1 strictly inside, 0 outside, -1 on boundary of a triangle */
static int inTri(double px,double py,double ax,double ay,double bx,double by,double cx,double cy){
  double area=(bx-ax)*(cy-ay)-(cx-ax)*(by-ay);
  if(fabs(area)<1e-9) return 0;
  double d1=(px-bx)*(ay-by)-(ax-bx)*(py-by);
  double d2=(px-cx)*(by-cy)-(bx-cx)*(py-cy);
  double d3=(px-ax)*(cy-ay)-(cx-ax)*(py-ay);
  int neg=(d1<0)||(d2<0)||(d3<0), pos=(d1>0)||(d2>0)||(d3>0);
  if(neg&&pos) return 0;
  if(fabs(d1)<1e-6*area||fabs(d2)<1e-6*area||fabs(d3)<1e-6*area) return -1;
  return 1;
}
static int is_sent(TESStesselator*t,TESSvertex*v){
  return v->s<t->bmin[0]-0.5||v->s>t->bmax[0]+0.5||v->t<t->bmin[1]-0.5||v->t>t->bmax[1]+0.5;
}
static int insidePinch(TESStesselator*t){
  TESSvertex*v;
  for(v=t->mesh->vHead.next;v!=&t->mesh->vHead;v=v->next){
    if(!v->anEdge||is_sent(t,v))continue;
    TESShalfEdge*e=v->anEdge; TESSface*seq[512]; int k=0,ok=1;
    do{ if(e->Org!=v){ok=0;break;} seq[k++]=e->Lface; e=e->Onext; }while(e!=v->anEdge&&k<512);
    if(!ok||k>=512||k<1)continue;
    if(k<4)continue;
    int starts[512],nr=0;
    if(k>0) for(int i=0;i<k;i++) if(seq[i]!=seq[(i+k-1)%k]) starts[nr++]=i;
    if(nr==0){ nr=1; starts[0]=0; }
    for(int r=0;r<nr;r++){
      TESSface*f=seq[starts[r]]; if(!f||!f->inside)continue;
      int occ=0; for(int r2=0;r2<nr;r2++) if(seq[starts[r2]]==f) occ++;
      if(occ>=2) return 1;
    }
  }
  return 0;
}
int main(int argc,char**argv){
  int iters=argc>1?atoi(argv[1]):5000; int seed=argc>2?atoi(argv[2]):1; int grid=argc>3?atoi(argv[3]):5;
  S=(unsigned long long)seed|(1ULL<<40);
  int bad=0,pinch=0,checked=0,tessfail=0,nsucc=0;
  static const int ruleset[3]={TESS_WINDING_ODD,TESS_WINDING_NONZERO,TESS_WINDING_ABS_GEQ_TWO};
  for(int it=0;it<iters;it++){
    gen(grid);
    int rule=ruleset[rnd(3)];
    /* arrangement check on a separate tesselator */
    TESStesselator*ta=tessNewTess(NULL);
    for(int k=0;k<NC;k++){ tessSetOption(ta,TESS_REVERSE_CONTOURS,REV[k]); tessAddContour(ta,2,P[k],2*sizeof(TESSreal),N[k]); }
    ta->windingRule=rule; tessProjectPolygon(ta);
    if(tessComputeInterior(ta)){
      if(insidePinch(ta)){ pinch++; if(pinch==1){
        printf("PINCH repro iter=%d rule=%d\n",it,rule);
        for(int k=0;k<NC;k++){printf("  [");for(int j=0;j<N[k];j++)printf("%s%g,%g",j?", ":"",(double)P[k][j*2],(double)P[k][j*2+1]);printf("] rev=%d\n",REV[k]);}
      }}
    }
    tessDeleteTess(ta);
    /* end-to-end coverage check */
    TESStesselator*t=tessNewTess(NULL);
    for(int k=0;k<NC;k++){ tessSetOption(t,TESS_REVERSE_CONTOURS,REV[k]); tessAddContour(t,2,P[k],2*sizeof(TESSreal),N[k]); }
    int ok=tessTesselate(t,rule,TESS_POLYGONS,3,2,NULL);
    if(!ok) tessfail++; else nsucc++;
    if(ok){
      const TESSreal*vv=tessGetVertices(t); const TESSindex*ee=tessGetElements(t);
      int vc=tessGetVertexCount(t), ec=tessGetElementCount(t);
      for(double py=0.5;py<grid;py+=1.0) for(double px=0.5;px<grid;px+=1.0){
        if(nearEdge(px,py))continue;
        int want=insideRule(windingAt2(px,py),rule);
        int got=0,onedge=0;
        for(int i=0;i<ec&&!got;i++){
          int a=ee[i*3],b=ee[i*3+1],c=ee[i*3+2];
          if(a==TESS_UNDEF)continue;
          int r=inTri(px,py,vv[a*2],vv[a*2+1],vv[b*2],vv[b*2+1],vv[c*2],vv[c*2+1]);
          if(r==1) got=1; else if(r==-1) onedge=1;
        }
        if(onedge && !got) continue;   /* sample sits on an output edge: skip */
        checked++;
        if(got!=want){ bad++;
          if(bad<=5){
            printf("MISMATCH iter=%d rule=%d pt=(%g,%g) want=%d got=%d NC=%d\n",it,rule,px,py,want,got,NC);
            for(int k=0;k<NC;k++){printf("  [");for(int j=0;j<N[k];j++)printf("%s%g,%g",j?", ":"",(double)P[k][j*2],(double)P[k][j*2+1]);printf("] rev=%d\n",REV[k]);}
          }
        }
      }
    }
    tessDeleteTess(t);
  }
  printf("done iters=%d seed=%d grid=%d tessfail=%d samples=%d mismatches=%d pinches=%d\n",iters,seed,grid,tessfail,checked,bad,pinch);
  return 0;
}
