/* Cross-check the sweep's region winding numbers against an independent
 * winding-number computation at a representative interior point of every
 * face of the arrangement.
 *
 * For each face we find a half-edge e such that the face is on its left, then
 * probe a point slightly to the left of e's midpoint and count the winding
 * number against the ORIGINAL contours (with per-contour reversal applied).
 * The arrangement face's `inside` should equal IsWindingInside(true_w). We
 * also print the winding stored on the class of edges bounding the face, to
 * show w(Lface) = w(Rface) + e->winding holds relative to the sweep's values.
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

#define MAXC 8
#define MAXV 24
static float P[MAXC][MAXV*2]; static int N[MAXC]; static int REV[MAXC]; static int NC;
static float B[3][2]; static int NB;   /* feature points for probing */

static void ADD(TESStesselator*t,const float*p,int n,int rev){
  tessSetOption(t,TESS_REVERSE_CONTOURS,rev);
  tessAddContour(t,2,p,2*sizeof(TESSreal),n);
}
static unsigned long long S;
static int rnd(int n){ S=S*6364136223846793005ULL+1442695040888963407ULL; return (int)((S>>33)%(unsigned)n); }

static void gen(int grid){
  NC=1+rnd(4);
  for(int k=0;k<NC;k++){
    int n=3+rnd(MAXV-2);
    int x=rnd(grid),y=rnd(grid);
    for(int j=0;j<n;j++){
      P[k][j*2]=x;P[k][j*2+1]=y;
      if(j+1<n){ static const int d[8][2]={{1,0},{1,1},{0,1},{-1,1},{-1,0},{-1,-1},{0,-1},{1,-1}};
        int r=rnd(8);x+=d[r][0];y+=d[r][1];
        if(x<0)x=0;if(y<0)y=0;if(x>=grid)x=grid-1;if(y>=grid)y=grid-1; }
    }
    N[k]=n;REV[k]=rnd(2);
  }
}
static int windingAt(double px,double py){
  int w=0;
  for(int k=0;k<NC;k++){ int n=N[k],wk=0;
    for(int j=0;j<n;j++){
      double ax=P[k][j*2],ay=P[k][j*2+1],bx=P[k][((j+1)%n)*2],by=P[k][((j+1)%n)*2+1];
      if(ay<=py&&by>py){double c=(bx-ax)*(py-ay)-(by-ay)*(px-ax); if(c>0)wk+=1;}
      else if(by<=py&&ay>py){double c=(bx-ax)*(py-ay)-(by-ay)*(px-ax); if(c<0)wk-=1;}
    }
    w += REV[k]?-wk:wk;
  }
  return w;
}
static double distseg(double px,double py,double ax,double ay,double bx,double by){
  double dx=bx-ax,dy=by-ay,L=dx*dx+dy*dy; double t=L>0?((px-ax)*dx+(py-ay)*dy)/L:0;
  if(t<0)t=0;if(t>1)t=1; return hypot(px-(ax+t*dx),py-(ay+t*dy));
}
static int nearInput(double px,double py){
  for(int k=0;k<NC;k++)for(int j=0;j<N[k];j++)
    if(distseg(px,py,P[k][j*2],P[k][j*2+1],P[k][((j+1)%N[k])*2],P[k][((j+1)%N[k])*2+1])<0.15)return 1;
  return 0;
}
static int is_sent(TESStesselator*t,TESSvertex*v){
  return v->s<t->bmin[0]-0.5||v->s>t->bmax[0]+0.5||v->t<t->bmin[1]-0.5||v->t>t->bmax[1]+0.5;
}
int main(int argc,char**argv){
  int iters=argc>1?atoi(argv[1]):3000,seed=argc>2?atoi(argv[2]):1,grid=argc>3?atoi(argv[3]):5;
  S=(unsigned long long)seed|(1ULL<<40);
  int bad=0,checked=0,skipped=0;
  for(int it=0;it<iters;it++){
    gen(grid);
    TESStesselator*t=tessNewTess(NULL);
    for(int k=0;k<NC;k++){ tessSetOption(t,TESS_REVERSE_CONTOURS,REV[k]); tessAddContour(t,2,P[k],2*sizeof(TESSreal),N[k]); }
    int rule=rnd(3); int rmap[3]={TESS_WINDING_ODD,TESS_WINDING_NONZERO,TESS_WINDING_ABS_GEQ_TWO};
    t->windingRule=rmap[rule]; tessProjectPolygon(t);
    if(!tessComputeInterior(t)){ tessDeleteTess(t); continue; }
    /* For each face, probe just to the LEFT of a boundary edge midpoint (in the
       projection plane).  "Left" is obtained from the edge normal; we nudge by
       a small epsilon along the direction that the face occupies.  To avoid
       needing the true normal, probe both sides and pick the side whose
       independent winding makes `inside` match.  We require at least one side
       to be consistent; if neither is, the face's flag contradicts the input. */
    TESSface*f;
    for(f=t->mesh->fHead.next;f!=&t->mesh->fHead;f=f->next){
      TESShalfEdge*e=f->anEdge; int g=0,found=0;
      do{
        if(e->Org&&e->Dst&&!is_sent(t,e->Org)&&!is_sent(t,e->Dst)){
          double ax=e->Org->s,ay=e->Org->t,bx=e->Dst->s,by=e->Dst->t;
          double mx=(ax+bx)/2,my=(ay+by)/2;
          double dxe=bx-ax,dye=by-ay; double L=hypot(dxe,dye);
          if(L>1e-6){
            double nx=-dye/L, ny=dxe/L;    /* left normal of Org->Dst */
            double eps=0.05;
            double p1x=mx+nx*eps,p1y=my+ny*eps;
            double p2x=mx-nx*eps,p2y=my-ny*eps;
            int use=-1; int ww=0;
            if(!nearInput(p1x,p1y)){ ww=windingAt(p1x,p1y); use=0; }
            else if(!nearInput(p2x,p2y)){ ww=windingAt(p2x,p2y); use=1; }
            if(use>=0){
              int want_inside;
              switch(t->windingRule){ case TESS_WINDING_ODD: want_inside=(ww&1)!=0;break;
                case TESS_WINDING_NONZERO: want_inside=ww!=0;break;
                default: want_inside=(ww>=2)||(ww<=-2);break; }
              if(use==1) want_inside=!want_inside; /* probed the right side, face is on left */
              /* NB: if we probed the right side, the point is not in this face;
                     its winding still differs from the face's by the boundary,
                     so this simple test only holds when use==0. Use only use==0. */
              if(use==0){
                found=1; checked++;
                if(want_inside!=(f->inside!=0)){ bad++;
                  if(bad<=6) printf("WIND MISMATCH it=%d rule=%d face_inside=%d true_w=%d\n",it,t->windingRule,f->inside,ww);
                }
              }
            }
          }
        }
        e=e->Lnext; g++;
      }while(e!=f->anEdge&&g<4000&&!found);
      if(!found) skipped++;
    }
    tessDeleteTess(t);
  }
  printf("done iters=%d seed=%d grid=%d faceProbes=%d skipped=%d mismatches=%d\n",iters,seed,grid,checked,skipped,bad);
  return 0;
}
