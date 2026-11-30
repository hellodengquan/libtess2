/* Print each generated case, then run the sweep (asserts enabled).  Stops at
   the first case that aborts, so the offending input is visible in the log. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tess.h"
#include "mesh.h"
#include "sweep.h"
#include "geom.h"
void tessProjectPolygon( TESStesselator *tess );
#define MAXC 8
#define MAXV 24
static float P[MAXC][MAXV*2]; static int N[MAXC]; static int REV[MAXC]; static int NC;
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
int main(int argc,char**argv){
  int iters=argc>1?atoi(argv[1]):3000,seed=argc>2?atoi(argv[2]):1,grid=argc>3?atoi(argv[3]):5;
  S=(unsigned long long)seed|(1ULL<<40);
  for(int it=0;it<iters;it++){
    gen(grid);
    int rule=rnd(3);
    printf("ITER %d rule=%d NC=%d\n",it,rule,NC);
    for(int k=0;k<NC;k++){ printf("  C%d rev=%d n=%d:",k,REV[k],N[k]);
      for(int j=0;j<N[k];j++) printf(" %g,%g",(double)P[k][j*2],(double)P[k][j*2+1]);
      printf("\n"); }
    fflush(stdout);
    TESStesselator*t=tessNewTess(NULL);
    for(int k=0;k<NC;k++){ tessSetOption(t,TESS_REVERSE_CONTOURS,REV[k]); tessAddContour(t,2,P[k],2*sizeof(TESSreal),N[k]); }
    int rmap[3]={TESS_WINDING_ODD,TESS_WINDING_NONZERO,TESS_WINDING_ABS_GEQ_TWO};
    t->windingRule=rmap[rule]; tessProjectPolygon(t);
    tessComputeInterior(t);
    tessDeleteTess(t);
  }
  printf("all ok\n");
  return 0;
}
