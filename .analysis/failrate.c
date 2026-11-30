#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "tess.h"
#define MAXC 8
#define MAXV 24
static float P[MAXC][MAXV*2]; static int N[MAXC]; static int REV[MAXC]; static int NC;
static unsigned long long S;
static int rnd(int n){ S=S*6364136223846793005ULL+1442695040888963407ULL; return (int)((S>>33)%(unsigned)n); }
static void gen(int grid){
  NC=1+rnd(4);
  for(int k=0;k<NC;k++){
    int n=3+rnd(MAXV-2), x=rnd(grid),y=rnd(grid);
    for(int j=0;j<n;j++){ P[k][j*2]=x;P[k][j*2+1]=y;
      if(j+1<n){ static const int d[8][2]={{1,0},{1,1},{0,1},{-1,1},{-1,0},{-1,-1},{0,-1},{1,-1}};
        int r=rnd(8);x+=d[r][0];y+=d[r][1]; if(x<0)x=0;if(y<0)y=0;if(x>=grid)x=grid-1;if(y>=grid)y=grid-1; } }
    N[k]=n;REV[k]=rnd(2);
  }
}
static double area2(float*p,int n){ double a=0; for(int j=0;j<n;j++){ int k=(j+1)%n; a+=p[j*2]*p[k*2+1]-p[k*2]*p[j*2+1]; } return a; }
static int hasZeroArea(void){ for(int k=0;k<NC;k++) if(fabs(area2(P[k],N[k]))<1e-9) return 1; return 0; }
static int hasZeroLen(void){ for(int k=0;k<NC;k++)for(int j=0;j<N[k];j++){int m=(j+1)%N[k]; if(P[k][j*2]==P[k][m*2]&&P[k][j*2+1]==P[k][m*2+1]) return 1;} return 0; }
int main(int argc,char**argv){
  int iters=argc>1?atoi(argv[1]):5000, seed=argc>2?atoi(argv[2]):1, grid=argc>3?atoi(argv[3]):5;
  S=(unsigned long long)seed|(1ULL<<40);
  int fail=0, failNodeg=0, deg=0, total=0;
  for(int it=0;it<iters;it++){
    gen(grid); total++;
    int d = hasZeroArea()||hasZeroLen(); if(d) deg++;
    TESStesselator*t=tessNewTess(NULL);
    for(int k=0;k<NC;k++){ tessSetOption(t,TESS_REVERSE_CONTOURS,REV[k]); tessAddContour(t,2,P[k],2*sizeof(TESSreal),N[k]); }
    int rule=rnd(3); int rm[3]={TESS_WINDING_ODD,TESS_WINDING_NONZERO,TESS_WINDING_ABS_GEQ_TWO};
    int ok=tessTesselate(t,rm[rule],TESS_POLYGONS,3,2,NULL);
    if(!ok){ fail++; if(!d) failNodeg++; }
    tessDeleteTess(t);
  }
  printf("iters=%d degenerate=%d fail=%d fail_without_degenerate=%d\n",total,deg,fail,failNodeg);
  return 0;
}
