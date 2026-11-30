/* Sector invariants around each processed vertex.
 *
 * Fan: e_0, e_1=e_0->Onext, ..., e_{k-1}. Sector S_i is the wedge between
 * e_i and e_{i+1} and lies on e_i's left, so it belongs to F_i=e_i->Lface.
 * Crossing e_i from right to left changes the winding by e_i->winding, hence
 *     w(S_i) = w(S_{i-1}) + e_i->winding,   and sum_i e_i->winding == 0.
 *
 * Checks:
 *   closure   : sum of e_i->winding around the ring == 0
 *   face-wind : wedges of the same face must have equal winding (a face is a
 *               single region, so a single winding)
 *   pinch     : an inside face occupying >= 2 disjoint cyclic runs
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
  } else if(!strcmp(name,"diag-squares")){
    float a[]={0,0,1,0,1,1,0,1}, b[]={1,1,2,1,2,2,1,2};
    ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"nested-ccw")){
    float a[]={0,0,6,0,6,6,0,6}, b[]={2,2,4,2,4,4,2,4};
    ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"two-sq-corner")){
    float a[]={0,0,1,0,1,1,0,1}, b[]={0,0,-1,0,-1,-1,0,-1};
    ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"two-sq-diag")){
    float a[]={0,0,1,0,1,1,0,1}, b[]={1,1,2,1,2,2,1,2};
    ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"two-sq-side")){
    float a[]={0,0,1,0,1,1,0,1}, b[]={1,0,2,0,2,1,1,1};
    ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"4tri-shared-v")){
    float a[]={0,0,2,-1,2,1}, b[]={0,0,-2,1,-2,-1}, c[]={0,0,1,2,-1,2}, d[]={0,0,-1,-2,1,-2};
    ADD(t,a,3,0);ADD(t,b,3,0);ADD(t,c,3,0);ADD(t,d,3,0);
  } else if(!strcmp(name,"bowtie")){
    float a[]={0,0,2,2,2,0,0,2}; ADD(t,a,4,0);
  } else if(!strcmp(name,"fig8-single")){
    float a[]={0,0,2,0,0,2,0,0,-2,0,0,-2}; ADD(t,a,6,0);
  } else if(!strcmp(name,"hole-vertex")){
    float o[]={0,0,4,0,4,4,0,4}, h[]={2,0,3,1,2,2,1,1}; ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"hole-edge")){
    float o[]={0,0,6,0,6,6,0,6}, h[]={3,0,4,1,3,2,2,1}; ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"hole-corner")){
    float o[]={0,0,4,0,4,4,0,4}, h[]={0,0,2,0,2,2,0,2}; ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"two-holes-touch")){
    float o[]={0,0,10,0,10,10,0,10}, h1[]={3,3,5,3,5,5,3,5}, h2[]={5,5,7,5,7,7,5,7};
    ADD(t,o,4,0);ADD(t,h1,4,1);ADD(t,h2,4,1);
  } else if(!strcmp(name,"island-touch-hole-vtx")){
    float o[]={0,0,12,0,12,12,0,12}, h[]={2,2,10,2,10,10,2,10}, i[]={2,6,5,5,5,7};
    ADD(t,o,4,0);ADD(t,h,4,1);ADD(t,i,3,0);
  } else if(!strcmp(name,"overlap-sq")){
    float a[]={0,0,2,0,2,2,0,2}, b[]={1,1,3,1,3,3,1,3}; ADD(t,a,4,0);ADD(t,b,4,0);
  } else if(!strcmp(name,"annulus")){
    float o[]={0,0,6,0,6,6,0,6}, h[]={2,2,4,2,4,4,2,4}; ADD(t,o,4,0);ADD(t,h,4,1);
  } else if(!strcmp(name,"notch-touch")){
    float a[]={0,0,4,0,4,4,2,2,3,3,3,1,1,1,1,3,2,2,0,4}; ADD(t,a,10,0);
  } else if(!strcmp(name,"coincident-contours")){
    float a[]={0,0,4,0,4,4,0,4}; ADD(t,a,4,0); ADD(t,a,4,0);
  } else if(!strcmp(name,"tri-cross-vertex")){
    float a[]={0,0,2,0,0,2}, b[]={0,0,-2,0,0,-2}, c[]={0,0,2,0,0,-2};
    ADD(t,a,3,0);ADD(t,b,3,0);ADD(t,c,3,0);
  } else return 0;
  return 1;
}
static int is_sent(TESStesselator*t,TESSvertex*v){
  return v->s<t->bmin[0]-0.5||v->s>t->bmax[0]+0.5||v->t<t->bmin[1]-0.5||v->t>t->bmax[1]+0.5;
}
static void check(const char*name,int rule,int verbose){
  TESStesselator*t=tessNewTess(NULL); if(!build(t,name)){printf("unknown\n");return;}
  t->windingRule=rule; tessProjectPolygon(t);
  if(!tessComputeInterior(t)){printf("%-22s r=%d FAILED\n",name,rule);tessDeleteTess(t);return;}
  /* ---- absolute face windings: seed unbounded face (touches a sentinel
     vertex) with 0, then propagate winding(Lface)=winding(Rface)+e->winding. */
  int nf=0; TESSface*flist[4096]; int fw[4096]; int fknown[4096];
  TESSface*g;
  for(g=t->mesh->fHead.next;g!=&t->mesh->fHead;g=g->next){ if(nf<4096){ flist[nf]=g; fw[nf]=0; fknown[nf]=0; nf++; } }
  int sentFace=-1;
  for(int i=0;i<nf&&sentFace<0;i++){
    TESShalfEdge*e=flist[i]->anEdge; int gcount=0;
    do{ if((e->Org&&is_sent(t,e->Org))||(e->Dst&&is_sent(t,e->Dst))){ sentFace=i; break; }
        e=e->Lnext; gcount++; }while(e!=flist[i]->anEdge&&gcount<5000);
  }
  /* propagate */
  if(sentFace>=0){ fw[sentFace]=0; fknown[sentFace]=1; }
  int changed=1, guard=0;
  while(changed && guard<10000){
    changed=0; guard++;
    TESShalfEdge*e;
    for(e=t->mesh->eHead.next;e!=&t->mesh->eHead;e=e->next){
      if(!e->Org||!e->Dst)continue;
      int li=-1,ri=-1; for(int i=0;i<nf;i++){ if(flist[i]==e->Lface)li=i; if(flist[i]==e->Rface)ri=i; }
      if(li<0||ri<0)continue;
      if(fknown[ri]&&!fknown[li]){ fw[li]=fw[ri]+e->winding; fknown[li]=1; changed=1; }
      if(fknown[li]&&!fknown[ri]){ fw[ri]=fw[li]-e->winding; fknown[ri]=1; changed=1; }
    }
  }
  int closureFail=0,faceWindFail=0,inPinch=0,outPinch=0,nv=0;
  TESSvertex*v;
  for(v=t->mesh->vHead.next;v!=&t->mesh->vHead;v=v->next){
    if(!v->anEdge||is_sent(t,v))continue;
    TESShalfEdge*e=v->anEdge; TESShalfEdge*eds[512]; int k=0,ok=1;
    do{ if(e->Org!=v){ok=0;break;} eds[k++]=e; e=e->Onext; }while(e!=v->anEdge&&k<512);
    if(!ok||k>=512||k<1)continue;
    nv++;
    /* closure */
    int sum=0; for(int i=0;i<k;i++) sum+=eds[i]->winding;
    if(sum!=0) closureFail++;
    /* sector windings: start arbitrary at 0, w_i = w_{i-1}+edge_i->winding */
    int w[512]; int acc=0;
    for(int i=0;i<k;i++){ acc+=eds[i]->winding; w[i]=acc; }
    /* wedges of same face must share winding */
    for(int i=0;i<k;i++) for(int j=i+1;j<k;j++)
      if(eds[i]->Lface && eds[i]->Lface==eds[j]->Lface && w[i]!=w[j]) faceWindFail++;
    /* pinch runs */
    TESSface*seq[512]; for(int i=0;i<k;i++) seq[i]=eds[i]->Lface;
    int starts[512],nr=0;
    for(int i=0;i<k;i++) if(seq[i]!=seq[(i+k-1)%k]) starts[nr++]=i;
    if(nr==0){nr=1;starts[0]=0;}
    for(int r=0;r<nr;r++){
      TESSface*f=seq[starts[r]]; int occ=0;
      for(int r2=0;r2<nr;r2++) if(seq[starts[r2]]==f) occ++;
      if(occ>=2){ if(f&&f->inside) inPinch++; else outPinch++; }
    }
    if(verbose && k>2){
      printf("  v(%.3g,%.3g) deg=%d fan:",(double)v->s,(double)v->t,k);
      for(int i=0;i<k;i++){
        int faceid=-1,fi2=0; TESSface*g2; for(g2=t->mesh->fHead.next;g2!=&t->mesh->fHead;g2=g2->next,fi2++) if(g2==eds[i]->Lface){faceid=fi2;break;}
        TESSface*prevf=eds[(i+k-1)%k]->Lface;
        int sep = (eds[i]->Lface!=prevf);
        int aw = (faceid>=0&&fknown[faceid])?fw[faceid]:w[i];
        printf(" %sS%d[F%d%s w=%d]%s",
          sep?"|":"", i, faceid, (eds[i]->Lface&&eds[i]->Lface->inside)?"*":"",
          aw, sep?"":"(seam)");
      }
      printf("\n");
    }
  }
  printf("%-22s r=%d V:%2d closureFail:%d faceWindFail:%d INpinch:%d OUTpinch:%d\n",
    name,rule,nv,closureFail,faceWindFail,inPinch,outPinch);
  (void)verbose;
  tessDeleteTess(t);
}
int main(int argc,char**argv){
  const char*names[]={"quadrants","two-sq-corner","two-sq-diag","diag-squares","nested-ccw","two-sq-side","4tri-shared-v",
    "bowtie","fig8-single","hole-vertex","hole-edge","hole-corner","two-holes-touch",
    "island-touch-hole-vtx","overlap-sq","annulus","notch-touch","coincident-contours","tri-cross-vertex"};
  int rules[]={TESS_WINDING_ODD,TESS_WINDING_POSITIVE,TESS_WINDING_NONZERO,TESS_WINDING_ABS_GEQ_TWO};
  int verbose = 0, only = -1;
  for(int a=1;a<argc;a++){
    if(!strcmp(argv[a],"-v")) verbose=1;
    else { only=-1; for(unsigned i=0;i<sizeof(names)/sizeof(*names);i++) if(!strcmp(argv[a],names[i])) only=(int)i; }
  }
  for(unsigned i=0;i<sizeof(names)/sizeof(*names);i++){
    if(only>=0&&(int)i!=only)continue;
    for(int r=0;r<4;r++) check(names[i],rules[r],verbose);
  }
  return 0;
}
