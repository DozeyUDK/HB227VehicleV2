#include "HBVehicleBVH.h"
#include <stdlib.h>
#include <string.h>
#include <float.h>
static int hbbi_valid(const HBBVH_Box*b){int i;if(!b)return 0;for(i=0;i<3;i++)if(!(b->lo[i]>=-FLT_MAX&&b->hi[i]<=FLT_MAX&&b->lo[i]<=b->hi[i]))return 0;return 1;}
static int hbbi_overlap(const HBBVH_Box*a,const HBBVH_Box*b){int i;for(i=0;i<3;i++)if(a->lo[i]>b->hi[i]||a->hi[i]<b->lo[i])return 0;return 1;}
static void hbbi_expand(HBBVH_Box*a,const HBBVH_Box*b){int i;for(i=0;i<3;i++){if(b->lo[i]<a->lo[i])a->lo[i]=b->lo[i];if(b->hi[i]>a->hi[i])a->hi[i]=b->hi[i];}}
static int hbbi_build(HBBVH_Index*t,int first,int count,int depth){
 int id=t->used++,i,j,k,axis=0,mid;HBBVH_Node*n=&t->nodes[id];double span=0,pivot;
 n->box=t->boxes[t->order[first]];n->first=first;n->count=count;n->left=n->right=-1;
 for(i=first+1;i<first+count;i++)hbbi_expand(&n->box,&t->boxes[t->order[i]]);
 if(count<=8||depth>=32)return id;
 for(i=0;i<3;i++){double d=(double)n->box.hi[i]-n->box.lo[i];if(d>span){axis=i;span=d;}}
 pivot=((double)n->box.lo[axis]+n->box.hi[axis])*.5;
 i=first;j=first+count-1;
 while(i<=j){const HBBVH_Box*b=&t->boxes[t->order[i]];if(((double)b->lo[axis]+b->hi[axis])*.5<pivot)i++;else{k=t->order[i];t->order[i]=t->order[j];t->order[j--]=k;}}
 mid=i-first;if(mid<1||mid>=count)mid=count/2;
 n->left=hbbi_build(t,first,mid,depth+1);n->right=hbbi_build(t,first+mid,count-mid,depth+1);n->count=0;return id;
}
void hbbvh_free(HBBVH_Index*t){if(!t)return;free(t->boxes);free(t->nodes);free(t->order);memset(t,0,sizeof(*t));}
int hbbvh_build(HBBVH_Index*t,const HBBVH_Box*boxes,int count){
 HBBVH_Index a;int i;if(!t||!boxes||count<1||count>250000)return 0;memset(&a,0,sizeof(a));
 for(i=0;i<count;i++)if(!hbbi_valid(&boxes[i]))return 0;
 a.boxes=(HBBVH_Box*)malloc(sizeof(*a.boxes)*count);a.nodes=(HBBVH_Node*)malloc(sizeof(*a.nodes)*2*count);a.order=(int*)malloc(sizeof(*a.order)*count);
 if(!a.boxes||!a.nodes||!a.order){hbbvh_free(&a);return 0;}
 memcpy(a.boxes,boxes,sizeof(*boxes)*count);a.count=count;for(i=0;i<count;i++)a.order[i]=i;
 hbbi_build(&a,0,count,0);hbbvh_free(t);*t=a;return 1;
}
static int hbbi_query(const HBBVH_Index*t,int id,const HBBVH_Box*b,HBBVH_Visit visit,void*ctx){
 const HBBVH_Node*n=&t->nodes[id];int i,k,r=0;if(!hbbi_overlap(&n->box,b))return 0;
 if(n->count){for(i=n->first;i<n->first+n->count;i++){k=t->order[i];if(hbbi_overlap(&t->boxes[k],b)){visit(ctx,k);r++;}}return r;}
 return hbbi_query(t,n->left,b,visit,ctx)+hbbi_query(t,n->right,b,visit,ctx);
}
int hbbvh_query(const HBBVH_Index*t,const HBBVH_Box*b,HBBVH_Visit visit,void*ctx){if(!t||!t->nodes||!t->used||!hbbi_valid(b)||!visit)return -1;return hbbi_query(t,0,b,visit,ctx);}
