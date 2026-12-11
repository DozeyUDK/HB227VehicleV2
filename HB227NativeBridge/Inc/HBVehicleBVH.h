#ifndef HB_VEHICLE_BVH_H
#define HB_VEHICLE_BVH_H
#ifdef __cplusplus
extern "C" {
#endif
typedef struct HBBVH_Box {float lo[3],hi[3];} HBBVH_Box;
typedef struct HBBVH_Node {HBBVH_Box box;int left,right,first,count;} HBBVH_Node;
typedef struct HBBVH_Index {HBBVH_Box* boxes;HBBVH_Node* nodes;int* order;int count,used;} HBBVH_Index;
typedef void (*HBBVH_Visit)(void*,int);
/* Owns immutable copies of bounds, not engine pointers. Initialize to zero. */
int hbbvh_build(HBBVH_Index*,const HBBVH_Box*,int);
void hbbvh_free(HBBVH_Index*);
int hbbvh_query(const HBBVH_Index*,const HBBVH_Box*,HBBVH_Visit,void*);
#ifdef __cplusplus
}
#endif
#endif
