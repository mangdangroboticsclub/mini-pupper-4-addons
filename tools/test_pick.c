/* host test: the poses the pick routine asks for (motion.c PK_*) are all reachable at its crouch height, for objects
 * from 5 to 60 mm tall and the spot +- the assist nudges; v10: and every move between them (the arm checks every
 * point of a move itself and stops at a limit - that must never happen at the centre spot) */
#include <stdio.h>
#include <math.h>
#include "../common/arm6_kin.h"
#include "../pupper/main/moves.h"
static int path(const arm6_pose_t *a, const arm6_pose_t *b, float fz){ float ja[6],jb[6],j[6]; int e=0; arm6_joints(a,ja); arm6_joints(b,jb);
  for(int i=0;i<=100;i++){ for(int k=0;k<6;k++) j[k]=ja[k]+(jb[k]-ja[k])*i/100.0f; arm6_pose_t p; arm6_from_joints(j,&p); e|=arm6_check(&p,fz);} return e; }
int main(void){ const float H=PICK_HEIGHT, X=PICK_SPOT_X, Y=PICK_SPOT_Y; float fz=arm6_floor_z(H); int bad=0, n=0, cbad=0;
  for(float h=5;h<=60;h+=5) for(float dx=-10;dx<=10;dx+=5) for(float dy=-20;dy<=20;dy+=10){
    float z=fz+fmaxf(0.5f*h,20.0f); arm6_pose_t p; const float zs[3]={z+45,z,z+4};
    for(int k=0;k<3;k++){ n++; int e=arm6_ik_auto(X+dx,Y+dy,zs[k],90,70,fz,&p); if(e){ bad++; if(dx==0&&dy==0){ printf("CENTRE h %2.0f %s: %s\n",h,k?"low":"above",arm6_err_text(e)); cbad++; } } } }
  /* the moves, at the centre spot, for every object height */
  for(float h=5;h<=60;h+=5){
    const float z=fz+fmaxf(0.5f*h,20.0f); arm6_pose_t above,low,shut,up,drop,dropo,c=ARM6_POSE_CARRY; c.grip=ARM6_GRIP_MIN;
    if(arm6_ik_auto(X,Y,z+45,90,70,fz,&above)||arm6_ik_auto(X,Y,z+45,90,ARM6_GRIP_MIN,fz,&up)||arm6_ik_auto(X,Y,z,90,70,fz,&low)||arm6_ik_auto(X,Y,z,90,ARM6_GRIP_MIN,fz,&shut)
       ||arm6_ik_auto(X,Y,z+4,90,ARM6_GRIP_MIN,fz,&drop)||arm6_ik_auto(X,Y,z+4,90,70,fz,&dropo)) continue;   /* counted above */
    struct { const arm6_pose_t *a,*b; const char *name; } M[] = {
      { &ARM6_POSE_HOME, &ARM6_POSE_CARRY, "folded -> carry (crouching)" }, { &ARM6_POSE_CARRY, &above, "carry -> above" },
      { &above, &low, "above -> down" }, { &low, &shut, "close" }, { &shut, &up, "lift straight up" }, { &up, &c, "up -> carry" },
      { &c, &drop, "carry -> put down" }, { &SHOW_BASE[FH_SWAY], &drop, "show carry -> put down" }, { &drop, &dropo, "let go" },
      { &dropo, &above, "up" }, { &above, &ARM6_POSE_CARRY, "back to carry" }, { &ARM6_POSE_CARRY, &ARM6_POSE_HOME, "fold" } };
    for(unsigned i=0;i<sizeof M/sizeof M[0];i++){ int e=path(M[i].a,M[i].b,fz); if(e){ printf("h %2.0f %-24s %s\n",h,M[i].name,arm6_err_text(e)); cbad++; } } }
  arm6_pose_t c=ARM6_POSE_CARRY; c.grip=8; int e=arm6_check(&c,arm6_floor_z(70)); if(e){ printf("carry: %s\n",arm6_err_text(e)); cbad++; }
  printf("pick spot %.0f %.0f (crouch %.0f): %d of %d poses reachable (the misses are at the outermost nudges); centre spot: %s\n", X, Y, H, n-bad, n, cbad?"FAILS":"every object height and every move OK"); return cbad?1:0; }
