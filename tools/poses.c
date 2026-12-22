#include <stdio.h>
#include <math.h>
#include "../common/arm6_kin.h"
static void show(const char*n,const arm6_pose_t*p){ float e[3],v[3],t[3],j[6]; arm6_fk(p,ARM6_GRASP,e,v,t); arm6_joints(p,j);
  int c=arm6_check(p,arm6_floor_z(70)); printf("%-6s elbow(%5.0f %5.0f %5.0f) pivot(%5.0f %5.0f %5.0f) grasp(%5.0f %5.0f %5.0f)  J %4.0f %4.0f %4.0f %4.0f %4.0f %4.0f  -> %s\n",
  n,e[0],e[1],e[2],v[0],v[1],v[2],t[0],t[1],t[2],j[0],j[1],j[2],j[3],j[4],j[5],arm6_err_text(c)); }
int main(void){
  show("REF",&ARM6_POSE_REF); show("HOME",&ARM6_POSE_HOME); show("CARRY",&ARM6_POSE_CARRY); show("STEP",&ARM6_POSE_STEP);
  float tg[][4]={{130,-20,70,90},{135,0,70,90},{150,-20,50,90},{40,-100,70,90},{0,-110,70,90},{120,-60,70,90},{110,20,70,90}};
  for(unsigned i=0;i<sizeof tg/sizeof tg[0];i++){ arm6_pose_t p; float fz=arm6_floor_z(tg[i][2]); int r=arm6_ik_auto(tg[i][0],tg[i][1],fz+15,tg[i][3],30,fz,&p);
    printf("pick x %4.0f y %4.0f (height %2.0f, floor %5.1f): %-20s yaw %5.1f sh %5.1f flex %5.1f pitch %5.1f\n",tg[i][0],tg[i][1],tg[i][2],fz,arm6_err_text(r),p.yaw,p.sh,p.flex,p.pitch); }
  return 0; }
