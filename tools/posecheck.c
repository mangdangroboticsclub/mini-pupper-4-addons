/* try arm poses: fk + check (floor at the stand) */
#include <stdio.h>
#include <stdlib.h>
#include "../common/arm6_kin.h"
int main(int argc,char**argv){ if(argc<7) return 1; arm6_pose_t p={atof(argv[1]),atof(argv[2]),atof(argv[3]),atof(argv[4]),atof(argv[5]),atof(argv[6])};
  float e[3],v[3],t[3],tip[3]; arm6_fk(&p,ARM6_GRASP,e,v,t); arm6_fk(&p,ARM6_FINGER,NULL,NULL,tip); int c=arm6_check(&p,arm6_floor_z(argc>7?atof(argv[7]):70));
  printf("%6.0f %5.0f %5.0f %4.0f %5.0f %4.0f | elbow %4.0f %4.0f %4.0f  pivot %4.0f %4.0f %4.0f  tip %4.0f %4.0f %4.0f  %s\n",p.yaw,p.sh,p.flex,p.roll,p.pitch,p.grip,e[0],e[1],e[2],v[0],v[1],v[2],tip[0],tip[1],tip[2],arm6_err_text(c)); return c?1:0; }
