#include <stdio.h>
#include <math.h>
#include "../common/arm6_kin.h"
int main(void){ for(int H=50;H<=60;H+=5){ float fz=arm6_floor_z((float)H); printf("height %d: all of above / at / drop reachable for a 30 mm object ('#')\n",H);
 for(int y=-40;y<=40;y+=5){ printf(" y %3d |",y); for(int x=105;x<=175;x+=5){ float z=fz+20; arm6_pose_t p; int ok=!arm6_ik_auto(x,y,z+45,90,70,fz,&p)&&!arm6_ik_auto(x,y,z,90,70,fz,&p)&&!arm6_ik_auto(x,y,z+4,90,8,fz,&p); printf("%c",ok?'#':'.'); } printf("\n"); }
 printf("        x 105 .. 175 step 5\n"); } return 0; }
