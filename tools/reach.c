#include <stdio.h>
#include "../common/arm6_kin.h"
int main(void){ for(int h=70;h>=50;h-=20){ float fz=arm6_floor_z((float)h); printf("height %d (floor %.1f), object 30 mm: grasp z = floor+20\n",h,fz);
  for(int y=-150;y<=60;y+=15){ printf(" y %4d |",y); for(int x=-60;x<=200;x+=15){ arm6_pose_t p; int r=arm6_ik_auto((float)x,(float)y,fz+20,90,30,fz,&p);
     printf("%c", r==0?'#':(r&ARM6_E_BODY)?'b':(r&ARM6_E_FLOOR)?'f':(r&ARM6_E_REACH)?'.':'l'); } printf("\n"); }
  printf("        x -60 ... 200 step 15\n"); } return 0; }
