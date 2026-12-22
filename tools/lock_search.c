#include <stdio.h>
#include <math.h>
#include "../pupper/main/moves.h"
#include "../pupper/main/body.h"
int main(void){ const dance_t *D=&DANCES[2]; int best=-1; arm6_pose_t bp={0};
  for(float sh=20;sh<=90;sh+=5) for(float fl=40;fl<=105;fl+=5){ arm6_pose_t a={0,sh,fl,90,sh-fl,20}; if(arm6_check(&a,arm6_floor_z(70))) continue;
    float e3[3],v3[3],g[3]; arm6_fk(&a,ARM6_GRASP,e3,v3,g); int ok=0,n=0;
    for(int i=2;i<D->n-2;i++){ const dance_key_t*k=&D->k[i],*k2=&D->k[i+1]; for(int t=0;t<=k2->t_ms-k->t_ms;t+=30){ body_pose_t b; body_lerp(&k->b,&k2->b,body_minjerk((float)t/(k2->t_ms-k->t_ms)),&b);
       float pb[3]; body_from_stand(&b,g,pb); arm6_pose_t p; n++; if(!arm6_ik_auto(pb[0],pb[1],pb[2],-b.pitch,20,arm6_floor_z(70+b.z),&p)) ok++; } }
    if(ok>best){ best=ok; bp=a; printf("sh %.0f flex %.0f pitch %.0f: grasp %.0f %.0f %.0f  %d/%d\n",sh,fl,a.pitch,g[0],g[1],g[2],ok,n); } }
  return 0; }
