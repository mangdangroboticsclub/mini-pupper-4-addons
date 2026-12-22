/* the arm-only demos (arm/main/solo.html DEMO) against the limits, the dog and both floors, and every move between
 * their poses (from the folded pose, as the page starts them); v10: the post on the right (arm6_yaw_min).
 * And the two smooth demos the arm board plays itself (common/arm_demos.c): every 10 ms, how fast, how hard. */
#include <stdio.h>
#include <math.h>
#include "../common/arm6_kin.h"
#include "../common/arm_demos.h"
#define HOMEP {0,100,105,90,75,10}
static const float WAVE[][6] = { HOMEP,{0,100,45,90,0,50},{25,100,45,90,0,20},{-6,100,45,90,0,50},{25,100,45,90,0,20},{-6,100,45,90,0,50},{0,100,45,90,0,50},HOMEP };
static const float LOOK[][6] = { HOMEP,{0,75,85,90,15,30},{60,75,85,90,15,30},{-20,75,85,90,15,30},{0,75,85,90,15,30},{0,60,70,90,-20,30},HOMEP };
static const float NOD[][6]  = { HOMEP,{0,80,80,90,0,10},{0,80,80,90,-30,10},{0,80,80,90,30,10},{0,80,80,90,-30,10},{0,80,80,90,30,10},{0,80,80,90,0,70},{0,80,80,90,0,8},{0,80,80,90,0,70},{0,80,80,90,0,8},HOMEP };
static const float GRAB[][6] = { HOMEP,{0,60,70,90,10,20},{0,55,80,90,10,45},{0,55,80,90,10,10},{0,60,70,90,10,10},HOMEP };
static int path(const arm6_pose_t *a,const arm6_pose_t *b,float fz){ float ja[6],jb[6],j[6]; int e=0; arm6_joints(a,ja); arm6_joints(b,jb);
  for(int i=0;i<=100;i++){ for(int k=0;k<6;k++) j[k]=ja[k]+(jb[k]-ja[k])*i/100.0f; arm6_pose_t p; arm6_from_joints(j,&p); e|=arm6_check(&p,fz);} return e; }
static int run(const char *name,const float (*P)[6],int n){
  int bad=0; const float tf=13.9f, df=arm6_floor_z(70);
  for(int i=0;i<n;i++){
    arm6_pose_t p={P[i][0],P[i][1],P[i][2],P[i][3],P[i][4],P[i][5]};
    int a=arm6_check(&p,tf), b=arm6_check(&p,df);
    float e[3],v[3],t[3]; arm6_fk(&p,ARM6_FINGER,e,v,t);
    if(a||b){ printf("%-5s %2d  table %-14s dog %-14s tip %.0f %.0f %.0f\n",name,i,a?arm6_err_text(a):"ok",b?arm6_err_text(b):"ok",t[0],t[1],t[2]); bad++; }
    if(i){ arm6_pose_t q={P[i-1][0],P[i-1][1],P[i-1][2],P[i-1][3],P[i-1][4],P[i-1][5]};
      int c=path(&q,&p,tf)|path(&q,&p,df); if(c){ printf("%-5s %d-%d  the move crosses: %s\n",name,i-1,i,arm6_err_text(c)); bad++; } }
  }
  printf("demo %-5s %2d poses: %s\n",name,n,bad?"FAIL":"all poses and moves OK"); return bad; }
#define RUN(N,A) run(N,A,(int)(sizeof A/sizeof A[0]))
static int smooth(int d){
  const float T=ad_length(d), tf=ad_taught(d)?NAN:13.9f, df=ad_taught(d)?NAN:arm6_floor_z(70);   /* taught: no floor model */ arm6_pose_t prev, home=ARM6_POSE_HOME, end; float vp[6]={0},vmax=0,amax=0; int bad=0;
  /* the lead-in from folded to its start, and (noodle) the fold-away after its end */
  if(path(&home,ad_start(d),tf)|path(&home,ad_start(d),df)){ printf("  %s: folded -> start crosses a limit\n",AD_NAMES[d]); bad++; }
  ad_eval(d,T+1.0f,&end);
  if(path(&end,&home,tf)|path(&end,&home,df)){ printf("  %s: end -> folded crosses a limit\n",AD_NAMES[d]); bad++; }
  for(int ms=0; ms<=(int)(T*1000)+20; ms+=10){ arm6_pose_t p; ad_eval(d,ms/1000.0f,&p);
    const int e=arm6_check(&p,tf)|arm6_check(&p,df);
    if(e){ if(bad<4) printf("  %s at %.2f s: %s\n",AD_NAMES[d],ms/1000.0,arm6_err_text(e)); bad++; }
    if(ms){ const float *a=&p.yaw,*b=&prev.yaw; for(int j=0;j<6;j++){ const float v=(a[j]-b[j])/0.01f*(j==5?0.5f:1.0f);   /* grip: two jaws */
      if(fabsf(v)>vmax) vmax=fabsf(v);
      if(ms>10){ const float ac=fabsf(v-vp[j])/0.01f; if(ac>amax) amax=ac; }
      vp[j]=v; } }
    prev=p; }
  if(vmax>300.0f||amax>6000.0f) bad++;
  printf("smooth %-13s %4.1f s: %s, fastest joint %3.0f deg/s (max 300), hardest push %4.0f deg/s2 (max 6000)\n",AD_TITLES[d],T,bad?"FAIL":"every point OK",vmax,amax);
  return bad; }
/* right -> left: every step for every object height 5..60 and every holding opening 4..56 (what the jaws measure on
 * things up to ~7 cm, minus 14), and the move from each step to the next, from the folded pose - on a table, and on
 * the dog standing at 62..90 mm (70 = the normal stand; above ~76 the floor is lower than the arm reaches: it goes
 * as low as it can) */
static int rl_one(int where, int high, float fz, const char *name){
  int bad=0, n=0;
  for(float h=5;h<=60;h+=5) for(float hold=4;hold<=56;hold+=4){ arm6_pose_t prev=ARM6_POSE_HOME, p;
    for(int s=0;s<RL_N;s++){ n++; int e=ad_rl_pose(s,where,high,h,hold,fz,&p); if(!e) e=path(&prev,&p,fz);
      if(e){ if(bad<4) printf("  right->left %s h %.0f hold %.0f, %s: %s\n",name,h,hold,AD_RL_TEXT[high][s],arm6_err_text(e)); bad++; break; }
      prev=p; } }
  const float *sp=AD_RL_SPOT[where];
  { const float z=ad_rl_pick_z(sp,5,fz)-fz; printf("              %-22s grasps a 5 mm thing %.0f mm above the floor\n",name,z); }
  if(high) printf("right->left   %-22s pick (%.0f, %.0f) -> let go as high as it goes: %d steps, %s\n",name,sp[0],sp[1],n,bad?"FAIL":"every step and move OK");
  else printf("right->left   %-22s pick (%.0f, %.0f) -> place (%.0f, %.0f): %d steps, %s\n",name,sp[0],sp[1],sp[2],sp[3],n,bad?"FAIL":"every step and move OK");
  return bad; }
static int rightleft(void){
  int bad=0;
  for(int high=0;high<2;high++){
    bad+=rl_one(AD_RL_TABLE,high,13.9f,"on a table");
    for(float hd=62;hd<=90;hd+=4){ char nm[40]; snprintf(nm,sizeof nm,"on the dog, height %.0f",hd); bad+=rl_one(AD_RL_DOG,high,arm6_floor_z(hd),nm); } }
  return bad; }
int main(void){
  int bad=RUN("wave",WAVE)+RUN("look",LOOK)+RUN("nod",NOD)+RUN("grab",GRAB);
  for(int d=0; d<AD_N; d++) bad+=smooth(d);
  bad+=rightleft();
  /* IK on the table: a few points just above it (information: the v10 arm is shorter) */
  const float tf=13.9f; arm6_pose_t o; int ok=0,n=0;
  for(float x=90;x<=200;x+=10)for(float y=-120;y<=80;y+=20){n++; if(!arm6_ik_auto(x,y,tf+25,45,30,tf,&o))ok++;}
  printf("table IK at z=floor+25: %d of %d reachable\n",ok,n);
  printf(bad?"FAIL %d\n":"PASS\n",bad); return bad;}
