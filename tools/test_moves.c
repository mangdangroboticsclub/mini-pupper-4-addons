/* host test: every arm key of every dance / animation passes arm6_check at the body height it happens at; the
 * chicken-head segments stay reachable (IK every 15 ms along the body path); body_feet() is sane. */
#include <stdio.h>
#include <math.h>
#include "../pupper/main/moves.h"
#include "../pupper/main/body.h"
/* the arm moves joint by joint in step (all joints start and end together): check every point of the way */
static int jpath(const arm6_pose_t *a,const arm6_pose_t *b,float fz){ float ja[6],jb[6],j[6]; int e=0; arm6_joints(a,ja); arm6_joints(b,jb);
  for(int i=0;i<=100;i++){ for(int k=0;k<6;k++) j[k]=ja[k]+(jb[k]-ja[k])*i/100.0f; arm6_pose_t p; arm6_from_joints(j,&p); e|=arm6_check(&p,fz);} return e; }
int main(void){
  int bad=0;
  for(int d=0; d<N_DANCES; d++){
    const dance_t *D=&DANCES[d]; int lockfail=0, lockn=0; float lock_w[3]={0}, lock_q[3]={0}, lock_down=0; int locked=0;
    for(int i=0;i<D->n;i++){
      const dance_key_t *k=&D->k[i];
      float fz=arm6_floor_z(70.0f+k->b.z);
      if(k->flags&DK_ARM){ int e=arm6_check(&k->a,fz); if(e){ printf("%s key %d (%u ms): %s\n",D->name,i,k->t_ms,arm6_err_text(e)); bad++; } }
      if(i>0 && (k->flags&DK_ARM)){ int e=jpath(&D->k[i-1].a,&k->a,fminf(fz,arm6_floor_z(70.0f+D->k[i-1].b.z)));   /* v10: the way there too */
        if(e){ printf("%s key %d-%d: the move crosses: %s\n",D->name,i-1,i,arm6_err_text(e)); bad++; } }
      if(i>0 && k->t_ms<=D->k[i-1].t_ms){ printf("%s key %d: time not increasing\n",D->name,i); bad++; }
      if((k->flags&DK_LOCK) && !locked){         /* lock: the grasp point of the previous arm pose, in the stand frame */
        float e3[3],v3[3],g[3],q[3]; arm6_fk(&D->k[i-1].a,ARM6_GRASP,e3,v3,g); arm6_fk(&D->k[i-1].a,ARM6_GRASP+20,NULL,NULL,q);
        body_to_stand(&D->k[i].b,g,lock_w); body_to_stand(&D->k[i].b,q,lock_q); lock_down=0; locked=1;   /* as motion.c lock_begin() */
        printf("%s: lock at %.0f %.0f %.0f\n",D->name,lock_w[0],lock_w[1],lock_w[2]); (void)lock_down; }
      if(!(k->flags&DK_LOCK)) locked=0;
      if(locked && i+1<D->n){                     /* walk the segment i -> i+1 */
        const dance_key_t *k2=&D->k[i+1];
        for(int t=0;t<=k2->t_ms-k->t_ms;t+=15){ body_pose_t b; body_lerp(&k->b,&k2->b,body_minjerk((float)t/(k2->t_ms-k->t_ms)),&b);
          float pb[3],qb[3]; body_from_stand(&b,lock_w,pb); body_from_stand(&b,lock_q,qb); arm6_pose_t p; lockn++;   /* as lock_track() */
          float down=atan2f(-(qb[2]-pb[2]),hypotf(qb[0]-pb[0],qb[1]-pb[1]))*57.29578f;
          int e=arm6_ik_auto(pb[0],pb[1],pb[2],down,k->a.grip,arm6_floor_z(70.0f+b.z),&p);
          if(e){ if(!lockfail) printf("%s: chicken head fails at %u ms (+%d): %s\n",D->name,k->t_ms,t,arm6_err_text(e)); lockfail++; } } }
    }
    printf("%-13s %2d keys, %5.1f s%s", D->name, D->n, D->k[D->n-1].t_ms/1000.0, lockn?"":"\n");
    if(lockn) printf(", chicken head: %d / %d IK points reachable\n", lockn-lockfail, lockn);
    bad+=lockfail;
  }
  for(int a=0;a<N_ARM_ANIMS;a++) for(int i=0;i<ARM_ANIMS[a].n;i++){ int e=arm6_check(&ARM_ANIMS[a].k[i].p,arm6_floor_z(70)); if(e){ printf("anim %s key %d: %s\n",ARM_ANIMS[a].name,i,arm6_err_text(e)); bad++; } }
  for(int a=0;a<N_ARM_ANIMS;a++) for(int i=0;i<ARM_ANIMS[a].n;i++){   /* the anims loop, and start from the walking pose */
    const arm6_pose_t *p0=&ARM_ANIMS[a].k[(i+ARM_ANIMS[a].n-1)%ARM_ANIMS[a].n].p;
    int e=jpath(p0,&ARM_ANIMS[a].k[i].p,arm6_floor_z(70))|jpath(&ARM6_POSE_HOME,&ARM_ANIMS[a].k[i].p,arm6_floor_z(70));
    if(e){ printf("anim %s key %d: the move crosses: %s\n",ARM_ANIMS[a].name,i,arm6_err_text(e)); bad++; } }
  /* body_feet: the stand gives x=y=0, z=height; moving the body forward moves the feet back */
  body_pose_t b0={0}; sg_foot_t f[4]; body_feet(&b0,70,f); for(int l=0;l<4;l++) if(fabsf(f[l].x)>1e-3f||fabsf(f[l].y)>1e-3f||fabsf(f[l].z-70)>1e-3f){ printf("stand feet wrong\n"); bad++; }
  body_pose_t b1={10,0,0,0,0,0}; body_feet(&b1,70,f); if(fabsf(f[0].x+10)>1e-3f){ printf("x shift wrong\n"); bad++; }
  body_pose_t b2={0,0,0,0,10,0}; body_feet(&b2,70,f); printf("nose up 10 deg: front feet z %.1f, rear z %.1f (front legs longer)\n",f[0].z,f[2].z);
  if(!(f[0].z>f[2].z)){ printf("pitch sign wrong\n"); bad++; }
  printf("%s\n", bad?"FAILED":"all dance and animation poses OK");
  return bad?1:0; }
