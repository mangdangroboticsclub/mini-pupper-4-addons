/* host test: arm6_kin.c against arm_kin_v10_ref.py (reads poses + expected numbers from stdin) */
#include <stdio.h>
#include <math.h>
#include "../common/arm6_kin.h"
int main(void){
    double maxd=0; int n=0;
    char kind[8];
    while(scanf("%7s",kind)==1){
        if(kind[0]=='F'){ arm6_pose_t p; double r,e[9]; scanf("%f %f %f %f %f %lf",&p.yaw,&p.sh,&p.flex,&p.roll,&p.pitch,&r);
            for(int i=0;i<9;i++) scanf("%lf",&e[i]);
            float a[3],b[3],c[3]; arm6_fk(&p,(float)r,a,b,c); float g[9]={a[0],a[1],a[2],b[0],b[1],b[2],c[0],c[1],c[2]};
            for(int i=0;i<9;i++){ double d=fabs(g[i]-e[i]); if(d>maxd) maxd=d; } n++; }
        else if(kind[0]=='Y'){ double s,e; if(scanf("%lf %lf",&s,&e)!=2) return 1; double d=fabs(arm6_yaw_min((float)s)-e); if(d>maxd) maxd=d; n++; }
        else { double x,y,z,dn,gr; int ok; double e[6]; scanf("%lf %lf %lf %lf %lf %d",&x,&y,&z,&dn,&gr,&ok); for(int i=0;i<6;i++) scanf("%lf",&e[i]);
            arm6_pose_t p; int r=arm6_ik((float)x,(float)y,(float)z,(float)dn,(float)gr,&p);
            if((r==0)!=(ok==1)){ printf("IK reach mismatch at %g %g %g\n",x,y,z); return 1; }
            if(ok){ float g[6]={p.yaw,p.sh,p.flex,p.roll,p.pitch,p.grip}; for(int i=0;i<6;i++){ double d=fabs(g[i]-e[i]); if(i==0) d=fabs(remainder(d,360.0)); if(d>maxd) maxd=d; } }
            n++; }
    }
    printf("%d cases, largest difference to arm_kin_v10_ref.py: %.4f (mm or deg)\n",n,maxd);
    return maxd<0.02?0:1;
}
