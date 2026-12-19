/* Offline, vertical quasi-static bounds per leg. Build from build_msvc:
   cl /std:c11 /O2 ../jump_force.c
   jump_force.exe [target_Fn_N] [Tp_Nm] [constant_strut_N_per_leg]
   Omit the last argument to use the measured linkage fit. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv) {
    const double weight = 25.0 * 9.81, wheel = .512084 * 9.81;
    const double fn = argc > 1 ? atof(argv[1]) : weight * .5 * (1 + .2/.20);
    const double tp = argc > 2 ? atof(argv[2]) : 0;
    const double strut = argc > 3 ? atof(argv[3]) : 0;
    if (!isfinite(strut) || strut < 0) return 1;
    if (argc > 3) printf("Constant strut %.2f N per leg\n", strut);
    else puts("Measured spring compensation fit");
    if (!isfinite(fn) || !isfinite(tp) || fn < 0 || fabs(tp)>41) return 1;
    const double a=.210, b=.250;
    double min40=1e9, min20=1e9, maxT=0, at=0;
    printf("Fn=%.3f N, Tp=%.3f Nm\n",fn,tp);
    puts("mm,J_m,spring_N,stand_abs_Nm,T1_Nm,T2_Nm,Fn40_N,Fn20.5_N,FnSim200_N");
    for (int i=1400; i<=3400; ++i) {
        double L=i*.0001;
        /* Symmetric linkage: phi1=phi0+alpha, phi4=phi0-alpha.
           |dL/dphi1| = |dL/dphi4| = 0.5 |dL/dalpha|. */
        double alpha=acos((a*a+L*L-b*b)/(2*a*L));
        double j=a*sin(alpha)*L*L/(L*L+b*b-a*a);
        double s=sqrt(.031751562+.125*L*L);
        double spring=argc > 3 ? strut*.125*L/s : 1.570828598*L/(s*(s-.145));
        double passive=spring+wheel;
        double t1=.5*tp-j*(fn-passive), t2=.5*tp+j*(fn-passive);
        double f40=passive+(40-.5*fabs(tp))/j;
        double f20=passive+(20.5-.5*fabs(tp))/j;
        if (f40<min40) { min40=f40; at=L; }
        min20=fmin(min20,f20);
        maxT=fmax(maxT,fmax(fabs(t1),fabs(t2)));
        if (i%100==0)
            printf("%d,%.6f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                   i/10,j,spring,j*(weight*.5-passive),t1,t2,f40,f20,passive+200);
    }
    printf("min Fn40 %.3f N at %.1f mm, min Fn20.5 %.3f N, peak |T| %.3f Nm\n",
           min40,at*1000,min20,maxT);
    return 0;
}
