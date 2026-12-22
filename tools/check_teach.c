/* check_teach: every point of a teach recording (CSV, 20 ms apart) against the arm's limits and the dog's keep-out
 * (not the floor: you showed it these poses), and how fast / hard the joints move.
 *   gcc -O2 -o check_teach check_teach.c ../common/arm6_kin.c -lm && ./check_teach pupperarm_teach_smooth.csv   */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "../common/arm6_kin.h"
int main(int argc, char **argv)
{
    FILE *f = argc > 1 ? fopen(argv[1], "r") : NULL;
    if (!f) { printf("usage: check_teach file.csv\n"); return 2; }
    char line[256]; float prev[6] = { 0 }, vprev[6] = { 0 }, vmax = 0, amax = 0; int n = 0, bad = 0;
    while (fgets(line, sizeof line, f)) {
        if (line[0] == '#' || line[0] == 't') continue;
        float v[7]; if (sscanf(line, "%f,%f,%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6]) != 7) continue;
        arm6_pose_t p = { v[1], v[2], v[3], v[4], v[5], v[6] }; const float *q = &p.yaw;
        const int e = arm6_check(&p, NAN);
        if (e && bad++ < 10) printf("  %.2f s: %s (%.0f %.0f %.0f %.0f %.0f %.0f)\n", n * 0.02, arm6_err_text(e), q[0], q[1], q[2], q[3], q[4], q[5]);
        if (n) for (int j = 0; j < 6; j++) {
            const float s = (q[j] - prev[j]) / 0.02f * (j == 5 ? 0.5f : 1.0f);
            if (fabsf(s) > vmax) vmax = fabsf(s);
            if (n > 1 && fabsf(s - vprev[j]) / 0.02f > amax) amax = fabsf(s - vprev[j]) / 0.02f;
            vprev[j] = s;
        }
        memcpy(prev, q, sizeof prev); n++;
    }
    printf("%d points (%.1f s): %s, fastest joint %.0f deg/s, hardest push %.0f deg/s2\n", n, n * 0.02, bad ? "SOME REFUSED" : "all OK", vmax, amax);
    return bad != 0;
}
