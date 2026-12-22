/* body.h - body pose maths (portable C: also built into the host tests).
 *
 * Frames: the STAND frame = the body frame of the dog standing still at its stand height (x forward, y left, z up,
 * mm). A body pose (body_pose_t, motion.h) moves the body relative to the stand frame while the paws stay planted.  */
#ifndef BODY_H
#define BODY_H
#include "motion.h"
#include "stanford_gait.h"
#ifdef __cplusplus
extern "C" {
#endif

/* the four paw targets (hip-relative, sg_foot_t) for the body at pose b, the paws planted where the stand has them */
void body_feet(const body_pose_t *b, float height, sg_foot_t f[4]);
/* a point given in the stand frame -> the body frame of pose b (and back) */
void body_from_stand(const body_pose_t *b, const float ps[3], float pb[3]);
void body_to_stand(const body_pose_t *b, const float pb[3], float ps[3]);
/* minimum-jerk blend of two body poses, u 0..1 */
void body_lerp(const body_pose_t *a, const body_pose_t *c, float u, body_pose_t *o);
float body_minjerk(float u);

#ifdef __cplusplus
}
#endif
#endif
