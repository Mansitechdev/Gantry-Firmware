#ifndef LAB_MOTION_LIMITS_H
#define LAB_MOTION_LIMITS_H
/* Values in drive units; physical scaling has not been verified. */
#ifndef MOTION_LAB_MAX_DELTA
#define MOTION_LAB_MAX_DELTA 50
#endif
#ifndef MOTION_LAB_MAX_VELOCITY
#define MOTION_LAB_MAX_VELOCITY 30U
#endif
#if (MOTION_LAB_MAX_DELTA <= 0) || (MOTION_LAB_MAX_DELTA > 250)
#error "MOTION_LAB_MAX_DELTA must be 1..250"
#endif
#if (MOTION_LAB_MAX_VELOCITY == 0) || (MOTION_LAB_MAX_VELOCITY > 30)
#error "MOTION_LAB_MAX_VELOCITY must be 1..30"
#endif
#endif
