#ifndef PROFILE4_H
#define PROFILE4_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Rest-to-rest symmetric point-to-point profile. Choose ONE distance unit
 * (counts, mm, rad ...). All times are seconds, all limits positive. */
typedef struct {
    double velocity, acceleration, jerk, snap; /* unit/s through unit/s^4 */
} Profile4Limits;

typedef struct {
    double position, velocity, acceleration, jerk;
} Profile4State;

typedef struct {
    uint32_t ticks[4]; /* td, tj, ta, tv, each in sample periods */
    uint32_t total_ticks;
    double period, distance, snap; /* signed displacement and signed snap */
    Profile4State edge[15];       /* local initial state for each segment */
} Profile4;

/* Returns 1 on success, 0 on invalid input or unrepresentable duration.
 * The caller supplies one instance per independent motion. */
int Profile4_Plan(Profile4 *plan, double distance, double period,
                  const Profile4Limits *limits);

/* For a successfully planned move. Tick 0 is the relative origin.
 * Returns segment 1..15, or 0 at/after the endpoint (zero derivatives). */
unsigned Profile4_Sample(const Profile4 *plan, uint32_t tick, Profile4State *out);

#ifdef __cplusplus
}
#endif
#endif

