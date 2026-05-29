#ifndef NAVIGATION_H
#define NAVIGATION_H

#include "main.h"

typedef enum {
    NAV_STATE_SCAN,
    NAV_STATE_COMPUTE_WP,
    NAV_STATE_GOTO_WAYPOINT,
    NAV_STATE_GOTO_GOAL,
    NAV_STATE_GOAL_REACHED,
    NAV_STATE_FAILED
} NavState_t;

void NavigatePath(float goal_x, float goal_y, float goal_theta_deg);

#endif /* NAVIGATION_H */
