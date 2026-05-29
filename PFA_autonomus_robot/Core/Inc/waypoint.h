#ifndef WAYPOINT_H
#define WAYPOINT_H

#include "main.h"

uint8_t Path_ComputeWaypoint(float goal_x, float goal_y,
                             float *wp_x, float *wp_y);

#endif /* WAYPOINT_H */
