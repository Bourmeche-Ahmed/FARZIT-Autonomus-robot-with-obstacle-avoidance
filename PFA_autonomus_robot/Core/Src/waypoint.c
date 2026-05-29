#include "waypoint.h"
#include "odometry.h"
#include "scan.h"
#include "odometry.h"
#include <math.h>

uint8_t Path_ComputeWaypoint(float goal_x, float goal_y, float *wp_x, float *wp_y)
{
    float dx       = goal_x - current_x_mm;
    float dy       = goal_y - current_y_mm;
    float path_len = sqrtf(dx * dx + dy * dy);

    if (path_len <= 1.0f) {
        *wp_x = goal_x;
        *wp_y = goal_y;
        return 1;
    }

    float ux = dx / path_len;
    float uy = dy / path_len;
    float px = -uy;
    float py =  ux;

    float goal_bearing_deg = atan2f(dy, dx) * (180.0f / (float)M_PI);

    float   closest_proj = path_len;
    float   farthest_proj = 0.0f;
    uint8_t found        = 0;
    uint16_t left_hits   = 0;
    uint16_t right_hits  = 0;

    for (uint16_t i = 0; i < (uint16_t)scan_count; i++) {

        if (scan_distances[i] == 0
            || (float)scan_distances[i] >= PATH_SAFETY_DIST_MM) {
            continue;
        }

        float bearing_diff = NormalizeAngleDeg(scan_angles[i] - goal_bearing_deg);
        if (fabsf(bearing_diff) > BEARING_FILTER_DEG) continue;

        float angle_rad = scan_angles[i] * ((float)M_PI / 180.0f);
        float ox = current_x_mm + (float)scan_distances[i] * cosf(angle_rad);
        float oy = current_y_mm + (float)scan_distances[i] * sinf(angle_rad);

        float rel_x = ox - current_x_mm;
        float rel_y = oy - current_y_mm;

        float proj = rel_x * ux + rel_y * uy;
        float perp = rel_x * px + rel_y * py;

        if (proj < PATH_MIN_PROJ_MM) continue;
        if (fabsf(perp) >= CORRIDOR_HALF_MM) continue;

        if (!found || proj < closest_proj) {
            closest_proj = proj;
        }

        if (!found || proj > farthest_proj) {
            farthest_proj = proj;
        }

        found = 1;

        if (perp >= 0.0f) left_hits++;
        else              right_hits++;
    }

    if (!found) {
        *wp_x = goal_x;
        *wp_y = goal_y;
        return 1;
    }

    float wp_proj = closest_proj * 0.8f;

    float lateral = ROBOT_HALF_WIDTH_MM + OBSTACLE_HALF_WIDTH_MM
                  + SIDE_CLEARANCE_MM + CLEARANCE_AFTER_MM * 0.5f;
    float side_sign = (left_hits <= right_hits) ? 1.0f : -1.0f;

    *wp_x = current_x_mm + wp_proj * ux + side_sign * lateral * px;
    *wp_y = current_y_mm + wp_proj * uy + side_sign * lateral * py;

    if (*wp_x < 0.0f)    *wp_x = 0.0f;
    if (*wp_x > 3000.0f) *wp_x = 3000.0f;
    if (*wp_y < 0.0f)    *wp_y = 0.0f;
    if (*wp_y > 2000.0f) *wp_y = 2000.0f;

    return 0;
}
