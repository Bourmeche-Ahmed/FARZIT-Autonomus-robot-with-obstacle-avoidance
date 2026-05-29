#include "waypoint.h"
#include "odometry.h"
#include "scan.h"
#include "telemetry.h"

#include <math.h>
#include <stdio.h>

uint8_t Path_ComputeWaypoint(float goal_x, float goal_y, float *wp_x, float *wp_y)
{
    float dx = goal_x - current_x_mm;
    float dy = goal_y - current_y_mm;
    float path_len = sqrtf(dx * dx + dy * dy);

    if (path_len <= 1.0f) {
        *wp_x = goal_x;
        *wp_y = goal_y;
        return 1u;
    }

    float ux = dx / path_len;
    float uy = dy / path_len;
    float px = -uy;
    float py = ux;

    float closest_proj = path_len;
    float closest_perp = 0.0f;
    uint8_t found = 0u;
    uint16_t left_hits = 0u;
    uint16_t right_hits = 0u;

    for (uint16_t i = 0u; i < (uint16_t)scan_count; i++) {
        float rel_x = scan_world_x[i] - current_x_mm;
        float rel_y = scan_world_y[i] - current_y_mm;
        float proj = rel_x * ux + rel_y * uy;
        float perp = rel_x * px + rel_y * py;

        if (proj < PATH_MIN_PROJ_MM) {
            continue;
        }

        if (fabsf(perp) > CORRIDOR_HALF_MM) {
            continue;
        }

        if (!found || proj < closest_proj) {
            closest_proj = proj;
            closest_perp = perp;
            found = 1u;
        }

        if (perp >= 0.0f) {
            left_hits++;
        } else {
            right_hits++;
        }
    }

    if (!found) {
        *wp_x = goal_x;
        *wp_y = goal_y;

        {
            char dbg[96];
            snprintf(dbg, sizeof(dbg),
                     "WPDBG:scan_n=%u,found=0,wp=goal\n",
                     (unsigned)scan_count);
            Telem_Send(dbg);
        }

        return 1u;
    }

    float wp_proj = closest_proj + CLEARANCE_AFTER_MM;
    if (wp_proj > path_len) {
        wp_proj = path_len;
    }

    /* Keep the waypoint laterally next to the obstacle, but increase the
     * forward clearance so the robot reaches a point slightly farther along
     * the path before starting the bypass. */
    float lateral = ROBOT_HALF_WIDTH_MM + OBSTACLE_HALF_WIDTH_MM
                  + SIDE_CLEARANCE_MM;
    float side_sign;

    if (left_hits < right_hits) {
        side_sign = 1.0f;
    } else if (right_hits < left_hits) {
        side_sign = -1.0f;
    } else {
        /* Tie: move away from the closest obstacle side instead of
         * defaulting to the left side. */
        side_sign = (closest_perp >= 0.0f) ? -1.0f : 1.0f;
    }

    *wp_x = current_x_mm + wp_proj * ux + side_sign * lateral * px;
    *wp_y = current_y_mm + wp_proj * uy + side_sign * lateral * py;

    {
        char dbg[128];
        snprintf(dbg, sizeof(dbg),
                 "WPDBG:scan_n=%u,left=%u,right=%u,found=1,proj=%.1f,perp=%.1f,wp=%.1f,%.1f\n",
                 (unsigned)scan_count, (unsigned)left_hits, (unsigned)right_hits,
                 closest_proj, closest_perp, *wp_x, *wp_y);
        Telem_Send(dbg);
    }

    return 0u;
}
