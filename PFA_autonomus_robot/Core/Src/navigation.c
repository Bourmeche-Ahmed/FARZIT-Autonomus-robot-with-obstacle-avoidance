#include "navigation.h"
#include "odometry.h"
#include "scan.h"
#include "waypoint.h"
#include "telemetry.h"
#include "motion.h"
#include "tof.h"
#include <math.h>
#include <stdio.h>

void NavigatePath(float goal_x, float goal_y, float goal_theta_deg)
{
    NavState_t state    = NAV_STATE_SCAN;
    uint8_t    iteration = 0;
    uint8_t    perform_full_scan = 0u; /* set after obstacle backoff to trigger 360° scan */
    float      wp_x     = goal_x;
    float      wp_y     = goal_y;

    while (state != NAV_STATE_GOAL_REACHED && state != NAV_STATE_FAILED)
    {
        float dx   = goal_x - current_x_mm;
        float dy   = goal_y - current_y_mm;
        float dist = sqrtf(dx * dx + dy * dy);

        switch (state)
        {
            case NAV_STATE_SCAN:
                if (dist <= PF_GOAL_TOL_MM) {
                    state = NAV_STATE_GOAL_REACHED;
                    break;
                }
                if (iteration >= 20) {
                    state = NAV_STATE_FAILED;
                    break;
                }
                if (perform_full_scan) {
                    /* We just backed off from an obstacle: wait a short time
                     * to allow sensors to stabilise, then do a full 360° scan
                     * using the updated odometry (Emergency_Backoff already
                     * updated current_x_mm/current_y_mm). */
                    HAL_Delay(200);
                    Scan_Clear();
                    /* Use a denser sample period during recovery scans so we
                     * store more obstacle points for waypoint computation. */
                    Scan_FullSweep(360.0f, 20u);
                    HAL_Delay(150);
                    {
                        char telem[64];
                        snprintf(telem, sizeof(telem),
                                 "POSE:x=%.1f,y=%.1f,h=%.1f,state=SCAN\n",
                                 current_x_mm, current_y_mm, current_heading_deg);
                        Telem_Send(telem);
                    }
                    /* keep perform_full_scan set so COMPUTE_WP can detect
                     * that a full sweep was performed and apply the fallback
                     * logic if needed; it will be cleared in the compute
                     * state after use. */
                    iteration++;
                    state = NAV_STATE_COMPUTE_WP;
                    break;
                }

                /* Default: align the robot toward the direct bearing to the goal
                 * and compute waypoint without a full sweep. */
                {
                    float bearing_deg = atan2f(dy, dx) * (180.0f / (float)M_PI);
                    float turn_deg = NormalizeAngleDeg(bearing_deg - current_heading_deg);
                    Turn_Degrees(turn_deg);
                    HAL_Delay(200);

                    char telem[64];
                    snprintf(telem, sizeof(telem),
                             "POSE:x=%.1f,y=%.1f,h=%.1f,state=ALIGN_TO_GOAL\n",
                             current_x_mm, current_y_mm, current_heading_deg);
                    Telem_Send(telem);
                }
                iteration++;
                state = NAV_STATE_COMPUTE_WP;
                break;

            case NAV_STATE_COMPUTE_WP:
                if (dist <= PF_GOAL_TOL_MM) {
                    state = NAV_STATE_GOAL_REACHED;
                    break;
                }
                wp_x = goal_x;
                wp_y = goal_y;
                {
                    uint8_t clear = Path_ComputeWaypoint(goal_x, goal_y, &wp_x, &wp_y);

                    HAL_Delay(120);

                    {
                        /* clear the flag now that we are using the scan
                         * results (fallback logic above consumes it). */
                        perform_full_scan = 0u;

                        char telem[120];
                        if (clear) {
                            snprintf(telem, sizeof(telem),
                                     "EVENT:type=PATH_CLEAR,gx=%.1f,gy=%.1f\n",
                                     goal_x, goal_y);
                        } else {
                            snprintf(telem, sizeof(telem),
                                     "EVENT:type=WP_COMPUTED,wx=%.1f,wy=%.1f\n",
                                     wp_x, wp_y);
                        }
                        Telem_Send(telem);
                    }
                    /* Free path goes straight to goal; only blocked paths
                     * use a waypoint. */
                    if (clear) {
                        state = NAV_STATE_GOTO_GOAL;
                    } else {
                        state = NAV_STATE_GOTO_WAYPOINT;
                    }
                }
                break;

            case NAV_STATE_GOTO_WAYPOINT:
                
                {
                    char dbg[96];
                    snprintf(dbg, sizeof(dbg), "NAV:CALL_GOTO_WP,wx=%.1f,wy=%.1f\n", wp_x, wp_y);
                    Telem_Send(dbg);
                }

                HAL_Delay(100);

                /* Ensure we align to the waypoint heading before driving
                 * there - skip_align must be 0 so GoTo performs the initial
                 * turn toward the waypoint. Previously the call used
                 * skip_align=1 which caused the robot to drive in the
                 * current heading and miss lateral waypoints. */
                if (GoTo(wp_x, wp_y, 0.0f, 0u) == MOTION_STATUS_ABORTED_OBSTACLE) {
                    perform_full_scan = 1u;
                    state = NAV_STATE_SCAN;
                    break;
                }
                HAL_Delay(200);
                {
                    char telem[80];
                    snprintf(telem, sizeof(telem),
                             "POSE:x=%.1f,y=%.1f,h=%.1f,state=GOTO_WAYPOINT\n",
                             current_x_mm, current_y_mm, current_heading_deg);
                    Telem_Send(telem);
                }

                /* Update pose to the waypoint after successful transit so
                 * downstream navigation uses the corrected position. GoTo()
                 * already updates odometry; here we snap to the target
                 * waypoint coordinates to avoid accumulated drift. */
                current_x_mm = wp_x;
                current_y_mm = wp_y;

                HAL_Delay(100);
                state = NAV_STATE_GOTO_GOAL;
                break;

            case NAV_STATE_GOTO_GOAL:
                
                /* Always align to the goal before driving so the robot's
                 * heading matches the motion direction. */
                if (GoTo(goal_x, goal_y, goal_theta_deg, 0u) == MOTION_STATUS_ABORTED_OBSTACLE) {
                    perform_full_scan = 1u;
                    state = NAV_STATE_SCAN;
                    break;
                }
                HAL_Delay(200);
                {
                    char telem[80];
                    snprintf(telem, sizeof(telem),
                             "POSE:x=%.1f,y=%.1f,h=%.1f,state=GOTO_GOAL\n",
                             current_x_mm, current_y_mm, current_heading_deg);
                    Telem_Send(telem);
                }
                {
                    float gdx   = goal_x - current_x_mm;
                    float gdy   = goal_y - current_y_mm;
                    float gdist = sqrtf(gdx * gdx + gdy * gdy);
                    if (gdist <= PF_GOAL_TOL_MM) {
                        state = NAV_STATE_GOAL_REACHED;
                    } else {
                        state = NAV_STATE_SCAN;
                    }
                }
                break;

            default:
                state = NAV_STATE_FAILED;
                break;
        }
    }

    if (state == NAV_STATE_GOAL_REACHED) {
        
        {
            char telem[80];
            snprintf(telem, sizeof(telem),
                     "EVENT:type=GOAL_REACHED,x=%.1f,y=%.1f\n",
                     current_x_mm, current_y_mm);
            Telem_Send(telem);
        }
    } else {
        
        {
            char telem[80];
            snprintf(telem, sizeof(telem),
                     "EVENT:type=NAV_FAILED,iter=%u\n",
                     (unsigned)iteration);
            Telem_Send(telem);
        }
    }
}
