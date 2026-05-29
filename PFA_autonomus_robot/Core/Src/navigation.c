#include "navigation.h"
#include "odometry.h"
#include "scan.h"
#include "waypoint.h"
#include "telemetry.h"
#include "motion.h"
#include <math.h>
#include <stdio.h>

void NavigatePath(float goal_x, float goal_y, float goal_theta_deg)
{
    (void)goal_theta_deg;

    NavState_t state    = NAV_STATE_SCAN;
    uint8_t    iteration = 0;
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
                
                Scan_Clear();
                Scan_FullSweep(360.0f, 33u);
                HAL_Delay(100);
                {
                    char telem[64];
                    snprintf(telem, sizeof(telem),
                             "POSE:x=%.1f,y=%.1f,h=%.1f,state=SCAN\n",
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
                    
                    {
                        char telem[96];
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
                    state = clear ? NAV_STATE_GOTO_GOAL : NAV_STATE_GOTO_WAYPOINT;
                }
                break;

            case NAV_STATE_GOTO_WAYPOINT:
                
                GoTo(wp_x, wp_y, 0.0f);
                HAL_Delay(200);
                {
                    char telem[80];
                    snprintf(telem, sizeof(telem),
                             "POSE:x=%.1f,y=%.1f,h=%.1f,state=GOTO_WAYPOINT\n",
                             current_x_mm, current_y_mm, current_heading_deg);
                    Telem_Send(telem);
                }
                {
                    float wp_dx   = wp_x - current_x_mm;
                    float wp_dy   = wp_y - current_y_mm;
                    float wp_dist = sqrtf(wp_dx * wp_dx + wp_dy * wp_dy);
                    
                    if (wp_dist <= PF_GOAL_TOL_MM) {
                        current_x_mm = wp_x;
                        current_y_mm = wp_y;
                    }
                }
                state = NAV_STATE_GOTO_GOAL;
                break;

            case NAV_STATE_GOTO_GOAL:
                
                GoTo(goal_x, goal_y, 0.0f);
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
