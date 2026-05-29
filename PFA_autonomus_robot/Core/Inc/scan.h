#ifndef SCAN_H
#define SCAN_H

#include "main.h"

void Scan_Clear(void);
void Scan_Store(uint16_t distance_mm, float heading_deg, float robot_x, float robot_y);
void Scan_FullSweep(float degrees, uint32_t sample_period_ms);

extern uint16_t scan_distances[];
extern float    scan_angles[];
extern float    scan_world_x[];
extern float    scan_world_y[];
extern volatile uint16_t scan_count;

#endif /* SCAN_H */
