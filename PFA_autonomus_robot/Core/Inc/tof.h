#ifndef TOF_H
#define TOF_H

#include "main.h"
#include "vl53l0x_api.h"

void LidarInit(void);
uint16_t ToF_ReadOnce(void);

extern volatile uint16_t tof_distance_mm;
extern volatile uint8_t  tof_last_status;
extern volatile uint16_t tof_last_mm;

extern VL53L0X_RangingMeasurementData_t RangingData;
extern VL53L0X_Dev_t  vl53l0x_c;
extern VL53L0X_DEV    Dev;

#endif /* TOF_H */
