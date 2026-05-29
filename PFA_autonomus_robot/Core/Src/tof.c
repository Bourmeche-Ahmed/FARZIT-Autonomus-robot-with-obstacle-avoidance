#include "tof.h"

VL53L0X_RangingMeasurementData_t RangingData;
VL53L0X_Dev_t  vl53l0x_c;
VL53L0X_DEV    Dev = &vl53l0x_c;

volatile uint16_t tof_distance_mm = 0;
volatile uint8_t  tof_last_status = 0;
volatile uint16_t tof_last_mm     = 0;

void LidarInit(void)
{
    uint32_t refSpadCount;
    uint8_t  isApertureSpads, VhvSettings, PhaseCal;

    VL53L0X_WaitDeviceBooted(Dev);
    VL53L0X_DataInit(Dev);
    VL53L0X_StaticInit(Dev);
    VL53L0X_PerformRefCalibration(Dev, &VhvSettings, &PhaseCal);
    VL53L0X_PerformRefSpadManagement(Dev, &refSpadCount, &isApertureSpads);
    VL53L0X_SetDeviceMode(Dev, VL53L0X_DEVICEMODE_SINGLE_RANGING);

    VL53L0X_SetLimitCheckEnable(Dev, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE, 1);
    VL53L0X_SetLimitCheckEnable(Dev, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE, 1);
    VL53L0X_SetLimitCheckValue(Dev, VL53L0X_CHECKENABLE_SIGNAL_RATE_FINAL_RANGE,
                               (FixPoint1616_t)(0.1 * 65536));
    VL53L0X_SetLimitCheckValue(Dev, VL53L0X_CHECKENABLE_SIGMA_FINAL_RANGE,
                               (FixPoint1616_t)(60 * 65536));
    VL53L0X_SetMeasurementTimingBudgetMicroSeconds(Dev, 33000);
    VL53L0X_SetVcselPulsePeriod(Dev, VL53L0X_VCSEL_PERIOD_PRE_RANGE,   18);
    VL53L0X_SetVcselPulsePeriod(Dev, VL53L0X_VCSEL_PERIOD_FINAL_RANGE, 14);
}

uint16_t ToF_ReadOnce(void)
{
    Dev->I2cDevAddr = 0x52;
    VL53L0X_PerformSingleRangingMeasurement(Dev, &RangingData);
    tof_last_status = (uint8_t)RangingData.RangeStatus;
    tof_last_mm     = RangingData.RangeMilliMeter;
    return (RangingData.RangeStatus == 0) ? RangingData.RangeMilliMeter : 0;
}
