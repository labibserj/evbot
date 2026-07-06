#include "vl53l0x_wrapper.h"
#include "vl53l0x_api.h"        /* ST VL53L0X core API (add to project) */
#include "stm32f4xx_hal.h"

static VL53L0X_Dev_t s_dev;
static VL53L0X_DEV   Dev = &s_dev;

bool VL53_Init(void)
{
    VL53L0X_Error st;
    uint32_t refSpadCount;
    uint8_t  isApertureSpads;
    uint8_t  vhv, phase;

    s_dev.I2cDevAddr      = 0x29;   /* 7-bit; platform shim shifts to 0x52 */
    s_dev.comms_type      = 1;      /* I2C */
    s_dev.comms_speed_khz = 400;

    HAL_Delay(10);                  /* boot settle after power-up */

    st = VL53L0X_DataInit(Dev);                                              if (st) return false;
    st = VL53L0X_StaticInit(Dev);                                            if (st) return false;
    st = VL53L0X_PerformRefCalibration(Dev, &vhv, &phase);                   if (st) return false;
    st = VL53L0X_PerformRefSpadManagement(Dev, &refSpadCount, &isApertureSpads); if (st) return false;
    st = VL53L0X_SetDeviceMode(Dev, VL53L0X_DEVICEMODE_CONTINUOUS_RANGING);  if (st) return false;
    st = VL53L0X_SetMeasurementTimingBudgetMicroSeconds(Dev, 33000);         if (st) return false;  /* ~33 ms */
    st = VL53L0X_StartMeasurement(Dev);                                      if (st) return false;

    return true;
}

/* Non-blocking-ish: returns true only when a new sample was available.
 * out_valid == false means the reading is unreliable (out of range / status!=0)
 * and the FSM must treat it as "unknown", NOT as "clear". */
bool VL53_ReadDistance(uint16_t *out_mm, bool *out_valid)
{
    uint8_t ready = 0;
    if (VL53L0X_GetMeasurementDataReady(Dev, &ready) != VL53L0X_ERROR_NONE) return false;
    if (!ready) return false;

    VL53L0X_RangingMeasurementData_t data;
    if (VL53L0X_GetRangingMeasurementData(Dev, &data) != VL53L0X_ERROR_NONE) return false;

    VL53L0X_ClearInterruptMask(Dev, 0);   /* required to arm the next continuous sample */

    *out_valid = (data.RangeStatus == 0);
    *out_mm    = data.RangeMilliMeter;
    return true;
}
