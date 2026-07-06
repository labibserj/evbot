/* ============================================================================
 * vl53l0x_platform.c  —  HAL I2C shim for ST's VL53L0X API
 * ----------------------------------------------------------------------------
 * This IMPLEMENTS the low-level comms functions declared in ST's
 * vl53l0x_platform.h. ST ships its own vl53l0x_platform.c in the API package —
 * you must EXCLUDE that file from the build (or delete it) and use THIS one,
 * otherwise you get duplicate-symbol link errors.
 *
 * Address handling: Dev->I2cDevAddr holds the 7-bit address (0x29). HAL wants
 * the 8-bit form, so we shift left by 1 -> 0x52. This is the #1 "sensor won't
 * ACK" trap; it is handled here in addr8().
 *
 * VL53L0X multi-byte registers are BIG-ENDIAN on the wire — byte swaps below.
 * ==========================================================================*/
#include "vl53l0x_platform.h"
#include "vl53l0x_api.h"
#include "i2c.h"                 /* CubeMX-generated; provides hi2c1 */

#define VL53L0X_I2C   hi2c1      /* <-- change if you put the sensor on I2C2/I2C3 */
#define I2C_TMO_MS    50u

static inline uint8_t addr8(VL53L0X_DEV Dev) { return (uint8_t)(Dev->I2cDevAddr << 1); }

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count)
{
    return (HAL_I2C_Mem_Write(&VL53L0X_I2C, addr8(Dev), index, I2C_MEMADD_SIZE_8BIT,
                              pdata, (uint16_t)count, I2C_TMO_MS) == HAL_OK)
           ? VL53L0X_ERROR_NONE : VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count)
{
    return (HAL_I2C_Mem_Read(&VL53L0X_I2C, addr8(Dev), index, I2C_MEMADD_SIZE_8BIT,
                             pdata, (uint16_t)count, I2C_TMO_MS) == HAL_OK)
           ? VL53L0X_ERROR_NONE : VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV Dev, uint8_t index, uint8_t data)
{
    return VL53L0X_WriteMulti(Dev, index, &data, 1);
}

VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV Dev, uint8_t index, uint16_t data)
{
    uint8_t b[2] = { (uint8_t)(data >> 8), (uint8_t)(data & 0xFF) };
    return VL53L0X_WriteMulti(Dev, index, b, 2);
}

VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t data)
{
    uint8_t b[4] = { (uint8_t)(data >> 24), (uint8_t)(data >> 16),
                     (uint8_t)(data >> 8),  (uint8_t)(data & 0xFF) };
    return VL53L0X_WriteMulti(Dev, index, b, 4);
}

VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV Dev, uint8_t index, uint8_t *data)
{
    return VL53L0X_ReadMulti(Dev, index, data, 1);
}

VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV Dev, uint8_t index, uint16_t *data)
{
    uint8_t b[2];
    VL53L0X_Error s = VL53L0X_ReadMulti(Dev, index, b, 2);
    *data = ((uint16_t)b[0] << 8) | b[1];
    return s;
}

VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t *data)
{
    uint8_t b[4];
    VL53L0X_Error s = VL53L0X_ReadMulti(Dev, index, b, 4);
    *data = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
            ((uint32_t)b[2] << 8)  |  (uint32_t)b[3];
    return s;
}

VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV Dev, uint8_t index, uint8_t AndData, uint8_t OrData)
{
    uint8_t d;
    VL53L0X_Error s = VL53L0X_RdByte(Dev, index, &d);
    if (s != VL53L0X_ERROR_NONE) return s;
    d = (uint8_t)((d & AndData) | OrData);
    return VL53L0X_WrByte(Dev, index, d);
}

VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV Dev)        { (void)Dev; HAL_Delay(1); return VL53L0X_ERROR_NONE; }
VL53L0X_Error VL53L0X_LockSequenceAccess(VL53L0X_DEV Dev)  { (void)Dev; return VL53L0X_ERROR_NONE; }
VL53L0X_Error VL53L0X_UnlockSequenceAccess(VL53L0X_DEV Dev){ (void)Dev; return VL53L0X_ERROR_NONE; }
