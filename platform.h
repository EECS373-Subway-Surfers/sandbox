#ifndef _PLATFORM_H_
#define _PLATFORM_H_

#include <stdint.h>
#include "vl53l0x_platform.h"
#include "cybsp.h"
#include "xmc_i2c.h"
#include "xmc_gpio.h"
#include "xmc_common.h"

/* Must match the configured USIC I2C channel and board pin assignments. */
#define VL53L0X_I2C_CHANNEL XMC_I2C2_CH0

#ifndef VL53_SDA_PORT
#define VL53_SDA_PORT XMC_GPIO_PORT5
#define VL53_SDA_PIN  0U
#endif
#ifndef VL53_SCL_PORT
#define VL53_SCL_PORT XMC_GPIO_PORT5
#define VL53_SCL_PIN  2U
#endif

/* ---- VL53L0X platform API ---- */
VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV Dev, uint8_t index,
                                 uint8_t *pdata, uint32_t count);
VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV Dev, uint8_t index,
                                uint8_t *pdata, uint32_t count);
VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV Dev);
VL53L0X_Error VL53L0X_LockSequenceAccess(VL53L0X_DEV Dev);
VL53L0X_Error VL53L0X_UnlockSequenceAccess(VL53L0X_DEV Dev);

uint8_t VL53L0X_Platform_HasError(void);
void    VL53L0X_Platform_ClearError(void);
uint8_t VL53L0X_Platform_BusRecover(void);

/* ---- VL53L7CX platform API ---- */
/* VL53L7CX_Platform is the opaque handle passed into every VL53L7CX call.
 * address is the 8-bit I2C address (default 0x52). */
typedef struct {
    uint16_t address;
} VL53L7CX_Platform;

uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAddress,
                          uint8_t *p_values, uint32_t size);
uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAddress,
                          uint8_t *p_values, uint32_t size);
uint8_t VL53L7CX_WrByte(VL53L7CX_Platform *p_platform, uint16_t RegisterAddress,
                         uint8_t value);
uint8_t VL53L7CX_RdByte(VL53L7CX_Platform *p_platform, uint16_t RegisterAddress,
                         uint8_t *p_value);
uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *p_platform, uint32_t TimeMs);
void    VL53L7CX_SwapBuffer(uint8_t *buffer, uint16_t size);

#endif /* _PLATFORM_H_ */
