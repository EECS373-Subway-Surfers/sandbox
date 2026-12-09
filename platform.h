#ifndef _PLATFORM_H_
#define _PLATFORM_H_

#include <stdint.h>
#include "vl53l0x_platform.h"
#include "cybsp.h"
#include "xmc_i2c.h"
#include "xmc_gpio.h"
#include "xmc_common.h"

/* Must match the configured USIC I2C channel and board pin assignments. */
#define VL53L0X_I2C_CHANNEL XMC_USIC2_CH0

#ifndef VL53_SDA_PORT
#define VL53_SDA_PORT XMC_GPIO_PORT5
#define VL53_SDA_PIN  0U
#endif
#ifndef VL53_SCL_PORT
#define VL53_SCL_PORT XMC_GPIO_PORT5
#define VL53_SCL_PIN  2U
#endif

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

#endif /* _PLATFORM_H_ */
