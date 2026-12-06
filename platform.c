// /**
//   *
//   * Copyright (c) 2021 STMicroelectronics.
//   * All rights reserved.
//   *
//   * This software is licensed under terms that can be found in the LICENSE file
//   * in the root directory of this software component.
//   * If no LICENSE file comes with this software, it is provided AS-IS.
//   *
//   ******************************************************************************
//   */

// #include "platform.h"

// uint8_t VL53L7CX_RdByte(
// 		VL53L7CX_Platform *p_platform,
// 		uint16_t RegisterAdress,
// 		uint8_t *p_value)
// {
// 	uint8_t status = 255;
	
// 	/* Need to be implemented by customer. This function returns 0 if OK */

// 	return status;
// }

// uint8_t VL53L7CX_WrByte(
// 		VL53L7CX_Platform *p_platform,
// 		uint16_t RegisterAdress,
// 		uint8_t value)
// {
// 	uint8_t status = 255;

// 	/* Need to be implemented by customer. This function returns 0 if OK */

// 	return status;
// }

// uint8_t VL53L7CX_WrMulti(
// 		VL53L7CX_Platform *p_platform,
// 		uint16_t RegisterAdress,
// 		uint8_t *p_values,
// 		uint32_t size)
// {
// 	uint8_t status = 255;
	
// 		/* Need to be implemented by customer. This function returns 0 if OK */

// 	return status;
// }

// uint8_t VL53L7CX_RdMulti(
// 		VL53L7CX_Platform *p_platform,
// 		uint16_t RegisterAdress,
// 		uint8_t *p_values,
// 		uint32_t size)
// {
// 	uint8_t status = 255;
	
// 	/* Need to be implemented by customer. This function returns 0 if OK */
	
// 	return status;
// }

// uint8_t VL53L7CX_Reset_Sensor(
// 		VL53L7CX_Platform *p_platform)
// {
// 	uint8_t status = 0;
	
// 	/* (Optional) Need to be implemented by customer. This function returns 0 if OK */
	
// 	/* Set pin LPN to LOW */
// 	/* Set pin AVDD to LOW */
// 	/* Set pin VDDIO  to LOW */
// 	VL53L7CX_WaitMs(p_platform, 100);

// 	/* Set pin LPN of to HIGH */
// 	/* Set pin AVDD of to HIGH */
// 	/* Set pin VDDIO of  to HIGH */
// 	VL53L7CX_WaitMs(p_platform, 100);

// 	return status;
// }

// void VL53L7CX_SwapBuffer(
// 		uint8_t 		*buffer,
// 		uint16_t 	 	 size)
// {
// 	uint32_t i, tmp;
	
// 	/* Example of possible implementation using <string.h> */
// 	for(i = 0; i < size; i = i + 4) 
// 	{
// 		tmp = (
// 		  buffer[i]<<24)
// 		|(buffer[i+1]<<16)
// 		|(buffer[i+2]<<8)
// 		|(buffer[i+3]);
		
// 		memcpy(&(buffer[i]), &tmp, 4);
// 	}
// }	

// uint8_t VL53L7CX_WaitMs(
// 		VL53L7CX_Platform *p_platform,
// 		uint32_t TimeMs)
// {
// 	uint8_t status = 255;

// 	/* Need to be implemented by customer. This function returns 0 if OK */
	
// 	return status;
// }

/**
 * platform.c - VL53L7CX ULD platform layer for XMC4700 (XMC peripheral library)
 *
 * Design goals (the things that usually make vl53l7cx_init() fail):
 *   - Large firmware writes are split into small I2C transactions, and every
 *     chunk restarts with the 16-bit register address advanced by the chunk
 *     size.
 *   - Register address is sent big-endian; reads use a repeated start.
 *   - Every wait on the I2C peripheral has a timeout, so a bad transfer returns
 *     an error instead of hanging or silently continuing.
 *   - WaitMs() is a real millisecond delay (DWT cycle counter), independent
 *     of SysTick.
 *   - Optional LPn / I2C_RST handling in VL53L7CX_Reset_Sensor().
 *
 * ASSUMPTIONS (change if wrong):
 *   - I2C channel is USIC2_CH0 (XMC_I2C2_CH0), already initialised and started
 *     elsewhere (XMC_I2C_CH_Init + pin setup + XMC_I2C_CH_Start), in plain
 *     polling mode: NO FIFOs, NO interrupts.
 *   - p_platform->address is the 8-bit form (0x52), which is what the XMC
 *     library expects.
 *   - platform.h provides VL53L7CX_Platform { uint16_t address; } and the
 *     standard ULD prototypes.
 */

#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "platform.h"
#include "xmc_i2c.h"
#include "xmc_gpio.h"

/* ------------------------------------------------------------------------ */
/* Configuration                                                            */
/* ------------------------------------------------------------------------ */

#ifndef VL53_I2C_CH
#define VL53_I2C_CH            XMC_I2C2_CH0     /* USIC2_CH0 */
#endif

#define VL53_I2C_CHUNK         2048U             /* data bytes per I2C transaction */
#define VL53_I2C_TIMEOUT_MS    10U              /* per-byte / per-flag timeout    */

/* Optional control pins.
 * If left undefined, Reset_Sensor() just does a delay (LPn assumed pulled up). */
/* #define VL53_LPN_PORT       XMC_GPIO_PORT1 */
/* #define VL53_LPN_PIN        0U             */
/* #define VL53_I2C_RST_PORT   XMC_GPIO_PORT1 */
/* #define VL53_I2C_RST_PIN    1U             */

/* ------------------------------------------------------------------------ */
/* Status flag masks                                                        */
/* ------------------------------------------------------------------------ */

#define F_ACK   ((uint32_t)XMC_I2C_CH_STATUS_FLAG_ACK_RECEIVED)
#define F_RX    ((uint32_t)XMC_I2C_CH_STATUS_FLAG_RECEIVE_INDICATION | \
                 (uint32_t)XMC_I2C_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION)
#define F_ERR   ((uint32_t)XMC_I2C_CH_STATUS_FLAG_NACK_RECEIVED  | \
                 (uint32_t)XMC_I2C_CH_STATUS_FLAG_ARBITRATION_LOST | \
                 (uint32_t)XMC_I2C_CH_STATUS_FLAG_ERROR | \
                 (uint32_t)XMC_I2C_CH_STATUS_FLAG_WRONG_TDF_CODE_FOUND)
#define F_ALL   (F_ACK | F_RX | F_ERR)

/* Error codes returned by the low-level helpers (any nonzero = failure) */
#define VL53_OK            0U
#define VL53_ERR_BUS       1U   /* NACK, arbitration lost, protocol error */
#define VL53_ERR_TIMEOUT   2U

/* Sticky transport error so the application can detect failures even if a
 * higher-level driver call does not propagate the platform return code. */
static volatile uint8_t vl53_i2c_error = 0U;

/* ------------------------------------------------------------------------ */
/* Timing helpers (DWT cycle counter)                                       */
/* ------------------------------------------------------------------------ */

static void cyc_enable(void)
{
    static uint8_t enabled = 0U;
    if (enabled == 0U) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0U;
        DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
        enabled = 1U;
    }
}

static inline uint32_t timeout_cycles(void)
{
    return (SystemCoreClock / 1000U) * VL53_I2C_TIMEOUT_MS;
}

uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *p_platform, uint32_t TimeMs)
{
    (void)p_platform;
    cyc_enable();

    const uint32_t cycles_per_ms = SystemCoreClock / 1000U;
    while (TimeMs-- > 0U) {
        const uint32_t t0 = DWT->CYCCNT;
        while ((DWT->CYCCNT - t0) < cycles_per_ms) { /* spin */ }
    }
    return 0U;
}

/* ------------------------------------------------------------------------ */
/* Low-level I2C helpers                                                    */
/* ------------------------------------------------------------------------ */

static void i2c_clear_flags(void)
{
    XMC_I2C_CH_ClearStatusFlag(VL53_I2C_CH, F_ALL);
}

/* Wait until one of ok_mask is set. Returns 0 / VL53_ERR_BUS / VL53_ERR_TIMEOUT */
static uint8_t i2c_wait(uint32_t ok_mask)
{
    const uint32_t limit = timeout_cycles();
    const uint32_t t0    = DWT->CYCCNT;

    for (;;) {
        const uint32_t f = XMC_I2C_CH_GetStatusFlag(VL53_I2C_CH);

        if ((f & F_ERR) != 0U) {
            return VL53_ERR_BUS;
        }
        if ((f & ok_mask) != 0U) {
            XMC_I2C_CH_ClearStatusFlag(VL53_I2C_CH, ok_mask);
            return VL53_OK;
        }
        if ((DWT->CYCCNT - t0) > limit) {
            return VL53_ERR_TIMEOUT;
        }
    }
}

/* Make sure the stop code has left TBUF before the next transaction starts. */
static void i2c_stop(void)
{
    const uint32_t limit = timeout_cycles();
    const uint32_t t0    = DWT->CYCCNT;

    XMC_I2C_CH_MasterStop(VL53_I2C_CH);

    while (XMC_USIC_CH_GetTransmitBufferStatus(VL53_I2C_CH) != XMC_USIC_CH_TBUF_STATUS_IDLE) {
        if ((DWT->CYCCNT - t0) > limit) {
            break;
        }
    }
}

/* START + address(W) + 16-bit register address (big-endian) */
static uint8_t i2c_send_reg(uint8_t addr8, uint16_t reg)
{
    uint8_t st;

    XMC_I2C_CH_MasterStart(VL53_I2C_CH, addr8, XMC_I2C_CH_CMD_WRITE);
    st = i2c_wait(F_ACK);
    if (st != VL53_OK) { return st; }

    XMC_I2C_CH_MasterTransmit(VL53_I2C_CH, (uint8_t)(reg >> 8));
    st = i2c_wait(F_ACK);
    if (st != VL53_OK) { return st; }

    XMC_I2C_CH_MasterTransmit(VL53_I2C_CH, (uint8_t)(reg & 0xFFU));
    return i2c_wait(F_ACK);
}

static uint8_t i2c_write_chunk(uint8_t addr8, uint16_t reg,
                               const uint8_t *data, uint32_t len)
{
    uint8_t st;

    i2c_clear_flags();
    st = i2c_send_reg(addr8, reg);

    for (uint32_t i = 0U; (st == VL53_OK) && (i < len); i++) {
        XMC_I2C_CH_MasterTransmit(VL53_I2C_CH, data[i]);
        st = i2c_wait(F_ACK);
    }

    i2c_stop();
    if (st != VL53_OK) {
        i2c_clear_flags();
    }
    return st;
}

static uint8_t i2c_read_chunk(uint8_t addr8, uint16_t reg,
                              uint8_t *data, uint32_t len)
{
    uint8_t st;

    i2c_clear_flags();
    st = i2c_send_reg(addr8, reg);

    if (st == VL53_OK) {
        XMC_I2C_CH_MasterRepeatedStart(VL53_I2C_CH, addr8, XMC_I2C_CH_CMD_READ);
        st = i2c_wait(F_ACK);
    }

    for (uint32_t i = 0U; (st == VL53_OK) && (i < len); i++) {
        if (i == (len - 1U)) {
            XMC_I2C_CH_MasterReceiveNack(VL53_I2C_CH);
        } else {
            XMC_I2C_CH_MasterReceiveAck(VL53_I2C_CH);
        }

        st = i2c_wait(F_RX);
        if (st == VL53_OK) {
            data[i] = (uint8_t)XMC_I2C_CH_GetReceivedData(VL53_I2C_CH);
        }
    }

    i2c_stop();
    if (st != VL53_OK) {
        i2c_clear_flags();
    }
    return st;
}

/* ------------------------------------------------------------------------ */
/* ULD platform API                                                         */
/* ------------------------------------------------------------------------ */

uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAddress,
                         uint8_t *p_values, uint32_t size)
{
    uint32_t offset = 0U;
    cyc_enable();

    while (offset < size) {
        uint32_t n = size - offset;
        if (n > VL53_I2C_CHUNK) { n = VL53_I2C_CHUNK; }

        /* Address advances with every chunk: each transaction restarts at reg */
        const uint8_t st = i2c_write_chunk((uint8_t)p_platform->address,
                                           (uint16_t)(RegisterAddress + offset),
                                           &p_values[offset], n);
        if (st != VL53_OK) {
            vl53_i2c_error = 1U;
            printf("WrMulti FAIL ret=%u\n", st);
            return st; }
        offset += n;
    }
    return 0U;
}

uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAddress,
                         uint8_t *p_values, uint32_t size)
{
    uint32_t offset = 0U;
    cyc_enable();

    while (offset < size) {
        uint32_t n = size - offset;
        if (n > VL53_I2C_CHUNK) { n = VL53_I2C_CHUNK; }

        const uint8_t st = i2c_read_chunk((uint8_t)p_platform->address,
                                          (uint16_t)(RegisterAddress + offset),
                                          &p_values[offset], n);
        if (st != VL53_OK) { 
            vl53_i2c_error = 1U;
            printf("RdMulti FAIL ret=%u\n", st);
            return st; }
        offset += n;
    }
    return 0U;
}

uint8_t VL53L7CX_Platform_HasError(void)
{
    return vl53_i2c_error;
}

void VL53L7CX_Platform_ClearError(void)
{
    vl53_i2c_error = 0U;
}

uint8_t VL53L7CX_WrByte(VL53L7CX_Platform *p_platform, uint16_t RegisterAddress,
                        uint8_t value)
{
    return VL53L7CX_WrMulti(p_platform, RegisterAddress, &value, 1U);
}

uint8_t VL53L7CX_RdByte(VL53L7CX_Platform *p_platform, uint16_t RegisterAddress,
                        uint8_t *p_value)
{
    return VL53L7CX_RdMulti(p_platform, RegisterAddress, p_value, 1U);
}

void VL53L7CX_SwapBuffer(uint8_t *buffer, uint16_t size)
{
    /* Reverses byte order of each 32-bit word (host is little-endian). */
    for (uint32_t i = 0U; (i + 3U) < size; i += 4U) {
        const uint32_t tmp = ((uint32_t)buffer[i]     << 24) |
                             ((uint32_t)buffer[i + 1U] << 16) |
                             ((uint32_t)buffer[i + 2U] << 8)  |
                             ((uint32_t)buffer[i + 3U]);
        memcpy(&buffer[i], &tmp, 4U);
    }
}

#if defined(VL53_LPN_PORT) || defined(VL53_I2C_RST_PORT)
static void gpio_out(XMC_GPIO_PORT_t *port, uint8_t pin, uint8_t high)
{
    const XMC_GPIO_CONFIG_t cfg = {
        .mode         = XMC_GPIO_MODE_OUTPUT_PUSH_PULL,
        .output_level = high ? XMC_GPIO_OUTPUT_LEVEL_HIGH : XMC_GPIO_OUTPUT_LEVEL_LOW
    };
    XMC_GPIO_Init(port, pin, &cfg);
}
#endif

/* Call BEFORE vl53l7cx_init(). A reset wipes the uploaded firmware, so it must
 * be followed by a fresh init. */
uint8_t VL53L7CX_Reset_Sensor(VL53L7CX_Platform *p_platform)
{
#ifdef VL53_I2C_RST_PORT
    gpio_out(VL53_I2C_RST_PORT, VL53_I2C_RST_PIN, 0U);   /* I2C_RST low = normal */
#endif
#ifdef VL53_LPN_PORT
    gpio_out(VL53_LPN_PORT, VL53_LPN_PIN, 0U);           /* LPn low = comms off  */
    VL53L7CX_WaitMs(p_platform, 100U);
    gpio_out(VL53_LPN_PORT, VL53_LPN_PIN, 1U);           /* LPn high = comms on  */
#endif
    VL53L7CX_WaitMs(p_platform, 100U);
    return 0U;
}
