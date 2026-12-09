/**
 * platform.c - VL53L0X platform layer for XMC4700 (XMC peripheral library)
 *
 * Hang-proofing:
 *   - Every XMC_I2C_CH_Master* library call is preceded by tbuf_idle_wait().
 *     The library spins on the USIC transmit buffer with no timeout, so a
 *     stuck TBUF after a bus error used to hang the whole application.
 *   - i2c_abort() forces TBUF idle and clears flags after any failure.
 *   - VL53L0X_Platform_BusRecover() clocks SCL to free a slave that holds
 *     SDA low, sends a STOP, and restarts the I2C channel.
 *
 * Other design points:
 *   - VL53L0X transfers use an 8-bit register index, as required by its PAL.
 *   - Every wait on the I2C peripheral has a timeout.
 *   - WaitMs() is a real millisecond delay (DWT cycle counter).
 *
 * ASSUMPTIONS :
 *   - I2C channel is USIC2_CH0 (XMC_I2C2_CH0), already initialised and started
 *     elsewhere, in plain polling mode: NO FIFOs, NO interrupts.
 *   - p_platform->address is the 8-bit form (0x52).
 *   - SDA/SCL pins are defined in platform.h (VERIFY them).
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
#define VL53_I2C_CH            VL53L0X_I2C_CHANNEL /* USIC2_CH0 */
#endif

#define VL53_I2C_TIMEOUT_MS    10U              /* per-byte / per-flag timeout    */
#define VL53_RECOVER_CLOCKS    9U               /* SCL pulses for bus recovery    */
#define VL53_RECOVER_HALF_US   5U               /* ~100 kHz while recovering      */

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

static void delay_us(uint32_t us)
{
    const uint32_t cycles = (SystemCoreClock / 1000000U) * us;
    const uint32_t t0 = DWT->CYCCNT;
    while ((DWT->CYCCNT - t0) < cycles) { /* spin */ }
}

/* ------------------------------------------------------------------------ */
/* Low-level I2C helpers                                                    */
/* ------------------------------------------------------------------------ */

static void i2c_clear_flags(void)
{
    XMC_I2C_CH_ClearStatusFlag(VL53_I2C_CH, F_ALL);
}

/* Wait until the transmit buffer is idle. Returns false on timeout.
 * MUST be called before every XMC_I2C_CH_Master* call: the library blocks
 * on TBUF with no timeout, which is what used to hang the application. */
static bool tbuf_idle_wait(void)
{
    const uint32_t limit = timeout_cycles();
    const uint32_t t0    = DWT->CYCCNT;

    while (XMC_USIC_CH_GetTransmitBufferStatus(VL53_I2C_CH) ==
           XMC_USIC_CH_TBUF_STATUS_BUSY) {
        if ((DWT->CYCCNT - t0) > limit) {
            return false;
        }
    }
    return true;
}

/* Force TBUF idle (discarding whatever is stuck in it) and clear all flags. */
static void i2c_abort(void)
{
    XMC_USIC_CH_SetTransmitBufferStatus(VL53_I2C_CH,
                                        XMC_USIC_CH_TBUF_STATUS_SET_IDLE);
    i2c_clear_flags();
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

/* Send STOP without ever blocking forever. */
static void i2c_stop(void)
{
    if (tbuf_idle_wait()) {
        XMC_I2C_CH_MasterStop(VL53_I2C_CH);
        if (!tbuf_idle_wait()) {
            i2c_abort();
        }
    } else {
        i2c_abort();    /* never call MasterStop on a stuck TBUF */
    }
}

/* START + address(W) + 8-bit VL53L0X register index */
static uint8_t i2c_send_reg(uint8_t addr8, uint8_t reg)
{
    uint8_t st;

    if (!tbuf_idle_wait()) { return VL53_ERR_TIMEOUT; }
    XMC_I2C_CH_MasterStart(VL53_I2C_CH, addr8, XMC_I2C_CH_CMD_WRITE);
    st = i2c_wait(F_ACK);
    if (st != VL53_OK) { return st; }

    if (!tbuf_idle_wait()) { return VL53_ERR_TIMEOUT; }
    if (!tbuf_idle_wait()) { return VL53_ERR_TIMEOUT; }
    XMC_I2C_CH_MasterTransmit(VL53_I2C_CH, reg);
    return i2c_wait(F_ACK);
}

static uint8_t i2c_write_chunk(uint8_t addr8, uint8_t reg,
                               const uint8_t *data, uint32_t len)
{
    uint8_t st;

    i2c_clear_flags();
    st = i2c_send_reg(addr8, reg);

    for (uint32_t i = 0U; (st == VL53_OK) && (i < len); i++) {
        if (!tbuf_idle_wait()) {
            st = VL53_ERR_TIMEOUT;
            break;
        }
        XMC_I2C_CH_MasterTransmit(VL53_I2C_CH, data[i]);
        st = i2c_wait(F_ACK);
    }

    i2c_stop();
    if (st != VL53_OK) {
        i2c_abort();
    }
    return st;
}

static uint8_t i2c_read_chunk(uint8_t addr8, uint8_t reg,
                              uint8_t *data, uint32_t len)
{
    uint8_t st;

    i2c_clear_flags();
    st = i2c_send_reg(addr8, reg);

    if (st == VL53_OK) {
        if (!tbuf_idle_wait()) {
            st = VL53_ERR_TIMEOUT;
        } else {
            XMC_I2C_CH_MasterRepeatedStart(VL53_I2C_CH, addr8, XMC_I2C_CH_CMD_READ);
            st = i2c_wait(F_ACK);
        }
    }

    for (uint32_t i = 0U; (st == VL53_OK) && (i < len); i++) {
        if (!tbuf_idle_wait()) {
            st = VL53_ERR_TIMEOUT;
            break;
        }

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
        i2c_abort();
    }
    return st;
}

/* ------------------------------------------------------------------------ */
/* Bus recovery                                                             */
/* ------------------------------------------------------------------------ */

/* Read / write the 8-bit port-control field of one pin directly, so the
 * original alternate-function (USIC) mode is restored exactly, whatever
 * Device Configurator chose. */
static uint8_t pin_ctrl_save(XMC_GPIO_PORT_t *port, uint8_t pin)
{
    const uint32_t shift = (uint32_t)(pin & 3U) * 8U;
    return (uint8_t)((port->IOCR[pin >> 2] >> shift) & 0xFFU);
}

static void pin_ctrl_restore(XMC_GPIO_PORT_t *port, uint8_t pin, uint8_t ctrl)
{
    const uint32_t shift = (uint32_t)(pin & 3U) * 8U;
    const uint32_t idx   = (uint32_t)(pin >> 2);
    port->IOCR[idx] = (port->IOCR[idx] & ~(0xFFUL << shift)) |
                      ((uint32_t)ctrl << shift);
}

/* Wait (bounded) for SCL to actually go high, in case the slave stretches it */
static void scl_release_and_wait(void)
{
    XMC_GPIO_SetOutputHigh(VL53_SCL_PORT, VL53_SCL_PIN);
    for (uint32_t i = 0U; i < 100U; i++) {
        if (XMC_GPIO_GetInput(VL53_SCL_PORT, VL53_SCL_PIN) != 0U) {
            break;
        }
        delay_us(1U);
    }
}

uint8_t VL53L0X_Platform_BusRecover(void)
{
    cyc_enable();

    /* 1. Drop whatever the USIC was in the middle of */
    i2c_abort();

    /* 2. Take over SCL/SDA as open-drain GPIOs (remember the USIC setting) */
    const uint8_t scl_saved = pin_ctrl_save(VL53_SCL_PORT, VL53_SCL_PIN);
    const uint8_t sda_saved = pin_ctrl_save(VL53_SDA_PORT, VL53_SDA_PIN);

    XMC_GPIO_SetOutputHigh(VL53_SCL_PORT, VL53_SCL_PIN);
    XMC_GPIO_SetOutputHigh(VL53_SDA_PORT, VL53_SDA_PIN);
    XMC_GPIO_SetMode(VL53_SCL_PORT, VL53_SCL_PIN, XMC_GPIO_MODE_OUTPUT_OPEN_DRAIN);
    XMC_GPIO_SetMode(VL53_SDA_PORT, VL53_SDA_PIN, XMC_GPIO_MODE_OUTPUT_OPEN_DRAIN);
    delay_us(10U);

    /* 3. Clock SCL until the slave lets go of SDA (max 9 pulses) */
    for (uint32_t i = 0U;
         (i < VL53_RECOVER_CLOCKS) &&
         (XMC_GPIO_GetInput(VL53_SDA_PORT, VL53_SDA_PIN) == 0U);
         i++) {
        XMC_GPIO_SetOutputLow(VL53_SCL_PORT, VL53_SCL_PIN);
        delay_us(VL53_RECOVER_HALF_US);
        scl_release_and_wait();
        delay_us(VL53_RECOVER_HALF_US);
    }

    /* 4. Generate a STOP: SCL low, SDA low, SCL high, SDA high */
    XMC_GPIO_SetOutputLow(VL53_SCL_PORT, VL53_SCL_PIN);
    delay_us(VL53_RECOVER_HALF_US);
    XMC_GPIO_SetOutputLow(VL53_SDA_PORT, VL53_SDA_PIN);
    delay_us(VL53_RECOVER_HALF_US);
    scl_release_and_wait();
    delay_us(VL53_RECOVER_HALF_US);
    XMC_GPIO_SetOutputHigh(VL53_SDA_PORT, VL53_SDA_PIN);
    delay_us(VL53_RECOVER_HALF_US);

    const uint8_t sda_free = (XMC_GPIO_GetInput(VL53_SDA_PORT, VL53_SDA_PIN) != 0U) ? 1U : 0U;
    const uint8_t scl_free = (XMC_GPIO_GetInput(VL53_SCL_PORT, VL53_SCL_PIN) != 0U) ? 1U : 0U;

    /* 5. Give the pins back to the USIC */
    pin_ctrl_restore(VL53_SCL_PORT, VL53_SCL_PIN, scl_saved);
    pin_ctrl_restore(VL53_SDA_PORT, VL53_SDA_PIN, sda_saved);

    /* 6. Reset the I2C channel itself (Stop may report busy; ignore it, the
     *    abort above already cleared TBUF) */
    (void)XMC_I2C_CH_Stop(VL53_I2C_CH);
    XMC_I2C_CH_Start(VL53_I2C_CH);
    i2c_abort();

    vl53_i2c_error = 0U;

    if ((sda_free == 0U) || (scl_free == 0U)) {
        printf("I2C bus recovery: bus still stuck (SDA=%u SCL=%u)\n",
               (unsigned)sda_free, (unsigned)scl_free);
        return 1U;
    }
    return 0U;
}

/* ------------------------------------------------------------------------ */
/* VL53L0X platform API                                                     */
/* ------------------------------------------------------------------------ */

#define VL53L0X_I2C_MAX_TRANSFER 64U

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV Dev, uint8_t index,
                                 uint8_t *pdata, uint32_t count)
{
    cyc_enable();
    if (count > VL53L0X_I2C_MAX_TRANSFER) {
        return VL53L0X_ERROR_INVALID_PARAMS;
    }

    const uint8_t st = i2c_write_chunk(Dev->I2cDevAddr, index, pdata, count);
    if (st != VL53_OK) {
        vl53_i2c_error = 1U;
        printf("VL53L0X WriteMulti FAIL ret=%u\n", st);
        return VL53L0X_ERROR_CONTROL_INTERFACE;
    }
    return VL53L0X_ERROR_NONE;
}

VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV Dev, uint8_t index,
                                uint8_t *pdata, uint32_t count)
{
    cyc_enable();
    if (count > VL53L0X_I2C_MAX_TRANSFER) {
        return VL53L0X_ERROR_INVALID_PARAMS;
    }

    const uint8_t st = i2c_read_chunk(Dev->I2cDevAddr, index, pdata, count);
    if (st != VL53_OK) {
        vl53_i2c_error = 1U;
        printf("VL53L0X ReadMulti FAIL ret=%u\n", st);
        return VL53L0X_ERROR_CONTROL_INTERFACE;
    }
    return VL53L0X_ERROR_NONE;
}

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV Dev, uint8_t index, uint8_t data)
{
    return VL53L0X_WriteMulti(Dev, index, &data, 1U);
}

VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV Dev, uint8_t index, uint16_t data)
{
    uint8_t bytes[2];

    /* VL53L0X multi-byte register values are transferred most-significant
     * byte first. */
    bytes[0] = (uint8_t)(data >> 8);
    bytes[1] = (uint8_t)data;
    return VL53L0X_WriteMulti(Dev, index, bytes, sizeof(bytes));
}

VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t data)
{
    uint8_t bytes[4];

    bytes[0] = (uint8_t)(data >> 24);
    bytes[1] = (uint8_t)(data >> 16);
    bytes[2] = (uint8_t)(data >> 8);
    bytes[3] = (uint8_t)data;
    return VL53L0X_WriteMulti(Dev, index, bytes, sizeof(bytes));
}

VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV Dev, uint8_t index, uint8_t *data)
{
    return VL53L0X_ReadMulti(Dev, index, data, 1U);
}

VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV Dev, uint8_t index, uint16_t *data)
{
    uint8_t bytes[2];
    VL53L0X_Error status = VL53L0X_ReadMulti(Dev, index, bytes, sizeof(bytes));

    if (status == VL53L0X_ERROR_NONE) {
        *data = ((uint16_t)bytes[0] << 8) | (uint16_t)bytes[1];
    }
    return status;
}

VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t *data)
{
    uint8_t bytes[4];
    VL53L0X_Error status = VL53L0X_ReadMulti(Dev, index, bytes, sizeof(bytes));

    if (status == VL53L0X_ERROR_NONE) {
        *data = ((uint32_t)bytes[0] << 24) |
                ((uint32_t)bytes[1] << 16) |
                ((uint32_t)bytes[2] << 8) |
                (uint32_t)bytes[3];
    }
    return status;
}

VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV Dev, uint8_t index,
                                 uint8_t AndData, uint8_t OrData)
{
    uint8_t data;
    VL53L0X_Error status = VL53L0X_RdByte(Dev, index, &data);

    if (status != VL53L0X_ERROR_NONE) {
        return status;
    }

    data = (uint8_t)((data & AndData) | OrData);
    return VL53L0X_WrByte(Dev, index, data);
}

VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV Dev)
{
    (void)Dev;
    XMC_Delay(1U);
    return VL53L0X_ERROR_NONE;
}

VL53L0X_Error VL53L0X_LockSequenceAccess(VL53L0X_DEV Dev)
{
    (void)Dev;
    return VL53L0X_ERROR_NONE;
}

VL53L0X_Error VL53L0X_UnlockSequenceAccess(VL53L0X_DEV Dev)
{
    (void)Dev;
    return VL53L0X_ERROR_NONE;
}

uint8_t VL53L0X_Platform_HasError(void)
{
    return vl53_i2c_error;
}

void VL53L0X_Platform_ClearError(void)
{
    vl53_i2c_error = 0U;
}

/* ------------------------------------------------------------------------ */
/* VL53L7CX platform layer (16-bit register addressing)                     */
/* ------------------------------------------------------------------------ */

/* START + addr(W) + 16-bit register address (high byte then low byte) */
static uint8_t i2c_send_reg16(uint8_t addr8, uint16_t reg)
{
    uint8_t st;

    if (!tbuf_idle_wait()) { return VL53_ERR_TIMEOUT; }
    XMC_I2C_CH_MasterStart(VL53_I2C_CH, addr8, XMC_I2C_CH_CMD_WRITE);
    st = i2c_wait(F_ACK);
    if (st != VL53_OK) { return st; }

    if (!tbuf_idle_wait()) { return VL53_ERR_TIMEOUT; }
    XMC_I2C_CH_MasterTransmit(VL53_I2C_CH, (uint8_t)(reg >> 8U));
    st = i2c_wait(F_ACK);
    if (st != VL53_OK) { return st; }

    if (!tbuf_idle_wait()) { return VL53_ERR_TIMEOUT; }
    XMC_I2C_CH_MasterTransmit(VL53_I2C_CH, (uint8_t)(reg & 0xFFU));
    return i2c_wait(F_ACK);
}

static uint8_t i2c_write_chunk16(uint8_t addr8, uint16_t reg,
                                  const uint8_t *data, uint32_t len)
{
    uint8_t st;

    i2c_clear_flags();
    st = i2c_send_reg16(addr8, reg);

    for (uint32_t i = 0U; (st == VL53_OK) && (i < len); i++) {
        if (!tbuf_idle_wait()) { st = VL53_ERR_TIMEOUT; break; }
        XMC_I2C_CH_MasterTransmit(VL53_I2C_CH, data[i]);
        st = i2c_wait(F_ACK);
    }

    i2c_stop();
    if (st != VL53_OK) { i2c_abort(); }
    return st;
}

static uint8_t i2c_read_chunk16(uint8_t addr8, uint16_t reg,
                                 uint8_t *data, uint32_t len)
{
    uint8_t st;

    i2c_clear_flags();
    st = i2c_send_reg16(addr8, reg);

    if (st == VL53_OK) {
        if (!tbuf_idle_wait()) {
            st = VL53_ERR_TIMEOUT;
        } else {
            XMC_I2C_CH_MasterRepeatedStart(VL53_I2C_CH, addr8, XMC_I2C_CH_CMD_READ);
            st = i2c_wait(F_ACK);
        }
    }

    for (uint32_t i = 0U; (st == VL53_OK) && (i < len); i++) {
        if (!tbuf_idle_wait()) { st = VL53_ERR_TIMEOUT; break; }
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
    if (st != VL53_OK) { i2c_abort(); }
    return st;
}

uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAddress,
                          uint8_t *p_values, uint32_t size)
{
    cyc_enable();
    const uint8_t st = i2c_write_chunk16((uint8_t)p_platform->address,
                                          RegisterAddress, p_values, size);
    if (st != VL53_OK) {
        vl53_i2c_error = 1U;
        return 1U;
    }
    return 0U;
}

uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *p_platform, uint16_t RegisterAddress,
                          uint8_t *p_values, uint32_t size)
{
    cyc_enable();
    const uint8_t st = i2c_read_chunk16((uint8_t)p_platform->address,
                                         RegisterAddress, p_values, size);
    if (st != VL53_OK) {
        vl53_i2c_error = 1U;
        return 1U;
    }
    return 0U;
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

uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *p_platform, uint32_t TimeMs)
{
    (void)p_platform;
    XMC_Delay(TimeMs);
    return 0U;
}

/* Reverses the byte order of each 32-bit word (sensor is big-endian, ARM is little-endian) */
void VL53L7CX_SwapBuffer(uint8_t *buffer, uint16_t size)
{
    uint16_t i;
    uint32_t tmp;

    for (i = 0U; (uint16_t)(i + 3U) < size; i += 4U) {
        tmp = ((uint32_t)buffer[i]      << 24U) |
              ((uint32_t)buffer[i + 1U] << 16U) |
              ((uint32_t)buffer[i + 2U] <<  8U) |
              ((uint32_t)buffer[i + 3U]);
        buffer[i]      = (uint8_t)(tmp);
        buffer[i + 1U] = (uint8_t)(tmp >>  8U);
        buffer[i + 2U] = (uint8_t)(tmp >> 16U);
        buffer[i + 3U] = (uint8_t)(tmp >> 24U);
    }
}
