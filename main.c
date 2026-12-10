/***********************************************************************************
 * File Name:   main.c
 *
 * Description: Subway Surfers gesture controller — USB HID keyboard driven by a
 *              VL53L7CX ToF sensor (jump/crouch) and PlayStation controller
 *              (left/right/pause) on the XMC4700.
 *
 ***********************************************************************************
 * Copyright 2021-2023, Cypress Semiconductor Corporation (an Infineon company) or
 * an affiliate of Cypress Semiconductor Corporation.  All rights reserved.
 *
 * This software, including source code, documentation and related
 * materials ("Software") is owned by Cypress Semiconductor Corporation
 * or one of its affiliates ("Cypress") and is protected by and subject to
 * worldwide patent protection (United States and foreign),
 * United States copyright laws and international treaty provisions.
 * Therefore, you may use this Software only as provided in the license
 * agreement accompanying the software package from which you
 * obtained this Software ("EULA").
 * If no EULA applies, Cypress hereby grants you a personal, non-exclusive,
 * non-transferable license to copy, modify, and compile the Software
 * source code solely for use in connection with Cypress's
 * integrated circuit products.  Any reproduction, modification, translation,
 * compilation, or representation of this Software except as specified
 * above is prohibited without the express written permission of Cypress.
 *
 * Disclaimer: THIS SOFTWARE IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING, BUT NOT LIMITED TO, NONINFRINGEMENT, IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE. Cypress
 * reserves the right to make changes to the Software without notice. Cypress
 * does not assume any liability arising out of the application or use of the
 * Software or any product or circuit described in the Software. Cypress does
 * not authorize its products for use in any products where a malfunction or
 * failure of the Cypress product may reasonably be expected to result in
 * significant property damage, injury or death ("High Risk Product"). By
 * including Cypress's product in a High Risk Product, the manufacturer
 * of such system or application assumes all risk of such use and in doing
 * so agrees to indemnify Cypress against all liability.
 **********************************************************************************/

#include "cybsp.h"
#include "cy_utils.h"
#include "cy_retarget_io.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include "vl53l7cx_api.h"
#include "xmc_spi.h"
#include "xmc_gpio.h"
#include "xmc_common.h"
#include "USB.h"
#include "USB_HID.h"
#include "ili9488.h"

#ifndef VL53L7CX_NB_TARGET_PER_ZONE
#define VL53L7CX_NB_TARGET_PER_ZONE 1U
#endif

/* === Output options === */

#define PRINT_GRID   0  /* print distance grid every frame */
#define PRINT_STATUS 0  /* print height/baseline/dev every frame (~4ms UART cost) */

/* === Sensor mode === */

#define USE_4X4 0  /* 4x4@60Hz for fast gestures, 8x8@15Hz for more detail */

#if USE_4X4
  #define GRID       4U
  #define GRID_RES   VL53L7CX_RESOLUTION_4X4
  #define RANGING_HZ 60U
#else
  #define GRID       8U
  #define GRID_RES   VL53L7CX_RESOLUTION_8X8
  #define RANGING_HZ 15U
#endif

#define ZONES (GRID * GRID)

/* === Tuning === */

#define MIN_DIST_MM                     150
#define MAX_DIST_MM                     4000
#define MIN_VALID_ZONES                 (ZONES * 3U) / 8U
#define ZONE_ROW_FIRST                  0U
#define ZONE_ROW_LAST                   (GRID - 1U)
#define ZONE_COL_FIRST                  0U
#define ZONE_COL_LAST                   (GRID - 1U)
#define HEIGHT_PERCENTILE               70U
#define SMOOTH_MEDIAN3                  1

#define CAL_MS                          2000
#define CAL_TOLERANCE_MM                120.0f
#define CAL_MIN_STEADY_PCT              70U
#define LOST_MS                         2000

/* CROUCH_RELEASE_MM must be < CROUCH_DROP_MM for correct hysteresis */
#define CROUCH_DROP_MM                  60.0f
#define CROUCH_RELEASE_MM               50.0f
#define CROUCH_CONFIRM_MS               40

#define JUMP_LOOKBACK_MS                300
#define JUMP_RISE_MM                    50.0f
#define JUMP_ABOVE_BASE_MM              45.0f
#define JUMP_ABOVE_BASE_AFTER_CROUCH_MM 70.0f
#define STANDUP_LOCKOUT_MS              300
#define JUMP_COOLDOWN_MS                400

#define DEADBAND_MM                     80.0f
#define BASELINE_ALPHA                  0.02f
#define RESEED_MS                       3000

/* === Derived constants === */

#define MS_TO_FRAMES(ms) ((uint32_t)(((uint32_t)(ms) * RANGING_HZ + 999U) / 1000U))

#define CAL_FRAMES             MS_TO_FRAMES(CAL_MS)
#define LOST_FRAMES_MAX        MS_TO_FRAMES(LOST_MS)
#define CROUCH_CONFIRM_FRAMES  MS_TO_FRAMES(CROUCH_CONFIRM_MS)
#define JUMP_LOOKBACK_FRAMES   MS_TO_FRAMES(JUMP_LOOKBACK_MS)
#define JUMP_COOLDOWN_FRAMES   MS_TO_FRAMES(JUMP_COOLDOWN_MS)
#define STANDUP_LOCKOUT_FRAMES MS_TO_FRAMES(STANDUP_LOCKOUT_MS)
#define RESEED_FRAMES          MS_TO_FRAMES(RESEED_MS)
#define HIST_LEN               (JUMP_LOOKBACK_FRAMES + 1U)

/* === Gesture IRQ mapping === */

#define JUMP_IRQn           ERU1_0_IRQn
#define CROUCH_IRQn         ERU1_1_IRQn
#define JUMP_IRQ_PRIORITY   10U
#define CROUCH_IRQ_PRIORITY 10U

/* === Sensor timing === */

#define SENSOR_POLL_INTERVAL_MS  10U
#define SENSOR_FRAME_TIMEOUT_MS  1000U
#define SENSOR_RECOVER_MAX_TRIES 15U
#define SENSOR_RECOVER_DELAY_MS  2000U

/* === USB === */

#define VENDOR_ID        0x058B
#define PRODUCT_ID       0x0278
#define INPUT_REPORT_SIZE 1
#define VENDOR_PAGE_ID   0x12

/* === Key codes === */

#define KEY_NONE  0
#define KEY_ESC   1
#define KEY_RIGHT 2
#define KEY_LEFT  3
#define KEY_DOWN  4
#define KEY_UP    5
#define KEY_SPACE 6
#define KEY_A     7

/* === PlayStation SPI pins === */

#define PIN_MOSI 5   /* P0_5, orange wire  */
#define PIN_MISO 4   /* P0_4, brown wire (needs pull-up) */
#define PIN_SCLK 11  /* P0_11, blue wire   */
#define PIN_CS   6   /* P0_6, yellow wire  */
#define PORT     0

#define DDR_SPI_HW  XMC_USIC1_CH0
#define DDR_CS_PIN  6U
#define DDR_CS_PORT XMC_GPIO_PORT0

/* === Button === */

#define BTN_PORT       XMC_GPIO_PORT0
#define BTN_PIN        12U
#define BTN_CONFIRM_MS 20U
#define BTN_RELEASE_MS 20U

/* === Types === */

typedef struct {
    bool    valid;
    float   height_mm;
    uint8_t zones;
} frame_t;

typedef struct {
    bool up;
    bool down;
    bool left;
    bool right;
    bool circle;
} Controller_State_t;

typedef enum {
    IDLE,
    CALIBRATE,
    RUNNING,
    PAUSED,
    GAME_OVER
} Game_State;

typedef enum {
    BTN_IDLE,
    BTN_PENDING,
    BTN_HELD
} btn_state_t;

/* === USB HID report descriptor === */

static const U8 usb_hid_keyboard_report[] = {
    /* Collection 1: Keyboard (Device -> PC) */
    0x05, 0x01,        /* USAGE_PAGE (Generic Desktop)   */
    0x09, 0x06,        /* USAGE (Keyboard)               */
    0xA1, 0x01,        /* COLLECTION (Application)       */
    0x85, 0x01,        /*   REPORT_ID (1)                */
    0x05, 0x07,        /*   USAGE_PAGE (Keyboard/Keypad) */
    0x09, 0x29,        /*   USAGE (Escape)      -> idx 1 */
    0x09, 0x4F,        /*   USAGE (RightArrow)  -> idx 2 */
    0x09, 0x50,        /*   USAGE (LeftArrow)   -> idx 3 */
    0x09, 0x51,        /*   USAGE (DownArrow)   -> idx 4 */
    0x09, 0x52,        /*   USAGE (UpArrow)     -> idx 5 */
    0x09, 0x2C,        /*   USAGE (SpaceBar)    -> idx 6 */
    0x09, 0x04,        /*   USAGE (A)           -> idx 7 */
    0x15, 0x01,        /*   LOGICAL_MINIMUM (1)          */
    0x25, 0x07,        /*   LOGICAL_MAXIMUM (7)          */
    0x75, 0x08,        /*   REPORT_SIZE (8)              */
    0x95, 0x01,        /*   REPORT_COUNT (1)             */
    0x81, 0x00,        /*   INPUT (Data,Ary,Abs)         */
    0xC0,              /* END_COLLECTION                  */

    /* Collection 2: Vendor data (PC -> Device) */
    0x06, 0x00, 0xFF,  /* USAGE_PAGE (Vendor 0xFF00)     */
    0x09, 0x01,        /* USAGE (Vendor Usage 1)         */
    0xA1, 0x01,        /* COLLECTION (Application)       */
    0x85, 0x02,        /*   REPORT_ID (2)                */
    0x09, 0x02,        /*   USAGE (Vendor Usage 2)       */
    0x15, 0x00,        /*   LOGICAL_MINIMUM (0)          */
    0x26, 0xFF, 0x00,  /*   LOGICAL_MAXIMUM (255)        */
    0x75, 0x08,        /*   REPORT_SIZE (8)              */
    0x95, 0x01,        /*   REPORT_COUNT (1)             */
    0x91, 0x02,        /*   OUTPUT (Data,Var,Abs)        */
    0xC0               /* END_COLLECTION                  */
};

static const USB_DEVICE_INFO device_info = {
    VENDOR_ID,
    PRODUCT_ID,
    "Infineon Technologies",
    "EECS 373 XMC project",
    "12345678"
};

/* === Global state === */

/* Sensor */
static VL53L7CX_Configuration dev;
static VL53L7CX_ResultsData   results;
static bool sensor_fault = false;
static bool sensor_dead  = false;

volatile bool     jump   = false;
volatile bool     crouch = false;
volatile uint32_t sensor_timer = 0;
volatile uint32_t sensor_frame_age_ms = 0;

/* Debugger-watchable */
volatile uint32_t jump_count          = 0;
volatile uint32_t crouch_count        = 0;
volatile float    current_height_mm   = 0.0f;
volatile float    current_baseline_mm = 0.0f;
volatile float    current_dev_mm      = 0.0f;
volatile uint8_t  calibrated_flag     = 0;

/* Game */
static Game_State previous_game_state = -1;
Game_State current_game_state = IDLE;
uint32_t top_scores[3] = {0, 0, 0};
volatile uint32_t lcd_timer  = 0;
volatile uint32_t g_ms       = 0;
volatile bool     poll_ready = false;
volatile uint32_t game_time  = 0;

/* Controller */
Controller_State_t current_controller_state  = {0};
Controller_State_t previous_controller_state = {0};

/* Gesture detection */
static bool     calibrated = false;
static float    baseline   = 0.0f;
static float    cal_buf[CAL_FRAMES];
static uint32_t cal_n      = 0U;
static float    sm_buf[3];
static uint32_t sm_n       = 0U;
static uint32_t invalid_n  = 0U;
static float    z_hist[HIST_LEN];
static uint32_t hist_n     = 0U;
static uint32_t hist_index = 0U;
static uint32_t cooldown     = 0U;
static uint32_t crouch_n     = 0U;
static uint32_t oob_n        = 0U;
static bool     crouched     = false;
static bool     jump_armed   = true;
static uint32_t standup_lock = 0U;

/* Button debounce */
static volatile btn_state_t btn_state = BTN_IDLE;
static volatile uint32_t    btn_t;

/* USB */
static USB_HID_HANDLE hid_instance_handle;
static U8 ep_out_buffer[USB_HS_INT_MAX_PACKET_SIZE] __attribute__((aligned(4)));

/* =========================================================================
 *  Sensor: frame analysis & gesture detection
 * ========================================================================= */

static void analyse_frame(const VL53L7CX_ResultsData *res, frame_t *f)
{
    int16_t d[ZONES];
    uint8_t n = 0U;

    f->valid     = false;
    f->height_mm = 0.0f;
    f->zones     = 0U;

    for (uint8_t z = 0U; z < ZONES; z++) {
        const uint8_t row = (uint8_t)(z / GRID);
        const uint8_t col = (uint8_t)(z % GRID);
        if ((row < ZONE_ROW_FIRST) || (row > ZONE_ROW_LAST) ||
            (col < ZONE_COL_FIRST) || (col > ZONE_COL_LAST)) {
            continue;
        }
        const uint16_t k    = (uint16_t)z * VL53L7CX_NB_TARGET_PER_ZONE;
        const uint8_t  st   = res->target_status[k];
        const int16_t  dist = res->distance_mm[k];

        if (((st == 5U) || (st == 9U)) && (dist > MIN_DIST_MM) && (dist < MAX_DIST_MM)) {
            int16_t i = (int16_t)n;
            while ((i > 0) && (d[i - 1] > dist)) {
                d[i] = d[i - 1];
                i--;
            }
            d[i] = dist;
            n++;
        }
    }

    f->zones = n;
    if (n < MIN_VALID_ZONES) {
        return;
    }
    f->valid = true;
    const uint32_t idx = ((uint32_t)(n - 1U) * HEIGHT_PERCENTILE) / 100U;
    f->height_mm = (float)d[idx];
}

static float smooth_height(float x)
{
#if SMOOTH_MEDIAN3
    sm_buf[2] = sm_buf[1];
    sm_buf[1] = sm_buf[0];
    sm_buf[0] = x;
    if (sm_n < 3U) {
        sm_n++;
        return x;
    }
    float a = sm_buf[0], b = sm_buf[1], c = sm_buf[2], t;
    if (a > b) { t = a; a = b; b = t; }
    if (b > c) { t = b; b = c; c = t; }
    if (a > b) { t = a; a = b; b = t; }
    return b;
#else
    return x;
#endif
}

static void hist_push(float z)
{
    z_hist[hist_index] = z;
    hist_index = (hist_index + 1U) % HIST_LEN;
    if (hist_n < HIST_LEN) {
        hist_n++;
    }
}

static void calibrate_restart(void)
{
    calibrated          = false;
    calibrated_flag     = 0U;
    hist_n              = 0U;
    cooldown            = 0U;
    crouch_n            = 0U;
    oob_n               = 0U;
    crouched            = false;
    jump_armed          = true;
    standup_lock        = 0U;
    current_baseline_mm = 0.0f;
    current_dev_mm      = 0.0f;
    cal_n               = 0U;
    sm_n                = 0U;
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
    printf("Calibrating - stand upright and hold still...\n");
}

static void gesture_update(const frame_t *f)
{
    if (!f->valid) {
        if ((invalid_n < LOST_FRAMES_MAX) && (++invalid_n >= LOST_FRAMES_MAX)) {
            printf("Lost ground reading - recalibrating\n");
            calibrate_restart();
        }
        return;
    }
    invalid_n = 0U;

    const float h_raw = f->height_mm;
    const float h     = smooth_height(h_raw);
    current_height_mm = h;

    /* Calibration phase */
    if (!calibrated) {
        cal_buf[cal_n++] = h;

        if (cal_n >= CAL_FRAMES) {
            for (uint32_t i = 1U; i < cal_n; i++) {
                const float v = cal_buf[i];
                uint32_t j = i;
                while ((j > 0U) && (cal_buf[j - 1U] > v)) {
                    cal_buf[j] = cal_buf[j - 1U];
                    j--;
                }
                cal_buf[j] = v;
            }
            const float med = cal_buf[cal_n / 2U];

            uint32_t steady = 0U;
            for (uint32_t i = 0U; i < cal_n; i++) {
                if (fabsf(cal_buf[i] - med) <= CAL_TOLERANCE_MM) {
                    steady++;
                }
            }

            if ((steady * 100U) >= (cal_n * CAL_MIN_STEADY_PCT)) {
                baseline        = med;
                calibrated      = true;
                calibrated_flag = 1U;
                /* Pre-fill history so jump detector is ready immediately */
                for (uint32_t i = 0U; i < HIST_LEN; i++) { z_hist[i] = baseline; }
                hist_n     = HIST_LEN;
                hist_index = 0U;
                current_baseline_mm = baseline;
                XMC_GPIO_SetOutputLow(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
                XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
                printf("Calibrated: standing height = %d mm. Ready!\n", (int)baseline);
            } else {
                printf("Calibration: too much movement (%u%% steady), retrying...\n",
                       (unsigned)((steady * 100U) / cal_n));
                cal_n = 0U;
            }
        }
        return;
    }

    /* Running: gesture detection */
    hist_push(h);

    if (cooldown > 0U) {
        cooldown--;
        if (cooldown == 0U) {
            XMC_GPIO_SetOutputLow(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
        }
    }

    const float dev     = h     - baseline;
    const float dev_raw = h_raw - baseline;
    current_dev_mm = dev;

    /* Crouch / stand-up */
    if (crouched) {
        if (dev > -CROUCH_RELEASE_MM) {
            crouched = false;
            XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
            /* Flush history so the dip can't act as a false pre-jump dip */
            for (uint32_t i = 0U; i < HIST_LEN; i++) { z_hist[i] = h; }
            hist_index = 0U;
        }
    } else if ((cooldown == 0U) && (dev_raw <= -CROUCH_DROP_MM)) {
        crouch_n++;
        if (crouch_n >= CROUCH_CONFIRM_FRAMES) {
            crouched = true;
            crouch_n = 0U;
            NVIC_SetPendingIRQ(CROUCH_IRQn);
        }
    } else if (dev_raw > -(CROUCH_DROP_MM * 0.5f)) {
        crouch_n = 0U;
    }

    /* Track recent crouch so stand-up doesn't read as a jump */
    if (crouched) {
        standup_lock = STANDUP_LOCKOUT_FRAMES;
    } else if (standup_lock > 0U) {
        standup_lock--;
    }

    /* Re-arm jump detector */
    if ((!jump_armed) && (cooldown == 0U)) {
        jump_armed = true;
    }

    /* Jump: rise from the dip (lowest point in lookback window) */
    if (jump_armed && (cooldown == 0U) && (hist_n >= HIST_LEN)) {
        float lo = z_hist[hist_index];
        for (uint32_t i = 1U; i < HIST_LEN; i++) {
            float value = z_hist[(hist_index + i) % HIST_LEN];
            if (value < lo) {
                lo = value;
            }
        }

        const float above_needed = (standup_lock > 0U) ? JUMP_ABOVE_BASE_AFTER_CROUCH_MM
                                                        : JUMP_ABOVE_BASE_MM;

        if (((h_raw - lo) >= JUMP_RISE_MM) && ((h_raw - baseline) >= above_needed)) {
            NVIC_SetPendingIRQ(JUMP_IRQn);
            jump_armed = false;
            cooldown   = JUMP_COOLDOWN_FRAMES;
            crouch_n   = 0U;
            standup_lock = 0U;
            if (crouched) {
                crouched = false;
                XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
            }
        }
    }

    /* Baseline drift (frozen while crouched / mid-jump) */
    if ((!crouched) && jump_armed && (cooldown == 0U) && (standup_lock == 0U)) {
        if (fabsf(dev) < DEADBAND_MM) {
            baseline += BASELINE_ALPHA * dev;
            oob_n = 0U;
        } else {
            oob_n++;
            if (oob_n >= RESEED_FRAMES) {
                baseline = h;
                oob_n = 0U;
            }
        }
    }
    current_baseline_mm = baseline;
}

#if PRINT_GRID
static void print_grid(const VL53L7CX_ResultsData *res)
{
    for (uint8_t r = 0U; r < GRID; r++) {
        for (uint8_t c = 0U; c < GRID; c++) {
            printf("%5d", (int)res->distance_mm[(r * GRID + c) * VL53L7CX_NB_TARGET_PER_ZONE]);
        }
        printf("\n");
    }
    printf("\n");
}
#endif

/* =========================================================================
 *  Sensor: I2C communication, init, recovery
 * ========================================================================= */

static bool sensor_call_ok(uint8_t status)
{
    return (status == VL53L7CX_STATUS_OK) &&
           (VL53L7CX_Platform_HasError() == 0U);
}

static bool sensor_initialize(void)
{
    uint8_t status;
    uint8_t is_alive = 0U;
    uint8_t ready = 0U;

    (void)VL53L7CX_Platform_BusRecover();
    (void)vl53l7cx_stop_ranging(&dev);
    (void)VL53L7CX_Reset_Sensor(&dev.platform);

    VL53L7CX_Platform_ClearError();
    status = vl53l7cx_is_alive(&dev, &is_alive);
    if (!sensor_call_ok(status) || (is_alive == 0U)) {
        printf("VL53L7CX probe failed (status %u, alive %u)\n", status, is_alive);
        return false;
    }

    VL53L7CX_Platform_ClearError();
    status = vl53l7cx_init(&dev);
    if (!sensor_call_ok(status)) {
        printf("VL53L7CX init failed: %u\n", status);
        return false;
    }

    VL53L7CX_Platform_ClearError();
    status = vl53l7cx_set_resolution(&dev, GRID_RES);
    if (!sensor_call_ok(status)) {
        printf("VL53L7CX resolution setup failed: %u\n", status);
        return false;
    }

    VL53L7CX_Platform_ClearError();
    status = vl53l7cx_set_ranging_frequency_hz(&dev, RANGING_HZ);
    if (!sensor_call_ok(status)) {
        printf("VL53L7CX frequency setup failed: %u\n", status);
        return false;
    }

    VL53L7CX_Platform_ClearError();
    status = vl53l7cx_start_ranging(&dev);
    if (!sensor_call_ok(status)) {
        printf("VL53L7CX start-ranging failed: %u\n", status);
        return false;
    }

    for (uint32_t tries = 0U; tries < 1000U; tries++) {
        ready = 0U;
        VL53L7CX_Platform_ClearError();
        status = vl53l7cx_check_data_ready(&dev, &ready);
        if (!sensor_call_ok(status)) {
            printf("VL53L7CX ready check failed: %u\n", status);
            return false;
        }
        if (ready != 0U) {
            sensor_frame_age_ms = 0U;
            printf("VL53L7CX ready\n");
            return true;
        }
        XMC_Delay(1U);
    }

    printf("VL53L7CX first frame timed out\n");
    VL53L7CX_Platform_ClearError();
    (void)vl53l7cx_stop_ranging(&dev);
    return false;
}

static void recover_sensor(void)
{
    printf("Sensor fault: attempting recovery\n");
    for (uint32_t attempt = 0U; attempt < SENSOR_RECOVER_MAX_TRIES; attempt++) {
        printf("Recovery attempt %u/%u\n",
               (unsigned)(attempt + 1U), (unsigned)SENSOR_RECOVER_MAX_TRIES);
        if (sensor_initialize()) {
            sensor_fault = false;
            sensor_frame_age_ms = 0U;
            sensor_timer = 0U;
            current_game_state = CALIBRATE;
            printf("Sensor recovered; recalibrating\n");
            return;
        }
        XMC_Delay(SENSOR_RECOVER_DELAY_MS);
    }
    sensor_dead = true;
    printf("Sensor unrecoverable after %u attempts — power cycle required\n",
           (unsigned)SENSOR_RECOVER_MAX_TRIES);
}

static bool read_sensor(void)
{
    static uint8_t s_err_count = 0U;
    uint8_t ready = 0U;
    uint8_t status;

    VL53L7CX_Platform_ClearError();
    status = vl53l7cx_check_data_ready(&dev, &ready);
    if (!sensor_call_ok(status)) {
        printf("VL53L7CX ready check error: %u (streak %u)\n", status, (unsigned)(s_err_count + 1U));
        if (++s_err_count >= 3U) {
            s_err_count = 0U;
            return false;
        }
        return true;
    }
    s_err_count = 0U;

    if (ready != 0U) {
        frame_t f;
        VL53L7CX_Platform_ClearError();
        status = vl53l7cx_get_ranging_data(&dev, &results);
        if (!sensor_call_ok(status)) {
            printf("VL53L7CX ranging data error: %u\n", status);
            return false;
        }

        sensor_frame_age_ms = 0U;
        analyse_frame(&results, &f);
        gesture_update(&f);

        #if PRINT_GRID
            print_grid(&results);
        #endif
        #if PRINT_STATUS
            printf("valid=%u zones=%u h=%d base=%d dev=%d\n",
                    (unsigned)f.valid, (unsigned)f.zones, (int)current_height_mm,
                    (int)current_baseline_mm, (int)current_dev_mm);
        #endif
    } else if (sensor_frame_age_ms >= SENSOR_FRAME_TIMEOUT_MS) {
        printf("VL53L7CX frame timeout\n");
        return false;
    }

    return true;
}

/* =========================================================================
 *  Button debounce
 * ========================================================================= */

bool button_pressed_func(void)
{
    if (btn_state == BTN_IDLE) return false;

    uint32_t now = g_ms;
    bool low = (XMC_GPIO_GetInput(BTN_PORT, BTN_PIN) == 0U);

    if (btn_state == BTN_PENDING) {
        if ((now - btn_t) >= BTN_CONFIRM_MS) {
            if (low) {
                btn_state = BTN_HELD;
                btn_t = now;
                return true;
            }
            btn_state = BTN_IDLE;
        }
    } else {
        if (low) {
            btn_t = now;
        } else if ((now - btn_t) >= BTN_RELEASE_MS) {
            btn_state = BTN_IDLE;
        }
    }
    return false;
}

/* =========================================================================
 *  PlayStation controller (SPI)
 * ========================================================================= */

static uint8_t spi_transfer_byte(uint8_t tx_byte)
{
    XMC_SPI_CH_ClearStatusFlag(DDR_SPI_HW,
        XMC_SPI_CH_STATUS_FLAG_RECEIVE_INDICATION |
        XMC_SPI_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION);

    XMC_SPI_CH_Transmit(DDR_SPI_HW, tx_byte, XMC_SPI_CH_MODE_STANDARD);

    while ((XMC_SPI_CH_GetStatusFlag(DDR_SPI_HW) &
           (XMC_SPI_CH_STATUS_FLAG_RECEIVE_INDICATION |
            XMC_SPI_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION)) == 0U);

    return (uint8_t)XMC_SPI_CH_GetReceivedData(DDR_SPI_HW);
}

void read_controller(Controller_State_t *state)
{
    const uint8_t tx_poll[5] = {0x01, 0x42, 0x00, 0x00, 0x00};
    uint8_t rx_data[5] = {0};

    XMC_GPIO_SetOutputLow(DDR_CS_PORT, DDR_CS_PIN);
    for (int i = 0; i < 5; i++) {
        rx_data[i] = spi_transfer_byte(tx_poll[i]);
    }
    XMC_GPIO_SetOutputHigh(DDR_CS_PORT, DDR_CS_PIN);

    if ((rx_data[1] == 0x41) && rx_data[2] == 0x5A) {
        uint8_t dpad_byte = ~rx_data[3];
        uint8_t face_byte = ~rx_data[4];

        state->up     = (dpad_byte & (1U << 4)) != 0U;
        state->right  = (dpad_byte & (1U << 5)) != 0U;
        state->down   = (dpad_byte & (1U << 6)) != 0U;
        state->left   = (dpad_byte & (1U << 7)) != 0U;
        state->circle = (face_byte & (1U << 5)) != 0U;
    }
}

/* =========================================================================
 *  USB HID
 * ========================================================================= */

static void usbd_hid_init(void)
{
    USB_HID_INIT_DATA hid_init_data;
    memset(&hid_init_data, 0, sizeof(hid_init_data));

    hid_init_data.EPIn  = USBD_AddEP(1, USB_TRANSFER_TYPE_INT, USB_HS_INT_MAX_PACKET_SIZE, NULL, 0);
    hid_init_data.EPOut = USBD_AddEP(0, USB_TRANSFER_TYPE_INT, USB_HS_INT_MAX_PACKET_SIZE,
                                     ep_out_buffer, sizeof(ep_out_buffer));
    hid_init_data.pReport        = usb_hid_keyboard_report;
    hid_init_data.NumBytesReport = sizeof(usb_hid_keyboard_report);

    hid_instance_handle = USBD_HID_Add(&hid_init_data);
}

static void send_single_key(uint8_t key_index)
{
    uint8_t report[2];
    report[0] = 0x01;
    report[1] = key_index;

    while ((USBD_GetState() & USB_STAT_CONFIGURED) != USB_STAT_CONFIGURED) {
        printf("Waiting for connection...\r\n");
    }

    USBD_HID_Write(hid_instance_handle, &report, sizeof(report), 0);
    report[1] = KEY_NONE;
    USBD_HID_Write(hid_instance_handle, &report, sizeof(report), 0);
}

static void usbd_hid_keyboard_task(uint8_t key)
{
    send_single_key(key);
}

static void check_usb_receive(void)
{
    static uint8_t rx_buf[64];
    int num_bytes = USBD_HID_Read(hid_instance_handle, rx_buf, sizeof(rx_buf), 5);

    if (num_bytes >= 2 && rx_buf[0] == 0x02 && rx_buf[1] == 'G') {
        current_game_state = GAME_OVER;
        printf("Game Over received from PC!\r\n");
    }
}

/* =========================================================================
 *  LCD display
 * ========================================================================= */

void update_display(uint32_t time, uint32_t *top_scores)
{
    bool state_changed = (current_game_state != previous_game_state);
    previous_game_state = current_game_state;

    if (current_game_state == IDLE && state_changed) {
        fillScreen(color565(255, 255, 255));
        ILI9488_printText("Subway Surfers!", 5, 5, color565(0,0,0), color565(255,255,255), 5);
        ILI9488_printText("Top 3 Scores:", 5, 65, color565(0,0,0), color565(255,255,255), 4);
        ILI9488_printText("Press button to play!", 5, 265, color565(0,0,0), color565(255,255,255), 3);

        for (int i = 0; i < 3; i++) {
            char line_buffer[24];
            snprintf(line_buffer, sizeof(line_buffer), "%d. %lu", i + 1, (unsigned long)top_scores[i]);
            ILI9488_printText(line_buffer, 5, 105 + (i * 25), color565(0,0,0), 0xFFFF, 3);
        }
    } else if (current_game_state == CALIBRATE) {
        fillScreen(color565(255, 255, 255));
        if (calibrated) {
            ILI9488_printText("3", 150, 130, color565(255,0,0), color565(255,255,255), 8);
            XMC_Delay(1000);
            ILI9488_printText("2", 150, 130, color565(255,0,0), color565(255,255,255), 8);
            XMC_Delay(1000);
            ILI9488_printText("1", 150, 130, color565(255,0,0), color565(255,255,255), 8);
            XMC_Delay(1000);
            fillScreen(color565(255, 255, 255));
            ILI9488_printText("GAME START!", 50, 130, color565(255,0,0), color565(255,255,255), 5);
        } else {
            ILI9488_printText("Calibrating...", 40, 130, color565(255,0,0), color565(255,255,255), 5);
        }
    } else if (current_game_state == RUNNING) {
        if (state_changed) {
            fillScreen(color565(255, 240, 255));
            ILI9488_printText("..GAME IN PROGRESS..", 5, 90,
                              color565(200,0,200), color565(255,240,255), 4);
        }
        char time_buffer[24];
        snprintf(time_buffer, sizeof(time_buffer), "Time: %lu   ", (unsigned long)time);
        ILI9488_printText(time_buffer, 120, 150, color565(200,0,200), color565(255,240,255), 3);
    } else if (current_game_state == PAUSED && state_changed) {
        fillScreen(color565(255, 0, 0));
        if (sensor_fault) {
            ILI9488_printText("SENSOR ERROR", 55, 110, color565(255,255,255), color565(255,0,0), 4);
            ILI9488_printText("RECOVERING...", 55, 170, color565(255,255,255), color565(255,0,0), 3);
        } else {
            ILI9488_printText("PAUSED", 140, 130, color565(255,255,255), color565(255,0,0), 5);
        }
    } else if (current_game_state == GAME_OVER && state_changed) {
        fillScreen(color565(0, 0, 0));
        ILI9488_printText("GAME OVER", 60, 130, color565(255,255,255), color565(0,0,0), 6);
        ILI9488_printText("Your score was: ", 60, 195, color565(255,255,255), color565(0,0,0), 4);

        char time_elapsed[16];
        snprintf(time_elapsed, sizeof(time_elapsed), "%lu", time);
        ILI9488_printText(time_elapsed, 90, 250, color565(0,0,0), color565(255,255,255), 6);

        bool high_score = false;
        bool top_three = false;
        for (int i = 0; i < 3; i++) {
            if (time > top_scores[i]) {
                if (i == 0) {
                    high_score = true;
                    top_scores[2] = top_scores[1];
                    top_scores[1] = top_scores[0];
                } else if (i == 1) {
                    top_three = true;
                    top_scores[2] = top_scores[1];
                }
                top_scores[i] = time;
                break;
            }
        }

        XMC_Delay(5000);
        if (high_score) {
            fillScreen(0xFFFF);
            ILI9488_printText("HIGH SCORE!!!", 130, 250, color565(0,0,0), 0xFFFF, 4);
        } else if (top_three) {
            fillScreen(color565(100, 50, 100));
            ILI9488_printText("LEADERBOARD!", 130, 250, color565(0,0,0), 0xFFFF, 4);
        }
        XMC_Delay(2000);

        current_game_state = IDLE;
        game_time = 0;
    }
}

/* =========================================================================
 *  Interrupt handlers
 * ========================================================================= */

void SysTick_Handler(void)
{
    g_ms++;
    if (current_game_state == RUNNING) {
        lcd_timer++;
        sensor_timer++;
    }
    if (((current_game_state == RUNNING) || (current_game_state == CALIBRATE)) &&
        (sensor_frame_age_ms < SENSOR_FRAME_TIMEOUT_MS)) {
        sensor_frame_age_ms++;
    }
    poll_ready = true;
}

void ERU0_1_IRQHandler(void)
{
    NVIC_ClearPendingIRQ(ERU0_1_IRQn);
    if (btn_state == BTN_IDLE) {
        btn_t = g_ms;
        btn_state = BTN_PENDING;
    }
}

void ERU1_0_IRQHandler(void)
{
    jump = true;
    jump_count++;
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
}

void ERU1_1_IRQHandler(void)
{
    crouch = true;
    crouch_count++;
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
}

static void gesture_irq_init(void)
{
    NVIC_SetPriority(JUMP_IRQn, JUMP_IRQ_PRIORITY);
    NVIC_SetPriority(CROUCH_IRQn, CROUCH_IRQ_PRIORITY);
    NVIC_ClearPendingIRQ(JUMP_IRQn);
    NVIC_ClearPendingIRQ(CROUCH_IRQn);
    NVIC_EnableIRQ(JUMP_IRQn);
    NVIC_EnableIRQ(CROUCH_IRQn);
}

/* =========================================================================
 *  main
 * ========================================================================= */

int main(void)
{
    cy_rslt_t result = cybsp_init();
    if (result != CY_RSLT_SUCCESS) {
        CY_ASSERT(0);
    }
    SystemCoreClockUpdate();
    __enable_irq();

    NVIC_SetPriority(ERU0_1_IRQn, 3);
    NVIC_EnableIRQ(ERU0_1_IRQn);
    gesture_irq_init();

    cy_retarget_io_init(CYBSP_DEBUG_UART_HW);

    /* Sensor */
    dev.platform.address = 0x52;
    while (!sensor_initialize()) {
        printf("VL53L7CX initialization failed; retrying\n");
        XMC_Delay(500U);
    }

    /* LCD */
    ILI9488_Init();
    printf("LCD initialized\n");
    setRotation(3);
    fillScreen(0xFFFF);
    ILI9488_printText("EECS 373:", 5, 5, color565(0,0,0), 0xFFFF, 2);
    ILI9488_printText("Subway Surfers", 30, 130, color565(0,0,0), 0xFFFF, 5);

    /* USB */
    printf("\x1b[2J\x1b[;H");
    printf("*********************************************************************\r\n"
           "\t\temUSB Device: HID generic application\r\n"
           "*********************************************************************\r\n\n");
    USBD_Init();
    printf("APP_LOG: Initialization of USB Device successful\r\n\n");
    usbd_hid_init();
    printf("APP_LOG: End Point initialization done\r\n\n");
    USBD_SetDeviceInfo(&device_info);
    printf("APP_LOG: Configured the device information for enumeration\r\n\n");
    USBD_Start();
    printf("\nAPP_LOG: USB device stack started\n\n");

    SysTick_Config(SystemCoreClock / 1000U);

    /* Main loop */
    while (1) {
        if (sensor_fault && !sensor_dead) {
            recover_sensor();
        }

        if (current_game_state == IDLE) {
            update_display(0, top_scores);
        }

        if (button_pressed_func()) {
            if (current_game_state == IDLE) {
                current_game_state = CALIBRATE;
                update_display(0, top_scores);
            } else if (current_game_state == RUNNING) {
                printf("\nSPACE: power-up\n\n");
                usbd_hid_keyboard_task(KEY_SPACE);
            } else if ((current_game_state == PAUSED) && !sensor_fault && !sensor_dead) {
                current_game_state = RUNNING;
                printf("\nSPACE: resuming game\n\n");
                usbd_hid_keyboard_task(KEY_SPACE);
            }
        }

        if (current_game_state == CALIBRATE) {
            update_display(0, top_scores);
            calibrate_restart();
            while (!calibrated) {
                if (!read_sensor()) {
                    sensor_fault = true;
                    current_game_state = PAUSED;
                    update_display(0, top_scores);
                    break;
                }
            }
            if (sensor_fault) {
                continue;
            }
            printf("Calibration successful");
            printf("\nSPACE: game to begin\n\n");
            usbd_hid_keyboard_task(KEY_SPACE);
            current_game_state = RUNNING;
        }

        if (current_game_state == RUNNING && lcd_timer >= 960) {
            printf("UPDATING DISPLAY\n\n");
            check_usb_receive();
            update_display(game_time, top_scores);
            lcd_timer = 0;
            game_time++;
        }

        if (poll_ready && current_game_state == RUNNING) {
            poll_ready = false;
            read_controller(&current_controller_state);

            if (sensor_timer >= SENSOR_POLL_INTERVAL_MS) {
                sensor_timer = 0;
                if (!read_sensor()) {
                    sensor_fault = true;
                    current_game_state = PAUSED;
                    jump = false;
                    crouch = false;
                    usbd_hid_keyboard_task(KEY_ESC);
                    update_display(0, top_scores);
                    continue;
                }
            }

            if (jump) {
                jump = false;
                printf("\nUP\n\n");
                usbd_hid_keyboard_task(KEY_UP);
            }
            if (crouch) {
                crouch = false;
                printf("\nDOWN\n\n");
                usbd_hid_keyboard_task(KEY_DOWN);
            }
            if (current_controller_state.left && !previous_controller_state.left) {
                printf("\nLEFT\n\n");
                usbd_hid_keyboard_task(KEY_LEFT);
            }
            if (current_controller_state.right && !previous_controller_state.right) {
                printf("\nRIGHT\n\n");
                usbd_hid_keyboard_task(KEY_RIGHT);
            }
            if (current_controller_state.circle && !previous_controller_state.circle) {
                printf("\nPAUSE\n\n");
                usbd_hid_keyboard_task(KEY_ESC);
                current_game_state = PAUSED;
                update_display(0, top_scores);
                current_controller_state.circle = false;
            }
            previous_controller_state = current_controller_state;
        }
    }
}
