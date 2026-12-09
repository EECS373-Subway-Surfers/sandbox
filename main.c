/***********************************************************************************
 * File Name:   main.c
 *
 * Description: This is the source code for the USB HID generic code example 
 *              application using emUSB device stack for ModusToolbox.
 *
 * Related Document: See README.md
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

/* MTB Header file includes*/
#include "cybsp.h"
#include "cy_utils.h"
#include "cy_retarget_io.h"

/* standard libraries */
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* ToF sensor libraries */
#include "vl53l7cx_api.h"

#ifndef VL53L7CX_NB_TARGET_PER_ZONE
#define VL53L7CX_NB_TARGET_PER_ZONE 1U
#endif

/* SPI headers for SysTick polling */
#include "xmc_spi.h"
#include "xmc_gpio.h"
#include "xmc_common.h"

/* emUSB-Device header file includes */
#include "USB.h"
#include "USB_HID.h"

/* LCD header file includes */
#include "ili9488.h"

/* ----------------- STARTING DEFINITIONS FOR TOF SENSOR -------------------------- */

/* ============================== TUNING =================================== */
/* ---- Output options ---------------------------------------------------- */
#define PRINT_GRID      0   /* 1 = print the distance grid every frame (mm).
                               Detection keeps running while this is on.
                               Set to 0 for a clean JUMP/CROUCH-only console. */
#define PRINT_STATUS    0   /* 1 = print one line per frame: height, baseline,
                               deviation. VERY useful when tuning thresholds.
                               Keep OFF during gameplay: ~4ms of blocking UART
                               per frame eats most of the 16.7ms budget.       */

/* ---- Sensor mode ------------------------------------------------------- */
/* 8x8 @ 15 Hz = more detail, slower.  4x4 @ 60 Hz = much better for catching
 * fast jumps (a jump in the air is only ~0.4-0.5 s = ~6 frames at 15 Hz, but
 * ~25 frames at 60 Hz). If you use 4x4, set PRINT_GRID to 0 (the UART can't
 * print that fast). All timings below are in ms, so they adapt automatically. */
#define USE_4X4         0

/* ---- Which zones count ------------------------------------------------- */
#define MIN_DIST_MM         150   /* ignore readings closer than this           */
#define MAX_DIST_MM         4000  /* ignore readings farther than this          */
#define MIN_VALID_ZONES     (ZONES * 3U) / 8U    /* need at least this many good zones in a
                                     frame or frame is skipped. Lower it if
                                     you get lots of "no ground" on dark floors */

#define ZONE_ROW_FIRST      0U
#define ZONE_ROW_LAST       (GRID - 1U)
#define ZONE_COL_FIRST      0U
#define ZONE_COL_LAST       (GRID - 1U)

#define HEIGHT_PERCENTILE   70U
#define SMOOTH_MEDIAN3      1     /* 1 = median-of-3 over time */

/* ---- Calibration ------------------------------------------------------- */
#define CAL_MS              2000  /* stand still this long at start-up. Both LEDs
                                     are ON while calibrating, OFF when ready.   */
#define CAL_TOLERANCE_MM    120.0f /* a sample is "steady" if within this of the
                                      median of the calibration window           */
#define CAL_MIN_STEADY_PCT  70U   /* % of samples that must be steady, else retry.
                                     Lower it if calibration keeps failing.      */
#define LOST_MS             2000  /* no valid ground for this long -> recalibrate
                                     (also happens if the sensor is covered or
                                     closer than MIN_DIST_MM to something)       */
/* ---- Crouch ------------------------------------------------------------ */
#define CROUCH_DROP_MM      60.0f /* how far BELOW standing counts as a crouch.
                                    Too many false crouches -> raise.
                                      Crouches not detected   -> lower.          */
#define CROUCH_RELEASE_MM   50.0f /* back within this of standing = stood up    */
#define CROUCH_CONFIRM_MS   40    /* must stay low this long. Raise this if the
                                      dip BEFORE a jump gets reported as a crouch */

/* ---- Jump -------------------------------------------------------------- */
#define JUMP_LOOKBACK_MS    300    /* window used to find the pre-jump dip.
                                      Longer = catches slower wind-ups.          */
#define JUMP_RISE_MM        50.0f /* rise from the lowest point (the dip) in the
                                      window up to now. Jumps missed -> lower.
                                      False jumps -> raise.                       */
#define JUMP_ABOVE_BASE_MM  45.0f  /* must also end this far ABOVE standing height.
                                      Small hops missed -> lower this first.
                                      Random false jumps while walking -> raise.  */
#define JUMP_ABOVE_BASE_AFTER_CROUCH_MM 70.0f
                                   /* Standing up from a crouch usually
                                      overshoots your calibrated height a little, so
                                      this stops it counting as a jump. A real jump
                                      out of a crouch still clears it.
                                      Stand-up still reads as JUMP -> raise this.
                                      Jumps from a crouch missed   -> lower this.  */
#define STANDUP_LOCKOUT_MS  300    /* how long the stricter rule above stays active
                                      after you stand up from a crouch            */
#define JUMP_COOLDOWN_MS    500    /* ignore everything after a jump so the landing
                                      squat is not reported as a crouch           */

/* ---- Baseline drift ---------------------------------------------------- */
#define DEADBAND_MM         80.0f  /* baseline only adapts while within this of itself */
#define BASELINE_ALPHA      0.02f  /* adaptation speed (0 = never adapt)         */
#define RESEED_MS           3000   /* stuck outside the deadband this long (not
                                      crouched) -> accept the new height as the
                                      baseline (e.g. you stepped onto something)  */

/* ==================== end of tuning ========================= */
/* ==================== beginning sensor code ========================= */
#if USE_4X4
  #define GRID        4U
  #define GRID_RES    VL53L7CX_RESOLUTION_4X4
  #define RANGING_HZ  60U
#else
  #define GRID        8U
  #define GRID_RES    VL53L7CX_RESOLUTION_8X8
  #define RANGING_HZ  15U
#endif

#define ZONES  (GRID * GRID)

/* Convert milliseconds to a number of frames (rounded up) */
#define MS_TO_FRAMES(ms)   ((uint32_t)(((uint32_t)(ms) * RANGING_HZ + 999U) / 1000U))

#define CAL_FRAMES           MS_TO_FRAMES(CAL_MS)
#define LOST_FRAMES_MAX      MS_TO_FRAMES(LOST_MS)
#define CROUCH_CONFIRM_FRAMES MS_TO_FRAMES(CROUCH_CONFIRM_MS)
#define JUMP_LOOKBACK_FRAMES MS_TO_FRAMES(JUMP_LOOKBACK_MS)
#define JUMP_COOLDOWN_FRAMES MS_TO_FRAMES(JUMP_COOLDOWN_MS)
#define STANDUP_LOCKOUT_FRAMES MS_TO_FRAMES(STANDUP_LOCKOUT_MS)
#define RESEED_FRAMES        MS_TO_FRAMES(RESEED_MS)
#define HIST_LEN             (JUMP_LOOKBACK_FRAMES + 1U)

/*
 * Software-triggered interrupts: the detection code "fires" an otherwise
 * unused NVIC line with NVIC_SetPendingIRQ(); the handler sets the flag.
 */
#define JUMP_IRQn               ERU1_0_IRQn
#define CROUCH_IRQn             ERU1_1_IRQn
#define JUMP_IRQ_PRIORITY       10U
#define CROUCH_IRQ_PRIORITY     10U
#define SENSOR_POLL_INTERVAL_MS   10U
#define SENSOR_FRAME_TIMEOUT_MS   1000U
#define SENSOR_RECOVER_MAX_TRIES  15U
#define SENSOR_RECOVER_DELAY_MS   2000U

/* Flags set by the interrupts, cleared by application code */
volatile bool jump   = false;
volatile bool crouch = false;
volatile uint32_t sensor_timer = 0;
volatile uint32_t sensor_frame_age_ms = 0;

/* Globals you can watch live in the debugger */
volatile uint32_t jump_count          = 0;
volatile uint32_t crouch_count        = 0;
volatile float    current_height_mm   = 0.0f;  /* median distance to ground this frame */
volatile float    current_baseline_mm = 0.0f;  /* calibrated standing height           */
volatile float    current_dev_mm      = 0.0f;  /* height - baseline (+ up, - down)     */
volatile uint8_t  calibrated_flag     = 0;

static VL53L7CX_Configuration dev;
static VL53L7CX_ResultsData   results;
static bool sensor_fault = false;
static bool sensor_dead  = false;   /* set after all recovery attempts exhausted */
/* ==================== end defs sensor code ========================= */

/* ----------------- ENDING DEFINITIONS FOR TOF SENSOR -------------------------- */

/***********************************************************************************
 *       Defines configurable
 **********************************************************************************/
#define VENDOR_ID           0x058B  /* For Infineon Technologies */
#define PRODUCT_ID          0x0278  /* Procured PID for HID Generic device */

#define INPUT_REPORT_SIZE   1      /* Defines the input (device -> host) report size */
#define VENDOR_PAGE_ID      0x12    /* Defines the vendor specific page that */
                                    /* shall be used, allowed values 0x00 - 0xff */
                                    /* This value must be identical to HOST application */

// ============================================================================
// Hardware Pin Definitions
// ============================================================================
#define PIN_MOSI  5  // P0_5 PlayStation Command (Orange)
#define PIN_MISO  4  // P0_4 PlayStation Data (Brown) - Needs 1k-4.7k pull-up to 3.3V
#define PIN_SCLK  11  // P0_11 PlayStation Clock (Blue)
#define PIN_CS    6  // P0_6 PlayStation Attention / ATT (Yellow)
#define PORT      0

// ============================================================================
// USB key definitions
// ============================================================================
#define KEY_NONE    0
#define KEY_ESC     1
#define KEY_RIGHT   2
#define KEY_LEFT    3
#define KEY_DOWN    4
#define KEY_UP      5
#define KEY_SPACE   6
#define KEY_A       7 //for debugging purposes

// ============================================================================
// XMC channel/pins
// ============================================================================

#define DDR_SPI_HW  XMC_USIC1_CH0
#define DDR_CS_PIN 6U
#define DDR_CS_PORT XMC_GPIO_PORT0

// ============================================================================
// Data Structures & Globals
// ============================================================================

/* Information that are used during enumeration  */
static const USB_DEVICE_INFO device_info = {
    VENDOR_ID,                              /* VendorId */
    PRODUCT_ID,                             /* ProductId */
    "Infineon Technologies",                /* VendorName */
    "EECS 373 XMC project",     /* ProductName */
    "12345678"                              /* SerialNumber */
};
static USB_HID_HANDLE       hid_instance_handle;

// DDR pad state
typedef struct {
    // Primary DDR Arrows (Mapped to PlayStation D-Pad)
    bool up;
    bool down;
    bool left;
    bool right;
    bool circle; //to pause game; upper-right corner of ddr pad
} Controller_State_t;

// Game_State
typedef enum {
    IDLE,
    CALIBRATE,
    RUNNING,
    PAUSED,
    GAME_OVER
} Game_State;

/* Initialize */
static Game_State previous_game_state = -1;
Game_State current_game_state = IDLE;
uint32_t top_scores[3] = {0, 0, 0};

volatile uint32_t lcd_timer = 0;
volatile uint32_t g_ms = 0;
volatile bool poll_ready = false;
volatile bool  button_pressed = false;
volatile bool is_calibrated = false; //TODO: implement w/ToF logic
volatile uint32_t game_time = 0;

// controller states
Controller_State_t current_controller_state = {0};
Controller_State_t previous_controller_state = {0};

/* ==================== begin functions sensor code ========================= */

/* ---- Step 1: reduce the frame to a single "height above ground" ------- */
typedef struct {
    bool  valid;
    float height_mm;   /* percentile distance of valid zones */
    uint8_t zones;     /* how many zones were valid      */
} frame_t;
static void analyse_frame(const VL53L7CX_ResultsData *res, frame_t *f)
{
    int16_t d[ZONES];
    uint8_t n = 0U;

    f->valid = false;
    f->height_mm = 0.0f;
    f->zones = 0U;

    for (uint8_t z = 0U; z < ZONES; z++) {
        const uint8_t row = (uint8_t)(z / GRID);
        const uint8_t col = (uint8_t)(z % GRID);
        if ((row < ZONE_ROW_FIRST) || (row > ZONE_ROW_LAST) ||
            (col < ZONE_COL_FIRST) || (col > ZONE_COL_LAST)) {
            continue;                      /* zone masked out */
        }
        const uint16_t k  = (uint16_t)z * VL53L7CX_NB_TARGET_PER_ZONE;
        const uint8_t  st = res->target_status[k];
        const int16_t  dist = res->distance_mm[k];

        /* status 5 and 9 = good measurement */
        if (((st == 5U) || (st == 9U)) && (dist > MIN_DIST_MM) && (dist < MAX_DIST_MM)) {
            /* insertion sort so d[] stays ordered; median is d[n/2] */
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


/* ---- Step 2: calibration + gesture state machine ----------------------- */
static bool     calibrated = false;
static float    baseline   = 0.0f;
static float    cal_buf[CAL_FRAMES];
static uint32_t cal_n = 0U;
static float    sm_buf[3];
static uint32_t sm_n = 0U;
static uint32_t invalid_n = 0U;

static float    z_hist[HIST_LEN];   /* z_hist[0] = newest */
static uint32_t hist_n = 0U;

static uint32_t cooldown   = 0U;
static uint32_t crouch_n   = 0U;
static uint32_t oob_n      = 0U;
static bool     crouched   = false;
static bool     jump_armed = true;
static uint32_t standup_lock = 0U;   /* >0 = recently crouched, use the stricter jump rule */

static void cal_reset_accumulators(void)
{
    cal_n = 0U;
}

/* Call this any time you want to recalibrate (e.g. from a button handler) */
static void calibrate_restart(void)
{
    calibrated        = false;
    calibrated_flag   = 0U;
    hist_n            = 0U;
    cooldown          = 0U;
    crouch_n          = 0U;
    oob_n             = 0U;
    crouched          = false;
    jump_armed        = true;
    standup_lock      = 0U;
    current_baseline_mm = 0.0f;
    current_dev_mm      = 0.0f;
    cal_reset_accumulators();
    sm_n = 0U;
    /* both LEDs ON = calibrating (easy to see even when the console is busy) */
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
    printf("Calibrating - stand upright and hold still...\n");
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
    return b;                                  /* median of the last 3 frames */
#else
    return x;
#endif
}


static uint32_t hist_index = 0U;

static void hist_push(float z)
{
    z_hist[hist_index] = z;

    hist_index = (hist_index + 1U) % HIST_LEN;

    if (hist_n < HIST_LEN) {
        hist_n++;
    }
}

static void gesture_update(const frame_t *f)
{
    /* ---- lost the ground for a while? start over ---- */
    if (!f->valid) {
        if ((invalid_n < LOST_FRAMES_MAX) && (++invalid_n >= LOST_FRAMES_MAX)) {
            printf("Lost ground reading - recalibrating\n");
            calibrate_restart();
        }
        return;
    }
    invalid_n = 0U;

    const float h_raw = f->height_mm;            /* unsmoothed — used for jump peak detection */
    const float h     = smooth_height(h_raw);   /* smoothed  — used for history, crouch, baseline */
    current_height_mm = h;

    /* ---- calibration phase ---- */
    if (!calibrated) {
        cal_buf[cal_n++] = h;

        if (cal_n >= CAL_FRAMES) {
            /* sort the window (insertion sort) -> median = baseline */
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
                /* Pre-fill history with baseline so jump detector is ready
                 * immediately — without this there is a ~400ms blind spot
                 * after calibration while hist_n fills to HIST_LEN. */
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
                cal_reset_accumulators();
            }
        }
        return;
    }

    /* ---- running ---- */
    hist_push(h);

    if (cooldown > 0U) {
        cooldown--;
        if (cooldown == 0U) {
            XMC_GPIO_SetOutputLow(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
        }
    }

    const float dev     = h     - baseline;   /* smoothed — used for release, baseline adaptation */
    const float dev_raw = h_raw - baseline;   /* unsmoothed — used for fast crouch onset */
    current_dev_mm = dev;

    /* ---- crouch / stand up ---- */
    if (crouched) {
        if (dev > -CROUCH_RELEASE_MM) {
            crouched = false;
            XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
            /* Clear the crouch dip from history so it can't act as a
             * false pre-jump dip after the standup_lock expires. */
            for (uint32_t i = 0U; i < HIST_LEN; i++) { z_hist[i] = h; }
            hist_index = 0U;
        }
    } else if ((cooldown == 0U) && (dev_raw <= -CROUCH_DROP_MM)) {
        crouch_n++;
        if (crouch_n >= CROUCH_CONFIRM_FRAMES) {
            crouched = true;
            crouch_n = 0U;
            NVIC_SetPendingIRQ(CROUCH_IRQn);   /* -> ERU1_1_IRQHandler: crouch = true */
        }
    } else if (dev_raw > -(CROUCH_DROP_MM * 0.5f)) {
        crouch_n = 0U;
    }

    /* ---- remember that we were crouched, so standing up is not a jump ---- */
    if (crouched) {
        standup_lock = STANDUP_LOCKOUT_FRAMES;
    } else if (standup_lock > 0U) {
        standup_lock--;
    }

    /* ---- re-arm the jump detector once you are back near standing ---- */
    if ((!jump_armed) && (cooldown == 0U)) {
        jump_armed = true;
    }

    /* ---- jump: rise from the dip (lowest point in the window) ---- */
    if (jump_armed && (cooldown == 0U) && (hist_n >= HIST_LEN)) {
        float lo = z_hist[hist_index]; /*lowest point before this frame*/

        for (uint32_t i = 1U; i < HIST_LEN; i++) {
            float value = z_hist[(hist_index + i) % HIST_LEN];

            if (value < lo) {
                lo = value;
            }
        }

        const float above_needed = (standup_lock > 0U) ? JUMP_ABOVE_BASE_AFTER_CROUCH_MM
                                                        : JUMP_ABOVE_BASE_MM;

        if (((h_raw - lo) >= JUMP_RISE_MM) && ((h_raw - baseline) >= above_needed)) {
            NVIC_SetPendingIRQ(JUMP_IRQn);     /* -> ERU1_0_IRQHandler: jump = true */
            jump_armed = false;
            cooldown   = JUMP_COOLDOWN_FRAMES;
            crouch_n   = 0U;
            standup_lock = 0U;
            if (crouched) {                    /* jumped out of a crouch */
                crouched = false;
                XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
            }
        }
    }

    /* ---- baseline drift (frozen while crouched / mid-jump) ---- */
    if ((!crouched) && jump_armed && (cooldown == 0U) && (standup_lock == 0U)) {
        if (fabsf(dev) < DEADBAND_MM) {
            baseline += BASELINE_ALPHA * dev;
            oob_n = 0U;
        } else {
            oob_n++;
            if (oob_n >= RESEED_FRAMES) {      /* e.g. stepped onto something */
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
/* ==================== end functions sensor code ========================= */
/* button defines */
#define BTN_PORT XMC_GPIO_PORT0
#define BTN_PIN 12U
#define BTN_CONFIRM_MS 20U
#define BTN_RELEASE_MS 20U
typedef enum {
    BTN_IDLE,
    BTN_PENDING,
    BTN_HELD
} btn_state_t;

static volatile btn_state_t btn_state = BTN_IDLE;
static volatile uint32_t btn_t;

/***********************************************************************************
 *       Forward declarations
 **********************************************************************************/

#ifdef __cplusplus
extern "C" {     /* Make sure we have C-declarations in C++ programs */
#endif
    // USB HID
    static void usbd_hid_init(void);
    static void send_single_key(uint8_t key_index);
    static void usbd_hid_keyboard_task(uint8_t key);
    static void check_usb_receive(void);


    // Playstation Polling
    void SysTick_Handler(void);
    static void read_controller(Controller_State_t *state);

    // LCD 
    void update_display(uint32_t game_time, uint32_t top_scores[3]);

    /* ToF Sensor */
    // int _write(int file, char *ptr, int len)
    static void analyse_frame(const VL53L7CX_ResultsData *res, frame_t *f);
    static void cal_reset_accumulators(void);
    static void calibrate_restart(void);
    static float smooth_height(float x);
    static void hist_push(float z);
    static void gesture_update(const frame_t *f);
    static void print_grid(const VL53L7CX_ResultsData *res);
    static bool sensor_initialize(void);
    static bool read_sensor(void);
    static void recover_sensor(void);


    /* button functions*/
    bool button_pressed_func(void);
#ifdef __cplusplus
}
#endif

/***********************************************************************************
 *
 *       usb_hid_keyboard_report
 *
 * This report is generated according to the HID spec and HID Usage Tables
 * specifications given by the USB implementer's forum on their website. 
 *
 * [HID spec] -          Device Class Definition for Human Interface Devices (HID)
 *                       Firmware Specification—5/27/01, Version 1.11
 *                       https://www.usb.org/sites/default/files/hid1_11.pdf
 *
 * [HID Usage Tables] -  HID Usage Tables for Universal Serial Bus (USB)
 *                       Version 1.3
 *                       https://www.usb.org/sites/default/files/hut1_3_0.pdf
 *
 * [HID Descriptor] -    HID Descriptor Tool
 *                       https://www.usb.org/document-library/hid-descriptor-tool
 *
 *
 */
static const U8 usb_hid_keyboard_report[] = {
    /* ================= COLLECTION 1: KEYBOARD (Device -> PC) ================= */
    0x05, 0x01,        /* USAGE_PAGE (Generic Desktop) */
    0x09, 0x06,        /* USAGE (Keyboard) */
    0xA1, 0x01,        /* COLLECTION (Application) */
    0x85, 0x01,        /*   REPORT_ID (1) */
    
    /* Define the 5 allowed keys (Indices 1 through 5) */
    0x05, 0x07,        /*   USAGE_PAGE (Keyboard/Keypad) */
    0x09, 0x29,        /*   USAGE (Keyboard Escape)     -> Index 1 */
    0x09, 0x4F,        /*   USAGE (Keyboard RightArrow) -> Index 2 */
    0x09, 0x50,        /*   USAGE (Keyboard LeftArrow)  -> Index 3 */
    0x09, 0x51,        /*   USAGE (Keyboard DownArrow)  -> Index 4 */
    0x09, 0x52,        /*   USAGE (Keyboard UpArrow)    -> Index 5 */
    0x09, 0x2C,        /*   USAGE (Keyboard SpaceBar)   -> Index 6 */
    0x09, 0x04,        /*   USAGE (Keyboard A)          -> Index 7 */
    
    0x15, 0x01,        /*   LOGICAL_MINIMUM (1) */
    0x25, 0x07,        /*   LOGICAL_MAXIMUM (7) */
    0x75, 0x08,        /*   REPORT_SIZE (8) - 8 bits (1 byte) */
    0x95, 0x01,        /*   REPORT_COUNT (1) - 1 simultaneous key */
    0x81, 0x00,        /*   INPUT (Data,Ary,Abs) */
    0xC0,              /* END_COLLECTION */

    /* ================= COLLECTION 2: VENDOR DATA (PC -> Device) ================= */
    0x06, 0x00, 0xFF,  /* USAGE_PAGE (Vendor Defined 0xFF00) */
    0x09, 0x01,        /* USAGE (Vendor Usage 1) */
    0xA1, 0x01,        /* COLLECTION (Application) */
    0x85, 0x02,        /*   REPORT_ID (2) */
    
    0x09, 0x02,        /*   USAGE (Vendor Usage 2) */
    0x15, 0x00,        /*   LOGICAL_MINIMUM (0) */
    0x26, 0xFF, 0x00,  /*   LOGICAL_MAXIMUM (255) */
    0x75, 0x08,        /*   REPORT_SIZE (8) - 8 bits (1 byte) */
    0x95, 0x01,        /*   REPORT_COUNT (1) - 1 byte payload */
    0x91, 0x02,        /*   OUTPUT (Data,Var,Abs) */
    0xC0               /* END_COLLECTION */
};

// ============================================================================
// SysTick Interrupt Handler (Fires every 1 ms)
// ============================================================================
void SysTick_Handler(void) {
    /* Only keep track of in-game duration */
    g_ms++;
    if(current_game_state == RUNNING) {
        lcd_timer++;
        sensor_timer++;
    }
    if (((current_game_state == RUNNING) || (current_game_state == CALIBRATE)) &&
        (sensor_frame_age_ms < SENSOR_FRAME_TIMEOUT_MS)) {
        sensor_frame_age_ms++;
    }
    // Trigger a controller poll every 1 ms (1000 Hz)
    poll_ready = true;
}

// ============================================================================
// ERU Interrupt Handler (Fires when button is pressed)
// ============================================================================
bool button_pressed_func(void)
{
    if (btn_state == BTN_IDLE) return false;      // fast path

    uint32_t now = g_ms;
    bool low = (XMC_GPIO_GetInput(BTN_PORT, BTN_PIN) == 0U);

    if (btn_state == BTN_PENDING) {
        if ((now - btn_t) >= BTN_CONFIRM_MS) {
            if (low) {                            // still low: real press
                btn_state = BTN_HELD;
                btn_t = now;
                return true;
            }
            btn_state = BTN_IDLE;                 // was a glitch
        }
    } else { // BTN_HELD: wait for a clean release
        if (low) {
            btn_t = now;                          // still down, restart timer
        } else if ((now - btn_t) >= BTN_RELEASE_MS) {
            btn_state = BTN_IDLE;                 // re-armed
        }
    }
    return false;
}

void ERU0_1_IRQHandler(void) {
    printf("\nbutton pressed!\n\n");
    button_pressed = true;
    NVIC_ClearPendingIRQ(ERU0_1_IRQn);
    if (btn_state == BTN_IDLE) {
        btn_t = g_ms;
        btn_state = BTN_PENDING;
    }

}

/* ToF interrupt handler */
/* ---- Interrupt handlers (names must match the startup vector table) ---- */
/* TODO: check if main uses these? */
void ERU1_0_IRQHandler(void)
{
    jump = true;
    jump_count++;
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN); /* LED1 = Jump */
}

void ERU1_1_IRQHandler(void)
{
    crouch = true;
    crouch_count++;
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN); /* LED2 = Crouch */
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

/***********************************************************************************
 * Function Name: main
 ***********************************************************************************
 * Summary:
 * This is the main function for CM4 CPU. 
 *    1. It initializes the emUSB Device stack
 *    2. It enumerates a generic HID device. 
 *    3. It startes the HID echo functionality.
 * 
 * Parameters:
 *  void   
 *  
 * Return:
 *  int
 *
 **********************************************************************************/
int main(void) {
    cy_rslt_t result;
 
    /* Initialize the device and board peripherals */
       result = cybsp_init() ;
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }
 
    // check SystemCoreClock matches the actual 144 MHz clock speed
    SystemCoreClockUpdate();

    /* Enable global interrupts */
    __enable_irq();

    /* Enable push-button IRQ interrupts */
    NVIC_SetPriority(ERU0_1_IRQn, 3);
    NVIC_EnableIRQ(ERU0_1_IRQn);
    gesture_irq_init();


    /* Initialize printf retarget */
    cy_retarget_io_init(CYBSP_DEBUG_UART_HW);

    /* -------------------------SENSOR INITIALIZATION---------------------------- */

    dev.platform.address = 0x52;
    while (!sensor_initialize()) {
        printf("VL53L7CX initialization failed; retrying\n");
        XMC_Delay(500U);
    }

    /* ------------------------ LCD INITIALIZSTION ---------------------------- */

    /* Initialize LCD */
    ILI9488_Init();
    printf("LCD initialized\n");
    setRotation(3);
    //set our background color, we can just do plain white or whatever color
    fillScreen(0xFFFF);
    ILI9488_printText("EECS 373:", 5, 5, color565(0,0,0), 0xFFFF, 2); //"Subway Surfers!" title screen
    ILI9488_printText("Subway Surfers", 30, 130, color565(0,0,0), 0xFFFF, 5);

    
    /* ------------------------ HID INITIALIZSTION ---------------------------- */

    /* \x1b[2J\x1b[;H - ANSI ESC sequence for clear screen */
    printf("\x1b[2J\x1b[;H");

    printf( "*********************************************************************\r\n"
            "\t\temUSB Device: HID generic application                              \r\n"
            "*********************************************************************\r\n\n");

    /* Initialize the emUSB device stack */
    USBD_Init();
    printf("APP_LOG: Initialization of USB Device successful\r\n\n");

    /* Initialize the endpoint for HID class */
    usbd_hid_init();
    printf("APP_LOG: End Point initialization done\r\n\n");

    /* Set the device info for enumeration */
    USBD_SetDeviceInfo(&device_info);
    printf("APP_LOG: Configured the device information for enumeration \r\n\n");

    /* Start the USB stack*/
    USBD_Start();
    printf("\nAPP_LOG: USB device stack started\n\n");
    
    // Configure SysTick to fire every 1 ms (SystemCoreClock is 144 MHz)
    SysTick_Config(SystemCoreClock / 1000U); 



    while(1){
        if (sensor_fault && !sensor_dead) {
            recover_sensor();
        }

        // update display for the first time in idle state
        if(current_game_state == IDLE) {
            update_display(0, top_scores);
        }

        // Handle button presses for each game state
        if(button_pressed){
            if(current_game_state == IDLE) {
                /* Button pressed during IDLE means the user is ready for game to begin calibration */
                /* We enter calibration mode before counting down to RUNNING */
                current_game_state = CALIBRATE;
                update_display(0, top_scores);
                //TODO: add tof calibration function here?
                /* currently just calibrate logic does NOT work */
                // current_game_state = RUNNING;
                // printf("\nSPACE: game to begin\n\n");
                // usbd_hid_keyboard_task(KEY_SPACE);
            }
            else if(current_game_state == RUNNING) {
                /* Button pressed during game means hoverboard press in game */
                printf("\nSPACE: power-up\n\n");
                usbd_hid_keyboard_task(KEY_SPACE);
            }
            else if ((current_game_state == PAUSED) && !sensor_fault && !sensor_dead) {
                /* Button pressed during paused means resume game */
                current_game_state = RUNNING;
                printf("\nSPACE: resuming game \n\n");
                usbd_hid_keyboard_task(KEY_SPACE);
            } else if(current_game_state == CALIBRATE) {
                // calibrate sensor
                // update_display(0, top_scores);
                // calibrate_restart();
                // while (!calibrated) {
                //     read_sensor();
                //     XMC_Delay(2);
                // }
                // printf("\nSPACE: game to begin\n\n");
                // usbd_hid_keyboard_task(KEY_SPACE);
                // current_game_state = RUNNING;
            }
            button_pressed = false;
        }

        if(current_game_state == CALIBRATE) {
            // calibrate sensor
            update_display(0, top_scores);
            calibrate_restart();
            while (!calibrated) {
                if (!read_sensor()) {
                    sensor_fault = true;
                    current_game_state = PAUSED;
                    update_display(0, top_scores);
                    break;
                }
                // XMC_Delay(2);
            }
            if (sensor_fault) {
                continue;
            }
            printf("Calibration successful");
            printf("\nSPACE: game to begin\n\n");
            usbd_hid_keyboard_task(KEY_SPACE);
            current_game_state = RUNNING;
        }
        // LCD timer while game is running
        if (current_game_state == RUNNING && lcd_timer >= 960) {
            printf("UPDATING DISPLAY\n\n");
            check_usb_receive();
            update_display(game_time, top_scores);
            lcd_timer = 0; //counts ~1s
            game_time++;
        }
        if (poll_ready && current_game_state == RUNNING) {
            poll_ready = false;

            // printf("poll ready\n\n");
            //TODO: add back in edge detection for arrow presses
            //previous_controller_state = current_controller_state;
            read_controller(&current_controller_state);
            // printf("Read controller\n\n");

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
            // Detect newly pressed arrows (Rising Edge)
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

/* Declare a 4-byte aligned buffer for the OUT endpoint */
static U8 ep_out_buffer[USB_HS_INT_MAX_PACKET_SIZE] __attribute__((aligned(4)));

static void usbd_hid_init(void)
{
    USB_HID_INIT_DATA hid_init_data;

    memset(&hid_init_data, 0, sizeof(hid_init_data));
    hid_init_data.EPIn  = USBD_AddEP(1, USB_TRANSFER_TYPE_INT, USB_HS_INT_MAX_PACKET_SIZE, NULL, 0);
    
    /* Pass the valid buffer and its size instead of NULL, 0 */
    hid_init_data.EPOut = USBD_AddEP(0, USB_TRANSFER_TYPE_INT, USB_HS_INT_MAX_PACKET_SIZE, ep_out_buffer, sizeof(ep_out_buffer));

    hid_init_data.pReport        = usb_hid_keyboard_report;
    hid_init_data.NumBytesReport = sizeof(usb_hid_keyboard_report);

    hid_instance_handle = USBD_HID_Add(&hid_init_data);
}


/*******************************************************************************
* Function Name: delay
********************************************************************************
* Summary:
* This is the delay generation function based on the MCU clock cycles
*
* Parameters:
*  uint32_t cycles
*
* Return:
*  void
*
*******************************************************************************/
 void delay(uint32_t cycles)
{
    while(--cycles)
    {
      __NOP();       /* No operation */
    }
}  

static void check_usb_receive(void)
{
    /* Buffer must be at least max packet size (64 bytes) so USB packets don't overflow */
    static uint8_t rx_buf[64];

    /* Poll EPOut directly with a short 5ms timeout (returns bytes read, or 0 if none) */
    int num_bytes = USBD_HID_Read(hid_instance_handle, rx_buf, sizeof(rx_buf), 5);
  
    if (num_bytes >= 2 && rx_buf[0] == 0x02) {  /* Report ID 2 = Vendor Data */
        if (rx_buf[1] == 'G') {                 /* 'G' (0x47) = Game Over */
            current_game_state = GAME_OVER;
            printf("Game Over received from PC!\r\n");
        }
    }
}  

static void send_single_key(uint8_t key_index)
{
    uint8_t report[2];
    report[0] = 0x01;
    report[1] = key_index;
    int8_t check_write = 0;
    int8_t check_write2 = 0;

    /* Wait for configuration */
    while ((USBD_GetState() & USB_STAT_CONFIGURED ) != USB_STAT_CONFIGURED) {
        printf("Waiting for connection...\r\n");
    }

    /* 1. Send Key Down */
    check_write = USBD_HID_Write(hid_instance_handle, &report, sizeof(report), 0);
    /* 2. Send Key Up (0 = no keys asserted) */
    report[1] = KEY_NONE;
    check_write2 = USBD_HID_Write(hid_instance_handle, &report, sizeof(report), 0);
}

static void usbd_hid_keyboard_task(uint8_t key)
{
    send_single_key(key);
} 

static uint8_t spi_transfer_byte(uint8_t tx_byte) {
    XMC_SPI_CH_ClearStatusFlag(DDR_SPI_HW,
        XMC_SPI_CH_STATUS_FLAG_RECEIVE_INDICATION |
        XMC_SPI_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION);

    XMC_SPI_CH_Transmit(DDR_SPI_HW, tx_byte, XMC_SPI_CH_MODE_STANDARD);

    while ((XMC_SPI_CH_GetStatusFlag(DDR_SPI_HW) &
           (XMC_SPI_CH_STATUS_FLAG_RECEIVE_INDICATION |
            XMC_SPI_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION)) == 0U);

    return (uint8_t)XMC_SPI_CH_GetReceivedData(DDR_SPI_HW);
}

void read_controller(Controller_State_t *state) {
    const uint8_t tx_poll[5] = {0x01, 0x42, 0x00, 0x00, 0x00};
    uint8_t rx_data[5] = {0};

    // Pull ATT (CS) Low using Device Configurator pin macros
    XMC_GPIO_SetOutputLow(DDR_CS_PORT, DDR_CS_PIN);

    for (int i = 0; i < 5; i++) {
        rx_data[i] = spi_transfer_byte(tx_poll[i]);
    }

    // Pull ATT (CS) High
    XMC_GPIO_SetOutputHigh(DDR_CS_PORT, DDR_CS_PIN);

    if ((rx_data[1] == 0x41) && rx_data[2] == 0x5A) {
        uint8_t dpad_byte = ~rx_data[3];
        uint8_t face_byte = ~rx_data[4];
        // uint8_t face_byte = ~rx_data[4];

        state->up    = (dpad_byte & (1U << 4)) != 0U;
        state->right = (dpad_byte & (1U << 5)) != 0U;
        state->down  = (dpad_byte & (1U << 6)) != 0U;
        state->left  = (dpad_byte & (1U << 7)) != 0U;
        state->circle= (face_byte & (1U << 5)) != 0U;
    }
}

/* update_display: */
/* updates the LCD display depending on the current */
/* game state so user can keep track of game progress and status */
void update_display(uint32_t time, uint32_t *top_scores){
    /* check if the game state has changed */
    bool state_changed = (current_game_state != previous_game_state);
    previous_game_state = current_game_state;

    /* GAME IDLE */
    if(current_game_state == IDLE && state_changed){
        /* idle score screen  */
        fillScreen(color565(255, 255, 255));
        ILI9488_printText("Subway Surfers!", 5, 5, color565(0,0,0), color565(255, 255, 255), 5);
        ILI9488_printText("Top 3 Scores:", 5, 65, color565(0,0,0), color565(255, 255, 255), 4);
        ILI9488_printText("Press button to play!", 5, 265, color565(0,0,0), color565(255, 255, 255), 3);

        for(int i = 0; i < 3; i++){
            char line_buffer[24];
            // char score[24]; //TODO: what is this being used for?
            snprintf(line_buffer, sizeof(line_buffer), "%d. %lu", i + 1, (unsigned long)top_scores[i]);
            
            // Offset y by (i * 25) so each score appears below prev one
            int y_pos = 105 + (i * 25);
            
            ILI9488_printText(line_buffer, 5, y_pos, color565(0,0,0), 0xFFFF, 3);
        }
    } 
    /* GAME STARTING: CALIBRATING */
     else if(current_game_state == CALIBRATE){
        // TODO add Time of Flight Sensor Calibration code
        // TODO: we'll need to change our push-button start logic for calibration to complete
        // before the button interrupt is procesed by our game..?
        fillScreen(color565(255, 255, 255));
        if(calibrated){
            ILI9488_printText("3", 150, 130, color565(255,0,0), color565(255,255,255), 8);
            XMC_Delay(1000);
            
            ILI9488_printText("2", 150, 130, color565(255,0,0), color565(255,255,255), 8);
            XMC_Delay(1000);
            
            ILI9488_printText("1", 150, 130, color565(255,0,0), color565(255,255,255), 8);
            XMC_Delay(1000);

            fillScreen(color565(255, 255, 255));
            ILI9488_printText("GAME START!", 50, 130, color565(255,0,0), color565(255,255,255), 5);
        }
        else {
            ILI9488_printText("Calibrating...", 40, 130, color565(255,0,0), color565(255,255,255), 5);
        }
        // printf("\nSTART GAME\n\n");
        // usbd_hid_keyboard_task(KEY_SPACE);
    } 
    /* GAME IN PROGRESS */
    else if(current_game_state == RUNNING){
        // 1. Draw static elements ONCE when first entering RUNNING
        if (state_changed) {
            fillScreen(color565(255, 240, 255));
            ILI9488_printText("..GAME IN PROGRESS..", 5, 90, color565(200, 0, 200), color565(255, 240, 255), 4);
        }
        // 2. Continuously update the time on every call of the function
        char time_buffer[24];
        snprintf(time_buffer, sizeof(time_buffer), "Time: %lu   ", (unsigned long)time);
        
        ILI9488_printText(time_buffer, 120, 150, color565(200, 0, 200), color565(255, 240, 255), 3);
    }
    /* GAME PAUSED */
    else if(current_game_state == PAUSED && state_changed){
        /* Draw static elements once when first entering PAUSED */
        fillScreen(color565(255,0,0));
        if (sensor_fault) {
            ILI9488_printText("SENSOR ERROR", 55, 110, color565(255,255,255), color565(255,0,0), 4);
            ILI9488_printText("RECOVERING...", 55, 170, color565(255,255,255), color565(255,0,0), 3);
        } else {
            ILI9488_printText("PAUSED", 140, 130, color565(255,255,255), color565(255,0,0), 5);
        }
    }
    /* GAME OVER */
    else if(current_game_state == GAME_OVER){
        if(state_changed){
            /* Announce game over */
            fillScreen(color565(0,0,0));
            ILI9488_printText("GAME OVER", 60, 130, color565(255,255,255), color565(0,0,0), 6);
            ILI9488_printText("Your score was: ", 60, 195, color565(255,255,255),color565(0,0,0), 4);

            /* Display Score */
            char time_elapsed[16];
            snprintf(time_elapsed, sizeof(time_elapsed), "%lu", time);
            ILI9488_printText(time_elapsed, 90, 250, color565(0,0,0), color565(255,255,255), 6);

            /* Calculating Top Scores Logic */
            bool high_score = false;  
            bool top_three = false;
            for(int i = 0; i < 3; i++){
                if(time > top_scores[i]){
                    /* new high score has been set */
                    if(i == 0){
                        high_score = true;
                        top_scores[2] = top_scores[1];
                        top_scores[1] = top_scores[0];
                    }else if (i == 1){
                        top_three = true;
                        top_scores[2] = top_scores[1];
                    }
                    top_scores[i] = time;
                    break;
                }
            }
            
            /* Clear screen to display high score message */
            XMC_Delay(5000);
            if(high_score){
                fillScreen(0xFFFF);
                ILI9488_printText("HIGH SCORE!!!", 130, 250, color565(0,0,0),0xFFFF, 4);
            }
            else if(top_three){
                fillScreen(color565(100,50,100));
                ILI9488_printText("LEADERBOARD!", 130, 250, color565(0,0,0),0xFFFF, 4);
            }
            XMC_Delay(2000);

            current_game_state = IDLE;
            game_time = 0;
        }
    } //Game Over
}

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

    /* Unstick the I2C bus in case the MCU was reset mid-transaction
     * (sensor holds SDA low waiting for clock pulses it will never get). */
    (void)VL53L7CX_Platform_BusRecover();

    /* Stop any ranging left over from a previous session so vl53l7cx_init
     * can re-upload its firmware cleanly. Ignore the return value — if the
     * sensor was already idle this will just NACK. */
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
    /* All attempts failed — sensor likely needs a power cycle. Mark it dead
     * so the main loop stops retrying and the display stays on the error screen. */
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
            return false;   /* 3 consecutive I2C errors — real fault */
        }
        return true;        /* transient glitch — keep trying next poll */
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
/* [] END OF FILE */