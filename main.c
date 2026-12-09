/******************************************************************************
* File Name:   main.c
*
* Description: VL53L7CX time-of-flight sensor worn at the WAIST, pointed at
*              the GROUND. Detects JUMP and CROUCH.
*
* How it works
* ------------
*  The sensor measures distance to the floor, which is basically "waist
*  height".  Each frame the grid is reduced to ONE number: a high percentile
*  of the valid zone distances (the floor is the FARTHEST thing in view, so
*  your own legs/hips, which read closer, get ignored), then median-of-3
*  smoothed over time.
*
*      distance goes DOWN  -> you are getting lower  (crouch / pre-jump dip)
*      distance goes UP    -> you are rising         (standing up / jump)
*
*  1. CALIBRATION: at power-up (and whenever the ground is lost) the program
*     asks you to stand still for CAL_MS and averages the distance. That
*     becomes the STANDING BASELINE. Afterwards the baseline slowly follows
*     small drifts (posture changes, etc).
*
*  2. dev = height - baseline   (negative = lower than standing)
*
*  3. CROUCH: dev <= -CROUCH_DROP_MM for CROUCH_CONFIRM_MS. Ends when dev is
*     back within CROUCH_RELEASE_MM of the baseline.
*
*  4. JUMP: people dip first, then explode upward. So we compare the current
*     height to the LOWEST height in the last JUMP_LOOKBACK_MS (that includes
*     the dip). If we rose by at least JUMP_RISE_MM AND we are now at least
*     JUMP_ABOVE_BASE_MM above the standing baseline -> JUMP.
*     The "above baseline" check is what stops standing up from a crouch
*     from being counted as a jump (that ends at baseline, not above it).
*
*  Everything you are likely to tune is in the TUNING section below.
******************************************************************************/

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "cybsp.h"
#include "cy_utils.h"
#include "cy_retarget_io.h"
#include "xmc_gpio.h"
#include "xmc_common.h"
#include "vl53l7cx_api.h"

#ifndef VL53L7CX_NB_TARGET_PER_ZONE
#define VL53L7CX_NB_TARGET_PER_ZONE 1U
#endif

/* ========================================================================= */
/* ============================== TUNING =================================== */
/* ========================================================================= */

/* ---- Output options ---------------------------------------------------- */
#define PRINT_GRID      0   /* 1 = print the distance grid every frame (mm).
                               Detection keeps running while this is on.
                               Set to 0 for a clean JUMP/CROUCH-only console. */
#define PRINT_STATUS    1   /* 1 = print one line per frame: height, baseline,
                               deviation. VERY useful when tuning thresholds. */

/* ---- Sensor mode ------------------------------------------------------- */
/* 8x8 @ 15 Hz = more detail, slower.  4x4 @ 60 Hz = much better for catching
 * fast jumps (a jump in the air is only ~0.4-0.5 s = ~6 frames at 15 Hz, but
 * ~25 frames at 60 Hz). If you use 4x4, set PRINT_GRID to 0 (the UART can't
 * print that fast). All timings below are in ms, so they adapt automatically. */
#define USE_4X4         0

/* ---- Which zones count ------------------------------------------------- */
#define MIN_DIST_MM         150   /* ignore readings closer than this           */
#define MAX_DIST_MM         2500  /* ignore readings farther than this          */
#define MIN_VALID_ZONES     10    /* need at least this many good zones in a
                                     frame or the frame is skipped. Lower it if
                                     you get lots of "no ground" on dark floors */

/* Only zones inside this rectangle are used (8x8 grid: 0..7, 4x4 grid: 0..3).
 * Look at the printed grid: if your own leg/hip shows up as a patch of much
 * SHORTER distances (e.g. a column of 300-500 mm while the floor reads 700+),
 * exclude those columns/rows here. */
#define ZONE_ROW_FIRST      0U
#define ZONE_ROW_LAST       (GRID - 1U)
#define ZONE_COL_FIRST      0U
#define ZONE_COL_LAST       (GRID - 1U)

/* Height = this percentile of the valid zone distances (50 = median,
 * 100 = farthest). ~70 ignores close clutter (legs). Lower it if the reading
 * jumps around because of far/spurious zones; raise it if legs still leak in. */
#define HEIGHT_PERCENTILE   70U
#define SMOOTH_MEDIAN3      1     /* 1 = median-of-3 over time (kills 1-frame spikes) */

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
#define CROUCH_DROP_MM      150.0f /* how far BELOW standing counts as a crouch.
                                      Too many false crouches -> raise.
                                      Crouches not detected   -> lower.          */
#define CROUCH_RELEASE_MM   100.0f /* back within this of standing = stood up    */
#define CROUCH_CONFIRM_MS   150    /* must stay low this long. Raise this if the
                                      dip BEFORE a jump gets reported as a crouch */

/* ---- Jump -------------------------------------------------------------- */
#define JUMP_LOOKBACK_MS    450    /* window used to find the pre-jump dip.
                                      Longer = catches slower wind-ups.          */
#define JUMP_RISE_MM        100.0f /* rise from the lowest point (the dip) in the
                                      window up to now. Jumps missed -> lower.
                                      False jumps -> raise.                       */
#define JUMP_ABOVE_BASE_MM  60.0f  /* must also end this far ABOVE standing height.
                                      Small hops missed -> lower this first.
                                      Random false jumps while walking -> raise.  */
#define JUMP_ABOVE_BASE_AFTER_CROUCH_MM 150.0f
                                   /* STRICTER version of the line above, used while
                                      crouched and for STANDUP_LOCKOUT_MS after a
                                      crouch ends. Standing up from a crouch usually
                                      overshoots your calibrated height a little, so
                                      this stops it counting as a jump. A real jump
                                      out of a crouch still clears it.
                                      Stand-up still reads as JUMP -> raise this.
                                      Jumps from a crouch missed   -> lower this.  */
#define STANDUP_LOCKOUT_MS  800    /* how long the stricter rule above stays active
                                      after you stand up from a crouch            */
#define JUMP_COOLDOWN_MS    700    /* ignore everything after a jump so the landing
                                      squat is not reported as a crouch           */

/* ---- Baseline drift ---------------------------------------------------- */
#define DEADBAND_MM         80.0f  /* baseline only adapts while within this of itself */
#define BASELINE_ALPHA      0.02f  /* adaptation speed (0 = never adapt)         */
#define RESEED_MS           3000   /* stuck outside the deadband this long (not
                                      crouched) -> accept the new height as the
                                      baseline (e.g. you stepped onto something)  */

/* ========================================================================= */
/* ==================== end of tuning (code below) ========================= */
/* ========================================================================= */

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

/* Flags set by the interrupts, cleared by your application code */
volatile bool jump   = false;
volatile bool crouch = false;

/* Globals you can watch live in the debugger */
volatile uint32_t jump_count          = 0;
volatile uint32_t crouch_count        = 0;
volatile float    current_height_mm   = 0.0f;  /* median distance to ground this frame */
volatile float    current_baseline_mm = 0.0f;  /* calibrated standing height           */
volatile float    current_dev_mm      = 0.0f;  /* height - baseline (+ up, - down)     */
volatile uint8_t  calibrated_flag     = 0;

static VL53L7CX_Configuration dev;
static VL53L7CX_ResultsData   results;

/* ------------------------------------------------------------------------ */

/* ---- Interrupt handlers (names must match the startup vector table) ---- */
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

static void hist_push(float z)
{
    for (uint32_t i = HIST_LEN - 1U; i > 0U; i--) {
        z_hist[i] = z_hist[i - 1U];
    }
    z_hist[0] = z;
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

    const float h = smooth_height(f->height_mm);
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
                hist_n          = 0U;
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

    const float dev = h - baseline;   /* negative = lower than standing */
    current_dev_mm = dev;

    /* ---- crouch / stand up ---- */
    if (crouched) {
        if (dev > -CROUCH_RELEASE_MM) {
            crouched = false;
            XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
        }
    } else if ((cooldown == 0U) && (dev <= -CROUCH_DROP_MM)) {
        crouch_n++;
        if (crouch_n >= CROUCH_CONFIRM_FRAMES) {
            crouched = true;
            crouch_n = 0U;
            NVIC_SetPendingIRQ(CROUCH_IRQn);   /* -> ERU1_1_IRQHandler: crouch = true */
        }
    } else {
        crouch_n = 0U;
    }

    /* ---- remember that we were crouched, so standing up is not a jump ---- */
    if (crouched) {
        standup_lock = STANDUP_LOCKOUT_FRAMES;
    } else if (standup_lock > 0U) {
        standup_lock--;
    }

    /* ---- re-arm the jump detector once you are back near standing ---- */
    if ((!jump_armed) && (cooldown == 0U) && (dev < (JUMP_ABOVE_BASE_MM * 0.5f))) {
        jump_armed = true;
    }

    /* ---- jump: rise from the dip (lowest point in the window) ---- */
    if (jump_armed && (cooldown == 0U) && (hist_n >= HIST_LEN)) {
        float lo = z_hist[1];                  /* lowest point BEFORE this frame */
        for (uint32_t i = 2U; i < HIST_LEN; i++) {
            if (z_hist[i] < lo) {
                lo = z_hist[i];
            }
        }

        const float above_needed = (standup_lock > 0U) ? JUMP_ABOVE_BASE_AFTER_CROUCH_MM
                                                        : JUMP_ABOVE_BASE_MM;

        if (((h - lo) >= JUMP_RISE_MM) && (dev >= above_needed)) {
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

int main(void)
{
    cy_rslt_t result;

    result = cybsp_init();
    if (result != CY_RSLT_SUCCESS) {
        CY_ASSERT(0);
    }
    __enable_irq();

    /* Initialize printf via retarget-io (must come before any printf calls) */
    cy_retarget_io_init(CYBSP_DEBUG_UART_HW);

    gesture_irq_init();

    uint8_t status, isAlive = 0U, isReady = 0U;

    dev.platform.address = 0x52;

    status = vl53l7cx_is_alive(&dev, &isAlive);
    if (!isAlive || status != VL53L7CX_STATUS_OK) {
        printf("VL53L7CX not found (status %u)\n", status);
        while (1);
    }

    printf("Sensor is alive\n\n");

    status = vl53l7cx_init(&dev);
    if (status != VL53L7CX_STATUS_OK) {
        printf("VL53L7CX init failed: %u\n", status);
        while (1);
    }

    printf("Sensor Initialized\n\n");

    /* resolution must be set BEFORE the ranging frequency */
    vl53l7cx_set_resolution(&dev, GRID_RES);
    vl53l7cx_set_ranging_frequency_hz(&dev, RANGING_HZ);
    vl53l7cx_start_ranging(&dev);

    calibrate_restart();

    for (;;) {
        vl53l7cx_check_data_ready(&dev, &isReady);

        if (isReady) {
            frame_t f;

            vl53l7cx_get_ranging_data(&dev, &results);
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
        }

        /* Act on the flags, then clear them */
        if (jump) {
            jump = false;
            printf("JUMP\n");
            /* TODO: handle jump (e.g. send USB HID key) */
        }
        if (crouch) {
            crouch = false;
            printf("CROUCH\n");
            /* TODO: handle crouch (e.g. send USB HID key) */
        }

        XMC_Delay(2);
    }
}
/* [] END OF FILE */
