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
#include <string.h>
#include <stdio.h>

/* SPI headers for SysTick polling */
#include "xmc_spi.h"
#include "xmc_gpio.h"

/* emUSB-Device header file includes */
#include "USB.h"
#include "USB_HID.h"

/* LCD header file includes */
#include "ili9488.h"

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
volatile bool poll_ready = false;
volatile bool  button_pressed = false;
volatile bool is_calibrated = false; //TODO: implement w/ToF logic
volatile uint32_t game_time = 0;

// controller states
Controller_State_t current_controller_state = {0};
Controller_State_t previous_controller_state = {0};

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
    if(current_game_state == RUNNING) {
        lcd_timer++;
    }
    // Trigger a controller poll every 1 ms (1000 Hz)
    poll_ready = true;
}

// ============================================================================
// ERU Interrupt Handler (Fires when button is pressed)
// ============================================================================
void ERU0_1_IRQHandler(void) {
    printf("\nbutton pressed!\n\n");
    button_pressed = true;
    NVIC_ClearPendingIRQ(ERU0_1_IRQn);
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
int main(void)
    {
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

    /* Initialize printf retarget */
    cy_retarget_io_init(CYBSP_DEBUG_UART_HW);

    /* -------------------------TESTING LCD WORKING---------------------------- */
    /* f we're testing this alongside subway surfers move to bottom of main so it does it after game has ended */

    /* Initialize LCD */
    ILI9488_Init();
    printf("LCD initialized\n");
    setRotation(1);
    //set our background color, we can just do plain white or whatever color
    fillScreen(0xFDB8);
    char* lcd_title_text = "EECS 373: Subway Surfers";
    ILI9488_printText(lcd_title_text, 10, 185, color565(0,0,0), 0xFDB8, 5); //"Subway Surfers!" title screen
    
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
                current_game_state = RUNNING;
                printf("\nSPACE: game to begin\n\n");
                usbd_hid_keyboard_task(KEY_SPACE);
            }
            else if(current_game_state == RUNNING) {
                /* Button pressed during game means hoverboard press in game */
                printf("\nSPACE: power-up\n\n");
                usbd_hid_keyboard_task(KEY_SPACE);
            }
            else if (current_game_state == PAUSED) {
                /* Button pressed during paused means resume game */
                current_game_state = RUNNING;
                printf("\nSPACE: resuming game \n\n");
                usbd_hid_keyboard_task(KEY_SPACE);
            }
            button_pressed = false;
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

            // Detect newly pressed arrows (Rising Edge)
            if (current_controller_state.up && !previous_controller_state.up) {
                printf("\nUP\n\n");
                usbd_hid_keyboard_task(KEY_UP);
            }
            if (current_controller_state.down && !previous_controller_state.down) {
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
        /* idle score screen */
        fillScreen(color565(255, 255, 255));
        ILI9488_printText("Subway Surfers!", 5, 5, color565(0,0,0), color565(255, 255, 255), 5);
        ILI9488_printText("Top 3 Scores:", 5, 65, color565(0,0,0), color565(255, 255, 255), 2);
        for(int i = 0; i < 3; i++){
            char line_buffer[24];
            // char score[24]; //TODO: what is this being used for?
            snprintf(line_buffer, sizeof(line_buffer), "%d. %lu", i + 1, (unsigned long)top_scores[i]);
            
            // Offset y by (i * 25) so each score appears below prev one
            int y_pos = 85 + (i * 25);
            
            ILI9488_printText(line_buffer, 5, y_pos, color565(0,0,0), 0xFDB8, 2);
        }
    } 
    /* GAME STARTING: CALIBRATING */
    else if(current_game_state == CALIBRATE){
        // TODO add Time of Flight Sensor Calibration code
        // TODO: we'll need to change our push-button start logic for calibration to complete
        // before the button interrupt is procesed by our game..?
        fillScreen(color565(255, 255, 255));
        if(is_calibrated){
            ILI9488_printText("3", 150, 130, color565(255,0,0), color565(255,255,255), 8);
            XMC_Delay(1000);
            
            ILI9488_printText("2", 150, 130, color565(255,0,0), color565(255,255,255), 8);
            XMC_Delay(1000);
            
            ILI9488_printText("1", 150, 130, color565(255,0,0), color565(255,255,255), 8);
            XMC_Delay(1000);

            ILI9488_printText("GAME START!", 150, 130, color565(255,0,0), color565(255,255,255), 5);
        }
        else {
            ILI9488_printText("Calibrating...", 100, 130, color565(255,0,0), color565(255,255,255), 5);
        }
        printf("\nSTART GAME\n\n");
        usbd_hid_keyboard_task(KEY_SPACE);
    } 
    /* GAME IN PROGRESS */
    else if(current_game_state == RUNNING){
        // 1. Draw static elements ONCE when first entering RUNNING
        if (state_changed) {
            fillScreen(color565(255, 255, 255));
            ILI9488_printText("...GAME IN PROGRESS...", 10, 90, color565(200, 0, 200), color565(255, 255, 255), 4);
        }
        // 2. Continuously update the time on every call of the function
        char time_buffer[24];
        snprintf(time_buffer, sizeof(time_buffer), "Time: %lu   ", (unsigned long)time);
        
        // Passing the white background color (0xFFFF) overwrites previous characters cleanly
        ILI9488_printText(time_buffer, 120, 150, color565(0, 0, 0), color565(255, 255, 255), 3);
    }
    /* GAME PAUSED */
    else if(current_game_state == PAUSED && state_changed){
        /* Draw static elements once when first entering PAUSED */
        fillScreen(color565(255,0,0));
        ILI9488_printText("PAUSED", 130, 130, color565(255,255,255), color565(255,0,0), 5);
    }
    /* GAME OVER */
    else if(current_game_state == GAME_OVER){
        if(state_changed){
            /* Announce game over */
            fillScreen(color565(255,255,255));
            ILI9488_printText("GAME OVER", 100, 130, color565(0,0,0), color565(255,255,255), 6);
            ILI9488_printText("Your score was: ", 100, 195, color565(0,0,0),color565(255,255,255), 4);

            /* Display Score */
            char time_elapsed[16];
            snprintf(time_elapsed, sizeof(time_elapsed), "%lu", time);
            ILI9488_printText(time_elapsed, 100, 250, color565(0,0,0), color565(255,255,255), 6);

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
                fillScreen(color565(100,50,100));
                ILI9488_printText("HIGH SCORE!!!", 130, 250, color565(0,0,0),color565(100,50,100), 4);
            }
            else if(top_three){
                fillScreen(color565(100,50,100));
                ILI9488_printText("LEADERBOARD!", 130, 250, color565(0,0,0),color565(100,50,100), 4);
            }
            XMC_Delay(2000);

            current_game_state = IDLE;
            game_time = 0;
        }
    } //Game Over
}

/* [] END OF FILE */
