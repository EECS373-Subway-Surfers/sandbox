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
// #define OUTPUT_REPORT_SIZE  64      /* Defines the output (Host -> device) report size */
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
#define KEY_A       7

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
// static int8_t               hid_data_buffer[USB_HS_INT_MAX_PACKET_SIZE];
static USB_HID_HANDLE       hid_instance_handle;

// DDR pad state
typedef struct {
    // Primary DDR Arrows (Mapped to PlayStation D-Pad)
    bool up;
    bool down;
    bool left;
    bool right;
    bool circle;
} Controller_State_t;

// Game_State
typedef enum {
    IDLE,
    CALIBRATE,
    RUNNING,
    PAUSED,
    GAME_OVER
} Game_State;

static Game_State previous_state = -1;
Game_State game_state = IDLE;
uint32_t top_scores[3] = {0, 0, 0};

volatile uint32_t timer = 0;
volatile bool poll_ready = false;
volatile bool  button_pressed = false;

// controller states
Controller_State_t current_state = {0};
Controller_State_t prev_state = {0};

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
    void display_update(uint32_t game_time, uint32_t top_scores[3]);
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
    if(game_state == RUNNING) {
        timer++;
    }
    // Trigger a controller poll every 2 ms (500 Hz)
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
    /* Enable button IRQ interrupts */
    // NVIC_ClearPendingIRQ(ERU0_1_IRQn);
    NVIC_SetPriority(ERU0_1_IRQn, 3);
    NVIC_EnableIRQ(ERU0_1_IRQn);

    /* Initialize printf retarget */
    cy_retarget_io_init(CYBSP_DEBUG_UART_HW);

    /* -------------------------TESTING LCD WORKING---------------------------- */
    /* f we're testing this alongside subway surfers move to bottom of main so it does it after game has ended */

    /* Initialize for LCD */
    ILI9488_Init();
    printf("LCD initialized\n");
    setRotation(1);
    //set our background color, we can just do plain white or whatever color
    fillScreen(0xFDB8);


    //data to send to LCD: not sure how we're grabbing this?
    //but we always have some default text on the screen that won't change
    char* lcd_title_text = "Subway Surfers!";
    char* lcd_tiered_text = "Top 3 Scores:";
    ILI9488_printText(lcd_title_text, 5, 5, color565(0,0,0), 0xFDB8, 5); //"Subway Surfers!" title screen

    /* ------------------- GAME OVER TESTING VARIABLES: can ignore for now -----------------*/

    bool end_game_flag = false; //we would set this false at the beginning of each game

    /* this if would need to be within our while loop so it constantly checks */
    /* while loop for testing purposes */
    
    // if(!end_game_flag){
    //     printf("Game is still ongoing\n. Using this for testing purposes only");
    // }
    // else { 
    //     /*game over visualization*/
    //     fillScreen(color565(255,255,255));
    //     ILI9488_printText("GAME OVER", 140, 130, color565(0,0,0), color565(255,255,255), 5);
    //     ILI9488_printText("Your score was: ", 140, 195, color565(0,0,0),color565(255,255,255), 3);

    //     // ILI9488_printText(time_elapsed[current_player_index], 270, 155, color565(0,0,0),color565(255,255,255), 5);

    //     /* Display game over screen for 10 seconds before switching to idle top 3 scores */
    //     XMC_Delay(5000);
 
    //     /* idle score screen */
    //     fillScreen(0xFDB8);
    //     ILI9488_printText(lcd_title_text, 5, 5, color565(0,0,0), 0xFDB8, 5);
    // }
   
    /* -------------------------end of TESTING LCD WORKING---------------------------- */



    // // Interrupt for clock
    // NVIC_SetPriority(CCU41_0_IRQn, 10U);
    // NVIC_EnableIRQ(CCU41_0_IRQn);
    // XMC_CCU4_SLICE_StartTimer(CCU41_CC40);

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

    /* Set the device info for enumeration*/
    USBD_SetDeviceInfo(&device_info);
    printf("APP_LOG: Configured the device information for enumeration \r\n\n");

    /* Start the USB stack*/
    USBD_Start();
    printf("\nAPP_LOG: USB device stack started\n\n");
    
    // Configure SysTick to fire every 8 ms (SystemCoreClock is 144 MHz)
    SysTick_Config(SystemCoreClock / 1000U); 
    uint32_t game_time = 0;
    bool idle_displayed = false;

    while(1){
        // update display first time in idle state
        if(game_state == IDLE && idle_displayed == false) {
            display_update(0, top_scores);
            idle_displayed = true;
        }
        // Handle button presses for each state
        if(button_pressed){
            if(game_state == IDLE) {
                // enter calibrating mode:
                game_state = CALIBRATE;
                display_update(0, top_scores);
                game_state = RUNNING;
                printf("\nSPACE\n\n");
                usbd_hid_keyboard_task(KEY_SPACE);
            }
            else if(game_state == RUNNING) {
                printf("\nSPACE\n\n");
                usbd_hid_keyboard_task(KEY_SPACE);
            }
            else if (game_state == PAUSED) {
                game_state = RUNNING;
                printf("\nSPACE\n\n");
                usbd_hid_keyboard_task(KEY_SPACE);
            }
            button_pressed = false;
        }
        if (game_state == RUNNING && timer >= 960) {
            printf("DISPLAY UPDATE\n\n");
            display_update(game_time, top_scores);
            timer = 0;
            game_time++;
            check_usb_receive();
        }
        if (poll_ready && game_state == RUNNING) {
            poll_ready = false;

            printf("poll ready\n\n");
            // prev_state = current_state;
            read_controller(&current_state);
            printf("Read controller\n\n");

            // Example: Detect newly pressed arrows (Rising Edge)
            if (current_state.up) {
                printf("\nUP\n\n");
                usbd_hid_keyboard_task(KEY_UP);
            }
            if (current_state.down) {
                printf("\nDOWN\n\n");
                usbd_hid_keyboard_task(KEY_DOWN); 
             } 
            if (current_state.left) {
                printf("\nLEFT\n\n");
                usbd_hid_keyboard_task(KEY_LEFT);
            }
            if (current_state.right) {
                printf("\nRIGHT\n\n");
                usbd_hid_keyboard_task(KEY_RIGHT);
            }
            if (current_state.circle) {
                printf("\nPAUSE\n\n");
                usbd_hid_keyboard_task(KEY_ESC);
                game_state = PAUSED;
                display_update(0, top_scores);
                current_state.circle = false;
            }
        }
        if (game_state == GAME_OVER) {
            printf("\nGAME OVER\n\n");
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
             game_state = GAME_OVER;
            printf("Game Over received from PC!\r\n");
        }
    }
}  

static void send_single_key(uint8_t key_index)
   { 
    uint8_t report[2] = {0x01, key_index};


    int8_t check_write = 0;
    int8_t check_write2 = 0;


    /* Wait for configuration */
    while ((USBD_GetState() & USB_STAT_CONFIGURED ) != USB_STAT_CONFIGURED) {
        
        /* Ready to Read and Write HID messages. */
        /* Waiting for USB_STAT_CONFIGURED */

        // delay(XMC_SCU_CLOCK_GetCpuClockFrequency());
        // XMC_GPIO_SetOutputHigh(CYBSP_USER_LED_PORT, CYBSP_USER_LED_PIN);
        
        // delay(XMC_SCU_CLOCK_GetCpuClockFrequency());
        // XMC_GPIO_SetOutputLow(CYBSP_USER_LED_PORT, CYBSP_USER_LED_PIN);

        printf("Waiting for connection...\r\n");
    }

    /* 1. Send Key Down */
    check_write = USBD_HID_Write(hid_instance_handle, &report, sizeof(report), 0);
    // if(INPUT_REPORT_SIZE == check_write)
    // {
    //     printf("Write transfer successfully completed\n\n");
    // }
    // else if(0 == check_write)
    // {
    //     printf("Successful started an asynchronous write transfer or a timeout has occurred and no data was written.\n\n");
    // }
    // // else if ((check_write > 0) && (check_write < INPUT_REPORT_SIZE))
    // // {
    // //     printf("Timeout has occurred. Number of bytes that have been written within the given timeout: %d", check_write);
    // // }
    // else
    // {
    //     printf("Failed to write\n\n");
    // }
    /* 2. Send Key Up (0 = no keys asserted) */
    report[1] = KEY_NONE;
    check_write2 = USBD_HID_Write(hid_instance_handle, &report, sizeof(report), 0);

    // if(INPUT_REPORT_SIZE == check_write2)
    // {
    //     printf("Write transfer successfully completed\n\n");
    // }
    // else if(0 == check_write2)
    // {
    //     printf("Successful started an asynchronous write transfer or a timeout has occurred and no data was written.\n\n");
    // }
    // // else if ((check_write2 > 0) && (check_write2 < INPUT_REPORT_SIZE))
    // // {
    // //     printf("Timeout has occurred. Number of bytes that have been written within the given timeout: %d", check_write2);
    // // }
    // else
    // {
    //     printf("Failed to write\n\n");
    // }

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

    // for (volatile int d = 0; d < 30; d++);

    for (int i = 0; i < 5; i++) {
        rx_data[i] = spi_transfer_byte(tx_poll[i]);
        // for (volatile int d = 0; d < 70; d++); //removing delay to see if this fixes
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

// // Game_State previous_state = IDLE;
void display_update(uint32_t game_time, uint32_t *top_scores){
    bool state_changed = (game_state != previous_state);
    previous_state = game_state;
        // previous_state = state;
        if(game_state == IDLE){
            /* idle score screen */
            fillScreen(color565(200, 255, 255));
            ILI9488_printText("Subway Surfers!", 5, 5, color565(0,0,0), 0xFDB8, 5);
            ILI9488_printText("Top 3 Scores:", 5, 65, color565(0,0,0), 0xFDB8, 2);
            for(int i = 0; i < 3; i++){
                char line_buffer[24];
                char score[24];
                snprintf(line_buffer, sizeof(line_buffer), "%d. %lu", i + 1, (unsigned long)score[i]);
                // Offset Y by (i * 25) so each score appears below prev one
                int y_pos = 85 + (i * 25);
                
                ILI9488_printText(line_buffer, 5, y_pos, color565(0,0,0), 0xFDB8, 2);
            }
        } 
        else if(game_state == CALIBRATE){
            // TODO add Time of Flight Sensor Calibration code
            fillScreen(color565(255, 255, 255));
            ILI9488_printText("3", 130, 130, color565(255,255,255), color565(255,0,0), 5);
            XMC_Delay(1000);
            
            ILI9488_printText("2", 130, 130, color565(255,255,255), color565(255,0,0), 5);
            XMC_Delay(1000);
            
            ILI9488_printText("1", 130, 130, color565(255,255,255), color565(255,0,0), 5);
            XMC_Delay(1000);

        } 
        else if(game_state == RUNNING){
            // 1. Draw static elements ONCE when entering RUNNING
            if (state_changed) {
                fillScreen(color565(255, 255, 255));
                ILI9488_printText("IN PROGRESS", 80, 90, color565(200, 0, 200), color565(255, 255, 255), 4);
            }

            // 2. Continuously update the time on every call
            char time_buffer[24];
            snprintf(time_buffer, sizeof(time_buffer), "Time: %lu   ", (unsigned long)game_time);
            
            // Passing the white background color (0xFFFF) overwrites previous characters cleanly
            ILI9488_printText(time_buffer, 80, 150, color565(0, 0, 0), color565(255, 255, 255), 3);
        } //Game Playing
        else if(game_state == PAUSED){
            fillScreen(color565(255,0,0));
            ILI9488_printText("PAUSED", 130, 130, color565(255,255,255), color565(255,0,0), 5);
        } // Game Paused
        else if(game_state == GAME_OVER){
            /* Game Over Visualization */
            fillScreen(color565(255,255,255));
            ILI9488_printText("GAME OVER", 130, 130, color565(0,0,0), color565(255,255,255), 5);
            ILI9488_printText("Your score was: ", 130, 195, color565(0,0,0),color565(255,255,255), 3);

            /* Display Score */
            char time_elapsed[16];
            snprintf(time_elapsed, sizeof(time_elapsed), "%lu", game_time);
            ILI9488_printText(time_elapsed, 130, 250, color565(0,0,0), color565(255,255,255), 4);
        
            /* Calculating Top Scores Logic */
            bool high_score = false;
            bool top_three = false;
            for(int i = 2; i >= 0; i--){
                if(game_time > top_scores[i]){
                    top_scores[i] = game_time;
                    /* new high score has been set */
                    if(i == 0){
                        high_score = true;
                    }else{
                        top_three = true;
                    }
                    break;
                }
            }

            /* Clear screen to display high score message */
            if(top_three){
                fillScreen(color565(100,50,100));
                ILI9488_printText("LEADERBOARD", 130, 250, color565(0,0,0),color565(100,50,100), 4);
            }
            if(high_score){
                fillScreen(color565(100,50,100));
                ILI9488_printText("HIGH SCORE!!", 130, 250, color565(0,0,0),color565(100,50,100), 4);
            }
        } //Game Over
    }




/* [] END OF FILE */
