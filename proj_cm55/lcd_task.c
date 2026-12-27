/*******************************************************************************
* File Name        : lcd_task.c
*
* Description      : This file implements the LCD display modules for Face ID
*                    demo.
*
* Related Document : See README.md
*
********************************************************************************
* (c) 2025-2026, Infineon Technologies AG, or an affiliate of Infineon
* Technologies AG. All rights reserved.
* This software, associated documentation and materials ("Software") is
* owned by Infineon Technologies AG or one of its affiliates ("Infineon")
* and is protected by and subject to worldwide patent protection, worldwide
* copyright laws, and international treaty provisions. Therefore, you may use
* this Software only as provided in the license agreement accompanying the
* software package from which you obtained this Software. If no license
* agreement applies, then any use, reproduction, modification, translation, or
* compilation of this Software is prohibited without the express written
* permission of Infineon.
*
* Disclaimer: UNLESS OTHERWISE EXPRESSLY AGREED WITH INFINEON, THIS SOFTWARE
* IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
* INCLUDING, BUT NOT LIMITED TO, ALL WARRANTIES OF NON-INFRINGEMENT OF
* THIRD-PARTY RIGHTS AND IMPLIED WARRANTIES SUCH AS WARRANTIES OF FITNESS FOR A
* SPECIFIC USE/PURPOSE OR MERCHANTABILITY.
* Infineon reserves the right to make changes to the Software without notice.
* You are responsible for properly designing, programming, and testing the
* functionality and safety of your intended application of the Software, as
* well as complying with any legal requirements related to its use. Infineon
* does not guarantee that the Software will be free from intrusion, data theft
* or loss, or other breaches ("Security Breaches"), and Infineon shall have
* no liability arising out of any Security Breaches. Unless otherwise
* explicitly approved by Infineon, the Software may not be used in any
* application where a failure of the Product or any consequences of the use
* thereof can reasonably be expected to result in personal injury.
*******************************************************************************/

/*******************************************************************************
* Header Files
*******************************************************************************/
#include "cybsp.h"
#include "lcd_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "FreeRTOSConfig.h"
#include "cy_graphics.h"
#include "ifx_face_id.h"
#include "lcd_graphics.h"
#include "ifx_image_utils.h"
#include "ifx_time_utils.h"
#include "usb_camera_task.h"
#include "vg_lite.h"
#include "start_face_enrolment_btn_img.h"
#include "save_face_enrolment_btn_img.h"
#include "cancel_released_btn_img.h"
#include "cancel_pressed_btn_img.h"
#include "clear_released_btn_img.h"
#include "clear_pressed_btn_img.h"
#include "no_camera_img.h"
#include "camera_not_supported_img.h"
#include <inttypes.h>
#include "nomad_menu_lite.h"

typedef enum {
    APP_SCREEN_LOCK = 0,   /* Старт: приглашение сделать Face ID */
    APP_SCREEN_MENU,       /* Главное меню NOMAD-E84AI (после распознавания) */
    APP_SCREEN_AI_CAMERA,  /* Чистая камера (тап -> меню) */
    APP_SCREEN_SYS_INFO    /* Настройка базы лиц (Start/Cancel/Clear + выход в меню) */
} app_screen_t;

static volatile app_screen_t g_screen = APP_SCREEN_LOCK;
static volatile nomad_menu_item_t g_menu_pressed = MENU_NONE;

#ifdef ENABLE_WEB_STREAMING
#include "chunked_stream.h"
/* Include UART protocol for Face ID status codes */
#include "uart_protocol.h"
#endif

#ifdef USE_BIGGER_FONT
#include "ifx_gui_render.h"
#include "oob_uart_cmd.h"
#endif /* USE_BIGGER_FONT */

#ifdef ENABLE_WEB_STREAMING
/*******************************************************************************
* External Function Declaration for UART Streaming
*******************************************************************************/
extern void stream_push_frame(const uint16_t *rgb565);
extern void stream_push_frame_with_faceid(const uint16_t *rgb565, uint8_t faceid_status);
extern bool stream_send_faceid_metadata(const uart_faceid_metadata_t *metadata);
extern bool is_streaming_active(void);  /* Check if UART streaming is active */
#endif

/*******************************************************************************
* Macros
*******************************************************************************/
#define I2C_DELAY_MS      (200)

#ifdef TEST_SAVED_IMAGE
#include "one_detection.h"   /* Contains static uint8_t test_image_array[size] */
#define ONE_DETECTION_WIDTH  NUM_ONE_DETECTION_WIDTH    /* Your test image width */
#define ONE_DETECTION_HEIGHT NUM_ONE_DETECTION_HEIGHT   /* Your test image height */
#define ONE_DETECTION_SIZE   (ONE_DETECTION_WIDTH * ONE_DETECTION_HEIGHT * NUM_ONE_DETECTION_SIZE_MULTIPLIER)
#endif

#define HOME_BTN_X_POS                 (DISPLAY_W - HOME_BUTTON_IMG_WIDTH - HOME_BTN_OFFSET)
#define HOME_BTN_Y_POS                 (LCD_TEXT_TOP_MARGIN)
#define FACE_ENROL_BTN_X_POS           (FACE_ENROL_BTN_OFFSET)
#define FACE_ENROL_BTN_Y_POS           ((DISPLAY_H / NUM_DISPLAY_DIVISOR_3) + FACE_ENROL_BTN_Y_OFFSET)
#define CANCEL_BTN_X_POS               (FACE_ENROL_BTN_OFFSET)
#define CANCEL_BTN_Y_POS               (FACE_ENROL_BTN_Y_POS + CANCEL_BTN_Y_OFFSET + FACE_ENROL_BTN_Y_OFFSET)
#define CLEAR_BTN_X_POS                (FACE_ENROL_BTN_OFFSET)
#define CLEAR_BTN_Y_POS                (CANCEL_BTN_Y_POS + CLEAR_BTN_Y_OFFSET + FACE_ENROL_BTN_Y_OFFSET)
#define NO_CAMERA_IMG_X_POS            ((DISPLAY_W / 2U) - ((NO_CAMERA_IMG_WIDTH / 2U) + NO_CAMERA_IMG_OFFSET))
#define NO_CAMERA_IMG_Y_POS            ((DISPLAY_H / 2U) - (NO_CAMERA_IMG_HEIGHT / 2U))
#define CAMERA_NOT_SUPPORTED_IMG_X_POS ((DISPLAY_W / 2U) - ((CAMERA_NOT_SUPPORTED_IMG_WIDTH / 2U) + CAMERA_NOT_SUPPORTED_IMG_OFFSET))
#define CAMERA_NOT_SUPPORTED_IMG_Y_POS ((DISPLAY_H / 2U) - (CAMERA_NOT_SUPPORTED_IMG_HEIGHT / 2U))
#define FPS_TXT_Y_POS                  (DISPLAY_H - FPS_TXT_Y_OFFSET)
#define PLOT_ALIGNED_X                  (NUM_PLOT_ALIGNED_X)
#define PLOT_ALIGNED_Y                  (NUM_PLOT_ALIGNED_Y)

#ifdef USE_KIT_PSE84_HMI
#define ROTATE_ANGLE                    (90.0f)
#define ROTATE_MATRIX_X                 (240)
#define ROTATE_MATRIX_Y                 (240)
#define FLIP_MATRIX_X                   (1.0f)
#define FLIP_MATRIX_Y                   (1.0f)
#define HMI_BBOX_ROTATION_OFFSET_X      (70)
#endif

/*******************************************************************************
* Global Variables
*******************************************************************************/
vg_lite_buffer_t    *renderTarget; /* used by lcd_bsp.c */
vg_lite_buffer_t    usb_yuv_frames[NUM_IMAGE_BUFFERS]; /* used by usb_camera_task.c */

/* UART command flags set by oob_uart_cmd.c (non-HMI) or touch buttons (all targets) */
bool fid_home_start_enrollment_flag = false;
bool fid_home_cancel_enrollment_flag = false;
bool fid_home_clear_enrolled_users_flag = false;
#ifdef ENABLE_WEB_STREAMING
bool fid_home_complete_enrollment_flag = false;
#endif

cy_stc_scb_i2c_context_t disp_i2c_controller_context;
vg_lite_buffer_t home_button_buffer;
vg_lite_matrix_t home_button_matrix;

static vg_lite_matrix_t    matrix;
static cy_stc_gfx_context_t gfx_context;
static vg_lite_buffer_t    bgr565;
static vg_lite_buffer_t    display_buffer[NUM_DOUBLE_BUFFERS];      /* double display frame buffers */

static GFXSS_Type    *base = (GFXSS_Type*) GFXSS;

static enrollment_state_t enrollment_state = ENROLLMENT_STATE_NONE;
static enrollment_type_t enrollment_type = ENROLLMENT_TYPE_NONE;

/* Heap memory for VGLite to allocate memory for buffers, command, and tessellation buffers */
CY_SECTION(".cy_xip") __attribute__((aligned(128), used))
        uint8_t contiguous_mem[VGLITE_HEAP_SIZE] = {HEX_MEMORY_FILL_VALUE};
volatile void *vglite_heap_base = &contiguous_mem;

CY_SECTION(".cy_socmem_data")
__attribute__((aligned(64)))
static uint8_t Image_buf_bgr565[CAMERA_BUFFER_SIZE] = {RESET_VALUE_INDEX};

CY_SECTION(".cy_socmem_data")
__attribute__((aligned(64)))
static uint8_t  Image_buf_bgr888[(IMAGE_HEIGHT) * (IMAGE_WIDTH) * RGB888_BYTES_PER_PIXEL] = {RESET_VALUE_INDEX};

#ifdef USE_KIT_PSE84_HMI
/* Rotated BGR565 buffer: 90 CW rotation swaps dimensions to CAMERA_HEIGHT x CAMERA_WIDTH */
CY_SECTION(".cy_socmem_data")
__attribute__((aligned(64)))
static uint8_t Image_buf_bgr565_rotated[CAMERA_BUFFER_SIZE] = {RESET_VALUE_INDEX};
#endif /* USE_KIT_PSE84_HMI */

/* scale factor from the camera image to the display */
static float    scale_Cam2Disp;
static int      display_offset_x = RESET_VALUE_INDEX;
static int      display_offset_y = RESET_VALUE_INDEX;

/* 8 colors: red, green, blue, yellow, cyan, purple, white, black */
static uint8_t    color_r[COLOR_ARRAY_SIZE] = {COLOR_RED,   COLOR_BLACK, COLOR_BLACK, COLOR_RED,   COLOR_BLACK, COLOR_RED,   COLOR_RED,   COLOR_BLACK};
static uint8_t    color_g[COLOR_ARRAY_SIZE] = {COLOR_BLACK, COLOR_GREEN, COLOR_BLACK, COLOR_GREEN, COLOR_GREEN, COLOR_BLACK, COLOR_GREEN, COLOR_BLACK};
static uint8_t    color_b[COLOR_ARRAY_SIZE] = {COLOR_BLACK, COLOR_BLACK, COLOR_BLUE,  COLOR_BLACK, COLOR_BLUE,  COLOR_BLUE,  COLOR_BLUE,  COLOR_BLACK};

#ifdef SHOW_INFERENCING_TIME
static float    model_inferencing_time = RESET_VALUE_INDEX;
#else
static float    fps = RESET_VALUE_INDEX;
#endif /* SHOW_INFERENCING_TIME */

static float    Time_getInputImage;
static float    Prep_Wait_Buf = RESET_VALUE_INDEX;
static float    Prep_YUV422_to_bgr565 = RESET_VALUE_INDEX;
static float    Prep_bgr565_to_Disp = RESET_VALUE_INDEX;
static float    Prep_RGB565_to_RGB888 = RESET_VALUE_INDEX;

/* USB race condition recovery mode watchdog variables */
static float last_successful_frame_time = RESET_VALUE_INDEX;
static float watchdog_timeout = NUM_WATCHDOG_TIMEOUT_MS; /* milliseconds */
static int recovery_attempts = RESET_VALUE_INDEX;

/* Static Variables for Database Status (Merged System) */
static uint8_t current_user_count = RESET_VALUE_INDEX;
static bool database_full_overlay_flag = RESET_VALUE_INDEX;
static float database_full_overlay_timestamp = RESET_VALUE_INDEX;
/* Show overlay for 5 seconds */
static const float DATABASE_FULL_OVERLAY_DURATION_MS_CONST = DATABASE_FULL_OVERLAY_DURATION_MS;

#ifdef PLOT_ALIGNED_FACES
static aligned_faces_t aligned_faces;
#endif /* PLOT_ALIGNED_FACES*/

static ifx_faceid_embeddings_t faceid_embeddings;

volatile bool button_debouncing = false;
volatile uint32_t button_debounce_timestamp = RESET_VALUE_INDEX;

/* place in non-volatile flash memory */
CY_SECTION(".cy_nvm_user_data") __attribute__((used))ifx_faceid_embeddings_t enrolled_user_faceid_embeddings;

/* DC IRQ Config */
const cy_stc_sysint_t dc_irq_cfg =
{
        .intrSrc = GFXSS_DC_IRQ,
        .intrPriority = DC_INT_PRIORITY
};

/* GPU IRQ Config */
const cy_stc_sysint_t gpu_irq_cfg =
{
        .intrSrc = GFXSS_GPU_IRQ,
        .intrPriority = GPU_INT_PRIORITY
};

const cy_stc_sysint_t i2c_controller_irq_cfg =
{
        .intrSrc      = DISPLAY_I2C_CONTROLLER_IRQ,
        .intrPriority = I2C_CONTROLLER_IRQ_PRIORITY,
};

#if defined(USE_KIT_PSE84_HMI)
mtb_display_st7701s_backlight_config_t st7701s_backlight_cfg =
{
    .bl_port    = CYBSP_DISP_BACKLIGHT_PWM_PORT,
    .bl_pin     = CYBSP_DISP_BACKLIGHT_PWM_PIN,
    .pwm_hw     = CYBSP_PWM_DISP_BACKLIGHT_HW,
    .pwm_num    = CYBSP_PWM_DISP_BACKLIGHT_NUM,
    .pwm_config = &CYBSP_PWM_DISP_BACKLIGHT_config
};

mtb_ctp_ft5446_config_t ctp_ft5446_config =
{
    .scb_instance     = CYBSP_I2C_DISPLAY_CONTROLLER_HW,
    .i2c_context      = &disp_i2c_controller_context,
    .rst_port         = CYBSP_DISP_TP_RST_PORT,
    .rst_pin          = CYBSP_DISP_TP_RST_PIN,
    .irq_port         = CYBSP_DISP_TP_INT_PORT,
    .irq_pin          = CYBSP_DISP_TP_INT_PIN,
    .irq_num          = CYBSP_DISP_TP_INT_IRQ,
    .touch_event      = false
};
#else
mtb_ctp_ft5406_config_t ft5406_config =
{
        .i2c_base    = DISPLAY_I2C_CONTROLLER_HW,
        .i2c_context = &disp_i2c_controller_context
};
#endif

touch_button_event_t touch_button_event[BUTTON_ID_MAX];

/*******************************************************************************
* Functions
*******************************************************************************/

static void mirrorImage(vg_lite_buffer_t *buffer)
{
    uint8_t temp[NUM_TEMP_ARRAY_SIZE];
    uint8_t *start, *end;
    int m, n;
    int bytes_per_pixel = BYTES_PER_PIXEL;

    for (m = NUM_LOOP_START; m < CAMERA_HEIGHT; m++)
    {
        start = buffer->memory + m * (CAMERA_WIDTH * bytes_per_pixel);
        end = start + (CAMERA_WIDTH - NUM_LOOP_INCREMENT_1) * bytes_per_pixel;

        for (n = NUM_LOOP_START; n < CAMERA_WIDTH / NUM_DISPLAY_OFFSET_2; n++)
        {
            for (int i = NUM_LOOP_START; i < bytes_per_pixel; i++)
            {
                temp[i] = start[i];
            }
            for (int i = NUM_LOOP_START; i < bytes_per_pixel; i++)
            {
                start[i] = end[i];
            }
            for (int i = NUM_LOOP_START; i < bytes_per_pixel; i++)
            {
                end[i] = temp[i];
            }
            start += bytes_per_pixel;
            end -= bytes_per_pixel;
        }
    }
}

#ifdef USE_KIT_PSE84_HMI
static void rotate_frame(const uint8_t *src, uint8_t *dst)
{
    const uint16_t *src16 = (const uint16_t *)src;
    uint16_t *dst16 = (uint16_t *)dst;

    for (int new_y = 0; new_y < CAMERA_WIDTH; new_y++) {
        for (int new_x = 0; new_x < CAMERA_HEIGHT; new_x++) {
            int src_x = new_y;
            int src_y = CAMERA_HEIGHT - 1 - new_x;
            dst16[new_y * CAMERA_HEIGHT + new_x] = src16[src_y * CAMERA_WIDTH + src_x];
        }
    }
}
#endif /* USE_KIT_PSE84_HMI */

static ifx_faceid_rslt_t update_database_user_count(void)
{
    ifx_faceid_rslt_t result = ifx_face_id_get_enrolled_user_count(&faceid_embeddings, &current_user_count);
    if (result != IFX_FACEID_RSLT_SUCCESS)
    {
        printf("[LCD_TASK][ERROR] Failed to get user count: %d\n", result);
        current_user_count = RESET_VALUE_INDEX;
    }
    return result;
}

static bool is_database_full(void)
{
    return (current_user_count >= MAX_N_USER);
}

static void trigger_database_full_overlay(void)
{
    database_full_overlay_flag = true;
    database_full_overlay_timestamp = ifx_time_get_ms_f();
    printf("[LCD_TASK] Database full overlay triggered - will display warning\n");
}

static bool should_show_database_full_overlay(void)
{
    if (!database_full_overlay_flag) {
        return false;
    }

    float current_time = ifx_time_get_ms_f();
    float elapsed = current_time - database_full_overlay_timestamp;

    if (elapsed >= DATABASE_FULL_OVERLAY_DURATION_MS_CONST)
    {
        database_full_overlay_flag = false;
        return false;
    }

    return true;
}

static void display_database_status(void)
{
    ifx_lcd_set_FGcolor(COLOR_WHITE, COLOR_WHITE, COLOR_WHITE);
    ifx_lcd_set_BGcolor(COLOR_BLACK, COLOR_BLACK, COLOR_BLACK);
    ifx_lcd_printf(((DISPLAY_W - NUM_DISPLAY_OFFSET_11) / NUM_DISPLAY_OFFSET_2 - NUM_DISPLAY_OFFSET_120), LCD_TEXT_TOP_MARGIN, "USERS: %d/%d", current_user_count, MAX_N_USER);

    if (is_database_full())
    {
        ifx_lcd_set_FGcolor(COLOR_RED, COLOR_BLACK, COLOR_BLACK);
        ifx_lcd_set_BGcolor(COLOR_BLACK, COLOR_BLACK, COLOR_BLACK);
        ifx_lcd_printf(((DISPLAY_W - NUM_DISPLAY_OFFSET_15) / NUM_DISPLAY_OFFSET_2), LCD_TEXT_TOP_MARGIN, "DATABASE FULL!");

        if (TOUCH_BUTTON_EVENT_PRESSED == touch_button_event[FACE_ENROL_BUTTON_ID].event)
        {
            touch_button_event[FACE_ENROL_BUTTON_ID].event = TOUCH_BUTTON_EVENT_RELEASED;
            touch_button_event[FACE_ENROL_BUTTON_ID].pressed = false;
        }
    }
    else if (current_user_count >= MAX_N_USER - NUM_LOOP_INCREMENT_1)
    {
        ifx_lcd_set_FGcolor(COLOR_YELLOW, COLOR_YELLOW, COLOR_BLACK);
        ifx_lcd_set_BGcolor(COLOR_BLACK, COLOR_BLACK, COLOR_BLACK);
        ifx_lcd_printf(((DISPLAY_W - NUM_DISPLAY_OFFSET_15) / NUM_DISPLAY_OFFSET_2), LCD_TEXT_TOP_MARGIN, "ALMOST FULL");
    }
}

static void display_database_full_overlay(void)
{
    ifx_lcd_set_FGcolor(COLOR_WHITE, COLOR_WHITE, COLOR_WHITE);
    ifx_lcd_set_BGcolor(COLOR_RED, COLOR_BLACK, COLOR_BLACK);
    ifx_lcd_printf(ALIGN_CENTER, DISPLAY_H / NUM_DISPLAY_OFFSET_2 - NUM_DISPLAY_OFFSET_40, "DATABASE FULL!");

    ifx_lcd_set_FGcolor(COLOR_YELLOW, COLOR_YELLOW, COLOR_BLACK);
    ifx_lcd_set_BGcolor(COLOR_DARK_RED, COLOR_BLACK, COLOR_BLACK);
    ifx_lcd_printf(ALIGN_CENTER, DISPLAY_H / NUM_DISPLAY_OFFSET_2 - NUM_DISPLAY_OFFSET_10, "MAX %d USERS ENROLLED", MAX_N_USER);
    ifx_lcd_printf(ALIGN_CENTER, DISPLAY_H / NUM_DISPLAY_OFFSET_2 + NUM_DISPLAY_OFFSET_20, "CLEAR USERS TO ADD NEW");

    ifx_lcd_set_FGcolor(COLOR_WHITE, COLOR_WHITE, COLOR_WHITE);
    ifx_lcd_set_BGcolor(COLOR_BLACK, COLOR_BLACK, COLOR_DARK_BLUE);
    ifx_lcd_printf(ALIGN_CENTER, DISPLAY_H / NUM_DISPLAY_OFFSET_2 + NUM_DISPLAY_OFFSET_50, "TOUCH CLEAR BUTTON");
}

static cy_en_rram_status_t ifx_copy_embeddings_to_nvm(uint32_t nvm_addr,
        uint8_t *src_addr,
        uint32_t num_bytes)
{
    cy_en_rram_status_t status = CY_RRAM_SUCCESS;

    CY_ASSERT(NULL != src_addr);

    taskENTER_CRITICAL();
    status = Cy_RRAM_NvmWriteByteArray(RRAMC0, nvm_addr, src_addr, num_bytes);
    if (CY_RRAM_SUCCESS == status)
    {
        cy_en_rram_hresp_t ahb_error = Cy_RRAM_GetAHBError(RRAMC0);
        if (CY_RRAM_AHB_NO_ERROR != ahb_error)
        {
            printf("[ERROR] AHB bus error while accessing NVM database 0x%08x\r\n", ahb_error);
            printf("[INFO] NVM status 0x%08" PRIx32 "\r\n", Cy_RRAM_GetStatus(RRAMC0));
            status = CY_RRAM_WRITE_OPERATION_ERROR;
        }
    }
    taskEXIT_CRITICAL();

    return status;
}

#ifdef PLOT_ALIGNED_FACES
static void plot_aligned_faces_bottom(void)
{
    ifx_faceid_rslt_t result;

    result = ifx_face_id_get_aligned_faces(&aligned_faces);
    if (result != IFX_FACEID_RSLT_SUCCESS || aligned_faces.num_aligned_faces == RESET_VALUE_INDEX)
    {
        return;
    }

    ifx_lcd_display_Rect_i8(PLOT_ALIGNED_X, PLOT_ALIGNED_Y,
            aligned_faces.aligned_faces,
            aligned_faces.face_width,
            aligned_faces.face_height);
}
#endif /* PLOT_ALIGNED_FACES */

static void i2c_controller_interrupt(void)
{
    Cy_SCB_I2C_Interrupt(DISPLAY_I2C_CONTROLLER_HW, &disp_i2c_controller_context);
}

static void touch_read_timer_cb(TimerHandle_t xTimer)
{
    CY_UNUSED_PARAMETER(xTimer);

    #if defined(USE_KIT_PSE84_HMI)
    cy_rslt_t result;
    #else
    cy_en_scb_i2c_status_t i2c_status = CY_SCB_I2C_SUCCESS;
    mtb_ctp_touch_event_t touch_event = MTB_CTP_TOUCH_UP;
    #endif
    static int touch_x = RESET_VALUE_INDEX;
    static int touch_y = RESET_VALUE_INDEX;
    volatile int x_val = RESET_VALUE_INDEX;
    volatile int y_val = RESET_VALUE_INDEX;

    #if defined(USE_KIT_PSE84_HMI)
    result = mtb_ctp_ft5446_get_single_touch(&touch_x, &touch_y);
    if ((CY_RSLT_SUCCESS == result) || button_debouncing)
    #else
    i2c_status = mtb_ctp_ft5406_get_single_touch(&touch_event, &touch_x, &touch_y);

    if ((CY_SCB_I2C_SUCCESS == i2c_status) &&
            ((MTB_CTP_TOUCH_DOWN == touch_event) || (MTB_CTP_TOUCH_CONTACT == touch_event)))
    #endif
    {
        if (!button_debouncing)
        {
            button_debouncing = true;
            button_debounce_timestamp = (uint32_t) (xTaskGetTickCount());
        }

        if (button_debouncing && ((xTaskGetTickCount() - button_debounce_timestamp) >= pdMS_TO_TICKS(DEBOUNCE_TIME_MS)))
        {
            button_debouncing = false;
            #if defined(USE_KIT_PSE84_HMI)
            x_val = touch_x;
            y_val = touch_y;
            #else
            x_val = ((ifx_lcd_get_Display_Width() - NUM_LOOP_INCREMENT_1) - NUM_DISPLAY_OFFSET_32) - touch_x;
            y_val = (ifx_lcd_get_Display_Height() - NUM_LOOP_INCREMENT_1) - touch_y;
            #endif

            /* 1. На экране блокировки: тап переводит в SYS INFO для настройки лиц */
            if (g_screen == APP_SCREEN_LOCK)
            {
                g_screen = APP_SCREEN_SYS_INFO;
                return;
            }

            /* 2. Главное меню */
            if (g_screen == APP_SCREEN_MENU)
            {
                nomad_menu_item_t hit = nomad_menu_hit_test(x_val, y_val, DISPLAY_W, DISPLAY_H);
                g_menu_pressed = hit;
                if (hit == MENU_AI_CAMERA)
                {
                    g_screen = APP_SCREEN_AI_CAMERA;
                    g_menu_pressed = MENU_NONE;
                }
                else if (hit == MENU_SYS_INFO)
                {
                    g_screen = APP_SCREEN_SYS_INFO;
                    g_menu_pressed = MENU_NONE;
                }
                return;
            }

            /* 3. Экран AI CAMERA: любой тап возвращает в меню */
            if (g_screen == APP_SCREEN_AI_CAMERA)
            {
                g_screen = APP_SCREEN_MENU;
                return;
            }

            /* 4. Экран SYS INFO: тап в правый верхний угол возвращает в меню */
            if (g_screen == APP_SCREEN_SYS_INFO && x_val > (DISPLAY_W - 140) && y_val < 80)
            {
                g_screen = APP_SCREEN_MENU;
                return;
            }

            /* 5. Кнопки Face ID (работают ТОЛЬКО в SYS INFO) */
            if (_device_connected && (x_val >= (int)(FACE_ENROL_BTN_X_POS - NUM_TOUCH_OFFSET_10)) && (x_val <= (int)(FACE_ENROL_BTN_X_POS + START_FACE_ENROLMENT_BUTTON_WIDTH)) &&
                    (y_val >= (int)(FACE_ENROL_BTN_Y_POS - NUM_TOUCH_OFFSET_10)) && (y_val <= (int)(FACE_ENROL_BTN_Y_POS + START_FACE_ENROLMENT_BUTTON_HEIGHT)))
            {
                switch (touch_button_event[FACE_ENROL_BUTTON_ID].event)
                {
                case TOUCH_BUTTON_EVENT_RELEASED:
                    touch_button_event[FACE_ENROL_BUTTON_ID].event = TOUCH_BUTTON_EVENT_PRESSED;
                    touch_button_event[FACE_ENROL_BUTTON_ID].pressed = true;
                    touch_button_event[FACE_ENROL_BUTTON_ID].released = false;
                    break;
                case TOUCH_BUTTON_EVENT_PRESSED:
                    touch_button_event[FACE_ENROL_BUTTON_ID].event = TOUCH_BUTTON_EVENT_RELEASED;
                    touch_button_event[FACE_ENROL_BUTTON_ID].pressed = false;
                    touch_button_event[FACE_ENROL_BUTTON_ID].released = true;
                    break;
                }
            }
            else if (_device_connected && (x_val >= (int)(CANCEL_BTN_X_POS - NUM_TOUCH_OFFSET_10)) && (x_val <= (int)(CANCEL_BTN_X_POS + CANCEL_RELEASED_BUTTON_WIDTH)) &&
                    (y_val >= (int)(CANCEL_BTN_Y_POS - NUM_TOUCH_OFFSET_5)) && (y_val <= (int)(CANCEL_BTN_Y_POS + CANCEL_RELEASED_BUTTON_HEIGHT)))
            {
                touch_button_event[CANCEL_ENROL_BUTTON_ID].event = TOUCH_BUTTON_EVENT_PRESSED;
                touch_button_event[CANCEL_ENROL_BUTTON_ID].pressed = true;
            }
            else if (_device_connected && (x_val >= (int)(CLEAR_BTN_X_POS - NUM_TOUCH_OFFSET_10)) && (x_val <= (int)(CLEAR_BTN_X_POS + CLEAR_RELEASED_BUTTON_WIDTH)) &&
                    (y_val >= (int)(CLEAR_BTN_Y_POS - NUM_TOUCH_OFFSET_5)) && (y_val <= (int)(CLEAR_BTN_Y_POS + CLEAR_RELEASED_BUTTON_HEIGHT)))
            {
                touch_button_event[CLEAR_ENROL_BUTTON_ID].event = TOUCH_BUTTON_EVENT_PRESSED;
                touch_button_event[CLEAR_ENROL_BUTTON_ID].pressed = true;
            }
        }
    }
}

static void touch_input_dev_init(void)
{
    cy_en_scb_i2c_status_t i2c_status = CY_SCB_I2C_SUCCESS;
    TimerHandle_t touch_timer_handle;

    #if defined(USE_KIT_PSE84_HMI)
    cy_en_sysint_status_t sysint_status = CY_SYSINT_SUCCESS;
    cy_rslt_t result;

    i2c_status = Cy_SCB_I2C_Init(DISPLAY_I2C_CONTROLLER_HW,
            &DISPLAY_I2C_CONTROLLER_config, &disp_i2c_controller_context);

    if (CY_SCB_I2C_SUCCESS != i2c_status)
    {
        printf("I2C controller initialization failed !!\r\n");
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }

    sysint_status = Cy_SysInt_Init(&i2c_controller_irq_cfg,
            &i2c_controller_interrupt);

    if (CY_SYSINT_SUCCESS != sysint_status)
    {
        printf("I2C controller interrupt initialization failed\r\n");
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }

    NVIC_EnableIRQ(i2c_controller_irq_cfg.intrSrc);
    Cy_SCB_I2C_Enable(DISPLAY_I2C_CONTROLLER_HW);
    Cy_SysLib_Delay(I2C_DELAY_MS);

    result = mtb_ctp_ft5446_init(&ctp_ft5446_config);

    if (CY_RSLT_SUCCESS != result)
    {
        printf("[ERROR] Touch driver initialization failed: %d\r\n",  (unsigned int) result);
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }
    #else
    i2c_status = mtb_ctp_ft5406_init(&ft5406_config);

    if (CY_SCB_I2C_SUCCESS != i2c_status)
    {
        printf("[ERROR] Touch driver initialization failed: %d\r\n", i2c_status);
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }
    #endif

    touch_timer_handle = xTimerCreate("touch_read_timer",
            pdMS_TO_TICKS(TOUCH_TIMER_PERIOD_MS),
            pdTRUE,
            (void*)RESET_VALUE_INDEX,
            touch_read_timer_cb);

    if (touch_timer_handle != NULL)
    {
        xTimerStart(touch_timer_handle, NUM_TIMER_START_VALUE);
    }
    else
    {
        printf("[ERROR] Touch read timer creation failed\r\n");
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }
}

inline static void cleanup(void)
{
    vg_lite_close();
}

static void init_buffer_system(void)
{
    printf("[LCD_TASK] Initializing buffer system\n");

    for (int i = NUM_LOOP_START; i < NUM_IMAGE_BUFFERS; i++)
    {
        _ImageBuff[i].BufReady = RESET_VALUE_INDEX;
        _ImageBuff[i].NumBytes = RESET_VALUE_INDEX;
    }
    __DMB();

    lastBuffer = RESET_VALUE_INDEX;
    __DMB();

    last_successful_frame_time = RESET_VALUE_INDEX;
    recovery_attempts = RESET_VALUE_INDEX;

    printf("[LCD_TASK] Buffer system initialized\n");
}

static void draw_filled_rect_to_framebuffer(uint16_t *framebuffer, int width, int height,
        int x1, int y1, int x2, int y2, uint16_t rgb565_color)
{
    if (x1 < (int)RESET_VALUE_INDEX) x1 = (int)RESET_VALUE_INDEX;
    if (y1 < (int)RESET_VALUE_INDEX) y1 = (int)RESET_VALUE_INDEX;
    if (x2 >= width) x2 = width - NUM_LOOP_INCREMENT_1;
    if (y2 >= height) y2 = height - NUM_LOOP_INCREMENT_1;

    if (x1 >= x2 || y1 >= y2) return;

    for (int y = y1; y <= y2; y++) {
        uint16_t *row_ptr = &framebuffer[y * width + x1];
        for (int x = NUM_LOOP_START; x <= (x2 - x1); x++) {
            row_ptr[x] = rgb565_color;
        }
    }
}

static bool is_enrollment_complete(ifx_on_dev_enroll_stats_t *progress)
{
    if (progress == NULL)
    {
        return false;
    }

    for (int i = NUM_LOOP_START; i < progress->num_poses; i++)
    {
        if (progress->enroll_progress[i] != PROGRESS_COMPLETED)
        {
            return false;
        }
    }

    printf("[LCD_TASK] All %d poses completed - auto-completing enrolment\n", progress->num_poses);
    return true;
}

static void draw_enrollment_progress_grid(ifx_on_dev_enroll_stats_t *progress, int current_pose, ifx_faceid_prediction_t *prediction, ifx_enrollment_config_t *config)
{
    const int grid_size = GRID_SIZE;
    const int grid_spacing = GRID_SPACING;
    const int text_offset_y = TEXT_OFFSET_Y;
    const int text_offset_x = TEXT_OFFSET_X;

    int grid_rows, grid_cols;
    int pose_positions[MAX_NUM_POSES][2];

    if (config->num_poses == NUM_DISPLAY_OFFSET_3)
    {
        grid_rows = NUM_GRID_ROWS_1;
        grid_cols = NUM_GRID_COLS_3;
        pose_positions[NUM_LOOP_START][NUM_LOOP_START] = RESET_VALUE_INDEX; pose_positions[NUM_LOOP_START][NUM_LOOP_INCREMENT_1] = RESET_VALUE_INDEX;
        pose_positions[NUM_LOOP_INCREMENT_1][NUM_LOOP_START] = RESET_VALUE_INDEX; pose_positions[NUM_LOOP_INCREMENT_1][NUM_LOOP_INCREMENT_1] = NUM_LOOP_INCREMENT_1;
        pose_positions[NUM_DISPLAY_OFFSET_2][NUM_LOOP_START] = RESET_VALUE_INDEX; pose_positions[NUM_DISPLAY_OFFSET_2][NUM_LOOP_INCREMENT_1] = NUM_DISPLAY_OFFSET_2;
    }
    else if (config->num_poses == 5)
    {
        grid_rows = 3;
        grid_cols = 3;
        pose_positions[0][0] = 0; pose_positions[0][1] = 1;
        pose_positions[1][0] = 2; pose_positions[1][1] = 1;
        pose_positions[2][0] = 1; pose_positions[2][1] = 0;
        pose_positions[3][0] = 1; pose_positions[3][1] = 2;
        pose_positions[4][0] = 1; pose_positions[4][1] = 1;
    }
    else
    {
        grid_rows = 3;
        grid_cols = 3;
        for (int i = 0; i < 9; i++)
        {
            pose_positions[i][0] = i / 3;
            pose_positions[i][1] = i % 3;
        }
    }

    const int grid_x = DISPLAY_W - ((grid_size + grid_spacing) * grid_cols + grid_spacing + 40);
    const int grid_y = DISPLAY_H - ((grid_size + grid_spacing) * grid_rows + grid_spacing + 100);

    const uint16_t color_not_started = RGB565(255, 165, 0);
    const uint16_t color_in_progress = RGB565(255, 0, 255);
    const uint16_t color_completed = RGB565(0, 255, 0);
    const uint16_t color_black = RGB565(0, 0, 0);
    const uint16_t color_red = RGB565(255, 0, 0);
    const uint16_t color_dark_gray = RGB565(64, 64, 64);

    draw_filled_rect_to_framebuffer(LCD_Addr, DISPLAY_W, DISPLAY_H,
            grid_x - 20,
            grid_y - 20,
            grid_x + (grid_size + grid_spacing) * grid_cols + 20,
            grid_y + (grid_size + grid_spacing) * grid_rows + 80,
            color_dark_gray);

    if (config->num_poses == 5)
    {
        for (int row = 0; row < grid_rows; row++)
        {
            for (int col = 0; col < grid_cols; col++)
            {
                bool position_used = false;
                for (int pose_idx = 0; pose_idx < config->num_poses; pose_idx++)
                {
                    if (pose_positions[pose_idx][0] == row && pose_positions[pose_idx][1] == col)
                    {
                        position_used = true;
                        break;
                    }
                }

                if (!position_used)
                {
                    int x = grid_x + col * (grid_size + grid_spacing);
                    int y = grid_y + row * (grid_size + grid_spacing);
                    draw_filled_rect_to_framebuffer(LCD_Addr, DISPLAY_W, DISPLAY_H,
                            x, y, x + grid_size, y + grid_size, color_dark_gray);
                }
            }
        }
    }

    for (int pose_idx = 0; pose_idx < config->num_poses; pose_idx++)
    {
        int row = pose_positions[pose_idx][0];
        int col = pose_positions[pose_idx][1];

        int x = grid_x + col * (grid_size + grid_spacing);
        int y = grid_y + row * (grid_size + grid_spacing);
        uint16_t color = 0;
        uint16_t border_color = color_black;
        int border_thickness = 3;

        switch (progress->enroll_progress[pose_idx])
        {
        case PROGRESS_NOT_STARTED:
            color = color_not_started;
            break;
        case PROGRESS_IN_PROGRESS:
            color = color_in_progress;
            break;
        case PROGRESS_COMPLETED:
            color = color_completed;
            break;
        default:
            color = RGB565(128, 128, 128);
            break;
        }

        if (current_pose == pose_idx)
        {
            border_color = color_red;
            border_thickness = 5;
        }

        draw_filled_rect_to_framebuffer(LCD_Addr, DISPLAY_W, DISPLAY_H,
                x - border_thickness, y - border_thickness,
                x + grid_size + border_thickness, y + grid_size + border_thickness,
                border_color);

        draw_filled_rect_to_framebuffer(LCD_Addr, DISPLAY_W, DISPLAY_H,
                x, y,
                x + grid_size, y + grid_size,
                color);

        uint8_t bg_r = ((color >> HEX_BIT_SHIFT_11) & HEX_RED_5BIT_MASK) << HEX_BIT_SHIFT_3;
        uint8_t bg_g = ((color >> HEX_BIT_SHIFT_5) & HEX_GREEN_6BIT_MASK) << HEX_BIT_SHIFT_2;
        uint8_t bg_b = (color & HEX_BLUE_5BIT_MASK) << HEX_BIT_SHIFT_3;

        char label[CHAR_STRING_LEN];
        const char* pose_name = progress->pose_names[pose_idx];
        if (strstr(pose_name, "-")) {
            char line1[CHAR_STRING_LEN], line2[CHAR_STRING_LEN];
            const char* hyphen_pos = strchr(pose_name, '-');
            int len1 = hyphen_pos - pose_name;

            strncpy(line1, pose_name, len1);
            line1[len1] = '\0';
            strcpy(line2, hyphen_pos + 1);

            ifx_lcd_set_FGcolor(255, 255, 255);
            ifx_lcd_set_BGcolor(bg_r, bg_g, bg_b);
            ifx_lcd_printf(x + text_offset_x, y + text_offset_y - 8, line1);
            ifx_lcd_printf(x + text_offset_x, y + text_offset_y + 8, line2);
        }
        else
        {
            sprintf(label, "%s", pose_name);
            ifx_lcd_set_FGcolor(0, 0, 0);
            ifx_lcd_set_BGcolor(bg_r, bg_g, bg_b);
            ifx_lcd_printf(x + text_offset_x, y + text_offset_y, label);
        }
    }

    ifx_lcd_set_FGcolor(255, 255, 255);
    ifx_lcd_set_BGcolor(64, 64, 64);
    int title_x = grid_x + ((grid_size + grid_spacing) * grid_cols) / 2 - TITLE_X_OFFSET;
    ifx_lcd_printf(title_x, grid_y - TITLE_Y_OFFSET, "HEAD POSE PROGRESS");

    int legend_x = grid_x + (grid_size + grid_spacing) * grid_cols - 100;
    int legend_y = grid_y + (grid_size + grid_spacing) * grid_rows + 10;
    int line_height = LINE_HEIGHT;

    draw_filled_rect_to_framebuffer(LCD_Addr, DISPLAY_W, DISPLAY_H,
            legend_x, legend_y,
            legend_x + LEGEND_SQUARE_SIZE, legend_y + LEGEND_SQUARE_SIZE,
            color_not_started);
    ifx_lcd_set_BGcolor(64, 64, 64);
    ifx_lcd_printf(legend_x + LEGEND_TEXT_OFFSET, legend_y + LEGEND_Y_OFFSET, "Not Started");

    legend_y += line_height;
    draw_filled_rect_to_framebuffer(LCD_Addr, DISPLAY_W, DISPLAY_H,
            legend_x, legend_y,
            legend_x + LEGEND_SQUARE_SIZE, legend_y + LEGEND_SQUARE_SIZE,
            color_in_progress);
    ifx_lcd_printf(legend_x + LEGEND_TEXT_OFFSET, legend_y + LEGEND_Y_OFFSET, "In Progress");

    legend_y += line_height;
    draw_filled_rect_to_framebuffer(LCD_Addr, DISPLAY_W, DISPLAY_H,
            legend_x, legend_y,
            legend_x + LEGEND_SQUARE_SIZE, legend_y + LEGEND_SQUARE_SIZE,
            color_completed);
    ifx_lcd_printf(legend_x + LEGEND_TEXT_OFFSET, legend_y + LEGEND_Y_OFFSET, "Completed");

    ifx_lcd_draw_Buffer();
    __DMB();
}

static void update_enrollment_display(ifx_faceid_prediction_t *prediction,
        ifx_enrollment_config_t *enrollment_config,
        enrollment_state_t state,
        enrollment_type_t type,
        ifx_on_dev_enroll_stats_t *progress,
        ifx_faceid_rslt_t enrollment_feedback)
{
    if (type != ENROLLMENT_TYPE_ON_DEVICE)
    {
        return;
    }

    if (progress == NULL)
    {
        printf("[LCD_TASK][ERROR] No enrolment progress data available\n");
        return;
    }

    int current_pose = -1;
    if (prediction->count == 1)
    {
        current_pose = ifx_face_id_get_pose_bin_index(enrollment_config, prediction->yaw[0], prediction->pitch[0], prediction->roll[0]);
    }

    draw_enrollment_progress_grid(progress, current_pose, prediction, enrollment_config);

    ifx_lcd_set_FGcolor(COLOR_WHITE, COLOR_WHITE, COLOR_WHITE);
    ifx_lcd_set_BGcolor(0, 0, 128);

    if (state == ENROLLMENT_STATE_WAITING_FOR_REFERENCE)
    {
        ifx_lcd_printf(ALIGN_LEFT, 40, "WAITING FOR REFERENCE FACE");

        if (prediction->count == 1)
        {
            float conf_pct = prediction->conf[0] * 100.0f;

            if (conf_pct >= 90.0f && prediction->frontal_face[0])
            {
                ifx_lcd_set_FGcolor(0, 255, 0);
                ifx_lcd_printf(ALIGN_LEFT, 70, "GOOD FACE DETECTED! HOLD STEADY");
            }
            else
            {
                ifx_lcd_set_FGcolor(255, 0, 0);
                ifx_lcd_printf(ALIGN_LEFT, 70, "LOOK DIRECTLY AT CAMERA (%.1f%%)", conf_pct);
            }
        }
        else if (prediction->count > 1)
        {
            ifx_lcd_set_FGcolor(255, 0, 0);
            ifx_lcd_printf(ALIGN_LEFT, 70, "TOO MANY FACES (%d). NEED JUST ONE.", prediction->count);
        }
        else
        {
            ifx_lcd_set_FGcolor(255, 0, 0);
            ifx_lcd_printf(ALIGN_LEFT, 70, "NO FACE DETECTED");
        }
    }
    else if (state == ENROLLMENT_STATE_COLLECTING)
    {
        ifx_lcd_printf(ALIGN_LEFT, 40, "COLLECTING POSES");

        int complete = 0;
        int in_progress = 0;
        for (int i = NUM_LOOP_START; i < progress->num_poses; i++)
        {
            if (progress->enroll_progress[i] == PROGRESS_COMPLETED)
            {
                complete++;
            }
            else if (progress->enroll_progress[i] == PROGRESS_IN_PROGRESS)
            {
                in_progress++;
            }
        }

        ifx_lcd_set_FGcolor(255, 255, 255);
        ifx_lcd_printf(ALIGN_LEFT, 70, "PROGRESS: %d COMPLETE, %d IN PROGRESS", complete, in_progress);

        if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_POSE_REF_LOW_CONF)
        {
            ifx_lcd_set_FGcolor(255, 165, 0);
            ifx_lcd_printf(ALIGN_LEFT, 100, "HOLD CURRENT POSE STEADY - QUALITY TOO LOW");
        }
        else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_POSE_OUT_OF_RANGE)
        {
            ifx_lcd_set_FGcolor(255, 0, 0);
            ifx_lcd_printf(ALIGN_LEFT, 100, "ADJUST HEAD POSE TO SUPPORTED RANGE");
        }
        else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_FACE_AT_BOUNDARY)
        {
            ifx_lcd_set_FGcolor(255, 0, 0);
            ifx_lcd_printf(ALIGN_LEFT, 100, "MOVE AWAY FROM IMAGE EDGES");
        }
        else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_MULTI_FACE)
        {
            ifx_lcd_set_FGcolor(255, 0, 0);
            ifx_lcd_printf(ALIGN_LEFT, 100, "TOO MANY FACES - ONLY ONE PERSON ALLOWED");
        }
        else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_LOW_SIM_MAIN_REF)
        {
            ifx_lcd_set_FGcolor(128, 0, 128);
            ifx_lcd_printf(ALIGN_LEFT, 100, "FACE TOO DIFFERENT TO MAIN REFERENCE");
        }
        else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_LOW_SIM_POSE_REF)
        {
            ifx_lcd_set_FGcolor(128, 0, 128);
            ifx_lcd_printf(ALIGN_LEFT, 100, "FACE TOO DIFFERENT TO POSE REFERENCE");
        }
        else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_POSE_COMPLETE)
        {
            ifx_lcd_set_FGcolor(0, 255, 0);
            if ((uint32_t)current_pose < (uint32_t)progress->num_poses) {
                ifx_lcd_printf(ALIGN_LEFT, 100, "EXCELLENT! %s POSE COMPLETED", progress->pose_names[current_pose]);
            } else {
                ifx_lcd_printf(ALIGN_LEFT, 100, "EXCELLENT! POSE COMPLETED");
            }
        }
        else
        {
            ifx_lcd_set_FGcolor(255, 255, 0);
            ifx_lcd_printf(ALIGN_LEFT, 100, "MOVE HEAD SLOWLY IN DIFFERENT POSES");
        }

        if (complete == progress->num_poses)
        {
            ifx_lcd_set_FGcolor(0, 255, 0);
            ifx_lcd_set_BGcolor(0, 128, 0);
            ifx_lcd_printf(ALIGN_LEFT, 130, "ALL POSES COMPLETE - AUTO-SAVING...");
        }
        else
        {
            ifx_lcd_set_FGcolor(255, 255, 255);
            ifx_lcd_set_BGcolor(0, 0, 128);
            ifx_lcd_printf(ALIGN_LEFT, 130, "TOUCH BUTTON TO FINISH EARLY OR WAIT FOR AUTO-COMPLETE");
        }
    }
    else if (state == ENROLLMENT_STATE_COMPLETING)
    {
        ifx_lcd_set_FGcolor(255, 255, 255);
        ifx_lcd_set_BGcolor(0, 0, 128);
        ifx_lcd_printf(ALIGN_LEFT, 40, "PROCESSING ENROLLMENT...");

        ifx_lcd_set_FGcolor(0, 255, 0);
        ifx_lcd_set_BGcolor(0, 128, 0);
        ifx_lcd_printf(ALIGN_LEFT, 70, "SAVING USER TO DATABASE...");
    }
}

static void dc_irq_handler(void)
{
    Cy_GFXSS_Clear_DC_Interrupt(base, &gfx_context);
}

static void gpu_irq_handler(void)
{
    Cy_GFXSS_Clear_GPU_Interrupt(base, &gfx_context);
    vg_lite_IRQHandler();
}

void update_lcd_display(ifx_faceid_prediction_t *prediction,
        display_mode_t current_display_mode,
        ifx_faceid_rslt_t enrollment_feedback,
        ifx_enrollment_config_t *enrollment_config)
{
    int16_t * bbox;
    int     id, cid, xtext, ytext;
    int16_t xmin, ymin, xmax, ymax;
    char display_name[2*CHAR_STRING_LEN];

    float time_draw_start = get_time_in_ms();
    vg_lite_error_t error = vg_lite_clear(renderTarget, NULL, BLACK_COLOR);
    if (error)
    {
        printf("\r\n[LCD_TASK][ERROR] vg_lite_clear() returned error %d\r\n", error);
        cleanup();
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }

    error = vg_lite_blit(renderTarget,
            &bgr565,
            &matrix,
            VG_LITE_BLEND_NONE,
            0,
            VG_LITE_FILTER_POINT);
    if (error)
    {
        printf("\r\n[LCD_TASK][ERROR] vg_lite_blit() (320x240 BGR565 ==> display BGR565) returned error %d\r\n", error);
        cleanup();
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }
    vg_lite_flush();
    vg_lite_finish();
    float time_draw_end = get_time_in_ms();
    Prep_bgr565_to_Disp = time_draw_end - time_draw_start;

    for (int i = 0; i < prediction->count; i++)
    {
        bbox = &prediction->bbox_int16[i << 2];
        id = prediction->id[i];
        #ifdef USE_KIT_PSE84_HMI
        xmin  = (int16_t)(bbox[0] * scale_Cam2Disp) + display_offset_x + HMI_BBOX_ROTATION_OFFSET_X;
        xmax  = (int16_t)(bbox[2] * scale_Cam2Disp) + display_offset_x + HMI_BBOX_ROTATION_OFFSET_X;
        #else
        xmin  = (int16_t)(bbox[0] * scale_Cam2Disp) + display_offset_x;
        xmax  = (int16_t)(bbox[2] * scale_Cam2Disp) + display_offset_x;
        #endif
        ymin  = (int16_t)(bbox[1] * scale_Cam2Disp) + display_offset_y;
        ymax  = (int16_t)(bbox[3] * scale_Cam2Disp) + display_offset_y;

        xmin = min(max(xmin, 1), DISPLAY_W-1);
        ymin = min(max(ymin, 1), DISPLAY_H-1);
        xmax = min(max(xmax, 1), DISPLAY_W-1);
        ymax = min(max(ymax, 1), DISPLAY_H-1);

        xtext = xmin;
        ytext = (ymin - 16 >= 0) ? ymin - 16 : ymax;

        if (current_display_mode == DISPLAY_MODE_ENROLLMENT)
        {
            ifx_lcd_set_FGcolor(0, 255, 0);
            ifx_lcd_draw_Rect(xmin, ymin, xmax, ymax);

            if (enrollment_state == ENROLLMENT_STATE_COLLECTING)
            {
#ifdef USE_BIGGER_FONT
                if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_POSE_OUT_OF_RANGE)
                {
                    ifx_set_fg_color((255 << 16) | (255 << 8));
                    ifx_set_bg_color(255 << 16);
                    ifx_print_to_buffer(xtext, ytext - 20, "ADJUST HEAD POSE");
                }
                else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_FACE_AT_BOUNDARY)
                {
                    ifx_set_fg_color((255 << 16) | (255 << 8));
                    ifx_set_bg_color(255 << 16);
                    ifx_print_to_buffer(xtext, ytext - 20, "MOVE AWAY FROM EDGE");
                }
                else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_POSE_REF_LOW_CONF)
                {
                    ifx_set_fg_color((255 << 16) | (255 << 8));
                    ifx_set_bg_color((255 << 16) | (165 << 8));
                    ifx_print_to_buffer(xtext, ytext - 20, "IMPROVE POSE QUALITY");
                }
                else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_MULTI_FACE)
                {
                    ifx_set_fg_color((255 << 16) | (255 << 8) | (255));
                    ifx_set_bg_color(255 << 16);
                    ifx_print_to_buffer(xtext, ytext - 20, "TOO MANY FACES");
                }
                else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_POSE_COMPLETE)
                {
                    ifx_set_fg_color(0);
                    ifx_set_bg_color(255 << 8);
                    ifx_print_to_buffer(xtext, ytext - 20, "POSE COMPLETE!");
                }
                else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_LOW_SIM_MAIN_REF || enrollment_feedback == IFX_FACEID_RSLT_ENROLL_LOW_SIM_POSE_REF)
                {
                    ifx_set_fg_color((255 << 16) | (255 << 8) | (255));
                    ifx_set_bg_color(128 << 16 | 128);
                    ifx_print_to_buffer(xtext, ytext - 20, "DIFFERENT PERSON?");
                }
                else
                {
                    ifx_set_fg_color((255 << 16) | (255 << 8) | (255));
                    ifx_set_bg_color(128 << 8);
                    ifx_print_to_buffer(xtext, ytext - 20, "ENROLLING...");
                }
                ifx_draw_buffer(renderTarget->memory);
#else
                if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_POSE_OUT_OF_RANGE)
                {
                    ifx_lcd_set_FGcolor(255, 255, 0);
                    ifx_lcd_set_BGcolor(255, 0, 0);
                    ifx_lcd_printfToBuffer(xtext, ytext, "ADJUST HEAD POSE");
                }
                else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_FACE_AT_BOUNDARY)
                {
                    ifx_lcd_set_FGcolor(255, 255, 0);
                    ifx_lcd_set_BGcolor(255, 0, 0);
                    ifx_lcd_printfToBuffer(xtext, ytext, "MOVE AWAY FROM EDGE");
                }
                else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_POSE_REF_LOW_CONF)
                {
                    ifx_lcd_set_FGcolor(255, 255, 0);
                    ifx_lcd_set_BGcolor(255, 165, 0);
                    ifx_lcd_printfToBuffer(xtext, ytext, "IMPROVE POSE QUALITY");
                }
                else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_MULTI_FACE)
                {
                    ifx_lcd_set_FGcolor(255, 255, 255);
                    ifx_lcd_set_BGcolor(255, 0, 0);
                    ifx_lcd_printfToBuffer(xtext, ytext, "TOO MANY FACES");
                }
                else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_POSE_COMPLETE)
                {
                    ifx_lcd_set_FGcolor(0, 0, 0);
                    ifx_lcd_set_BGcolor(0, 255, 0);
                    ifx_lcd_printfToBuffer(xtext, ytext, "POSE COMPLETE!");
                }
                else if (enrollment_feedback == IFX_FACEID_RSLT_ENROLL_LOW_SIM_MAIN_REF || enrollment_feedback == IFX_FACEID_RSLT_ENROLL_LOW_SIM_POSE_REF)
                {
                    ifx_lcd_set_FGcolor(255, 255, 255);
                    ifx_lcd_set_BGcolor(128, 0, 128);
                    ifx_lcd_printfToBuffer(xtext, ytext, "DIFFERENT PERSON?");
                }
                else
                {
                    ifx_lcd_set_FGcolor(255, 255, 255);
                    ifx_lcd_set_BGcolor(0, 128, 0);
                    ifx_lcd_printfToBuffer(xtext, ytext, "ENROLLING...");
                }
#endif /* USE_BIGGER_FONT */
            }
            else
            {
#ifdef USE_BIGGER_FONT
                ifx_set_fg_color((255 << 16) | (255 << 8) | (255));
                ifx_set_bg_color(128 << 8);
                ifx_print_to_buffer(xtext, ytext - 20, "ENROLLING...");
                ifx_draw_buffer(renderTarget->memory);
#else
                ifx_lcd_set_FGcolor(255, 255, 255);
                ifx_lcd_set_BGcolor(0, 128, 0);
                ifx_lcd_printfToBuffer(xtext, ytext, "ENROLLING...");
#endif /* USE_BIGGER_FONT */
            }
        }
        else
        {
            cid = (id >= 0) ? (id % 7) + 1 : 0;
            ifx_lcd_set_FGcolor(color_r[cid], color_g[cid], color_b[cid]);
            ifx_lcd_draw_Rect(xmin, ymin, xmax, ymax);

#ifdef DRAW_HEAD_POSE_AXES
            int16_t tdx = (int16_t)(xmin + ((xmax - xmin) / 2));
            int16_t tdy = (int16_t)(ymin + ((ymax - ymin) / 2));
            ifx_lcd_draw_HeadPoseAxes(tdx, tdy, prediction->yaw[i], prediction->pitch[i], prediction->roll[i]);
#endif /* DRAW_HEAD_POSE_AXES */
#ifdef DRAW_FACIAL_LANDMARKS
            int16_t plot_landmarks[10];
            for (int l = 0; l < 10; l++) {
                if (l < 5)
                {
                    plot_landmarks[l] = (int16_t)(prediction->landmarks[l] * scale_Cam2Disp) + display_offset_x;
                }
                else
                {
                    plot_landmarks[l] = (int16_t)(prediction->landmarks[l] * scale_Cam2Disp) + display_offset_y;
                }
            }
            ifx_lcd_draw_FacialLandmarks(plot_landmarks);
#endif /* DRAW_FACIAL_LANDMARKS */

#ifdef USE_BIGGER_FONT
            ifx_set_fg_color(((255 - color_r[cid]) << 16) | ((255 - color_g[cid]) << 8) | (255 - color_b[cid]));
#else
            ifx_lcd_set_FGcolor(255 - color_r[cid], 255 - color_g[cid], 255 - color_b[cid]);
#endif /* USE_BIGGER_FONT */

            if (id >= 0)
            {
                if (prediction->is_tracked[i])
                {
                    snprintf(display_name, sizeof(display_name), "*%s*", prediction->class_string[i]);
                }
                else
                {
                    snprintf(display_name, sizeof(display_name), "%s", prediction->class_string[i]);
                }

#ifdef USE_BIGGER_FONT
                ifx_set_bg_color((color_r[cid] << 16) | (color_g[cid] << 8) | color_b[cid]);
#ifdef PRINT_SCORES
                ifx_print_to_buffer(xtext, ytext - 20, "%s, %.2f %d", display_name, prediction->similarity[i], id);
#else
                ifx_print_to_buffer(xtext, ytext - 20, "%s", display_name);
#endif
                ifx_draw_buffer(renderTarget->memory);
#else
                ifx_lcd_set_BGcolor(color_r[cid], color_g[cid], color_b[cid]);
#ifdef PRINT_SCORES
                ifx_lcd_printfToBuffer(xtext, ytext, "%s, %.2f %d", display_name, prediction->similarity[i], id);
#else
                ifx_lcd_printfToBuffer(xtext, ytext, "%s", display_name);
#endif
#endif /* USE_BIGGER_FONT */
            }
            else
            {
#ifdef USE_BIGGER_FONT
                ifx_set_fg_color((255 << 16) | (255 << 8) | 255);
                ifx_set_bg_color(255 << 16);
#ifdef PRINT_SCORES
                ifx_print_to_buffer(xtext, ytext - 20, "Unknown, %.2f", prediction->similarity[i]);
#else
                ifx_print_to_buffer(xtext, ytext - 20, "Unknown");
#endif
                ifx_draw_buffer(renderTarget->memory);
#else
                ifx_lcd_set_FGcolor(COLOR_WHITE, COLOR_WHITE, COLOR_WHITE);
                ifx_lcd_set_BGcolor(HEX_RED_BACKGROUND, 0, 0);
#ifdef PRINT_SCORES
                ifx_lcd_printfToBuffer(xtext, ytext, "Unknown, %.2f", prediction->similarity[i]);
#else
                ifx_lcd_printfToBuffer(xtext, ytext, "Unknown");
#endif
#endif /* USE_BIGGER_FONT */
            }
        }

        ifx_lcd_draw_Buffer();
    }

    display_database_status();

    ifx_lcd_set_FGcolor(255, 255, 0);
    ifx_lcd_set_BGcolor(0, 0, 255);
    if (current_display_mode == DISPLAY_MODE_INFERENCE)
    {
        ifx_lcd_printf(ALIGN_LEFT, 10, "INFERENCE MODE");
    }
    else
    {
#ifndef DISABLE_ONDEV_ENROLL
        ifx_lcd_printf(ALIGN_LEFT, 10, "ENROLMENT MODE");

        if (enrollment_type == ENROLLMENT_TYPE_ON_DEVICE)
        {
            ifx_on_dev_enroll_stats_t enrollment_progress;
            ifx_faceid_rslt_t prog_result = ifx_on_device_enrollment(NULL, NULL, ENROLL_MODE_STATUS, &enrollment_progress, enrollment_config);

            if (prog_result == IFX_FACEID_RSLT_SUCCESS)
            {
                update_enrollment_display(prediction, enrollment_config, enrollment_state, enrollment_type, &enrollment_progress, enrollment_feedback);
            }
        }
#endif /* DISABLE_ONDEV_ENROLL */
    }

    ifx_lcd_set_FGcolor(0, 255, 0);
    ifx_lcd_set_BGcolor(0, 0, 0);

#ifdef SHOW_INFERENCING_TIME
    ifx_lcd_printf(ALIGN_RIGHT, FPS_TXT_Y_POS, "Model %5.1f ms", model_inferencing_time);
#else
    ifx_lcd_printf(ALIGN_RIGHT, FPS_TXT_Y_POS, "%5.1f Model FPS", fps);
#endif /* SHOW_INFERENCING_TIME */

#ifdef PLOT_ALIGNED_FACES
    if (prediction->count > 0)
    {
        plot_aligned_faces_bottom();
    }
#endif /* PLOT_ALIGNED_FACES */

    if (should_show_database_full_overlay())
    {
        display_database_full_overlay();
    }

    __DMB();
}

uint8_t * getInputImage(void)
{
    vg_lite_error_t error;
    float time_draw_start = get_time_in_ms();
    float current_time = time_draw_start;

    __DMB();
    uint8_t workBuffer = lastBuffer;
    uint8_t bufReady = 0;

    if (workBuffer >= NUM_IMAGE_BUFFERS)
    {
        printf("[LCD_TASK] Invalid lastBuffer %d, using buffer 0\n", workBuffer);
        workBuffer = 0;
    }

    bufReady = _ImageBuff[workBuffer].BufReady;
    __DMB();

    if (bufReady == 0)
    {
        uint8_t altBuffer = (workBuffer + 1) % NUM_IMAGE_BUFFERS;
        __DMB();
        if (_ImageBuff[altBuffer].BufReady == 1) {
            workBuffer = altBuffer;
            bufReady = 1;
            printf("[LCD_TASK] Primary buffer %d not ready, using buffer %d\n", lastBuffer, workBuffer);
        }
        __DMB();
    }

    if (bufReady == 0)
    {
        if (last_successful_frame_time == 0)
        {
            last_successful_frame_time = current_time;
        }

        float time_since_last_frame = current_time - last_successful_frame_time;

        if (time_since_last_frame > watchdog_timeout)
        {
            if (recovery_attempts == 0)
            {
                printf("[LCD_TASK][TIMEOUT] No frames for %.1f seconds\n", time_since_last_frame / 1000.0f);
                recovery_attempts = 1;
            }
        }
        return NULL;
    }

    if (recovery_attempts > 0)
    {
        printf("[LCD_TASK][RECOVERY] Frame received after timeout\n");
        recovery_attempts = 0;
    }
    last_successful_frame_time = current_time;

    __DMB();
    if (_ImageBuff[workBuffer].NumBytes != CAMERA_BUFFER_SIZE)
    {
        _ImageBuff[workBuffer].NumBytes = 0;
        __DMB();
        _ImageBuff[workBuffer].BufReady = 0;
        __DMB();
        return NULL;
    }

    float time_draw_1 = get_time_in_ms();
    error = vg_lite_blit(&bgr565, &usb_yuv_frames[workBuffer], NULL,
            VG_LITE_BLEND_NONE, 0, VG_LITE_FILTER_POINT);
    if (error) {
        printf("\r\n[LCD_TASK][ERROR] vg_lite_blit() error %d\r\n", error);
        _ImageBuff[workBuffer].NumBytes = 0;
        __DMB();
        _ImageBuff[workBuffer].BufReady = 0;
        __DMB();
        cleanup();
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }
    vg_lite_flush();
    vg_lite_finish();

#ifndef ENABLE_WEB_STREAMING
    _ImageBuff[workBuffer].NumBytes = 0;
    __DMB();
    _ImageBuff[workBuffer].BufReady = 0;
    __DMB();
#endif

    if (!point3mp_camera_enabled) {
        mirrorImage(&bgr565);
    }

    float time_draw_3 = get_time_in_ms();
#ifdef USE_KIT_PSE84_HMI
    rotate_frame(bgr565.memory, Image_buf_bgr565_rotated);
    ifx_image_conv_RGB565_to_RGB888(Image_buf_bgr565_rotated, CAMERA_HEIGHT, CAMERA_WIDTH,
            Image_buf_bgr888, IMAGE_WIDTH, IMAGE_HEIGHT);
#else
    ifx_image_conv_RGB565_to_RGB888(bgr565.memory, CAMERA_WIDTH, CAMERA_HEIGHT,
            Image_buf_bgr888, IMAGE_WIDTH, IMAGE_HEIGHT);
#endif /* USE_KIT_PSE84_HMI */

    float time_draw_end = get_time_in_ms();

#ifdef ENABLE_WEB_STREAMING
    extern bool chunked_stream_is_active(void);
    extern bool chunked_stream_push_frame(const uint16_t *rgb565);
    if (chunked_stream_is_active())
    {
        chunked_stream_push_frame((uint16_t*)bgr565.memory);
    }

    _ImageBuff[workBuffer].NumBytes = 0;
    __DMB();
    _ImageBuff[workBuffer].BufReady = 0;
    __DMB();
#endif

    Time_getInputImage      = time_draw_end - time_draw_start;
    Prep_Wait_Buf           = time_draw_1   - time_draw_start;
    Prep_YUV422_to_bgr565   = time_draw_3   - time_draw_1;
    Prep_RGB565_to_RGB888   = time_draw_end - time_draw_3;

#ifdef TEST_SAVED_IMAGE
    ifx_image_conv_RGB888_to_RGB565(one_detection, ONE_DETECTION_WIDTH, ONE_DETECTION_HEIGHT,
            bgr565.memory, CAMERA_WIDTH, CAMERA_HEIGHT);
    size_t copy_size = min(ONE_DETECTION_SIZE, sizeof(Image_buf_bgr888));
    memcpy(Image_buf_bgr888, one_detection, copy_size);
#endif /* TEST_SAVED_IMAGE */

    return Image_buf_bgr888;
}

void VG_LITE_ERROR_EXIT(char *msg, vg_lite_error_t vglite_status)
{
    printf("[LCD_TASK][ERROR] %s %d\r\n", msg, vglite_status);
    cleanup();
    CY_ASSERT(0);
}

void VG_switch_frame(void)
{
    static int _current_buffer = 0;

    vg_lite_flush();
    vg_lite_finish();

    Cy_GFXSS_Set_FrameBuffer(base, (uint32_t*) renderTarget->address, &gfx_context);
    __DMB();

    _current_buffer ^= 1;
    renderTarget = &display_buffer[_current_buffer];

    __DMB();
}

void cm55_ns_gfx_task(void *arg)
{
    CY_UNUSED_PARAMETER(arg);
    ifx_faceid_rslt_t   ifx_result = IFX_FACEID_RSLT_SUCCESS;
    ifx_faceid_rslt_t db_update_result;

    cy_en_gfx_status_t  status = CY_GFX_SUCCESS;
    cy_en_sysint_status_t sysint_status = CY_SYSINT_SUCCESS;
    vg_lite_error_t     vglite_status = VG_LITE_SUCCESS;

    uint8_t *image_buf = NULL;

    ifx_faceid_prediction_t prediction;
    ifx_faceid_opt_t opt = {
            .image_width    = IMAGE_WIDTH,
            .image_height   = IMAGE_HEIGHT,
            .scaled_width   = 0,
            .scaled_height  = 0
    };

    display_mode_t current_display_mode = DISPLAY_MODE_INFERENCE;

    float time_model_start = 0.0f;
    float time_model_end = 0.0f;

    #if defined(USE_KIT_PSE84_HMI)
    memset((void *)contiguous_mem, 0, FRAME_BUFFER_SIZE * 2U);
    #endif

    GFXSS_config.dc_cfg->gfx_layer_config->buffer_address    = (gctADDRESS *) vglite_heap_base;
    GFXSS_config.dc_cfg->gfx_layer_config->uv_buffer_address = (gctADDRESS *) vglite_heap_base;

    status = Cy_GFXSS_Init(base, &GFXSS_config, &gfx_context);
    if (CY_GFX_SUCCESS != status)
    {
        printf("[LCD_TASK][ERROR] Graphics subsystem initialization failed: Cy_GFXSS_Init() returned error %d\r\n", status);
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }

    sysint_status = Cy_SysInt_Init(&dc_irq_cfg, dc_irq_handler);
    if (CY_SYSINT_SUCCESS != sysint_status)
    {
        printf("[LCD_TASK][ERROR] Error in registering DC interrupt: %d\r\n", sysint_status);
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }
    NVIC_EnableIRQ(GFXSS_DC_IRQ);
    Cy_GFXSS_Clear_DC_Interrupt(base, &gfx_context);

    sysint_status = Cy_SysInt_Init(&gpu_irq_cfg, gpu_irq_handler);
    if (CY_SYSINT_SUCCESS != sysint_status)
    {
        printf("[LCD_TASK][ERROR] Error in registering GPU interrupt: %d\r\n", sysint_status);
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }

    Cy_GFXSS_Enable_GPU_Interrupt(base);
    NVIC_EnableIRQ(GFXSS_GPU_IRQ);

    #if defined(USE_KIT_PSE84_HMI)
    cy_rslt_t result;
    uint8_t brightness_level = 100;

    result = mtb_display_st7701s_init(GFXSS_GFXSS_MIPIDSI, &st7701s_backlight_cfg);

    if (CY_RSLT_SUCCESS != result)
    {
        printf("ST7701S 4-Inch display init failed with status = %u\r\n", (unsigned int) result);
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }

    mtb_display_st7701s_set_brightness(brightness_level);
    #else
    cy_en_scb_i2c_status_t i2c_result = CY_SCB_I2C_SUCCESS;

    i2c_result = Cy_SCB_I2C_Init(DISPLAY_I2C_CONTROLLER_HW,
            &DISPLAY_I2C_CONTROLLER_config, &disp_i2c_controller_context);

    if (CY_SCB_I2C_SUCCESS != i2c_result)
    {
        printf("I2C controller initialization failed !!\r\n");
#ifndef ENABLE_WEB_STREAMING
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
#endif
    }

    sysint_status = Cy_SysInt_Init(&i2c_controller_irq_cfg,
            &i2c_controller_interrupt);

    if (CY_SYSINT_SUCCESS != sysint_status)
    {
        printf("I2C controller interrupt initialization failed\r\n");
#ifndef ENABLE_WEB_STREAMING
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
#endif
    }

    NVIC_EnableIRQ(i2c_controller_irq_cfg.intrSrc);
    Cy_SCB_I2C_Enable(DISPLAY_I2C_CONTROLLER_HW);
    Cy_SysLib_Delay(I2C_DELAY_MS);

    i2c_result = mtb_disp_waveshare_4p3_init(DISPLAY_I2C_CONTROLLER_HW,
            &disp_i2c_controller_context);

    if (CY_SCB_I2C_SUCCESS != i2c_result)
    {
        printf("Waveshare 4.3-Inch display init failed with status = %u\r\n", (unsigned int) i2c_result);
#ifndef ENABLE_WEB_STREAMING
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
#endif
    }
    #endif

    ifx_lcd_set_Display_size(DISPLAY_W, DISPLAY_H);

    vg_module_parameters_t vg_params;
    vg_params.register_mem_base = (uint32_t) GFXSS_GFXSS_GPU_GCNANO;
    vg_params.gpu_mem_base[VG_PARAMS_POS] = GPU_MEM_BASE;
    vg_params.contiguous_mem_base[VG_PARAMS_POS] = vglite_heap_base;
    vg_params.contiguous_mem_size[VG_PARAMS_POS] = VGLITE_HEAP_SIZE;

    vg_lite_init_mem(&vg_params);

    vglite_status = vg_lite_init(256, 256);
    if (VG_LITE_SUCCESS != vglite_status)
    {
        VG_LITE_ERROR_EXIT("vg_lite engine init failed: vg_lite_init() returned error %d\r\n", vglite_status);
    }

    for (int ii = 0; ii < 2; ii++)
    {
        display_buffer[ii].width  = DISPLAY_W;
        display_buffer[ii].height = DISPLAY_H;
        display_buffer[ii].format = VG_LITE_BGR565;
        vglite_status = vg_lite_allocate(&display_buffer[ii]);
        if (VG_LITE_SUCCESS != vglite_status) {
            VG_LITE_ERROR_EXIT("display_buffer[] allocation failed in vglite space: vg_lite_allocate() returned error %d\r\n", vglite_status);
        }
    }
    renderTarget = &display_buffer[0];

    for (int i = 0; i < NUM_IMAGE_BUFFERS; i++)
    {
        usb_yuv_frames[i].width  = CAMERA_WIDTH;
        usb_yuv_frames[i].height = CAMERA_HEIGHT;
        usb_yuv_frames[i].format = VG_LITE_YUYV;
        usb_yuv_frames[i].image_mode = VG_LITE_NORMAL_IMAGE_MODE;
        vglite_status = vg_lite_allocate(&usb_yuv_frames[i]);
        if (VG_LITE_SUCCESS != vglite_status)
        {
            VG_LITE_ERROR_EXIT("camera buffers allocation failed in vglite space: vg_lite_allocate() returned error %d\r\n", vglite_status);
        }
    }

    bgr565.width  = CAMERA_WIDTH;
    bgr565.height = CAMERA_HEIGHT;
    bgr565.format = VG_LITE_BGR565;
    bgr565.image_mode = VG_LITE_NORMAL_IMAGE_MODE;
    bgr565.stride = CAMERA_WIDTH * 2;
    bgr565.handle = 0;
    bgr565.memory = (void *)Image_buf_bgr565;
    bgr565.address = (uint32_t)Image_buf_bgr565;

    vglite_status = vg_lite_clear(renderTarget, NULL, BLACK_COLOR);
    if (VG_LITE_SUCCESS != vglite_status)
    {
        VG_LITE_ERROR_EXIT("Clear failed: vg_lite_clear() returned error %d\r\n", vglite_status);
    }

    vg_lite_identity(&matrix);

    float scale_Cam2Disp_x = (float)DISPLAY_W / (float)CAMERA_WIDTH;
    float scale_Cam2Disp_y = (float)DISPLAY_H / (float)CAMERA_HEIGHT;
    scale_Cam2Disp = max(scale_Cam2Disp_x, scale_Cam2Disp_y);

    vg_lite_scale(scale_Cam2Disp, scale_Cam2Disp, &matrix);

    float translate_x = (DISPLAY_W / scale_Cam2Disp - CAMERA_WIDTH) * 0.5f;
    float translate_y = (DISPLAY_H / scale_Cam2Disp - CAMERA_HEIGHT) * 0.5f;

    display_offset_x = (DISPLAY_W - scale_Cam2Disp * IMAGE_WIDTH) / 2;
    display_offset_y = (DISPLAY_H - scale_Cam2Disp * CAMERA_HEIGHT) / 2;

    vg_lite_translate(translate_x, translate_y, &matrix);

#ifdef USE_KIT_PSE84_HMI
    vg_lite_identity(&matrix);
    vg_lite_translate(ROTATE_MATRIX_X, ROTATE_MATRIX_Y, &matrix);
    vg_lite_rotate(ROTATE_ANGLE, &matrix);
    vg_lite_scale(FLIP_MATRIX_X, FLIP_MATRIX_Y, &matrix);
    vg_lite_translate(-ROTATE_MATRIX_X, -ROTATE_MATRIX_Y, &matrix);
    vg_lite_scale(scale_Cam2Disp, scale_Cam2Disp, &matrix);
#endif /* USE_KIT_PSE84_HMI */

    touch_input_dev_init();

    for (uint8_t i = 0; i < BUTTON_ID_MAX; i++)
    {
        touch_button_event[i].event = TOUCH_BUTTON_EVENT_RELEASED;
        touch_button_event[i].pressed = false;
        touch_button_event[i].released = false;
    }

    cy_en_rram_status_t rram_status = Cy_RRAM_TSReadByteArray(RRAMC0,
            (uint32_t) &enrolled_user_faceid_embeddings,
            (uint8_t *) &faceid_embeddings,
            sizeof(enrolled_user_faceid_embeddings));

    if (CY_RRAM_SUCCESS != rram_status)
    {
        printf("[ERROR] Failed to read enrolled user data from NVM database\r\n");
    }

    printf("[LCD_TASK] Configuring enrolment parameters...\n");
    ifx_enrollment_config_t enrollment_config = {0};
    ifx_result = ifx_face_id_get_enrollment_config(&enrollment_config);
    if (ifx_result != IFX_FACEID_RSLT_SUCCESS)
    {
        printf("[LCD_TASK][ERROR] Failed to get enrolment config: %d\n", ifx_result);
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }
    enrollment_config.num_poses = NUM_POSES;

    printf("[LCD_TASK] Configuring inference parameters...\n");
    ifx_inference_config_t inference_config = {0};
    ifx_result = ifx_face_id_get_inference_config(&inference_config);
    if (ifx_result == IFX_FACEID_RSLT_SUCCESS)
    {
        if (Logitech_camera_enabled == 0) {
            inference_config.thresh_kp_conf = 0.7;
            inference_config.thresh_det_conf = 0.275;
            inference_config.default_face_id_sim_th = 0.5;
        }
    }
    else
    {
        printf("[LCD_TASK][ERROR] Failed to get inference config: %d\n", ifx_result);
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }

    ifx_result = ifx_face_id_init(&opt, &prediction, &faceid_embeddings, &inference_config, &enrollment_config);
    if (IFX_FACEID_RSLT_SUCCESS != ifx_result)
    {
        printf("\r\n[LCD_TASK][ERROR] ifx_face_id_init: fail\r\n\n");
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }

    uint16_t desired_display_h = DISPLAY_H;
    uint16_t desired_display_w = DISPLAY_W;

    bool display_error = true;
    if (GFXSS_dc_config.display_width != desired_display_w)
    {
        printf("\n[LCD_ERROR] GFXSS_dc_config.display_width = %" PRIu32 "\n", GFXSS_dc_config.display_width);
    }
    else if (GFXSS_dc_config.display_height != desired_display_h) {
        printf("\n[LCD_ERROR] GFXSS_dc_config.display_height = %" PRIu32 "\n", GFXSS_dc_config.display_height);
    }
    else if (GFXSS_dc_config.gfx_layer_config->width != desired_display_w)
    {
        printf("\n[LCD_ERROR] GFXSS_dc_config.gfx_layer_config.width = %d\n", GFXSS_dc_config.gfx_layer_config->width);
    }
    else if (GFXSS_dc_config.gfx_layer_config->height != desired_display_h)
    {
        printf("\n[LCD_ERROR] GFXSS_dc_config.gfx_layer_config.height = %d\n", GFXSS_dc_config.gfx_layer_config->height);
    }
    else if (GFXSS_mipidsi_display_params.hdisplay != desired_display_w)
    {
        printf("\n[LCD_ERROR] GFXSS_mipidsi_display_params.hdisplay = %d\n", GFXSS_mipidsi_display_params.hdisplay);
    }
    else if (GFXSS_mipidsi_display_params.vdisplay != desired_display_h)
    {
        printf("\n[LCD_ERROR] GFXSS_mipidsi_display_params.vdisplay = %d\n", GFXSS_mipidsi_display_params.vdisplay);
    }
    else
    {
        display_error = false;
    }
    if (display_error == true)
    {
        printf("\nPlease adjust your design.modus as appropraite for your selected build option display.\r\n");
        CY_ASSERT(NUM_CY_ASSERT_VALUE);
    }

    printf("[LCD_TASK] Clearing all buffers at startup\n");
    for (int i = 0; i < NUM_IMAGE_BUFFERS; i++)
    {
        _ImageBuff[i].BufReady = 0;
        _ImageBuff[i].NumBytes = 0;
    }
    __DMB();

    init_buffer_system();

    printf("[LCD_TASK] Initializing database user count...\n");
    ifx_faceid_rslt_t db_result = update_database_user_count();
    if (db_result != IFX_FACEID_RSLT_SUCCESS)
    {
        printf("[LCD_TASK][WARNING] Failed to initialize database user count: %d\n", db_result);
    }
    else
    {
        printf("[LCD_TASK] Database initialized with %d users\n", current_user_count);
    }

    ifx_faceid_rslt_t current_enrollment_feedback = IFX_FACEID_RSLT_SUCCESS;

    vTaskDelay(pdMS_TO_TICKS(1200));

    printf("[LCD_TASK] Starting while loop for model inference ...\n");

    while (1)
    {
        if (g_screen == APP_SCREEN_MENU)
        {
            nomad_menu_draw((uint16_t *)renderTarget->memory,
                            DISPLAY_W, DISPLAY_H,
                            12, 16, 9,
                            g_menu_pressed);
            SCB_CleanDCache_by_Addr((uint32_t *)renderTarget->memory,
                                    DISPLAY_W * DISPLAY_H * 2);
            VG_switch_frame();
            __DMB();
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }

        if (_device_connected)
        {
            image_buf = getInputImage();
            if (image_buf == NULL)
            {
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }

#ifdef ENABLE_WEB_STREAMING
            bool is_uart_streaming = chunked_stream_is_active();
#endif

            db_update_result = update_database_user_count();
            if (db_update_result != IFX_FACEID_RSLT_SUCCESS) {
                printf("[LCD_TASK][WARNING] Failed to update database user count: %d\n", db_update_result);
            }

            bool augment = (enrollment_state == ENROLLMENT_STATE_COLLECTING);
            time_model_start = ifx_time_get_ms_f();

            ifx_result = ifx_face_id_inference(
                    image_buf,
                    &opt,
                    &prediction,
                    &faceid_embeddings,
                    augment,
                    &inference_config);

            if (ifx_result != IFX_FACEID_RSLT_SUCCESS)
            {
                printf("[LCD_TASK][ERROR] Face inference failed with error: %u\n", ifx_result);
            }
            else if (g_screen == APP_SCREEN_LOCK)
            {
                /* На экране блокировки: если лицо распознано — пускаем в меню */
                for (int i = 0; i < prediction.count; i++)
                {
                    if (prediction.id[i] >= 0)
                    {
                        g_screen = APP_SCREEN_MENU;
                        break;
                    }
                }
            }
            else if (enrollment_type == ENROLLMENT_TYPE_ON_DEVICE)
            {
                ifx_on_dev_enroll_stats_t progress;
                ifx_faceid_rslt_t enroll_result = IFX_FACEID_RSLT_SUCCESS;

                if (enrollment_state == ENROLLMENT_STATE_WAITING_FOR_REFERENCE)
                {
                    enroll_result = ifx_on_device_enrollment(&prediction, &opt, ENROLL_MODE_INIT, &progress, &enrollment_config);
                    current_enrollment_feedback = enroll_result;
                    if (enroll_result == IFX_FACEID_RSLT_SUCCESS)
                    {
                        printf("[LCD_TASK] Reference face acquired, now collecting poses\n");
                        enrollment_state = ENROLLMENT_STATE_COLLECTING;
#ifdef ENABLE_WEB_STREAMING
                        if (chunked_stream_is_active())
                        {
                            char user_name[20];
                            snprintf(user_name, sizeof(user_name), "User_%d", current_user_count);

                            uint8_t current_pose = 0;
                            if (prediction.count == 1)
                            {
                                int pose_idx = ifx_face_id_get_pose_bin_index(&enrollment_config, prediction.yaw[0], prediction.pitch[0], prediction.roll[0]);
                                printf("[ENROLL_REF] Yaw=%.1f, Pitch=%.1f, Roll=%.1f -> Pose=%d\n",
                                    (double)prediction.yaw[0], (double)prediction.pitch[0], (double)prediction.roll[0], pose_idx);
                                if ((uint32_t)pose_idx < (uint32_t)progress.num_poses) {
                                    current_pose = (uint8_t)pose_idx;
                                }
                            }
                            else
                            {
                                for (int i = 0; i < progress.num_poses; i++)
                                {
                                    if (progress.enroll_progress[i] == PROGRESS_IN_PROGRESS)
                                    {
                                        current_pose = i;
                                        break;
                                    }
                                }
                            }

                            uint8_t completed = 0;
                            for (int i = 0; i < progress.num_poses; i++)
                            {
                                if (progress.enroll_progress[i] == PROGRESS_COMPLETED) completed++;
                            }
                            uint8_t progress_percent = (completed * 100) / progress.num_poses;

                            uint8_t pose_progress[MAX_ENROLLMENT_POSES] = {0};
                            for (int i = 0; i < progress.num_poses && i < MAX_ENROLLMENT_POSES; i++)
                            {
                                pose_progress[i] = (progress.enroll_progress[i] == PROGRESS_COMPLETED) ? 100 :
                                                (progress.enroll_progress[i] == PROGRESS_IN_PROGRESS) ? 50 : 0;
                            }

                            chunked_stream_push_enrollment_progress(2, current_pose, progress.num_poses,
                                                                progress_percent, pose_progress, user_name);
                        }
#endif
                    }
                    else if (enroll_result != IFX_FACEID_RSLT_ENROLL_WAITING)
                    {
                        printf("[LCD_TASK][ERROR] Failed to initialize enrolment\n");
                        enrollment_state = ENROLLMENT_STATE_NONE;
                        enrollment_type = ENROLLMENT_TYPE_NONE;
                        current_display_mode = DISPLAY_MODE_INFERENCE;
                    }
                }
                else if (enrollment_state == ENROLLMENT_STATE_COLLECTING)
                {
                    enroll_result = ifx_on_device_enrollment(&prediction, &opt, ENROLL_MODE_UPDATE, &progress, &enrollment_config);

#ifdef ENABLE_WEB_STREAMING
                    static uint32_t enroll_update_count = 0;
                    if (chunked_stream_is_active() && (++enroll_update_count % 3) == 0)
                    {
                        char user_name[20];
                        snprintf(user_name, sizeof(user_name), "User_%d", current_user_count);

                        uint8_t current_pose = 0;
                        if (prediction.count == 1)
                        {
                            int pose_idx = ifx_face_id_get_pose_bin_index(&enrollment_config, prediction.yaw[0], prediction.pitch[0], prediction.roll[0]);
                            printf("[ENROLL] Yaw=%.1f, Pitch=%.1f, Roll=%.1f -> Pose=%d\n",
                                (double)prediction.yaw[0], (double)prediction.pitch[0], (double)prediction.roll[0], pose_idx);
                            if ((uint32_t)pose_idx < (uint32_t)progress.num_poses)
                            {
                                current_pose = (uint8_t)pose_idx;
                            }
                        }
                        else
                        {
                            for (int i = 0; i < progress.num_poses; i++)
                            {
                                if (progress.enroll_progress[i] != PROGRESS_COMPLETED)
                                {
                                    current_pose = i;
                                    break;
                                }
                            }
                        }

                        uint8_t completed = 0;
                        for (int i = 0; i < progress.num_poses; i++)
                        {
                            if (progress.enroll_progress[i] == PROGRESS_COMPLETED) completed++;
                        }
                        uint8_t progress_percent = (completed * 100) / progress.num_poses;

                        uint8_t pose_progress[MAX_ENROLLMENT_POSES] = {0};
                        for (int i = 0; i < progress.num_poses && i < MAX_ENROLLMENT_POSES; i++)
                        {
                            pose_progress[i] = (progress.enroll_progress[i] == PROGRESS_COMPLETED) ? 100 :
                                            (progress.enroll_progress[i] == PROGRESS_IN_PROGRESS) ? 50 : 0;
                        }

                        chunked_stream_push_enrollment_progress(2, current_pose, progress.num_poses,
                                                            progress_percent, pose_progress, user_name);
                    }
#endif
                    current_enrollment_feedback = enroll_result;
                    if (is_enrollment_complete(&progress))
                    {
                        enrollment_state = ENROLLMENT_STATE_COMPLETING;
                        ifx_result = ifx_complete_on_device_enrollment(&faceid_embeddings, &enrollment_config, &inference_config);
                        if (ifx_result == IFX_FACEID_RSLT_SUCCESS)
                        {
                            printf("[LCD_TASK] On-device enrolment completed automatically!\n");

                            if (CY_RRAM_SUCCESS != ifx_copy_embeddings_to_nvm((uint32_t) &enrolled_user_faceid_embeddings,
                                    (uint8_t *) &faceid_embeddings,
                                    sizeof(faceid_embeddings)))
                            {
                                printf("[LCD_TASK][ERROR] Failed to add enrolled user data to the NVM database\r\n");
                            }
                            else
                            {
                                printf("[LCD_TASK] Added enrolled user data to the NVM database successfully!\r\n");
                                touch_button_event[FACE_ENROL_BUTTON_ID].event = TOUCH_BUTTON_EVENT_RELEASED;
                                touch_button_event[FACE_ENROL_BUTTON_ID].pressed = false;
                            }

                            db_update_result = update_database_user_count();
                            if (db_update_result != IFX_FACEID_RSLT_SUCCESS)
                            {
                                printf("[LCD_TASK][WARNING] Failed to update user count after enrolment: %d\n", db_update_result);
                            }

#ifdef ENABLE_WEB_STREAMING
                            char user_name[20];
                            snprintf(user_name, sizeof(user_name), "User_%d", current_user_count - 1);
                            chunked_stream_push_enrollment_progress(4, progress.num_poses, progress.num_poses,
                                                                100, progress.enroll_progress, user_name);
#endif
                        }
                        else if (ifx_result == IFX_FACEID_RSLT_DB_FULL)
                        {
                            printf("[LCD_TASK][ERROR] Database is full - cannot auto-complete enrolment\n");
                            trigger_database_full_overlay();

                            ifx_result = ifx_abort_on_device_enrollment(&enrollment_config);
                            if (ifx_result != IFX_FACEID_RSLT_SUCCESS) {
                                printf("[LCD_TASK][ERROR] Failed to properly abort enrolment\n");
                            }
                        }
                        else
                        {
                            printf("[LCD_TASK][ERROR] Failed to complete auto-enrolment\n");
                        }
                        enrollment_state = ENROLLMENT_STATE_NONE;
                        enrollment_type = ENROLLMENT_TYPE_NONE;
                        current_display_mode = DISPLAY_MODE_INFERENCE;
                    }
                }

                update_enrollment_display(&prediction, &enrollment_config, enrollment_state, enrollment_type, &progress, enroll_result);
            }

#ifdef ENABLE_FACEID_MODEL_PROFILE
            ifx_face_id_print_profiling_info();
#endif /* ENABLE_FACEID_MODEL_PROFILE */

            /* Clear button handler */
            if (touch_button_event[CLEAR_ENROL_BUTTON_ID].pressed || fid_home_clear_enrolled_users_flag)
            {
                touch_button_event[CLEAR_ENROL_BUTTON_ID].pressed = false;
                fid_home_clear_enrolled_users_flag = false;
                printf("Clearing all enrolled users from database\n");

                ifx_result = ifx_face_id_clear_all_enrolled_users(&faceid_embeddings, &inference_config);
                if (ifx_result == IFX_FACEID_RSLT_SUCCESS)
                {
                    printf("\n[LCD_TASK] Successfully cleared all enrolled users from the database\n");

                    if (CY_RRAM_SUCCESS != ifx_copy_embeddings_to_nvm((uint32_t) &enrolled_user_faceid_embeddings, (uint8_t *) &faceid_embeddings, sizeof(faceid_embeddings)))
                    {
                        printf("[LCD_TASK][ERROR] Failed to clear enrolled user data from the NVM database\r\n");
                    }
                    else
                    {
                        printf("[LCD_TASK] Successfully cleared all enrolled users from the NVM database\r\n");
                    }

                    db_update_result = update_database_user_count();
                    if (db_update_result != IFX_FACEID_RSLT_SUCCESS)
                    {
                        printf("[LCD_TASK][WARNING] Failed to update user count after clearing: %d\n", db_update_result);
                    }
                }
                else
                {
                    printf("\n[LCD_TASK][ERROR] Failed to clear enrolled users database\n");
                }
            }

            /* Cancel button handler */
            if (touch_button_event[CANCEL_ENROL_BUTTON_ID].pressed || fid_home_cancel_enrollment_flag)
            {
                fid_home_cancel_enrollment_flag = false;
                touch_button_event[CANCEL_ENROL_BUTTON_ID].pressed = false;

                if (TOUCH_BUTTON_EVENT_PRESSED == touch_button_event[FACE_ENROL_BUTTON_ID].event)
                {
                    touch_button_event[FACE_ENROL_BUTTON_ID].event = TOUCH_BUTTON_EVENT_RELEASED;
                    touch_button_event[FACE_ENROL_BUTTON_ID].pressed = false;
                }

                if (enrollment_state != ENROLLMENT_STATE_NONE && enrollment_type == ENROLLMENT_TYPE_ON_DEVICE)
                {
                    printf("[LCD_TASK] Cancelling on-device enrolment via BTN1\n");
                    ifx_result = ifx_abort_on_device_enrollment(&enrollment_config);
                    if (ifx_result != IFX_FACEID_RSLT_SUCCESS)
                    {
                        printf("[LCD_TASK][ERROR] Failed to properly abort enrolment\n");
                    }

                    enrollment_state = ENROLLMENT_STATE_NONE;
                    enrollment_type = ENROLLMENT_TYPE_NONE;
                    current_display_mode = DISPLAY_MODE_INFERENCE;
                }
                else if (enrollment_state == ENROLLMENT_STATE_UART_TRANSFER)
                {
                    printf("\n[LCD_TASK] Can't interrupt off-device enrolment during UART transfer\n");
                }
            }

#ifndef DISABLE_ONDEV_ENROLL
            /* Start/stop enrolment button handler */
#ifdef ENABLE_WEB_STREAMING
            if (touch_button_event[FACE_ENROL_BUTTON_ID].pressed || touch_button_event[FACE_ENROL_BUTTON_ID].released || fid_home_start_enrollment_flag || fid_home_complete_enrollment_flag)
#else
            if (touch_button_event[FACE_ENROL_BUTTON_ID].pressed || touch_button_event[FACE_ENROL_BUTTON_ID].released || fid_home_start_enrollment_flag)
#endif
            {
#ifdef ENABLE_WEB_STREAMING
                bool was_uart_command = fid_home_start_enrollment_flag;
                bool force_complete = fid_home_complete_enrollment_flag;
                fid_home_complete_enrollment_flag = false;
#endif
                fid_home_start_enrollment_flag = false;
                if (enrollment_state == ENROLLMENT_STATE_NONE)
                {
#ifdef ENABLE_WEB_STREAMING
                    if (was_uart_command && !chunked_stream_is_active())
                    {
                        printf("[LCD_TASK] Cannot start UART enrollment - streaming not active (send 'S' command first)\n");
                        touch_button_event[FACE_ENROL_BUTTON_ID].pressed = false;
                    }
                    else if (is_database_full())
#else
                    if (is_database_full())
#endif
                    {
                        printf("[LCD_TASK] Cannot start enrolment - database is full (%d/%d users)\n",
                                current_user_count, MAX_N_USER);
                        trigger_database_full_overlay();
                        touch_button_event[FACE_ENROL_BUTTON_ID].pressed = false;
                    }
                    else
                    {
                        printf("[LCD_TASK] Starting on-device enrolment - waiting for high-quality reference face\n");
                        enrollment_state = ENROLLMENT_STATE_WAITING_FOR_REFERENCE;
                        enrollment_type = ENROLLMENT_TYPE_ON_DEVICE;
                        current_display_mode = DISPLAY_MODE_ENROLLMENT;

#ifdef ENABLE_WEB_STREAMING
                        if (chunked_stream_is_active())
                        {
                            char user_name[20];
                            snprintf(user_name, sizeof(user_name), "User_%d", current_user_count);
                            uint8_t pose_progress[MAX_ENROLLMENT_POSES] = {0};
                            chunked_stream_push_enrollment_progress(1, 0, 5, 0, pose_progress, user_name);
                            printf("[LCD_TASK] Sent initial enrollment notification via UART\n");
                        }
#endif
                        touch_button_event[FACE_ENROL_BUTTON_ID].pressed = false;
                    }
                }
#ifdef ENABLE_WEB_STREAMING
                else if ((enrollment_state == ENROLLMENT_STATE_COLLECTING &&
                        enrollment_type == ENROLLMENT_TYPE_ON_DEVICE) ||
                        (force_complete && enrollment_state == ENROLLMENT_STATE_COLLECTING))
#else
                else if (enrollment_state == ENROLLMENT_STATE_COLLECTING &&
                        enrollment_type == ENROLLMENT_TYPE_ON_DEVICE)
#endif
                {
#ifdef ENABLE_WEB_STREAMING
                    printf("[LCD_TASK] Completing on-device enrolment%s...\n", force_complete ? " (early completion)" : "");
#else
                    printf("[LCD_TASK] Completing on-device enrolment...\n");
#endif
                    enrollment_state = ENROLLMENT_STATE_COMPLETING;

                    ifx_result = ifx_complete_on_device_enrollment(&faceid_embeddings, &enrollment_config, &inference_config);
                    if (ifx_result == IFX_FACEID_RSLT_SUCCESS)
                    {
                        printf("[LCD_TASK] On-device enrolment completed successfully!\n");

                        if (CY_RRAM_SUCCESS != ifx_copy_embeddings_to_nvm((uint32_t) &enrolled_user_faceid_embeddings,
                                (uint8_t *) &faceid_embeddings,
                                sizeof(faceid_embeddings)))
                        {
                            printf("[LCD_TASK][ERROR] Failed to add enrolled user data to the NVM database\r\n");
                        }
                        else
                        {
                            printf("[LCD_TASK] Added enrolled user data to the NVM database successfully!\r\n");
                        }

                        db_update_result = update_database_user_count();
                        if (db_update_result != IFX_FACEID_RSLT_SUCCESS)
                        {
                            printf("[LCD_TASK][WARNING] Failed to update user count after enrolment: %d\n", db_update_result);
                        }
                    }
                    else if (ifx_result == IFX_FACEID_RSLT_DB_FULL)
                    {
                        printf("[LCD_TASK][ERROR] Database is full - cannot add new user\n");
                        trigger_database_full_overlay();

                        ifx_result = ifx_abort_on_device_enrollment(&enrollment_config);
                        if (ifx_result != IFX_FACEID_RSLT_SUCCESS)
                        {
                            printf("[LCD_TASK][ERROR] Failed to properly abort enrolment\n");
                        }
                    }
                    else
                    {
                        printf("[LCD_TASK][ERROR] Failed to complete on-device enrolment\n");

                        ifx_result = ifx_abort_on_device_enrollment(&enrollment_config);
                        if (ifx_result != IFX_FACEID_RSLT_SUCCESS)
                        {
                            printf("[LCD_TASK][ERROR] Failed to properly abort enrolment\n");
                        }
                    }

                    enrollment_state = ENROLLMENT_STATE_NONE;
                    enrollment_type = ENROLLMENT_TYPE_NONE;
                    current_display_mode = DISPLAY_MODE_INFERENCE;
                    touch_button_event[FACE_ENROL_BUTTON_ID].released = false;
                }
                else if (enrollment_state == ENROLLMENT_STATE_WAITING_FOR_REFERENCE &&
                        enrollment_type == ENROLLMENT_TYPE_ON_DEVICE)
                {
                    printf("[LCD_TASK] Cancelling on-device enrolment\n");
                    enrollment_state = ENROLLMENT_STATE_NONE;
                    enrollment_type = ENROLLMENT_TYPE_NONE;
                    current_display_mode = DISPLAY_MODE_INFERENCE;
                    touch_button_event[FACE_ENROL_BUTTON_ID].released = false;
                }
                else if (enrollment_state == ENROLLMENT_STATE_UART_TRANSFER)
                {
                    printf("[LCD_TASK] Can't interrupt off-device enrolment during UART transfer\n");
                    touch_button_event[FACE_ENROL_BUTTON_ID].released = false;
                }
            }
#endif /* DISABLE_ONDEV_ENROLL */

            time_model_end = ifx_time_get_ms_f();

#ifdef SHOW_INFERENCING_TIME
            model_inferencing_time = (time_model_end - time_model_start);
#else
            fps = 1000.0f / (time_model_end - time_model_start);
#endif /* SHOW_INFERENCING_TIME */

#ifdef ENABLE_WEB_STREAMING
            if (!is_uart_streaming)
            {
#endif
                update_lcd_display(&prediction, current_display_mode, current_enrollment_feedback, &enrollment_config);

                if (g_screen == APP_SCREEN_LOCK)
                {
                    ifx_lcd_set_FGcolor(255, 255, 255);
                    ifx_lcd_set_BGcolor(0, 0, 128);
                    if (current_user_count == 0)
                    {
                        ifx_lcd_printf(ALIGN_CENTER, DISPLAY_H / 2 - 20, "NO FACES ENROLLED");
                        ifx_lcd_printf(ALIGN_CENTER, DISPLAY_H / 2 + 10, "TOUCH SCREEN FOR SYS INFO");
                    }
                    else
                    {
                        ifx_lcd_printf(ALIGN_CENTER, 30, "FACE ID TO UNLOCK");
                    }
                }
                else if (g_screen == APP_SCREEN_SYS_INFO)
                {
                    /* Check for start face enrolment button state */
                    switch (touch_button_event[FACE_ENROL_BUTTON_ID].event)
                    {
                    case TOUCH_BUTTON_EVENT_RELEASED:
                        ifx_lcd_display_Rect(FACE_ENROL_BTN_X_POS, FACE_ENROL_BTN_Y_POS, (uint8_t *) start_face_enrolment_btn_img_map, START_FACE_ENROLMENT_BUTTON_WIDTH, START_FACE_ENROLMENT_BUTTON_HEIGHT);
                        break;

                    case TOUCH_BUTTON_EVENT_PRESSED:
                        ifx_lcd_display_Rect(FACE_ENROL_BTN_X_POS, FACE_ENROL_BTN_Y_POS, (uint8_t *) save_face_enrolment_btn_img_map, SAVE_FACE_ENROLMENT_BUTTON_WIDTH, SAVE_FACE_ENROLMENT_BUTTON_HEIGHT);
                        break;
                    }

                    /* Check if clear enrolled users button is pressed */
                    if (TOUCH_BUTTON_EVENT_PRESSED == touch_button_event[CLEAR_ENROL_BUTTON_ID].event)
                    {
                        touch_button_event[CLEAR_ENROL_BUTTON_ID].event = TOUCH_BUTTON_EVENT_RELEASED;
                        ifx_lcd_display_Rect(CLEAR_BTN_X_POS, CLEAR_BTN_Y_POS, (uint8_t *) clear_pressed_btn_img_map, CLEAR_PRESSED_BUTTON_WIDTH, CLEAR_PRESSED_BUTTON_HEIGHT);
                    }
                    else
                    {
                        ifx_lcd_display_Rect(CLEAR_BTN_X_POS, CLEAR_BTN_Y_POS, (uint8_t *) clear_released_btn_img_map, CLEAR_RELEASED_BUTTON_WIDTH, CLEAR_RELEASED_BUTTON_HEIGHT);
                    }

                    /* Check if cancel face enrolment button is pressed */
                    if (TOUCH_BUTTON_EVENT_PRESSED == touch_button_event[CANCEL_ENROL_BUTTON_ID].event)
                    {
                        touch_button_event[CANCEL_ENROL_BUTTON_ID].event = TOUCH_BUTTON_EVENT_RELEASED;
                        ifx_lcd_display_Rect(CANCEL_BTN_X_POS, CANCEL_BTN_Y_POS, (uint8_t *) cancel_pressed_btn_img_map, CANCEL_PRESSED_BUTTON_WIDTH, CANCEL_PRESSED_BUTTON_HEIGHT);
                    }
                    else
                    {
                        ifx_lcd_display_Rect(CANCEL_BTN_X_POS, CANCEL_BTN_Y_POS, (uint8_t *) cancel_released_btn_img_map, CANCEL_RELEASED_BUTTON_WIDTH, CANCEL_RELEASED_BUTTON_HEIGHT);
                    }
                }

                /* switch frames to latest */
                VG_switch_frame();
#ifdef ENABLE_WEB_STREAMING
            }

            if (is_uart_streaming && ifx_result == IFX_FACEID_RSLT_SUCCESS)
            {
                #define MAX_META_FACES 4
                faceid_face_info_t faces[MAX_META_FACES];
                uint8_t num_faces = (prediction.count > MAX_META_FACES) ? MAX_META_FACES : prediction.count;

                int known_faces = 0;
                for (int i = 0; i < num_faces; i++)
                {
                    if (prediction.id[i] >= 0)
                    {
                        known_faces++;
                    }
                }

                for (int i = 0; i < num_faces; i++)
                {
                    int16_t *bbox = &prediction.bbox_int16[i << 2];
                    faces[i].bbox_x1 = bbox[0];
                    faces[i].bbox_y1 = bbox[1];
                    faces[i].bbox_x2 = bbox[2];
                    faces[i].bbox_y2 = bbox[3];
                    faces[i].user_id = prediction.id[i];

                    if (prediction.id[i] >= 0)
                    {
                        faces[i].confidence = (uint16_t)(prediction.similarity[i] * 1000.0f);
                        strncpy(faces[i].user_name, prediction.class_string[i], 15);
                        faces[i].user_name[15] = '\0';
                    }
                    else
                    {
                        faces[i].confidence = (uint16_t)(prediction.conf[i] * 1000.0f);
                        strcpy(faces[i].user_name, "Unknown");
                    }
                }

                bool metadata_sent = chunked_stream_push_faceid(num_faces, faces);

                static uint32_t frame_count = 0;
                frame_count++;

                if (num_faces > 0)
                {
                    static uint32_t frame_with_faces = 0;
                    frame_with_faces++;
                    if ((frame_with_faces % 30) == 1) {
                        printf("[Face ID] Frame %" PRIu32 ": %d faces (%d known, %d unknown) - Metadata %s\r\n",
                            frame_with_faces, num_faces, known_faces, num_faces - known_faces,
                            metadata_sent ? "SENT" : "FAILED");
                    }
                }
                else
                {
                    if ((frame_count % 100) == 1)
                    {
                        printf("[Face ID] Frame %" PRIu32 ": No faces detected - Metadata %s\r\n",
                            frame_count, metadata_sent ? "SENT" : "FAILED");
                    }
                }
            }
#endif
            __DMB();
        }
        else
        {
            for (uint8_t i = 0; i < NUM_IMAGE_BUFFERS; i++)
            {
                vg_lite_clear(renderTarget, NULL, BLACK_COLOR);
                vg_lite_finish();

                if (camera_not_supported)
                {
                    ifx_lcd_display_Rect(CAMERA_NOT_SUPPORTED_IMG_X_POS, CAMERA_NOT_SUPPORTED_IMG_Y_POS, (uint8_t *) camera_not_supported_img_map, CAMERA_NOT_SUPPORTED_IMG_WIDTH, CAMERA_NOT_SUPPORTED_IMG_HEIGHT);
                }
                else
                {
                    ifx_lcd_display_Rect(NO_CAMERA_IMG_X_POS, NO_CAMERA_IMG_Y_POS, (uint8_t *) no_camera_img_map, NO_CAMERA_IMG_WIDTH, NO_CAMERA_IMG_HEIGHT);
                }

                VG_switch_frame();
                __DMB();

                vTaskDelay(pdMS_TO_TICKS(30));
            }
        }
    }
}

/* [] END OF FILE */