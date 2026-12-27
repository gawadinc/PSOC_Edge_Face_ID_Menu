#ifndef NOMAD_MENU_LITE_H
#define NOMAD_MENU_LITE_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    MENU_NONE = -1,
    MENU_DOOM = 0,
    MENU_MP3_PLAYER,
    MENU_WIFI_SCAN,
    MENU_RTL_SDR,
    MENU_AI_CAMERA,
    MENU_SYS_INFO,
    MENU_COUNT
} nomad_menu_item_t;

/**
 * Отрисовка всего меню во фреймбуфер RGB565.
 * @param fb          указатель на фреймбуфер (uint16_t, RGB565)
 * @param w           ширина экрана (например, 800 или 640)
 * @param h           высота экрана (например, 480 или 400)
 * @param cpu_percent текущая загрузка CPU (0..100)
 * @param hour        часы (0..23)
 * @param minute      минуты (0..59)
 * @param pressed_idx индекс нажатой карточки (MENU_NONE если ничего не нажато)
 */
void nomad_menu_draw(uint16_t *fb, int w, int h,
                     int cpu_percent, int hour, int minute,
                     nomad_menu_item_t pressed_idx);

/**
 * Проверка попадания координат тача в одну из карточек.
 */
nomad_menu_item_t nomad_menu_hit_test(int x, int y, int w, int h);

#endif // NOMAD_MENU_LITE_H