#ifndef __RGB_H__
#define __RGB_H__

#include "stdint.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint8_t R;
  uint8_t G;
  uint8_t B;
} RGB_Color_TypeDef;

#define HIGH 119
#define LOW 60
#define NUM_START 1
#define NUM_END 1

// 模式定义
typedef enum {
  MODE_RED_BLUE_ALTERNATE = 0, // 红蓝交替
  MODE_RAINBOW_CYCLE,          // 彩虹循环
  MODE_AUDIO_VISUALIZER,       // 音频可视化
  MODE_COUNT                   // 模式总数
} RGB_Mode_TypeDef;

// 全局变量声明
extern RGB_Mode_TypeDef current_mode;
extern uint8_t light_power;

// 函数声明
void set_onergb_color(RGB_Color_TypeDef Color, uint8_t id);
void Reset_Load(void);
void all_rgb(uint8_t nums, uint8_t Numid, RGB_Color_TypeDef Color);
void RGB_SendArray(void);
void rgb_flush(void);
void rgb_show(void);
void mode_red_blue_alternate(void);
void mode_rainbow_cycle(void);
void mode_audio_visualizer(void);
void change_mode(void);
void toggle_light_power(void);

// rgb.h
extern const RGB_Color_TypeDef WHITE;
extern const RGB_Color_TypeDef HALF_WHITE;
extern const RGB_Color_TypeDef BLACK;
extern const RGB_Color_TypeDef RED;
extern const RGB_Color_TypeDef GREEN;
extern const RGB_Color_TypeDef BLUE;
extern const RGB_Color_TypeDef YELLOW;
extern const RGB_Color_TypeDef CYAN;
extern const RGB_Color_TypeDef MAGENTA;
extern const RGB_Color_TypeDef ORANGE;
extern const RGB_Color_TypeDef PURPLE;
extern const RGB_Color_TypeDef PINK;
extern const RGB_Color_TypeDef LIME;
extern const RGB_Color_TypeDef TEAL;
extern const RGB_Color_TypeDef NAVY;
extern const RGB_Color_TypeDef MAROON;
extern const RGB_Color_TypeDef OLIVE;
extern const RGB_Color_TypeDef GRAY;
extern const RGB_Color_TypeDef SILVER;
extern const RGB_Color_TypeDef GOLD;
extern const RGB_Color_TypeDef CORAL;
extern const RGB_Color_TypeDef SALMON;
extern const RGB_Color_TypeDef TURQUOISE;
extern const RGB_Color_TypeDef VIOLET;
extern const RGB_Color_TypeDef INDIGO;
extern const RGB_Color_TypeDef CHARTREUSE;
extern const RGB_Color_TypeDef HOTPINK;
extern const RGB_Color_TypeDef SKYBLUE;
extern const RGB_Color_TypeDef LIGHTGREEN;
extern const RGB_Color_TypeDef CRIMSON;
extern const RGB_Color_TypeDef DARKORANGE;



#ifdef __cplusplus
}
#endif

#endif

