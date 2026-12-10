#include "rgb.h"
#include "tim.h"
// #include <stdlib.h>  // for rand()

// 预定义颜色
// 预定义颜色 - 修正版，去除了重复并添加更多有用的颜色
const RGB_Color_TypeDef WHITE = {255, 255, 255};      // 纯白色
const RGB_Color_TypeDef HALF_WHITE = {127, 127, 127}; // 半亮白色
const RGB_Color_TypeDef BLACK = {0, 0, 0};            // 关闭
const RGB_Color_TypeDef RED = {255, 0, 0};            // 纯红色
const RGB_Color_TypeDef GREEN = {0, 255, 0};          // 纯绿色
const RGB_Color_TypeDef BLUE = {0, 0, 255};           // 纯蓝色
const RGB_Color_TypeDef YELLOW = {255, 255, 0};       // 黄色
const RGB_Color_TypeDef CYAN = {0, 255, 255};         // 青色
const RGB_Color_TypeDef MAGENTA = {255, 0, 255};      // 品红色
const RGB_Color_TypeDef ORANGE = {255, 127, 0};       // 橙色
const RGB_Color_TypeDef PURPLE = {128, 0, 128};       // 紫色
const RGB_Color_TypeDef PINK = {255, 192, 203};       // 粉色
const RGB_Color_TypeDef LIME = {191, 255, 0};         // 酸橙色
const RGB_Color_TypeDef TEAL = {0, 128, 128};         // 蓝绿色
const RGB_Color_TypeDef NAVY = {0, 0, 128};           // 海军蓝
const RGB_Color_TypeDef MAROON = {128, 0, 0};         // 栗色
const RGB_Color_TypeDef OLIVE = {128, 128, 0};        // 橄榄色
const RGB_Color_TypeDef GRAY = {128, 128, 128};       // 灰色
const RGB_Color_TypeDef SILVER = {192, 192, 192};     // 银色
const RGB_Color_TypeDef GOLD = {255, 215, 0};         // 金色
const RGB_Color_TypeDef CORAL = {255, 127, 80};       // 珊瑚色
const RGB_Color_TypeDef SALMON = {250, 128, 114};     // 鲑鱼色
const RGB_Color_TypeDef TURQUOISE = {64, 224, 208};   // 绿松石色
const RGB_Color_TypeDef VIOLET = {238, 130, 238};     // 紫罗兰色
const RGB_Color_TypeDef INDIGO = {75, 0, 130};        // 靛蓝色
const RGB_Color_TypeDef CHARTREUSE = {127, 255, 0};   // 查特酒绿
const RGB_Color_TypeDef HOTPINK = {255, 105, 180};    // 热粉色
const RGB_Color_TypeDef SKYBLUE = {135, 206, 235};    // 天蓝色
const RGB_Color_TypeDef LIGHTGREEN = {144, 238, 144}; // 浅绿色
const RGB_Color_TypeDef CRIMSON = {220, 20, 60};      // 绯红色
const RGB_Color_TypeDef DARKORANGE = {255, 140, 0};   // 深橙色

// 其他颜色定义...

uint32_t Color_deta_buf[NUM_END + 1][24];
RGB_Mode_TypeDef current_mode = MODE_RED_BLUE_ALTERNATE;
uint8_t light_power = 1; // 灯光开关状态

// 设置单个RGB灯颜色
void set_onergb_color(RGB_Color_TypeDef Color, uint8_t id) {
  uint8_t i;

  if (!light_power) {
    Color = BLACK; // 如果灯光关闭，设置为黑色
  }

  // 存储绿色通道
  for (i = 0; i < 8; i++)
    Color_deta_buf[id][i] = ((Color.G & (1 << (7 - i))) ? HIGH : LOW);

  // 存储红色通道
  for (i = 8; i < 16; i++)
    Color_deta_buf[id][i] = ((Color.R & (1 << (15 - i))) ? HIGH : LOW);

  // 存储蓝色通道
  for (i = 16; i < 24; i++)
    Color_deta_buf[id][i] = ((Color.B & (1 << (23 - i))) ? HIGH : LOW);
}

// 设置所有LED颜色
void all_rgb(uint8_t nums, uint8_t Numid, RGB_Color_TypeDef Color) {
  uint8_t i = 0;
  for (i = Numid - 1; i < nums; i++)
    set_onergb_color(Color, i);
}

// 重置加载
void Reset_Load(void) {
  uint8_t i;
  for (i = 0; i < 24; i++) {
    Color_deta_buf[NUM_END][i] = 0;
  }
}

// 刷新LED显示
void rgb_flush(void) {
  Reset_Load();
  RGB_SendArray();
}

// 发送数据到LED
// 发送数据到LED
// 发送数据到LED
// rgb.c - 修改RGB_SendArray，快速非阻塞版本（避免在中断中调用HAL_Delay）
void RGB_SendArray(void) {
  // 停止之前的DMA传输（如果在运行）
  HAL_TIM_PWM_Stop_DMA(&htim4, TIM_CHANNEL_1);

  // 启动新的DMA传输
  HAL_TIM_PWM_Start_DMA(&htim4, TIM_CHANNEL_1, (uint32_t *)Color_deta_buf,
                        (NUM_END + 1) * 24);

  // 注意：DMA传输是异步的，会在后台完成
  // WS2812B需要50us RESET时间，但我们不在这里等待
  // 下次调用时会自动停止旧的传输
}


// 红蓝交替模式
void mode_red_blue_alternate(void) {
  static uint8_t flip = 0;
  static uint32_t last_time = 0;
  uint32_t current_time = HAL_GetTick();

  // 每500ms切换一次
  if (current_time - last_time > 100) {
    last_time = current_time;
    flip = !flip;

    for (uint8_t i = 0; i < NUM_END; i++) {
      if ((i % 2 == 0 && flip) || (i % 2 != 0 && !flip)) {
        set_onergb_color(RED, i);
      } else {
        set_onergb_color(BLUE, i);
      }
    }
    rgb_flush();
  }
}

// 生成彩虹颜色
RGB_Color_TypeDef wheel(uint8_t wheel_pos) {
  wheel_pos = 255 - wheel_pos;
  if (wheel_pos < 85) {
    return (RGB_Color_TypeDef){255 - wheel_pos * 3, 0, wheel_pos * 3};
  } else if (wheel_pos < 170) {
    wheel_pos -= 85;
    return (RGB_Color_TypeDef){0, wheel_pos * 3, 255 - wheel_pos * 3};
  } else {
    wheel_pos -= 170;
    return (RGB_Color_TypeDef){wheel_pos * 3, 255 - wheel_pos * 3, 0};
  }
}

// 彩虹循环模式
// 彩虹循环模式 - 优化为更丝滑的效果
// rgb.c - 优化彩虹循环模式
// rgb.c - 简化彩虹模式，适配单个LED
void mode_rainbow_cycle(void) {
  static uint16_t j = 0;
  static uint32_t last_time = 0;
  uint32_t current_time = HAL_GetTick();

  // 每50ms更新一次颜色
  if (current_time - last_time >= 50) {
    last_time = current_time;

    // 单个LED直接使用j作为颜色索引
    set_onergb_color(wheel(j), 0);
    rgb_flush();

    // 每次增加3，让颜色变化更明显
    j += 3;
    if (j >= 256)
      j = 0;
  }
}



// 模拟音频可视化效果
void mode_audio_visualizer(void) {
  static uint32_t last_time = 0;
  static uint8_t height[NUM_END];
  static uint8_t color_index = 0;
  uint32_t current_time = HAL_GetTick();

  // 每100ms更新一次
  if (current_time - last_time > 100) {
    last_time = current_time;

    // 模拟音频数据（随机高度变化）
    for (uint8_t i = 0; i < NUM_END; i++) {
      // 固定变化高度，但保持平滑过渡
      int8_t change = ((i + current_time) % 5) - 2; // -2到2的变化，无需rand()
      int16_t new_height = height[i] + change;

      if (new_height < 0)
        new_height = 0;
      if (new_height > 15)
        new_height = 15;

      height[i] = new_height;
    }

    // 更新LED颜色
    color_index = (color_index + 1) % 256;
    RGB_Color_TypeDef base_color = wheel(color_index);

    for (uint8_t i = 0; i < NUM_END; i++) {
      if (i % 2 == 0) {
        // 单色模式
        set_onergb_color(
            (RGB_Color_TypeDef){height[i] * 16, 0, (15 - height[i]) * 16}, i);
      } else {
        // 彩色模式
        set_onergb_color((RGB_Color_TypeDef){base_color.R * height[i] / 15,
                                             base_color.G * height[i] / 15,
                                             base_color.B * height[i] / 15},
                         i);
      }
    }
    rgb_flush();
  }
}

// 切换模式
void change_mode(void) {
  current_mode = (current_mode + 1) % MODE_COUNT;

  // 切换模式时清空LED
  all_rgb(NUM_END, NUM_START, BLACK);
  rgb_flush();
}

// 灯光开关控制
void toggle_light_power(void) {
  light_power = !light_power;
  if (!light_power) {
    all_rgb(NUM_END, NUM_START, BLACK);
    rgb_flush();
  }
}
