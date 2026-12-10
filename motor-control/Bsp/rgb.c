#include "rgb.h"
#include "bsp_gpio.h"
#include "bsp_time.h"

const RGB_Color_TypeDef WHITE = {255, 255, 255};
const RGB_Color_TypeDef HALF_WHITE = {127, 127, 127};
const RGB_Color_TypeDef BLACK = {0, 0, 0};
const RGB_Color_TypeDef RED = {255, 0, 0};
const RGB_Color_TypeDef GREEN = {0, 255, 0};
const RGB_Color_TypeDef BLUE = {0, 0, 255};
const RGB_Color_TypeDef YELLOW = {255, 255, 0};
const RGB_Color_TypeDef CYAN = {0, 255, 255};
const RGB_Color_TypeDef MAGENTA = {255, 0, 255};
const RGB_Color_TypeDef ORANGE = {255, 127, 0};

RGB_Mode_TypeDef current_mode = MODE_RED_BLUE_ALTERNATE;
uint8_t light_power = 1;

static RGB_Color_TypeDef pending_color = {0, 0, 0};

static RGB_Color_TypeDef rgb_primary_only(RGB_Color_TypeDef color) {
  if (!light_power || (color.R == 0 && color.G == 0 && color.B == 0)) {
    return BLACK;
  }

  if (color.R >= color.G && color.R >= color.B) {
    return RED;
  }
  if (color.G >= color.B) {
    return GREEN;
  }
  return BLUE;
}

static void rgb_write_gpio(RGB_Color_TypeDef color) {
  color = rgb_primary_only(color);

  bsp_gpio_write(BSP_GPIO_LED_R, color.R ? BSP_LEVEL_LOW : BSP_LEVEL_HIGH);
  bsp_gpio_write(BSP_GPIO_LED_G, color.G ? BSP_LEVEL_LOW : BSP_LEVEL_HIGH);
  bsp_gpio_write(BSP_GPIO_LED_B, color.B ? BSP_LEVEL_LOW : BSP_LEVEL_HIGH);
}

void set_onergb_color(RGB_Color_TypeDef Color, uint8_t id) {
  (void)id;
  pending_color = rgb_primary_only(Color);
}

void all_rgb(uint8_t nums, uint8_t Numid, RGB_Color_TypeDef Color) {
  (void)nums;
  (void)Numid;
  set_onergb_color(Color, 0);
}

void Reset_Load(void) {
  pending_color = BLACK;
  rgb_write_gpio(BLACK);
}

void RGB_SendArray(void) {
  rgb_write_gpio(pending_color);
}

void rgb_flush(void) {
  RGB_SendArray();
}

void rgb_show(void) {
  rgb_flush();
}

void mode_red_blue_alternate(void) {
  static uint8_t flip = 0;
  static uint32_t last_time = 0;
  uint32_t current_time = bsp_time_millis();

  if (current_time - last_time > 100) {
    last_time = current_time;
    flip = !flip;
    set_onergb_color(flip ? RED : BLUE, 0);
    rgb_flush();
  }
}

RGB_Color_TypeDef wheel(uint8_t wheel_pos) {
  if (wheel_pos < 85) {
    return RED;
  }
  if (wheel_pos < 170) {
    return GREEN;
  }
  return BLUE;
}

void mode_rainbow_cycle(void) {
  static uint16_t j = 0;
  static uint32_t last_time = 0;
  uint32_t current_time = bsp_time_millis();

  if (current_time - last_time >= 250) {
    last_time = current_time;
    set_onergb_color(wheel((uint8_t)j), 0);
    rgb_flush();
    j = (uint16_t)((j + 85) % 255);
  }
}

void mode_audio_visualizer(void) {
  static uint8_t step = 0;
  static uint32_t last_time = 0;
  uint32_t current_time = bsp_time_millis();

  if (current_time - last_time > 100) {
    last_time = current_time;
    step = (uint8_t)((step + 1) % 3);
    set_onergb_color(step == 0 ? RED : (step == 1 ? GREEN : BLUE), 0);
    rgb_flush();
  }
}

void change_mode(void) {
  current_mode = (RGB_Mode_TypeDef)((current_mode + 1) % MODE_COUNT);
  all_rgb(NUM_END, NUM_START, BLACK);
  rgb_flush();
}

void toggle_light_power(void) {
  light_power = !light_power;
  if (!light_power) {
    all_rgb(NUM_END, NUM_START, BLACK);
    rgb_flush();
  }
}

static uint8_t rgb_motor_id = 1;
static uint32_t rgb_last_time = 0;
static uint8_t rgb_blink_count = 0;
static uint8_t rgb_blink_state = 0;
static uint32_t rgb_cycle_start = 0;

void rgb_set_motor_id(uint8_t motor_id) {
  rgb_motor_id = motor_id;
}

void rgb_show_motor_id_update(void) {
  uint32_t current_time = bsp_time_millis();

  if (current_time - rgb_cycle_start >= (uint32_t)(rgb_motor_id * 400 + 1000)) {
    rgb_cycle_start = current_time;
    rgb_blink_count = 0;
    rgb_blink_state = 0;
    rgb_last_time = current_time;
  }

  if (rgb_blink_count < rgb_motor_id) {
    if (current_time - rgb_last_time >= 200) {
      rgb_last_time = current_time;
      rgb_blink_state = !rgb_blink_state;
      set_onergb_color(rgb_blink_state ? GREEN : BLACK, 0);
      if (!rgb_blink_state) {
        rgb_blink_count++;
      }
      rgb_flush();
    }
  } else if (rgb_blink_state != 0) {
    rgb_blink_state = 0;
    set_onergb_color(BLACK, 0);
    rgb_flush();
  }
}
