/**
 * @file CDCProtocol.cpp
 * @brief CDC Protocol Implementation
 */

#include "CDCProtocol.hpp"
#include "Communication.hpp"
#include "bsp_time.h"
#include "bsp_usb.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ⚠️ 已实测：本工程用 --specs=nano.specs，newlib-nano 里 sniprintf 与 snprintf
//    **是同一个函数的两个别名**（arm-none-eabi-nm 显示二者地址完全相同：
//    sniprintf/snprintf 均位于 0x0802_xxxx 且 size 都是 108 B）。
//    也就是说 snprintf 本来就已经是"只支持整型格式"的 iprintf 引擎，
//    把它换成 sniprintf **一个字节都省不到**。故此处保持写 snprintf()，
//    语义更标准、不必去动 __MISC_VISIBLE（sniprintf 在严格 -std= 下默认不可见）。
//    同名别名对还有：sscanf≡siscanf、fprintf≡fiprintf、_svfprintf_r≡_svfiprintf_r
//    —— 做体积统计时千万别把它们当成两套实现重复累加。

extern "C" {
void FOC_SetMode(uint8_t mode);
uint8_t FOC_GetMode(void);
bool FOC_SetParameter(const char *param_str);
bool FOC_GetParameter(const char *name, float *value);
bool FOC_GetMotorStatusSnapshot(CDCProtocol::MotorStatus *status);
bool FOC_GetPhaseAdcDebugSnapshot(int32_t *ia, int32_t *ib, int32_t *ic);
void FOC_SetVofaRawStream(uint8_t enabled, uint16_t divider);
void FOC_Start(void);
void FOC_Stop(void);
uint16_t FOC_GetMechZeroRaw(void);
uint16_t FOC_GetUserZeroRaw(void);
bool FOC_IsUserZeroValid(void);
uint16_t FOC_CaptureUserZeroRaw(void);
void FOC_ApplyUserZeroRaw(uint16_t raw, bool valid);

void ConfigManager_SaveZeroPoint(uint16_t zero_point);
bool ConfigManager_SaveCANID(uint8_t can_id);
bool ConfigManager_SaveUserZero(uint16_t user_zero);
uint8_t ConfigManager_ReadRawCANID(void);
bool APP_IsInitOk(void);
uint8_t APP_GetInitErrorCode(void);
uint8_t APP_GetRgbStatusCode(void);
uint32_t APP_ReadExternalFlashId(void);
bool APP_IsKeyPressed(void);
}

namespace CDCProtocol {

static bool monitoring_enabled = false;
static bool wave_stream_enabled = false;
static bool wave_raw_enabled = false;
static uint32_t last_monitor_time = 0;
static uint32_t last_wave_time = 0;
static constexpr uint32_t kMonitorPeriodMs = 10U;
static constexpr uint32_t kWavePeriodMs = 1U;
static MotorStatus current_status = {};
static FirmwareInfo firmware_info = {};

/**
 * @brief 手写十进制整数解析（替代 atoi）
 *
 * 为什么不用 atoi：newlib 的 atoi 转调 strtol → _strtol_l.isra.0 → _ctype_，
 * 实测 atoi(8) + strtol(20) + _strtol_l.isra.0(244) + _ctype_(257 B rodata)
 * 共约 529 B FLASH。而本文件 5 处 atoi 的入参全部是
 * "命令名 + ':' 之后紧跟的十进制数字"，任何一个都不需要 strtol 的
 * 进制自动识别 / 空白跳过 / 溢出报错那一套。
 *
 * 语义与 atoi 对齐：跳过前导空格与制表符、接受可选的 '+'/'-' 号、
 * 读到第一个非数字为止、没有任何数字则返回 0。
 * ⚠️ 与 atoi 唯一的差别：超出 int 范围时本函数会回绕（atoi 是未定义行为）。
 *    本文件的取值域（<1000 的 divider、0-9 的 mode、uint16 零点、CAN ID）
 *    离溢出差着数量级，不受影响。
 */
static int ParseInt(const char *s) {
  if (s == nullptr) {
    return 0;
  }
  while (*s == ' ' || *s == '\t') {
    s++;
  }
  int sign = 1;
  if (*s == '+') {
    s++;
  } else if (*s == '-') {
    sign = -1;
    s++;
  }
  int value = 0;
  while (*s >= '0' && *s <= '9') {
    value = value * 10 + (*s - '0');
    s++;
  }
  return sign * value;
}

static void FormatFloat(char *buf, size_t size, float value) {
  if (buf == nullptr || size == 0U) {
    return;
  }

  bool negative = value < 0.0f;
  float abs_value = negative ? -value : value;
  uint32_t scaled = (uint32_t)(abs_value * 1000000.0f + 0.5f);
  uint32_t whole = scaled / 1000000U;
  uint32_t frac = scaled % 1000000U;

  if (negative) {
    snprintf(buf, size, "-%lu.%06lu", whole, frac);
  } else {
    snprintf(buf, size, "%lu.%06lu", whole, frac);
  }
}

static void SendString(const char *str) {
  if (str == nullptr || !bsp_usb_cdc_is_connected()) {
    return;
  }

  size_t len = strlen(str);
  size_t offset = 0;
  uint32_t start = bsp_time_millis();
  while (offset < len) {
    uint16_t chunk =
        static_cast<uint16_t>(((len - offset) > 64U) ? 64U : (len - offset));
    if (bsp_usb_cdc_write(reinterpret_cast<const uint8_t *>(str + offset),
                          chunk) == BSP_OK) {
      offset += chunk;
      start = bsp_time_millis();
    } else {
      bsp_usb_cdc_poll();
      if ((bsp_time_millis() - start) > 20U) {
        return;
      }
    }
  }
}

static void SendCANStatus() {
  char buf[320];
  uint8_t can_id = MotorComm::GetLocalMotorId();
  uint8_t raw_can_id = ConfigManager_ReadRawCANID();
  uint32_t rx_count = MotorComm::Slave::getRxCount();
  uint32_t cmd_count = MotorComm::Slave::getCommandMatchCount();
  uint32_t cmd_frame_count = MotorComm::Slave::getCommandFrameCount();
  uint32_t bad_frame_count = MotorComm::Slave::getBadFrameCount();
  uint32_t tx_count = MotorComm::Slave::getTxCount();
  uint32_t error_count = MotorComm::Slave::getErrorCount();
  uint16_t rx_id = MotorComm::Slave::getCurrentRxID();
  uint16_t tx_id = MotorComm::Slave::getCurrentTxID();
  uint16_t last_id = MotorComm::Slave::getLastRxFrameId();
  uint16_t bad_id = MotorComm::Slave::getLastBadFrameId();
  uint32_t tx_error = 0;
  uint32_t rx_error = 0;
  uint32_t error_log = 0;
  uint32_t last_error = 0;
  uint32_t data_last_error = 0;
  uint8_t error_passive = 0;
  uint8_t bus_off = 0;
  bool diag_ok = MotorComm::Slave::getBusDiagnostics(
      &tx_error, &rx_error, &error_log, &last_error, &data_last_error,
      &error_passive, &bus_off);

  snprintf(buf, sizeof(buf),
           "CAN_STATUS:ID=%d,RAWID=0x%02X,RXID=0x%03X,TXID=0x%03X,RX=%lu,"
           "FRAME_CMD=%lu,CMD=%lu,TX=%lu,BAD=%lu,BADID=0x%03X,"
           "LAST=0x%03X,RECENT=0x%03X/0x%03X/0x%03X/0x%03X,"
           "DLC=%u,FLAGS=0x%02X,TEC=%lu,REC=%lu,ELOG=%lu,LEC=%lu,DLEC=%lu,"
           "EP=%u,BO=%u,DIAG=%u,ERR=%lu\r\n",
           can_id, raw_can_id, rx_id, tx_id, rx_count, cmd_frame_count,
           cmd_count, tx_count, bad_frame_count, bad_id, last_id,
           MotorComm::Slave::getRecentRxFrameId(0),
           MotorComm::Slave::getRecentRxFrameId(1),
           MotorComm::Slave::getRecentRxFrameId(2),
           MotorComm::Slave::getRecentRxFrameId(3),
           MotorComm::Slave::getLastRxFrameDlc(),
           MotorComm::Slave::getLastRxFrameFlags(), tx_error, rx_error,
           error_log, last_error, data_last_error, error_passive, bus_off,
           diag_ok ? 1U : 0U, error_count);
  SendString(buf);
}

static void SendZeroStatus() {
  char buf[96];
  snprintf(buf, sizeof(buf), "ZERO_STATUS:MECH=%u,USER=%u,USER_VALID=%u\r\n",
           FOC_GetMechZeroRaw(), FOC_GetUserZeroRaw(),
           FOC_IsUserZeroValid() ? 1U : 0U);
  SendString(buf);
}

static void SendAppStatus() {
  char buf[128];
  snprintf(buf, sizeof(buf),
           "APP_STATUS:INIT=%s,ERR=%u,RGB=%u,FLASH_ID=0x%06lX,KEY=%u\r\n",
           APP_IsInitOk() ? "OK" : "FAIL", APP_GetInitErrorCode(),
           APP_GetRgbStatusCode(), APP_ReadExternalFlashId(),
           APP_IsKeyPressed() ? 1U : 0U);
  SendString(buf);
}

static void SendMotorInfo() {
  char buf[256];
  uint32_t flash_kb = firmware_info.flash_size / 1024U;
  uint32_t ram_kb = firmware_info.ram_size / 1024U;
  int len = snprintf(buf, sizeof(buf),
                     "INFO:NAME=G431_FOC,VER=%lu.%lu.%lu,"
                     "DATE=%lu,TIME=%06lu,HASH=%s,"
                     "FLASH=%luKB,RAM=%luKB,CAN_ID=%d,"
                     "PARAM_READ=1,"
                     "PARAM_WRITE=Id_target|Iq_target|Speed_target|"
                     "Position_target|Torque_target|Delta_Angle|"
                     "Id_PID|Iq_PID|Speed_PID|Position_PID|Torque_PID\r\n",
                     (firmware_info.version >> 24) & 0xFF,
                     (firmware_info.version >> 16) & 0xFF,
                     (firmware_info.version >> 8) & 0xFF,
                     firmware_info.build_date, firmware_info.build_time,
                     firmware_info.git_hash, flash_kb, ram_kb,
                     MotorComm::GetLocalMotorId());

  if (len > 0 && len < (int)sizeof(buf)) {
    SendString(buf);
  }
}

static void SendMotorStatusInternal() {
  (void)FOC_GetMotorStatusSnapshot(&current_status);

  char buf[256];
  int32_t pos_m = (int32_t)(current_status.position * 1000.0f);
  int32_t vel_m = (int32_t)(current_status.velocity * 1000.0f);
  int32_t ia_m = (int32_t)(current_status.ia * 1000.0f);
  int32_t ib_m = (int32_t)(current_status.ib * 1000.0f);
  int32_t ic_m = (int32_t)(current_status.ic * 1000.0f);
  int32_t vbus_c = (int32_t)(current_status.vbus * 100.0f);
  char temp_buf[24];
  FormatFloat(temp_buf, sizeof(temp_buf), current_status.temperature);

  snprintf(buf, sizeof(buf),
           "STATUS:"
           "P=%ld,"
           "V=%ld,"
           "IA=%ld,"
           "IB=%ld,"
           "IC=%ld,"
           "VB=%ld,"
           "TEMP=%s,"
           "ENC=%u,"
           "M=%d,"
           "E=%d\r\n",
           pos_m, vel_m, ia_m, ib_m, ic_m, vbus_c, temp_buf,
           current_status.encoder_raw, FOC_GetMode(), current_status.error_code);

  SendString(buf);
}

static void SendWaveFrame() {
  if (!bsp_usb_cdc_is_connected()) {
    return;
  }

  (void)FOC_GetMotorStatusSnapshot(&current_status);

  float values[3] = {};
  if (wave_raw_enabled) {
    int32_t ia = 0;
    int32_t ib = 0;
    int32_t ic = 0;
    (void)FOC_GetPhaseAdcDebugSnapshot(&ia, &ib, &ic);
    values[0] = static_cast<float>(ia);
    values[1] = static_cast<float>(ib);
    values[2] = static_cast<float>(ic);
  } else {
    values[0] = current_status.ia;
    values[1] = current_status.ib;
    values[2] = current_status.ic;
  }
  static constexpr uint8_t kChannelCount = 3U;
  static constexpr uint16_t kPayloadSize = sizeof(values);
  uint8_t buffer[6U + kPayloadSize + 1U] = {
      0xA5U,
      0x5AU,
      kChannelCount,
      0x00U,
      static_cast<uint8_t>(kPayloadSize & 0xFFU),
      static_cast<uint8_t>((kPayloadSize >> 8U) & 0xFFU),
  };
  memcpy(buffer + 6U, values, sizeof(values));

  uint8_t checksum = 0U;
  for (size_t i = 2U; i < (6U + kPayloadSize); ++i) {
    checksum = static_cast<uint8_t>(checksum + buffer[i]);
  }
  buffer[6U + kPayloadSize] = checksum;

  (void)bsp_usb_cdc_write(buffer, sizeof(buffer));
}

void Init() {
  monitoring_enabled = false;
  wave_stream_enabled = false;
  wave_raw_enabled = false;
  last_monitor_time = 0;
  last_wave_time = 0;
  memset(&current_status, 0, sizeof(current_status));
  memset(&firmware_info, 0, sizeof(firmware_info));
}

void Update() {}

void ProcessCommand(const char *cmd, uint16_t len) {
  (void)len;
  if (strncmp(cmd, "GET_INFO", 8) == 0) {
    SendMotorInfo();
  } else if (strncmp(cmd, "GET_STATUS", 10) == 0) {
    SendMotorStatusInternal();
  } else if (strncmp(cmd, "GET_CAN_STATUS", 14) == 0) {
    SendCANStatus();
  } else if (strncmp(cmd, "GET_ZERO_STATUS", 15) == 0) {
    SendZeroStatus();
  } else if (strncmp(cmd, "GET_APP_STATUS", 14) == 0) {
    SendAppStatus();
  } else if (strncmp(cmd, "START_MONITOR", 13) == 0) {
    monitoring_enabled = true;
    last_monitor_time = bsp_time_millis();
    SendString("OK:MONITOR_STARTED\r\n");
  } else if (strncmp(cmd, "STOP_MONITOR", 12) == 0) {
    monitoring_enabled = false;
    SendString("OK:MONITOR_STOPPED\r\n");
  } else if (strncmp(cmd, "START_WAVE", 10) == 0) {
    wave_stream_enabled = true;
    wave_raw_enabled = (strncmp(cmd, "START_WAVE_RAW", 14) == 0);
    last_wave_time = bsp_time_millis();
    SendString(wave_raw_enabled ? "OK:WAVE_RAW_STARTED\r\n" : "OK:WAVE_STARTED\r\n");
  } else if (strncmp(cmd, "STOP_WAVE", 9) == 0) {
    wave_stream_enabled = false;
    wave_raw_enabled = false;
    SendString("OK:WAVE_STOPPED\r\n");
  } else if (strncmp(cmd, "START_VOFA_RAW", 14) == 0) {
    uint16_t divider = 1U;
    if (cmd[14] == ':') {
      int parsed = ParseInt(cmd + 15);
      if (parsed > 0 && parsed <= 1000) {
        divider = static_cast<uint16_t>(parsed);
      }
    }
    FOC_SetVofaRawStream(1U, divider);
    char buf[40];
    snprintf(buf, sizeof(buf), "OK:VOFA_RAW_STARTED=%u\r\n", divider);
    SendString(buf);
  } else if (strncmp(cmd, "STOP_VOFA_RAW", 13) == 0) {
    FOC_SetVofaRawStream(0U, 1U);
    SendString("OK:VOFA_RAW_STOPPED\r\n");
  } else if (strncmp(cmd, "SET_MODE:", 9) == 0) {
    int mode = ParseInt(cmd + 9);
    FOC_SetMode((uint8_t)mode);
    char buf[32];
    snprintf(buf, sizeof(buf), "OK:MODE_SET=%d\r\n", mode);
    SendString(buf);
  } else if (strncmp(cmd, "GET_MODE", 8) == 0) {
    uint8_t mode = FOC_GetMode();
    char buf[32];
    snprintf(buf, sizeof(buf), "MODE:%d\r\n", mode);
    SendString(buf);
  } else if (strncmp(cmd, "SET_PARAM:", 10) == 0) {
    const char *param = cmd + 10;
    if (FOC_SetParameter(param)) {
      SendString("OK:PARAM_SET\r\n");
    } else {
      const char *eq = strchr(param, '=');
      char name_buf[48];
      if (eq != nullptr) {
        size_t name_len = static_cast<size_t>(eq - param);
        if (name_len >= sizeof(name_buf)) {
          name_len = sizeof(name_buf) - 1U;
        }
        memcpy(name_buf, param, name_len);
        name_buf[name_len] = '\0';
        char buf[96];
        snprintf(buf, sizeof(buf), "ERROR:UNKNOWN_PARAM,NAME=%s\r\n", name_buf);
        SendString(buf);
      } else {
        SendString("ERROR:UNKNOWN_PARAM\r\n");
      }
    }
  } else if (strncmp(cmd, "GET_PARAM:", 10) == 0) {
    const char *name = cmd + 10;
    float value = 0.0f;
    if (FOC_GetParameter(name, &value)) {
      char value_buf[24];
      FormatFloat(value_buf, sizeof(value_buf), value);
      char buf[96];
      snprintf(buf, sizeof(buf), "PARAM:%s=%s\r\n", name, value_buf);
      SendString(buf);
    } else {
      char buf[96];
      snprintf(buf, sizeof(buf), "ERROR:UNKNOWN_PARAM,NAME=%s\r\n", name);
      SendString(buf);
    }
  } else if (strncmp(cmd, "START_FOC", 9) == 0) {
    FOC_Start();
    SendString("OK:FOC_STARTED\r\n");
  } else if (strncmp(cmd, "STOP_FOC", 8) == 0) {
    FOC_Stop();
    SendString("OK:FOC_STOPPED\r\n");
  } else if (strncmp(cmd, "SAVE_ZERO:", 10) == 0) {
    uint16_t zero_value = (uint16_t)ParseInt(cmd + 10);
    ConfigManager_SaveZeroPoint(zero_value);
    char buf[32];
    snprintf(buf, sizeof(buf), "OK:ZERO_SAVED=%d\r\n", zero_value);
    SendString(buf);
  } else if (strncmp(cmd, "SAVE_USER_ZERO:", 15) == 0) {
    uint16_t user_zero = (uint16_t)ParseInt(cmd + 15);
    if (ConfigManager_SaveUserZero(user_zero)) {
      FOC_ApplyUserZeroRaw(user_zero, true);
      char buf[40];
      snprintf(buf, sizeof(buf), "OK:USER_ZERO_SAVED=%u\r\n", user_zero);
      SendString(buf);
    } else {
      SendString("ERROR:USER_ZERO_SAVE_FAILED\r\n");
    }
  } else if (strncmp(cmd, "SAVE_USER_ZERO", 14) == 0) {
    uint16_t user_zero = FOC_CaptureUserZeroRaw();
    if (ConfigManager_SaveUserZero(user_zero)) {
      FOC_ApplyUserZeroRaw(user_zero, true);
      char buf[40];
      snprintf(buf, sizeof(buf), "OK:USER_ZERO_SAVED=%u\r\n", user_zero);
      SendString(buf);
    } else {
      SendString("ERROR:USER_ZERO_SAVE_FAILED\r\n");
    }
  } else if (strncmp(cmd, "SAVE_CAN_ID:", 12) == 0) {
    uint8_t can_id = (uint8_t)ParseInt(cmd + 12);
    if (can_id < MotorComm::NODE_ID_MIN || can_id > MotorComm::NODE_ID_MAX) {
      SendString("ERROR:INVALID_CAN_ID\r\n");
      return;
    }

    bool flash_ok = ConfigManager_SaveCANID(can_id);
    bool runtime_ok = flash_ok && MotorComm::Slave::reconfigureNodeId(can_id);
    if (flash_ok && runtime_ok) {
      char buf[32];
      snprintf(buf, sizeof(buf), "OK:CAN_ID_SAVED=%d\r\n", can_id);
      SendString(buf);
    } else {
      SendString("ERROR:CAN_ID_SAVE_FAILED\r\n");
    }
  } else if (strncmp(cmd, "TEST_STATUS", 11) == 0) {
    SendString("STATUS:P=1234,V=567,IA=100,IB=200,IC=150,VB=2400,TEMP=25,ENC=1234,M=2,E=0\r\n");
  } else {
    SendString("ERROR:UNKNOWN_COMMAND\r\n");
  }
}

void PeriodicUpdate() {
  uint32_t current_time = bsp_time_millis();

  if (wave_stream_enabled && current_time - last_wave_time >= kWavePeriodMs) {
    SendWaveFrame();
    last_wave_time = current_time;
  }

  if (!monitoring_enabled) {
    return;
  }

  if (current_time - last_monitor_time >= kMonitorPeriodMs) {
    SendMotorStatusInternal();
    last_monitor_time = current_time;
  }
}

void SendMotorStatus() { SendMotorStatusInternal(); }

void SetMotorStatus(const MotorStatus *status) {
  if (status != nullptr) {
    memcpy(&current_status, status, sizeof(current_status));
  }
}

void UpdateMotorStatus(const MotorStatus *status) { SetMotorStatus(status); }

void SetMonitoringEnabled(bool enable) {
  monitoring_enabled = enable;
  if (enable) {
    last_monitor_time = bsp_time_millis();
  }
}

bool IsMonitoringEnabled() { return monitoring_enabled; }

void SetFirmwareInfo(const FirmwareInfo *info) {
  if (info != nullptr) {
    memcpy(&firmware_info, info, sizeof(firmware_info));
  }
}

} // namespace CDCProtocol
