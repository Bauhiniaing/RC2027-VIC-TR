#include "vesc.h"
#include <math.h>

/* 限幅到 [lo, hi]，NaN 返回 0 */
static float clampf(float val, float lo, float hi) {
  if (isnan(val))
    return 0.0f;
  if (val > hi)
    return hi;
  if (val < lo)
    return lo;
  return val;
}

/* float -> int16/int32 饱和转换。
 * 注意 2147483647.0f 在 float 里会舍入成 2^31，所以上界要用 >= 2^31 判断，
 * 否则 val == 2^31 时强转是未定义行为。 */
static int16_t clamp_float_to_int16(float val) {
  if (isnan(val))
    return 0;
  if (val >= 32767.0f)
    return 32767;
  if (val <= -32768.0f)
    return -32768;
  return (int16_t)val;
}

static int32_t clamp_float_to_int32(float val) {
  if (isnan(val))
    return 0;
  if (val >= 2147483648.0f)
    return INT32_MAX;
  if (val <= -2147483648.0f)
    return INT32_MIN;
  return (int32_t)val;
}

static void buffer_append_int16(uint8_t *buffer, int16_t number,
                                int32_t *index) {
  uint16_t u = (uint16_t)number;
  buffer[(*index)++] = (uint8_t)(u >> 8);
  buffer[(*index)++] = (uint8_t)(u & 0xFFU);
}

static void buffer_append_int32(uint8_t *buffer, int32_t number,
                                int32_t *index) {
  uint32_t u = (uint32_t)number;
  buffer[(*index)++] = (uint8_t)(u >> 24);
  buffer[(*index)++] = (uint8_t)((u >> 16) & 0xFFU);
  buffer[(*index)++] = (uint8_t)((u >> 8) & 0xFFU);
  buffer[(*index)++] = (uint8_t)(u & 0xFFU);
}

static void buffer_append_float16(uint8_t *buffer, float number, float scale,
                                  int32_t *index) {
  buffer_append_int16(buffer, clamp_float_to_int16(number * scale), index);
}

static void buffer_append_float32(uint8_t *buffer, float number, float scale,
                                  int32_t *index) {
  buffer_append_int32(buffer, clamp_float_to_int32(number * scale), index);
}

static void send_packet(uint8_t controller_id, CAN_PACKET_ID cmd,
                        const uint8_t *buffer, int32_t len) {
  (void)bsp_fdcan_send_ext(VESC_FDCAN,
                           (uint32_t)controller_id | ((uint32_t)cmd << 8),
                           buffer, (uint8_t)len);
}

/* ---------------- 目标值 + 周期发送（只在 1ms 中断里调用 vesc_update） ---------------- */
static volatile float s_target_erpm = 0.0f;
static float s_out_erpm = 0.0f;    /* 斜坡后实际发出去的值 */
static uint32_t s_elapsed_ms = 0;  /* vesc_update 开始跑后的毫秒数（到延时为止） */
static uint8_t s_send_div = 0;

void vesc_set_erpm(float erpm) {
  s_target_erpm = erpm; /* 主循环 / main() 里调用，只改变量，不直接发 CAN */
}

void vesc_set_shaft_rpm(float rpm) {
  s_target_erpm = rpm * VESC_POLE_PAIRS;
}

void vesc_update(void) {
  if (s_elapsed_ms < VESC_START_DELAY_MS) {
    s_elapsed_ms++;
  }
  if (++s_send_div < VESC_SEND_DIV_MS) {
    return;
  }
  s_send_div = 0;

  /* 上电延时内目标强制为 0；之后按斜坡逼近目标 */
  float target = 0.0f;
  if (s_elapsed_ms >= VESC_START_DELAY_MS) {
    target = clampf(s_target_erpm, -VESC_ERPM_MAX, VESC_ERPM_MAX);
  }
  const float step = VESC_ERPM_RAMP * (float)VESC_SEND_DIV_MS / 1000.0f;
  if (s_out_erpm < target - step) {
    s_out_erpm += step;
  } else if (s_out_erpm > target + step) {
    s_out_erpm -= step;
  } else {
    s_out_erpm = target;
  }

  comm_can_set_rpm(VESC_CONTROLLER_ID, s_out_erpm);
}

void comm_can_set_duty(uint8_t controller_id, float duty) {
  int32_t send_index = 0;
  uint8_t buffer[4] = {0};
  duty = clampf(duty, -VESC_DUTY_MAX, VESC_DUTY_MAX);
  buffer_append_float32(buffer, duty, 1e5f, &send_index);
  send_packet(controller_id, CAN_PACKET_SET_DUTY, buffer, send_index);
}

void comm_can_set_current(uint8_t controller_id, float current) {
  int32_t send_index = 0;
  uint8_t buffer[4] = {0};
  current = clampf(current, -VESC_CURRENT_MAX, VESC_CURRENT_MAX);
  buffer_append_float32(buffer, current, 1e3f, &send_index);
  send_packet(controller_id, CAN_PACKET_SET_CURRENT, buffer, send_index);
}

void comm_can_set_current_off_delay(uint8_t controller_id, float current,
                                    float off_delay) {
  int32_t send_index = 0;
  uint8_t buffer[6] = {0};
  current = clampf(current, -VESC_CURRENT_MAX, VESC_CURRENT_MAX);
  off_delay = clampf(off_delay, 0.0f, VESC_OFF_DELAY_MAX);
  buffer_append_float32(buffer, current, 1e3f, &send_index);
  buffer_append_float16(buffer, off_delay, 1e3f, &send_index);
  send_packet(controller_id, CAN_PACKET_SET_CURRENT, buffer, send_index);
}

void comm_can_set_current_brake(uint8_t controller_id, float current) {
  int32_t send_index = 0;
  uint8_t buffer[4] = {0};
  current = clampf(current, 0.0f, VESC_BRAKE_CURRENT_MAX);
  buffer_append_float32(buffer, current, 1e3f, &send_index);
  send_packet(controller_id, CAN_PACKET_SET_CURRENT_BRAKE, buffer, send_index);
}

void comm_can_set_rpm(uint8_t controller_id, float erpm) {
  int32_t send_index = 0;
  uint8_t buffer[4] = {0};
  erpm = clampf(erpm, -VESC_ERPM_MAX, VESC_ERPM_MAX);
  buffer_append_float32(buffer, erpm, 1.0f, &send_index);
  send_packet(controller_id, CAN_PACKET_SET_RPM, buffer, send_index);
}

void comm_can_set_pos(uint8_t controller_id, float pos_deg) {
  int32_t send_index = 0;
  uint8_t buffer[4] = {0};
  if (isnan(pos_deg) || isinf(pos_deg)) {
    return; /* 位置给错值宁可不发，避免跳到 0° */
  }
  pos_deg = fmodf(pos_deg, 360.0f);
  if (pos_deg < 0.0f) {
    pos_deg += 360.0f;
  }
  buffer_append_float32(buffer, pos_deg, 1e6f, &send_index);
  send_packet(controller_id, CAN_PACKET_SET_POS, buffer, send_index);
}

void comm_can_set_current_rel(uint8_t controller_id, float current_rel) {
  int32_t send_index = 0;
  uint8_t buffer[4] = {0};
  current_rel = clampf(current_rel, -1.0f, 1.0f);
  buffer_append_float32(buffer, current_rel, 1e5f, &send_index);
  send_packet(controller_id, CAN_PACKET_SET_CURRENT_REL, buffer, send_index);
}

void comm_can_set_current_rel_off_delay(uint8_t controller_id,
                                        float current_rel, float off_delay) {
  int32_t send_index = 0;
  uint8_t buffer[6] = {0};
  current_rel = clampf(current_rel, -1.0f, 1.0f);
  off_delay = clampf(off_delay, 0.0f, VESC_OFF_DELAY_MAX);
  buffer_append_float32(buffer, current_rel, 1e5f, &send_index);
  buffer_append_float16(buffer, off_delay, 1e3f, &send_index);
  send_packet(controller_id, CAN_PACKET_SET_CURRENT_REL, buffer, send_index);
}

void comm_can_set_current_brake_rel(uint8_t controller_id, float current_rel) {
  int32_t send_index = 0;
  uint8_t buffer[4] = {0};
  current_rel = clampf(current_rel, 0.0f, 1.0f);
  buffer_append_float32(buffer, current_rel, 1e5f, &send_index);
  send_packet(controller_id, CAN_PACKET_SET_CURRENT_BRAKE_REL, buffer,
              send_index);
}

void comm_can_set_handbrake(uint8_t controller_id, float current) {
  int32_t send_index = 0;
  uint8_t buffer[4] = {0};
  current = clampf(current, 0.0f, VESC_BRAKE_CURRENT_MAX);
  buffer_append_float32(buffer, current, 1e3f, &send_index);
  send_packet(controller_id, CAN_PACKET_SET_CURRENT_HANDBRAKE, buffer,
              send_index);
}

void comm_can_set_handbrake_rel(uint8_t controller_id, float current_rel) {
  int32_t send_index = 0;
  uint8_t buffer[4] = {0};
  current_rel = clampf(current_rel, 0.0f, 1.0f);
  buffer_append_float32(buffer, current_rel, 1e5f, &send_index);
  send_packet(controller_id, CAN_PACKET_SET_CURRENT_HANDBRAKE_REL, buffer,
              send_index);
}
