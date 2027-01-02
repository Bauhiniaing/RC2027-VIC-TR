/**
 * @file  steer_test.h
 * @brief 舵向角度测试模式：上电照常回零（steer_home），回零结束后底盘不跑，
 *        用 LCD 五向键调四个舵向 3508 的目标角，屏幕实时显示每路实际角度。
 *        用途：把轮子摆到正前方，记下屏幕上的 cur，填进 steer_home.h 的 STEER_HOME_OFFSET_1~4。
 *
 * 按键（LCD 自带五向键）：
 *   UP / DOWN    选轮子 W1 → W4（跳过 FAIL 的轮子）
 *   LEFT / RIGHT 目标角 -/+ 步距（短按一下一次，按住连发）
 *   MID 短按     切换步距 1° → 5° → 10° → 1°
 *   MID 长按     当前轮目标角归 0（回到光电零点）
 *
 * 开关：STEER_TEST_ENABLE = 1 开启；= 0 时本文件代码全部不编译，底盘和原来完全一样。
 */
#ifndef STEER_TEST_H
#define STEER_TEST_H

#include <stdint.h>
#include "bsp_lcd_key.h"

#define STEER_TEST_ENABLE   0       /* 1 = 舵向角度测试模式；0 = 关闭（不影响任何现有功能） */
#define STEER_TEST_RPM      10.0f   /* 测试调角限速，输出轴 rpm */

#if STEER_TEST_ENABLE

void steer_test_init(void);
void steer_test_poll(uint32_t now);
void steer_test_on_key(lcd_key_evt_t e);

uint8_t     steer_test_sel(void);          /* 当前选中的轮位 0~3；0xFF = 没有可调的轮子 */
float       steer_test_target(uint8_t w);  /* 该轮目标角，相对零点，输出轴 ° */
uint8_t     steer_test_step(void);         /* 当前步距 ° */
const char *steer_test_msg(void);          /* 最近一次操作提示 */

#endif /* STEER_TEST_ENABLE */
#endif /* STEER_TEST_H */
