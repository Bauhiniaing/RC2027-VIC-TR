/**
 * @file  ui_lcd.h
 * @brief 屏幕多页面显示，用屏幕自带五向键切换
 *
 *   中键 MID   → 总览 SUMMARY：每个模块一行，绿 = 正常，黄 = 进行中/部分在线，红 = 故障/离线（第 11 行是灵足 Z 轴）
 *   上键 UP    → 遥控器 RC：链路质量、通道、摇杆、拨杆、按键
 *   下键 DOWN  → 电机 MOTOR：CAN 统计、大疆 / 达妙 / 宇树 / 灵足 每个电机一行
 *   左键 LEFT  → 传感器 SENSOR：陀螺仪、光电、屏幕按键 ADC
 *   右键 RIGHT → 机构 MECH：舵向回正 + 360° 测试、机械臂、灵足 Z 轴
 *
 * 开机默认总览页。屏幕 280x240 横屏，16 号字：顶部标题栏 + 12 行正文 + 底部页签栏。
 */
#ifndef UI_LCD_H
#define UI_LCD_H

#include <stdint.h>

void ui_init(void);              /* LCD_Init() + lcd_key_init() 之后调一次 */
void ui_poll(uint32_t now_ms);   /* 主循环里一直调：内部 10ms 读按键，200ms 刷新屏幕 */

#endif
