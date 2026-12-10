/**
 * @file  app_p1.h
 * @brief 【P1 分支】机械臂 / 电机测试 / 串口打印 / 屏幕。P2 不改这个文件。
 */
#ifndef APP_P1_H
#define APP_P1_H
#include <stdint.h>

void p1_init(void);          /* 公共外设初始化后调用：机械臂、屏幕 */
void p1_post_init(void);     /* 开机打印之后：VOFA、上电测试 */
void p1_1ms(void);           /* 1ms 中断 */
void p1_loop(uint32_t now);  /* 主循环 */

#endif
