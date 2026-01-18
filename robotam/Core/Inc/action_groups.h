#ifndef __ACTION_GROUPS_H
#define __ACTION_GROUPS_H

#include "stm32f1xx_hal.h"  // 或者 "stm32f4xx_hal.h" 等
#include <stdint.h>
#include "w25q64.h"

// 定义 Flash 地址分配
#define FLASH_ADDR_BASE    0x000000
#define FLASH_ADDR_MAGIC   0x000000           // 地址0：标志位 (4字节)
#define FLASH_ADDR_COUNT   0x000004           // 地址4：步数 (1字节)
#define FLASH_ADDR_DATA    0x000100           // 地址256：动作数组起始点 (新的一页)

#define SAVE_MAGIC_NUMBER  0x524F4254         // "ROBT"

// 1. 定义常量
#define SERVO_COUNT   6
#define QUEUE_SIZE    15
#define MAX_RECORDED_STEPS 20
#define SERVO_MIN     500
#define SERVO_MAX     2500

// 2. 定义核心舵机结构体 
typedef struct {
    TIM_TypeDef* TIMx;
    uint32_t Channel;
    uint8_t  id;
    int pulse_offset;
    int min_limit;
    int max_limit;

    int target_queue[QUEUE_SIZE];
    int duration_queue[QUEUE_SIZE];
    uint8_t queue_count;

    int start_pulse;
    int target_pulse;
    int current_pulse;
    uint32_t move_tick;
    int duration;
    uint8_t moving;
} Servo_t;

// 3. 定义动作组步进结构体
typedef struct {
    int pulses[SERVO_COUNT];
    int duration;
} ActionStep_t;

// 4. 声明外部全局变量 
extern Servo_t servos[SERVO_COUNT];
extern uint8_t is_playing;
extern uint8_t recorded_count;
extern uint8_t is_looping;

// 5. 声明需要跨文件调用的函数
void Add_To_Servo_Queue(Servo_t *s, int val, int time_ms);
void Action_Add(int duration);
void Action_DeleteLast(void);
void Action_PrintAll(void);
void Action_ClearAll(void);
void Action_RunRecorded(void);
void Action_Playback_Handler(void);
void Action_SaveToFlash(void);
uint8_t Action_LoadFromFlash(void);


#endif