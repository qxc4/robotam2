/**
 ******************************************************************************
 * @file    action_groups.c
 * @brief   动作组管理与全局同步回放逻辑
 ******************************************************************************
 */

#include "action_groups.h"
#include <stdio.h>
#include "w25q64.h"

/* --- 全局变量定义 --- */

// 录制动作的存储空间
ActionStep_t recorded_group[MAX_RECORDED_STEPS]; 
uint8_t recorded_count = 0;      // 当前已录制的总步数

// 全局播放状态机变量 (main.c 通过 extern 引用此变量)
uint8_t is_playing = 0;          // 0: 手动/空闲模式, 1: 动作组回放模式
uint8_t current_play_step = 0;   // 当前正在回放的步骤索引
//循环标志位
uint8_t is_looping = 0;

/**
 * @brief  SAVE: 将内存中的动作永久保存到外部 Flash
 */
void Action_SaveToFlash(void) {
    printf("[Flash] Start saving to hardware...\r\n");

    // 1. 检查硬件 ID (确保 SPI 通讯正常)
    uint32_t id = W25Q64_ReadID();
    if (id == 0 || id == 0xFFFFFF) {
        printf("[ERR] Flash hardware error!\r\n");
        return;
    }

    // 2. 擦除扇区 (4KB)
    W25Q64_SectorErase(FLASH_ADDR_BASE);

    // 3. 写入标志位和步数 (它们都在第0页，且总长度小于256，不会绕回)
    uint32_t magic = SAVE_MAGIC_NUMBER;
    W25Q64_PageProgram(FLASH_ADDR_MAGIC, (uint8_t *)&magic, 4);
    W25Q64_PageProgram(FLASH_ADDR_COUNT, &recorded_count, 1);

    // 4. 【核心点】手动分页写入大数组
    // 因为驱动里的 PageProgram 不支持跨页，我们就在这里手动分段调用它
    uint8_t *data_ptr = (uint8_t *)recorded_group;
    uint32_t total_size = sizeof(recorded_group); // 20步约560字节
    
    // 第一段：写入数据的前 256 字节 (存入 Flash 的地址 256~511)
    W25Q64_PageProgram(FLASH_ADDR_DATA, data_ptr, 256);
    
    // 第二段：写入数据的中间 256 字节 (存入 Flash 的地址 512~767)
    W25Q64_PageProgram(FLASH_ADDR_DATA + 256, data_ptr + 256, 256);
    
    // 第三段：写入剩余的字节 (存入 Flash 的地址 768 之后)
    uint32_t remain = total_size - 512;
    if (remain > 0) {
        W25Q64_PageProgram(FLASH_ADDR_DATA + 512, data_ptr + 512, remain);
    }

    // 5. 立即读回验证
    uint32_t v_magic = 0;
    W25Q64_ReadData(FLASH_ADDR_MAGIC, (uint8_t *)&v_magic, 4);
    if (v_magic == SAVE_MAGIC_NUMBER) {
        printf("[OK] All %d steps saved and verified!\r\n", recorded_count);
    } else {
        printf("[ERR] Save failed! Data mismatch.\r\n");
    }
}

/**
 * @brief  LOAD: 从外部 Flash 读取保存的动作
 */
uint8_t Action_LoadFromFlash(void) {
    uint32_t read_magic = 0;

    // 1. 读取标志位
    W25Q64_ReadData(FLASH_ADDR_MAGIC, (uint8_t *)&read_magic, 4);

    // 2. 验证标志位
    if (read_magic != SAVE_MAGIC_NUMBER) {
        printf("[Flash] No valid data found (Magic:0x%08X).\r\n", (unsigned int)read_magic);
        recorded_count = 0;
        return 0; 
    }

    // 3. 读取记录的总步数
    W25Q64_ReadData(FLASH_ADDR_COUNT, &recorded_count, 1);

    // 4. 读取整块动作数组
    // 注意：W25Q64_ReadData 内部没有 256 字节限制，它可以一次性读完 560 字节
    W25Q64_ReadData(FLASH_ADDR_DATA, (uint8_t *)recorded_group, sizeof(recorded_group));

    printf("[Flash] Success! %d steps loaded from memory.\r\n", recorded_count);
    return 1;
}

/**
 * @brief  内部辅助函数：检查所有舵机是否都已停止运动
 * @return 1: 全部舵机停稳 (moving=0), 0: 还有舵机正在运动
 */
static uint8_t Are_All_Servos_Done(void) {
    for (int i = 0; i < SERVO_COUNT; i++) {
        // 只要有一个舵机的 moving 标志位为 1，就表示当前帧还没跑完
        if (servos[i].moving) return 0; 
    }
    return 1; // 只有全部为 0 才返回 1
}

/**
 * @brief  A: 录制指令 - 捕获当前所有舵机的姿态并保存
 * @param  duration: 该动作执行时的计划耗时(ms)
 */
void Action_Add(int duration) {
    if (recorded_count >= MAX_RECORDED_STEPS) {
        printf("[ERR] Record storage full! Max %d steps.\r\n", MAX_RECORDED_STEPS);
        return;
    }

    // 拍照：获取 6 个舵机当前设定的目标位置 (target_pulse)
    // 使用 target_pulse 而非 current_pulse 是为了保证录制点位的绝对准确
    for (int i = 0; i < SERVO_COUNT; i++) {
        recorded_group[recorded_count].pulses[i] = servos[i].target_pulse;
    }
    
    // 设置时间（最小保护：不低于200ms）
    recorded_group[recorded_count].duration = (duration < 200) ? 1000 : duration;

    recorded_count++;
    printf("[Teach] Step %d Saved. Time: %dms\r\n", recorded_count, duration);
}

/**
 * @brief  D: 删除最后录制的一帧
 */
void Action_DeleteLast(void) {
    if (recorded_count > 0) {
        recorded_count--;
        printf("[OK] Last step deleted. Total remaining: %d\r\n", recorded_count);
    } else {
        printf("[WARN] Nothing to delete.\r\n");
    }
}

/**
 * @brief  AC: 清空所有录制数据并让机械臂复位
 */
void Action_ClearAll(void) {
    // 1. 强行终止当前的播放状态和循环状态
    is_playing = 0;
    is_looping = 0;
    current_play_step = 0;
    
    // 2. 清空存储计数 (注意：如果你不想在复位时清空录制的内存，可以注释掉下面这行)
    recorded_count = 0; 
    
    // 3. 强制重置所有舵机
    for (int i = 0; i < SERVO_COUNT; i++) {
        servos[i].queue_count = 0; 
        servos[i].start_pulse = servos[i].current_pulse;
        servos[i].target_pulse = 1500;
        servos[i].move_tick = HAL_GetTick();
        servos[i].duration = 3000;
        servos[i].moving = 1;
    }
    printf("[System] STOP & Resetting all servos to 1500...\r\n");
}

/**
 * @brief  P: 打印当前录制的所有动作数据预览
 */
void Action_PrintAll(void) {
    if (recorded_count == 0) {
        printf("[INFO] Action group is empty.\r\n");
        return;
    }
    printf("\r\n--- Recorded Action Group (%d steps) ---\r\n", recorded_count);
    for (int i = 0; i < recorded_count; i++) {
        printf("[%02d] Dur:%4dms | Pos: ", i + 1, recorded_group[i].duration);
        for (int j = 0; j < SERVO_COUNT; j++) {
            printf("%4d ", recorded_group[i].pulses[j]);
        }
        printf("\r\n");
    }
    printf("----------------------------------------\r\n");
}

/**
 * @brief  G: 启动录制好的动作组回放
 */
void Action_RunRecorded(void) {
    if (recorded_count == 0) {
        printf("[WARN] No movements recorded. Use 'A' to add some.\r\n");
        return;
    }
    
    // 切换至播放模式，这会暂时锁死 main.c 里的手动队列加载逻辑
    is_playing = 1;
    current_play_step = 0;
    
    // 停止当前所有舵机正在进行的杂乱动作，准备接受统一指挥
    for (int i = 0; i < SERVO_COUNT; i++) {
        servos[i].moving = 0;
    }

    printf("[Run] Starting playback of %d steps...\r\n", recorded_count);
}

/**
 * @brief  【核心裁判】全局回放调度器
 */
void Action_Playback_Handler(void) {
    if (!is_playing) return;

    // 只有当 6 个舵机全部到达目标位置后，才处理下一帧
    if (Are_All_Servos_Done()) {
        
        // 如果剧本还没演完
        if (current_play_step < recorded_count) {
            
            // 统一下达本帧指令
            for (int i = 0; i < SERVO_COUNT; i++) {
                servos[i].start_pulse = servos[i].current_pulse;
                servos[i].target_pulse = recorded_group[current_play_step].pulses[i];
                servos[i].duration = recorded_group[current_play_step].duration;
                servos[i].move_tick = HAL_GetTick();
                servos[i].moving = 1;
            }
            current_play_step++;
        } 
        else {
            // --- 本轮演完了，检查是否需要循环 ---
            if (is_looping) {
                current_play_step = 0; // 重置到第一帧
                printf("[Loop] Action group restarting...\r\n");
            } else {
                is_playing = 0; // 单次模式，停止
                printf("[Finish] Playback completed.\r\n> ");
            }
        }
    }
}
