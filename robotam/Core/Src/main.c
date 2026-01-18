/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "action_groups.h"
#include "w25q64.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define UART_BUF_SIZE 256
#define SERVO_COUNT   6
#define QUEUE_SIZE 15  // 每个舵机最多排队 5 条指令
#define SERVO_MIN     500
#define SERVO_MAX     2500
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

Servo_t servos[SERVO_COUNT]; // 6个舵机阵列

// 串口缓冲区
char rx_buffer[UART_BUF_SIZE];
int  rx_index = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void UART_Check_Input(void);
void Command_Handler(char *line);
void Servo_Smooth_Update(void);
int  calculate_position(int elapsed, int total, int start, int end);
void Set_Servo_PWM_Hardware(Servo_t* s, int value);
void Init_All_Servos(void);
void Print_Help_Menu(void);
void Key_Scan_Task(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int stdout_putchar (int ch)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

int stdin_getchar (void )
{
    uint8_t ch;
    HAL_UART_Receive(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM3_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */
  Init_All_Servos();
// 3. 上电自动从 Flash 加载（但不运行）
    if (Action_LoadFromFlash()) {
        printf("[SYSTEM] Actions loaded from Flash. Wait for KEY1.\r\n");
    }
    
  // 打印系统启动信息
  Action_LoadFromFlash();

    Print_Help_Menu();
    printf("\r\n> ");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    UART_Check_Input(); // 串口指令随时待命
    Key_Scan_Task();    // 按键任务随时待命

    static uint32_t last_logic_tick = 0;
    if (HAL_GetTick() - last_logic_tick >= 20) {
        last_logic_tick = HAL_GetTick();

        Action_Playback_Handler(); // 处理回放步进
        Servo_Smooth_Update();    // 计算平滑输出
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/**
 * @brief 打印操作指南菜单
 */
void Print_Help_Menu(void) {
    printf("\r\n==============================================\r\n");
    printf("    6-AXIS ROBOT ARM CONTROL SYSTEM (QXC)    \r\n");
    printf("==============================================\r\n");
    printf(" [1. 实时控制指令]\r\n");
    printf("   S[id]:[pos]:[ms]   - 移动指定舵机 (例: S1:1500:1000)\r\n");
    printf("   B[0|1]             - 控制蜂鸣器 (例: B1)\r\n");
    
    printf("\r\n [2. 示教/录制指令]\r\n");
    printf("   A                  - 以默认1秒保存当前姿态\r\n");
    printf("   A:[ms]             - 以指定毫秒保存姿态 (例: A:2000)\r\n");
    printf("   D                  - 删除上一个录制的动作\r\n");
    printf("   P                  - 打印(预览)当前所有录制步\r\n");
    printf("   AC                 - 清空录制数据并复位舵机\r\n");
    printf("   G                  - 开始回放执行录制的动作组\r\n");
    
    printf("\r\n [3. 存储指令 (Flash)]\r\n");
    printf("   SAVE               - 将当前动作组永久保存到 Flash\r\n");
    printf("   LOAD               - 从 Flash 读取已保存的动作组\r\n");
    
    printf("\r\n [4. 其他]\r\n");
    printf("   H / ?              - 再次显示此帮助菜单\r\n");
    printf("==============================================\r\n");
    printf("> ");
}

/**
 * @brief 根据用户表格映射 6 个舵机的硬件配置
 * 映射关系：
 * S0: PB3 -> TIM2_CH2
 * S1: PB8 -> TIM4_CH3
 * S2: PB9 -> TIM4_CH4
 * S3: PB6 -> TIM4_CH1
 * S4: PB7 -> TIM4_CH2
 * S5: PB4 -> TIM3_CH1
 */
void Init_All_Servos(void) {
    // 必须开启 AFIO 时钟并重映射，否则 PB3(S1) 和 PB4(S6) 无法输出 PWM
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG(); 

    int def_min = SERVO_MIN;
    int def_max = SERVO_MAX;

    // S1 (PB3)
    servos[0] = (Servo_t){.TIMx=TIM2, .Channel=LL_TIM_CHANNEL_CH2, .id=1, .pulse_offset=0, .min_limit=def_min, .max_limit=def_max};
    
    // S2 (PB8)
    servos[1] = (Servo_t){.TIMx=TIM4, .Channel=LL_TIM_CHANNEL_CH3, .id=2, .pulse_offset=-60, .min_limit=900, .max_limit=2100};
    
    // S3 (PB9)
    servos[2] = (Servo_t){.TIMx=TIM4, .Channel=LL_TIM_CHANNEL_CH4, .id=3, .pulse_offset=-10, .min_limit=600, .max_limit=2400};
    
    // S4 (PB6)
    servos[3] = (Servo_t){.TIMx=TIM4, .Channel=LL_TIM_CHANNEL_CH1, .id=4, .pulse_offset=-30, .min_limit=650, .max_limit=2350};
    
    // S5 (PB7)
    servos[4] = (Servo_t){TIM4, LL_TIM_CHANNEL_CH2, 5, 0, def_min, def_max};
    
    // S6 (PB4)
    servos[5] = (Servo_t){.TIMx=TIM3, .Channel=LL_TIM_CHANNEL_CH1, .id=6, .pulse_offset=0, .min_limit=1100, .max_limit=1860};

    // 开启定时器硬件
    LL_TIM_EnableCounter(TIM2); LL_TIM_CC_EnableChannel(TIM2, LL_TIM_CHANNEL_CH2);
    LL_TIM_EnableCounter(TIM4); 
    LL_TIM_CC_EnableChannel(TIM4, LL_TIM_CHANNEL_CH1);
    LL_TIM_CC_EnableChannel(TIM4, LL_TIM_CHANNEL_CH2);
    LL_TIM_CC_EnableChannel(TIM4, LL_TIM_CHANNEL_CH3);
    LL_TIM_CC_EnableChannel(TIM4, LL_TIM_CHANNEL_CH4);
    LL_TIM_EnableCounter(TIM3); LL_TIM_CC_EnableChannel(TIM3, LL_TIM_CHANNEL_CH1);

    //统一初始化状态 ---
    for(int i = 0; i < SERVO_COUNT; i++) {
        servos[i].queue_count = 0;
        servos[i].moving = 0;        
        servos[i].current_pulse = 1500;
        servos[i].target_pulse = 1500;
        servos[i].start_pulse = 1500;
        Set_Servo_PWM_Hardware(&servos[i], 1500);
    }
}

/**
 * @brief 硬件抽象层：根据结构体信息写入对应的 PWM 寄存器
 */
void Set_Servo_PWM_Hardware(Servo_t* s, int value) {
    int final_pulse = value + s->pulse_offset;
    
    // 使用舵机独立的限幅值进行强制截断
    if (final_pulse < s->min_limit) final_pulse = s->min_limit;
    if (final_pulse > s->max_limit) final_pulse = s->max_limit;

    if      (s->Channel == LL_TIM_CHANNEL_CH1) LL_TIM_OC_SetCompareCH1(s->TIMx, final_pulse);
    else if (s->Channel == LL_TIM_CHANNEL_CH2) LL_TIM_OC_SetCompareCH2(s->TIMx, final_pulse);
    else if (s->Channel == LL_TIM_CHANNEL_CH3) LL_TIM_OC_SetCompareCH3(s->TIMx, final_pulse);
    else if (s->Channel == LL_TIM_CHANNEL_CH4) LL_TIM_OC_SetCompareCH4(s->TIMx, final_pulse);
}

/**
 * @brief 将任务加入舵机的等待队列
 */
void Add_To_Servo_Queue(Servo_t *s, int val, int time_ms) {
    if (s->queue_count < QUEUE_SIZE) {
        s->target_queue[s->queue_count] = val;
        s->duration_queue[s->queue_count] = (time_ms < 200) ? 200 : time_ms;
        s->queue_count++;
        printf("[Queue] S%d Task Added: Pos %d (Count:%d)\r\n", s->id, val, s->queue_count);
    } else {
        printf("[ERR] S%d Queue Full!\r\n", s->id);
    }
}


/**
 * @brief 增强版指令解析器：支持单条或多条指令
 * 示例：S5:2500:500;S2:1500:3000;L1
    操作说明：
    多轴移动：输入 S1:1000:500,S2:2000:500 -> 两个舵机同时开始平滑运动。
    示教录制：输入 A:2000 -> 记录当前 6 个舵机的目标点，并设定此步运行时间为 2 秒。
    管理动作：P 查看，D 删最后一步，AC 全部清空。
    回放：输入 G -> 机械臂自动按队列顺序执行所有录制好的动作。
 */
void Command_Handler(char *line) {
    char *token = strtok(line, ",");
    while (token != NULL) {
        // --- 新增：Flash 保存指令 ---
        if (strcmp(token, "SAVE") == 0 || strcmp(token, "save") == 0) {
            Action_SaveToFlash();
        }
        // --- 新增：Flash 读取指令 ---
        else if (strcmp(token, "LOAD") == 0 || strcmp(token, "load") == 0) {
            Action_LoadFromFlash();
        }
        // 优先级1：全字匹配指令
        if (strcmp(token, "AC") == 0 || strcmp(token, "ac") == 0) {
            Action_ClearAll();
        }
        // 优先级2：单字母开头指令
        else if (token[0] == 'A' || token[0] == 'a') {
            int dur = 1000;
            char *colon = strchr(token, ':');
            if (colon) dur = atoi(colon + 1);
            Action_Add(dur);
        }
        else if (token[0] == 'D' || token[0] == 'd') Action_DeleteLast();
        else if (token[0] == 'P' || token[0] == 'p') Action_PrintAll();
        else if (token[0] == 'G' || token[0] == 'g') Action_RunRecorded();
        else if (token[0] == 'H' || token[0] == 'h' || token[0] == '?') Print_Help_Menu();
        else {
            // 舵机 S1:1500:1000 格式
            char cmd; int id, val, ms;
            if (sscanf(token, " %c%d:%d:%d", &cmd, &id, &val, &ms) == 4) {
                if ((cmd == 'S' || cmd == 's') && id >= 1 && id <= SERVO_COUNT) {
                    Servo_t *s = &servos[id-1];
                    if (val >= s->min_limit && val <= s->max_limit) {
                        Add_To_Servo_Queue(s, val, ms);
                        printf("[OK] S%d scheduled -> %d\r\n", id, val);
                    } else printf("[ERR] S%d Range: %d-%d\r\n", id, s->min_limit, s->max_limit);
                }
            }
            // 开关 L1, B1 格式
            else if (sscanf(token, " %c%d", &cmd, &val) == 2) {
//                if (cmd == 'L') HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, val ? GPIO_PIN_RESET : GPIO_PIN_SET);
                if (cmd == 'B') HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, val ? GPIO_PIN_SET : GPIO_PIN_RESET);
            }
        }
        token = strtok(NULL, ",");
    }
    printf("> ");
}

/**
 * @brief 旋轮线（正弦速度）位置更新
 */
void Servo_Smooth_Update(void) {
    uint32_t now = HAL_GetTick();
    
    for (int i = 0; i < SERVO_COUNT; i++) {
        Servo_t *s = &servos[i];

        /* --- 逻辑 A: 手动队列加载 (仅在非回放模式下工作) --- */
        if (is_playing == 0) {  // 如果当前不是全局回放模式
            if (!s->moving && s->queue_count > 0) {
                // 自动提取手动队列中的下一条指令
                s->start_pulse = s->current_pulse;
                s->target_pulse = s->target_queue[0];
                s->duration = s->duration_queue[0];
                s->move_tick = now;
                s->moving = 1;

                // 队列前移
                for (int j = 0; j < s->queue_count - 1; j++) {
                    s->target_queue[j] = s->target_queue[j+1];
                    s->duration_queue[j] = s->duration_queue[j+1];
                }
                s->queue_count--;
                printf("[Queue] S%d Start Next: %d\r\n", s->id, s->target_pulse);
            }
        }

        /* --- 逻辑 B: 物理运动计算 (通用) --- */
        if (s->moving) {
            if (s->current_pulse != s->target_pulse) {
                int elapsed = (int)(now - s->move_tick);
                s->current_pulse = calculate_position(elapsed, s->duration, s->start_pulse, s->target_pulse);
                Set_Servo_PWM_Hardware(s, s->current_pulse);
            } else {
                s->moving = 0; // 停稳
                // 只有手动模式下才打印完成，防止动作组回放时刷屏
                if (!is_playing) printf("[Finish] S%d at %d\r\n> ", s->id, s->current_pulse);
            }
        }
    }
}

/**
 * @brief 数学核心：旋轮线轨迹规划
 */
int calculate_position(int elapsed, int total, int start, int end) {
    if (elapsed >= total) return end;
    if (elapsed <= 0)     return start;

    float ratio = (float)elapsed / (float)total;
    // 公式: s(t) = S0 + (S1-S0) * [t/T - sin(2πt/T)/(2π)]
    float pos = (float)start + (float)(end - start) * (ratio - sinf(2.0f * M_PI * ratio) / (2.0f * M_PI));
    return (int)(pos + 0.5f);
}

/**
 * @brief 非阻塞串口接收任务（防溢出、带回显）
 */
void UART_Check_Input(void) {
    uint8_t ch;
    // 1. 快速排空 RDR
    while (HAL_UART_Receive(&huart1, &ch, 1, 0) == HAL_OK) {
        // 注释掉回显，或者只在调试时开启
        // HAL_UART_Transmit(&huart1, &ch, 1, 10); 

        if (ch == '\r' || ch == '\n') {
            if (rx_index > 0) {
                rx_buffer[rx_index] = '\0';
                Command_Handler(rx_buffer);
                rx_index = 0;
            }
        } else if (rx_index < UART_BUF_SIZE - 1) {
            rx_buffer[rx_index++] = ch;
        }
    }
    
    // 2. 强力清理所有错误标志（溢出、噪声、帧错误）
    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE | UART_FLAG_NE | UART_FLAG_FE)) {
        __HAL_UART_CLEAR_OREFLAG(&huart1);
        __HAL_UART_CLEAR_NEFLAG(&huart1);
        __HAL_UART_CLEAR_FEFLAG(&huart1);
    }
}

/**
 * @brief 非阻塞按键扫描函数
 */
void Key_Scan_Task(void) {
    static uint32_t last_key_tick = 0;
    if (HAL_GetTick() - last_key_tick < 50) return; // 50ms 消抖

    // --- KEY1: 循环运行 ---
    if (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET) {
        if (recorded_count > 0) {
            is_looping = 1;       
            Action_RunRecorded(); 
            printf("[Key] KEY1 Pressed: Loop Run Started.\r\n");
        } else {
            printf("[Key] KEY1 Pressed: But RAM is empty!\r\n");
        }
        last_key_tick = HAL_GetTick();
        // 阻塞等待松开，防止连触发
        while(HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET);
    }

    // --- KEY2: 停止并复位 (不清除已录制的动作) ---
    if (HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_RESET) {
        // 1. 停止回放状态机
        is_playing = 0;    
        is_looping = 0;    
        
        // 2. 强制所有舵机平滑复位到 1500
        for (int i = 0; i < SERVO_COUNT; i++) {
            servos[i].queue_count = 0;           // 清空该舵机的手动排队任务
            servos[i].start_pulse = servos[i].current_pulse; // 从当前位置出发
            servos[i].target_pulse = 1500;       // 目标中位
            servos[i].move_tick = HAL_GetTick(); // 记录起始时间
            servos[i].duration = 1000;           // 1秒内完成复位
            servos[i].moving = 1;                // 激活运动计算
        }

        printf("[Key] KEY2 Pressed: Emergency Stop & Reseting Servos (RAM Preserved).\r\n");
        
        last_key_tick = HAL_GetTick();
        // 阻塞等待松开
        while(HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_RESET);
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
