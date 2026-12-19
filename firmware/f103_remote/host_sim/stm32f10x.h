/* 主机仿真用的假 stm32f10x.h：只提供 f103_remote_main.c 用到的类型、常量和函数。
 * 函数实现在 sim_f103.c 里，用于在电脑上把整个固件主循环跑起来。 */
#ifndef FAKE_STM32F10X_H
#define FAKE_STM32F10X_H
#include <stdint.h>

typedef enum { RESET = 0, SET = 1 } FlagStatus, ITStatus;
typedef enum { DISABLE = 0, ENABLE = 1 } FunctionalState;
typedef enum { Bit_RESET = 0, Bit_SET } BitAction;

typedef struct { int id; } GPIO_TypeDef;
typedef struct { int id; } USART_TypeDef;
typedef struct { int id; } TIM_TypeDef;
extern GPIO_TypeDef  sim_gpio[3];
extern USART_TypeDef sim_usart[3];
extern TIM_TypeDef   sim_tim[2];
#define GPIOA (&sim_gpio[0])
#define GPIOB (&sim_gpio[1])
#define GPIOC (&sim_gpio[2])
#define USART1 (&sim_usart[0])
#define USART2 (&sim_usart[1])
#define USART3 (&sim_usart[2])
#define TIM3 (&sim_tim[0])
#define TIM4 (&sim_tim[1])

#define GPIO_Pin_0  0x0001u
#define GPIO_Pin_2  0x0004u
#define GPIO_Pin_3  0x0008u
#define GPIO_Pin_6  0x0040u
#define GPIO_Pin_7  0x0080u
#define GPIO_Pin_9  0x0200u
#define GPIO_Pin_10 0x0400u
#define GPIO_Pin_11 0x0800u
#define GPIO_Pin_13 0x2000u
enum { GPIO_Mode_AF_PP = 1, GPIO_Mode_IN_FLOATING, GPIO_Mode_Out_OD, GPIO_Mode_Out_PP };
enum { GPIO_Speed_2MHz = 1, GPIO_Speed_50MHz };
typedef struct { uint16_t GPIO_Pin; int GPIO_Speed; int GPIO_Mode; } GPIO_InitTypeDef;

#define RCC_APB2Periph_GPIOA  1u
#define RCC_APB2Periph_GPIOB  2u
#define RCC_APB2Periph_GPIOC  4u
#define RCC_APB2Periph_USART1 8u
#define RCC_APB1Periph_TIM3   1u
#define RCC_APB1Periph_TIM4   2u
#define RCC_APB1Periph_USART2 4u
#define RCC_APB1Periph_USART3 8u

enum { TIM4_IRQn = 30, USART1_IRQn = 37 };
typedef struct { int NVIC_IRQChannel; int NVIC_IRQChannelPreemptionPriority;
                 int NVIC_IRQChannelSubPriority; int NVIC_IRQChannelCmd; } NVIC_InitTypeDef;

#define TIM_CKD_DIV1 0
#define TIM_CounterMode_Up 0
#define TIM_IT_Update 1u
#define TIM_FLAG_Update 1u
#define TIM_OCMode_PWM1 0
#define TIM_OutputState_Enable 1
#define TIM_OCPolarity_High 0
#define TIM_OCPreload_Enable 1
typedef struct { uint16_t TIM_Prescaler; uint16_t TIM_CounterMode; uint16_t TIM_Period;
                 uint16_t TIM_ClockDivision; uint8_t TIM_RepetitionCounter; } TIM_TimeBaseInitTypeDef;
typedef struct { int TIM_OCMode; int TIM_OutputState; uint16_t TIM_Pulse; int TIM_OCPolarity; } TIM_OCInitTypeDef;

#define USART_WordLength_8b 0
#define USART_StopBits_1 0
#define USART_Parity_No 0
#define USART_HardwareFlowControl_None 0
#define USART_Mode_Rx 4
#define USART_Mode_Tx 8
#define USART_IT_RXNE 1u
#define USART_FLAG_TXE 1u
#define USART_FLAG_TC 2u
typedef struct { uint32_t USART_BaudRate; int USART_WordLength; int USART_StopBits; int USART_Parity;
                 int USART_Mode; int USART_HardwareFlowControl; } USART_InitTypeDef;

void RCC_APB2PeriphClockCmd(uint32_t p, FunctionalState s);
void RCC_APB1PeriphClockCmd(uint32_t p, FunctionalState s);
void GPIO_Init(GPIO_TypeDef *g, GPIO_InitTypeDef *i);
void GPIO_SetBits(GPIO_TypeDef *g, uint16_t pin);
void GPIO_ResetBits(GPIO_TypeDef *g, uint16_t pin);
void GPIO_WriteBit(GPIO_TypeDef *g, uint16_t pin, BitAction v);
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *g, uint16_t pin);
void NVIC_Init(NVIC_InitTypeDef *n);
void TIM_TimeBaseInit(TIM_TypeDef *t, TIM_TimeBaseInitTypeDef *i);
void TIM_ClearFlag(TIM_TypeDef *t, uint16_t f);
void TIM_ITConfig(TIM_TypeDef *t, uint16_t it, FunctionalState s);
void TIM_Cmd(TIM_TypeDef *t, FunctionalState s);
ITStatus TIM_GetITStatus(TIM_TypeDef *t, uint16_t it);
void TIM_ClearITPendingBit(TIM_TypeDef *t, uint16_t it);
FlagStatus TIM_GetFlagStatus(TIM_TypeDef *t, uint16_t f);
void TIM_SetCounter(TIM_TypeDef *t, uint16_t c);
void TIM_OC1Init(TIM_TypeDef *t, TIM_OCInitTypeDef *o);
void TIM_OC1PreloadConfig(TIM_TypeDef *t, uint16_t p);
void TIM_ARRPreloadConfig(TIM_TypeDef *t, FunctionalState s);
void USART_Init(USART_TypeDef *u, USART_InitTypeDef *i);
void USART_ITConfig(USART_TypeDef *u, uint16_t it, FunctionalState s);
void USART_Cmd(USART_TypeDef *u, FunctionalState s);
FlagStatus USART_GetFlagStatus(USART_TypeDef *u, uint16_t f);
void USART_SendData(USART_TypeDef *u, uint16_t d);
ITStatus USART_GetITStatus(USART_TypeDef *u, uint16_t it);
uint16_t USART_ReceiveData(USART_TypeDef *u);
void USART_ClearITPendingBit(USART_TypeDef *u, uint16_t it);
#endif
