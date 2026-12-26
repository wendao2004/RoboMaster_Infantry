#ifndef __STM324xG_EVAL_H
#define __STM324xG_EVAL_H

#include "stm32f4xx.h"

#if !defined (USE_STM324xG_EVAL)
 #define USE_STM324xG_EVAL
#endif

typedef enum { LED1 = 0, LED2, LED3, LED4 } Led_TypeDef;
typedef enum { COM1 = 0, COM2 } COM_TypeDef;
typedef enum { BUTTON_WAKEUP = 0, BUTTON_TAMPER, BUTTON_KEY } Button_TypeDef;
typedef enum { BUTTON_MODE_GPIO = 0, BUTTON_MODE_EXTI } ButtonMode_TypeDef;

#define EVAL_COM1       UART5
#define EVAL_COM1_IRQn  UART5_IRQn

static inline void STM_EVAL_LEDInit(Led_TypeDef Led)   { (void)Led; }
static inline void STM_EVAL_LEDOn(Led_TypeDef Led)     { (void)Led; }
static inline void STM_EVAL_LEDOff(Led_TypeDef Led)    { (void)Led; }
static inline void STM_EVAL_LEDToggle(Led_TypeDef Led) { (void)Led; }

#endif /* __STM324xG_EVAL_H */
