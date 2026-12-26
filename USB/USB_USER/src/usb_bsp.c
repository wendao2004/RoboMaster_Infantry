/**
  * @file  usb_bsp.c
  * @brief USB OTG FS BSP - direct register access for RoboMaster C Board (STM32F407)
  *        PA11 = USB_DM, PA12 = USB_DP
  */
#include "usb_bsp.h"

void USB_OTG_BSP_Init(USB_OTG_CORE_HANDLE *pdev)
{
#ifdef USE_USB_OTG_FS
	/* Enable GPIOA clock */
	RCC->AHB1ENR |= (1 << 0);

	/* PA11, PA12 -> AF mode (MODER = 10) */
	GPIOA->MODER &= ~((3u << 22) | (3u << 24));
	GPIOA->MODER |=  ((2u << 22) | (2u << 24));

	/* High speed */
	GPIOA->OSPEEDR |= ((3u << 22) | (3u << 24));

	/* Push-pull */
	GPIOA->OTYPER &= ~((1u << 11) | (1u << 12));

	/* No pull */
	GPIOA->PUPDR &= ~((3u << 22) | (3u << 24));

	/* AF10 (OTG_FS) for PA11 and PA12 via AFR[1] (AFRH) */
	GPIOA->AFR[1] &= ~((0xFu << 12) | (0xFu << 16));
	GPIOA->AFR[1] |=  ((10u  << 12) | (10u  << 16));

	/* Enable SYSCFG clock */
	RCC->APB2ENR |= (1 << 14);

	/* Enable USB OTG FS clock */
	RCC->AHB2ENR |= (1 << 7);
#endif
}

void USB_OTG_BSP_EnableInterrupt(USB_OTG_CORE_HANDLE *pdev)
{
#ifdef USE_USB_OTG_FS
	NVIC_SetPriority(OTG_FS_IRQn, 5);
	NVIC_EnableIRQ(OTG_FS_IRQn);
#endif
}

void USB_OTG_BSP_uDelay(const uint32_t usec)
{
	uint32_t count = 55 * usec;  /* ~55 loops/us at 168MHz */
	while (count--) { __NOP(); }
}

void USB_OTG_BSP_mDelay(const uint32_t msec)
{
	USB_OTG_BSP_uDelay(msec * 1000);
}
