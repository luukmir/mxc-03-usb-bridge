/**
 * @file usb_hw.c
 * @brief STM32F411 USB_OTG_FS hardware initialization for TinyUSB.
 */

#include "usb_hw.h"
#include "main.h"
#include "tusb.h"

void USB_HW_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  // Configure USB_OTG_FS pins: PA8 (SOF), PA11 (DM), PA12 (DP).
  // 48 MHz USB clock is already supplied by PLLQ (HSE 25 MHz / 25 * 192 / 4).
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_11 | GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  // Enable USB_OTG_FS peripheral clock.
  __HAL_RCC_USB_OTG_FS_CLK_ENABLE();

  // Disable hardware VBUS sensing (PA9 not connected; sets GCCFG_NOVBUSSENS).
  tud_configure_dwc2_t cfg = CFG_TUD_CONFIGURE_DWC2_DEFAULT;
  cfg.vbus_sensing = false;
  tud_configure(0, TUD_CFGID_DWC2, &cfg);

  // Set USB IRQ priority (enabled inside tusb_init() -> dcd_int_enable(0)).
  // Keep higher priority than I2S TX DMA (2) so ISO OUT re-arming never slips
  // across a 1 ms SOF even/odd frame boundary during ASRC work.
  HAL_NVIC_SetPriority(OTG_FS_IRQn, 1, 0);
}

uint32_t tusb_time_millis_api(void) {
  return HAL_GetTick();
}
