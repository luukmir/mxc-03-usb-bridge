/**
 * @file usb_hw.h
 * @brief STM32F411 USB_OTG_FS hardware initialization for TinyUSB.
 */

#ifndef USB_HW_H_
#define USB_HW_H_

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configure USB_OTG_FS GPIO (PA8/PA11/PA12), peripheral clock,
 *        DWC2 VBUS option, and OTG_FS NVIC priority prior to tusb_init().
 */
void USB_HW_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* USB_HW_H_ */
