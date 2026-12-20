/**
 * \author Mr.Nobody
 * \file I3c_Pins.h
 * \ingroup I3c
 * \brief I3c module pin enumerations
 *
 * Pins of the STM32CubeMX database (signals I3C1_SCL / I3C1_SDA, the same on STM32H7R3, H7R7,
 * H7S3 and H7S7). The other STM32H7 lines have no I3C, only the unused items exist there. The
 * peripheral drives the pins open-drain and push-pull itself, they are configured as alternate
 * function without pull (the bus needs external pull-up resistors).
 *
 */

#ifndef I3C_I3C_PINS_H
#define I3C_I3C_PINS_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================== INCLUDES ================================== */
#include "Gpio_Types.h"                     /* GPIO types definitions         */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Value of the unused pin items (no instance, no port, no pin, no alternate function) */
#define I3C_PIN_UNUSED_VALUE \
    ( I3C_PIN_ENCODE(I3C_PERIPH_CNT,GPIO_PORT_CNT,GPIO_PIN_ID_CNT,GPIO_ALT_FUNC_CNT) )

/* ============================== TYPEDEFS ================================== */

/** \brief List of pins usable as the I3C_SCL signal of the I3C instances (STM32CubeMX database) */
typedef enum
{
#if defined(I3C1)
    I3C_SCL_PIN_I3C1_PB6  = I3C_PIN_ENCODE(I3C_PERIPH_1,GPIO_PORT_B,GPIO_PIN_ID_6,GPIO_ALT_FUNC_4),   /**< PB6 */
    I3C_SCL_PIN_I3C1_PB8  = I3C_PIN_ENCODE(I3C_PERIPH_1,GPIO_PORT_B,GPIO_PIN_ID_8,GPIO_ALT_FUNC_4),   /**< PB8 */
#endif /* I3C1 */
    I3C_SCL_PIN_UNUSED    = I3C_PIN_UNUSED_VALUE /**< No pin assigned */
}   i3c_SclPin_t;


/** \brief List of pins usable as the I3C_SDA signal of the I3C instances (STM32CubeMX database) */
typedef enum
{
#if defined(I3C1)
    I3C_SDA_PIN_I3C1_PB7  = I3C_PIN_ENCODE(I3C_PERIPH_1,GPIO_PORT_B,GPIO_PIN_ID_7,GPIO_ALT_FUNC_4),   /**< PB7 */
    I3C_SDA_PIN_I3C1_PB9  = I3C_PIN_ENCODE(I3C_PERIPH_1,GPIO_PORT_B,GPIO_PIN_ID_9,GPIO_ALT_FUNC_4),   /**< PB9 */
#endif /* I3C1 */
    I3C_SDA_PIN_UNUSED    = I3C_PIN_UNUSED_VALUE /**< No pin assigned */
}   i3c_SdaPin_t;

#ifdef __cplusplus
}
#endif

#endif /* I3C_I3C_PINS_H */
