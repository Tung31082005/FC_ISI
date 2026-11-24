/*
    ChibiOS - Copyright (C) 2006-2026 Giovanni Di Sirio.
    Adapted for Pixhawk 2.4.8 (STM32F427VIT6).
*/

#ifndef BOARD_H
#define BOARD_H

/*===========================================================================*/
/* Driver constants.                                                         */
/*===========================================================================*/

#define BOARD_PIXHAWK_248
#define BOARD_NAME                  "Pixhawk 2.4.8 (STM32F427)"

/*
 * Board oscillators-related settings.
 * Pixhawk uses a 24.000 MHz crystal for HSE.
 */
#if !defined(STM32_LSECLK)
#define STM32_LSECLK                0U
#endif

#if !defined(STM32_HSECLK)
#define STM32_HSECLK                24000000U
#endif

#define STM32_VDD                   330U

/*
 * MCU type as defined in the ST header.
 */
#undef STM32F427xx
#define STM32F427xx

/*
 * IO pins assignments.
 */
#define GPIOA_UART4_TX              0U
#define GPIOA_UART4_RX              1U
#define GPIOA_BATT_VOLT_SENS        2U
#define GPIOA_BATT_CURR_SENS        3U
#define GPIOA_VDD_5V_SENS           4U
#define GPIOA_SPI1_SCK              5U
#define GPIOA_SPI1_MISO             6U
#define GPIOA_SPI1_MOSI             7U
#define GPIOA_OTG_FS_VBUS           9U
#define GPIOA_OTG_FS_DM             11U
#define GPIOA_OTG_FS_DP             12U
#define GPIOA_SWDIO                 13U
#define GPIOA_SWCLK                 14U
#define GPIOA_ALARM                 15U

#define GPIOB_VDD_BRICK_VALID       5U
#define GPIOB_I2C1_SCL              8U
#define GPIOB_I2C1_SDA              9U
#define GPIOB_I2C2_SCL              10U
#define GPIOB_I2C2_SDA              11U
#define GPIOB_SPI2_SCK              13U
#define GPIOB_SPI2_MISO             14U
#define GPIOB_SPI2_MOSI             15U

#define GPIOC_SPI1_CS_MPU           2U
#define GPIOC_USART6_TX             6U
#define GPIOC_USART6_RX             7U
#define GPIOC_SDIO_D0               8U
#define GPIOC_SDIO_D1               9U
#define GPIOC_SDIO_D2               10U
#define GPIOC_SDIO_D3               11U
#define GPIOC_SDIO_CK               12U
#define GPIOC_SPI1_CS_L3GD20        13U
#define GPIOC_SPI1_CS_LSM303        15U

#define GPIOD_SDIO_CMD              2U
#define GPIOD_USART2_CTS            3U
#define GPIOD_USART2_RTS            4U
#define GPIOD_USART2_TX             5U
#define GPIOD_USART2_RX             6U
#define GPIOD_SPI1_CS_BARO          7U
#define GPIOD_USART3_TX             8U
#define GPIOD_USART3_RX             9U
#define GPIOD_SPI2_CS_FRAM          10U
#define GPIOD_USART3_CTS            11U
#define GPIOD_USART3_RTS            12U
#define GPIOD_TIM4_CH2              13U
#define GPIOD_TIM4_CH3              14U
#define GPIOD_MPU6000_DRDY          15U

#define GPIOE_SPI4_SCK              2U
#define GPIOE_VDD_3V3_SENSORS_EN    3U
#define GPIOE_SPI4_MISO             5U
#define GPIOE_SPI4_MOSI             6U
#define GPIOE_TIM1_CH1              9U
#define GPIOE_TIM1_CH2              11U
#define GPIOE_LED_FMU_BE            12U
#define GPIOE_TIM1_CH3              13U
#define GPIOE_TIM1_CH4              14U

/*
 * IO lines assignments.
 */
#define LINE_VDD_3V3_SENSORS_EN     PAL_LINE(GPIOE, GPIOE_VDD_3V3_SENSORS_EN)
#define LINE_LED_BE                 PAL_LINE(GPIOE, GPIOE_LED_FMU_BE)
#define LINE_UART4_TX               PAL_LINE(GPIOA, GPIOA_UART4_TX)
#define LINE_UART4_RX               PAL_LINE(GPIOA, GPIOA_UART4_RX)
#define LINE_BATT_VOLT_SENS         PAL_LINE(GPIOA, GPIOA_BATT_VOLT_SENS)
#define LINE_BATT_CURR_SENS         PAL_LINE(GPIOA, GPIOA_BATT_CURR_SENS)
#define LINE_VDD_5V_SENS            PAL_LINE(GPIOA, GPIOA_VDD_5V_SENS)
#define LINE_OTG_FS_DM              PAL_LINE(GPIOA, GPIOA_OTG_FS_DM)
#define LINE_OTG_FS_DP              PAL_LINE(GPIOA, GPIOA_OTG_FS_DP)
#define LINE_OTG_FS_VBUS            PAL_LINE(GPIOA, GPIOA_OTG_FS_VBUS)
#define LINE_ALARM                  PAL_LINE(GPIOA, GPIOA_ALARM)
#define LINE_VDD_BRICK_VALID        PAL_LINE(GPIOB, GPIOB_VDD_BRICK_VALID)
#define LINE_I2C1_SCL               PAL_LINE(GPIOB, GPIOB_I2C1_SCL)
#define LINE_I2C1_SDA               PAL_LINE(GPIOB, GPIOB_I2C1_SDA)
#define LINE_I2C2_SCL               PAL_LINE(GPIOB, GPIOB_I2C2_SCL)
#define LINE_I2C2_SDA               PAL_LINE(GPIOB, GPIOB_I2C2_SDA)

#define LINE_SPI2_SCK               PAL_LINE(GPIOB, GPIOB_SPI2_SCK)
#define LINE_SPI2_MISO              PAL_LINE(GPIOB, GPIOB_SPI2_MISO)
#define LINE_SPI2_MOSI              PAL_LINE(GPIOB, GPIOB_SPI2_MOSI)
#define LINE_SPI2_CS_FRAM           PAL_LINE(GPIOD, GPIOD_SPI2_CS_FRAM)

#define LINE_SPI1_SCK               PAL_LINE(GPIOA, GPIOA_SPI1_SCK)
#define LINE_SPI1_MISO              PAL_LINE(GPIOA, GPIOA_SPI1_MISO)
#define LINE_SPI1_MOSI              PAL_LINE(GPIOA, GPIOA_SPI1_MOSI)

#define LINE_SPI1_CS_MPU            PAL_LINE(GPIOC, GPIOC_SPI1_CS_MPU)
#define LINE_SPI1_CS_L3GD20         PAL_LINE(GPIOC, GPIOC_SPI1_CS_L3GD20)
#define LINE_SPI1_CS_LSM303         PAL_LINE(GPIOC, GPIOC_SPI1_CS_LSM303)
#define LINE_SPI1_CS_BARO           PAL_LINE(GPIOD, GPIOD_SPI1_CS_BARO)
#define LINE_MPU6000_DRDY           PAL_LINE(GPIOD, GPIOD_MPU6000_DRDY)

#define LINE_SDIO_D0                PAL_LINE(GPIOC, GPIOC_SDIO_D0)
#define LINE_SDIO_D1                PAL_LINE(GPIOC, GPIOC_SDIO_D1)
#define LINE_SDIO_D2                PAL_LINE(GPIOC, GPIOC_SDIO_D2)
#define LINE_SDIO_D3                PAL_LINE(GPIOC, GPIOC_SDIO_D3)
#define LINE_SDIO_CK                PAL_LINE(GPIOC, GPIOC_SDIO_CK)
#define LINE_SDIO_CMD               PAL_LINE(GPIOD, GPIOD_SDIO_CMD)

#define LINE_USART6_TX              PAL_LINE(GPIOC, GPIOC_USART6_TX)
#define LINE_USART6_RX              PAL_LINE(GPIOC, GPIOC_USART6_RX)

#define LINE_TELEM1_CTS             PAL_LINE(GPIOD, GPIOD_USART2_CTS)
#define LINE_TELEM1_RTS             PAL_LINE(GPIOD, GPIOD_USART2_RTS)
#define LINE_TELEM1_TX              PAL_LINE(GPIOD, GPIOD_USART2_TX)
#define LINE_TELEM1_RX              PAL_LINE(GPIOD, GPIOD_USART2_RX)

#define LINE_TELEM2_TX              PAL_LINE(GPIOD, GPIOD_USART3_TX)
#define LINE_TELEM2_RX              PAL_LINE(GPIOD, GPIOD_USART3_RX)
#define LINE_TELEM2_CTS             PAL_LINE(GPIOD, GPIOD_USART3_CTS)
#define LINE_TELEM2_RTS             PAL_LINE(GPIOD, GPIOD_USART3_RTS)

#define LINE_AUX_OUT1               PAL_LINE(GPIOE, GPIOE_TIM1_CH4)
#define LINE_AUX_OUT2               PAL_LINE(GPIOE, GPIOE_TIM1_CH3)
#define LINE_AUX_OUT3               PAL_LINE(GPIOE, GPIOE_TIM1_CH2)
#define LINE_AUX_OUT4               PAL_LINE(GPIOE, GPIOE_TIM1_CH1)
#define LINE_AUX_OUT5               PAL_LINE(GPIOD, GPIOD_TIM4_CH2)
#define LINE_AUX_OUT6               PAL_LINE(GPIOD, GPIOD_TIM4_CH3)

/*
 * LED helper macros (PE12 is Open-Drain, Active-LOW)
 */
#define palSetLed()                 palClearLine(LINE_LED_BE)
#define palClearLed()               palSetLine(LINE_LED_BE)
#define palToggleLed()              palToggleLine(LINE_LED_BE)

/*===========================================================================*/
/* Driver macros.                                                            */
/*===========================================================================*/

#define PIN_MODE_INPUT(n)           (0U << ((n) * 2U))
#define PIN_MODE_OUTPUT(n)          (1U << ((n) * 2U))
#define PIN_MODE_ALTERNATE(n)       (2U << ((n) * 2U))
#define PIN_MODE_ANALOG(n)          (3U << ((n) * 2U))
#define PIN_ODR_LOW(n)              (0U << (n))
#define PIN_ODR_HIGH(n)             (1U << (n))
#define PIN_OTYPE_PUSHPULL(n)       (0U << (n))
#define PIN_OTYPE_OPENDRAIN(n)      (1U << (n))
#define PIN_OSPEED_VERYLOW(n)       (0U << ((n) * 2U))
#define PIN_OSPEED_LOW(n)           (1U << ((n) * 2U))
#define PIN_OSPEED_MEDIUM(n)        (2U << ((n) * 2U))
#define PIN_OSPEED_HIGH(n)          (3U << ((n) * 2U))
#define PIN_PUPDR_FLOATING(n)       (0U << ((n) * 2U))
#define PIN_PUPDR_PULLUP(n)         (1U << ((n) * 2U))
#define PIN_PUPDR_PULLDOWN(n)       (2U << ((n) * 2U))
#define PIN_AFIO_AF(n, v)           ((v) << (((n) % 8U) * 4U))

/*
 * GPIOA setup:
 * PA0  - UART4_TX (Alternate 8) - GPS
 * PA1  - UART4_RX (Alternate 8, Pull-up) - GPS
 * PA2  - BATT_VOLT_SENS (Analog Input)
 * PA3  - BATT_CURR_SENS (Analog Input)
 * PA4  - VDD_5V_SENS (Analog Input)
 * PA5  - SPI1_SCK (Alternate 5)
 * PA6  - SPI1_MISO (Alternate 5, Pull-up)
 * PA7  - SPI1_MOSI (Alternate 5)
 * PA9  - USB VBUS (Input Floating)
 * PA11 - USB OTG_FS_DM (Alternate 10)
 * PA12 - USB OTG_FS_DP (Alternate 10)
 * PA13 - SWDIO (Alternate 0)
 * PA14 - SWCLK (Alternate 0)
 */
#define VAL_GPIOA_MODER             (PIN_MODE_ALTERNATE(0) | \
                                     PIN_MODE_ALTERNATE(1) | \
                                     PIN_MODE_ANALOG(2) | \
                                     PIN_MODE_ANALOG(3) | \
                                     PIN_MODE_ANALOG(4) | \
                                     PIN_MODE_ALTERNATE(5) | \
                                     PIN_MODE_ALTERNATE(6) | \
                                     PIN_MODE_ALTERNATE(7) | \
                                     PIN_MODE_INPUT(8) | \
                                     PIN_MODE_INPUT(9) | \
                                     PIN_MODE_INPUT(10) | \
                                     PIN_MODE_ALTERNATE(11) | \
                                     PIN_MODE_ALTERNATE(12) | \
                                     PIN_MODE_ALTERNATE(13) | \
                                     PIN_MODE_ALTERNATE(14) | \
                                     PIN_MODE_ALTERNATE(15))
#define VAL_GPIOA_OTYPER            0x00000000
#define VAL_GPIOA_OSPEEDR           0xFFFFFFFF
#define VAL_GPIOA_PUPDR             (PIN_PUPDR_PULLUP(1) | \
                                     PIN_PUPDR_PULLUP(6) | \
                                     PIN_PUPDR_PULLUP(13) | \
                                     PIN_PUPDR_PULLDOWN(14) | \
                                     PIN_PUPDR_PULLDOWN(15))
#define VAL_GPIOA_ODR               0x00000000
#define VAL_GPIOA_AFRL              (PIN_AFIO_AF(0, 8) | \
                                     PIN_AFIO_AF(1, 8) | \
                                     PIN_AFIO_AF(5, 5) | \
                                     PIN_AFIO_AF(6, 5) | \
                                     PIN_AFIO_AF(7, 5))
#define VAL_GPIOA_AFRH              (PIN_AFIO_AF(11, 10) | \
                                     PIN_AFIO_AF(12, 10) | \
                                     PIN_AFIO_AF(13, 0) | \
                                     PIN_AFIO_AF(14, 0) | \
                                     PIN_AFIO_AF(15, 1))

/*
 * GPIOB setup:
 * PB8  - I2C1_SCL  (Alternate 4, Open-Drain, Pull-up) - External GPS/I2C Port
 * PB9  - I2C1_SDA  (Alternate 4, Open-Drain, Pull-up) - External GPS/I2C Port
 * PB10 - I2C2_SCL  (Alternate 4, Open-Drain, Pull-up) - Internal Sensors (IST8310, TCA62724)
 * PB11 - I2C2_SDA  (Alternate 4, Open-Drain, Pull-up) - Internal Sensors (IST8310, TCA62724)
 * PB13 - SPI2_SCK  (Alternate 5, Push-Pull, High-Speed)
 * PB14 - SPI2_MISO (Alternate 5, Pull-up, High-Speed)
 * PB15 - SPI2_MOSI (Alternate 5, Push-Pull, High-Speed)
 */
#define VAL_GPIOB_MODER             (PIN_MODE_ALTERNATE(8) | \
                                     PIN_MODE_ALTERNATE(9) | \
                                     PIN_MODE_ALTERNATE(10) | \
                                     PIN_MODE_ALTERNATE(11) | \
                                     PIN_MODE_ALTERNATE(13) | \
                                     PIN_MODE_ALTERNATE(14) | \
                                     PIN_MODE_ALTERNATE(15))
#define VAL_GPIOB_OTYPER            (PIN_OTYPE_OPENDRAIN(8) | \
                                     PIN_OTYPE_OPENDRAIN(9) | \
                                     PIN_OTYPE_OPENDRAIN(10) | \
                                     PIN_OTYPE_OPENDRAIN(11))
#define VAL_GPIOB_OSPEEDR           0xFFFFFFFF
#define VAL_GPIOB_PUPDR             (PIN_PUPDR_PULLUP(5) | \
                                     PIN_PUPDR_PULLUP(8) | \
                                     PIN_PUPDR_PULLUP(9) | \
                                     PIN_PUPDR_PULLUP(10) | \
                                     PIN_PUPDR_PULLUP(11) | \
                                     PIN_PUPDR_PULLUP(14))
#define VAL_GPIOB_ODR               0x00000000
#define VAL_GPIOB_AFRL              0x00000000
#define VAL_GPIOB_AFRH              (PIN_AFIO_AF(8, 4) | \
                                     PIN_AFIO_AF(9, 4) | \
                                     PIN_AFIO_AF(10, 4) | \
                                     PIN_AFIO_AF(11, 4) | \
                                     PIN_AFIO_AF(13, 5) | \
                                     PIN_AFIO_AF(14, 5) | \
                                     PIN_AFIO_AF(15, 5))

/*
 * GPIOC setup:
 * PC2  - MPU-6000 CS (Output Push-Pull, starts HIGH / De-asserted)
 * PC6  - USART6_TX   (Alternate 8, Push-Pull, High-Speed)
 * PC7  - USART6_RX   (Alternate 8, Pull-up, High-Speed)
 * PC8  - SDIO_D0     (Alternate 12, Pull-up)
 * PC9  - SDIO_D1     (Alternate 12, Pull-up)
 * PC10 - SDIO_D2     (Alternate 12, Pull-up)
 * PC11 - SDIO_D3     (Alternate 12, Pull-up)
 * PC12 - SDIO_CK     (Alternate 12, Floating)
 * PC13 - L3GD20H CS  (Output Push-Pull, starts HIGH / De-asserted)
 * PC15 - LSM303D CS  (Output Push-Pull, starts HIGH / De-asserted)
 */
#define VAL_GPIOC_MODER             (PIN_MODE_OUTPUT(2) | \
                                     PIN_MODE_ALTERNATE(6) | \
                                     PIN_MODE_ALTERNATE(7) | \
                                     PIN_MODE_ALTERNATE(8) | \
                                     PIN_MODE_ALTERNATE(9) | \
                                     PIN_MODE_ALTERNATE(10) | \
                                     PIN_MODE_ALTERNATE(11) | \
                                     PIN_MODE_ALTERNATE(12) | \
                                     PIN_MODE_OUTPUT(13) | \
                                     PIN_MODE_OUTPUT(15))
#define VAL_GPIOC_OTYPER            0x00000000
#define VAL_GPIOC_OSPEEDR           0xFFFFFFFF
#define VAL_GPIOC_PUPDR             (PIN_PUPDR_PULLUP(7) | \
                                     PIN_PUPDR_PULLUP(8) | \
                                     PIN_PUPDR_PULLUP(9) | \
                                     PIN_PUPDR_PULLUP(10) | \
                                     PIN_PUPDR_PULLUP(11))
#define VAL_GPIOC_ODR               (PIN_ODR_HIGH(2) | \
                                     PIN_ODR_HIGH(13) | \
                                     PIN_ODR_HIGH(15))
#define VAL_GPIOC_AFRL              (PIN_AFIO_AF(6, 8) | \
                                     PIN_AFIO_AF(7, 8))
#define VAL_GPIOC_AFRH              (PIN_AFIO_AF(8, 12) | \
                                     PIN_AFIO_AF(9, 12) | \
                                     PIN_AFIO_AF(10, 12) | \
                                     PIN_AFIO_AF(11, 12) | \
                                     PIN_AFIO_AF(12, 12))

/*
 * GPIOD setup:
 * PD2  - SDIO_CMD       (Alternate 12, Pull-up)
 * PD3  - USART2_CTS     (Alternate 7, Pull-up)
 * PD4  - USART2_RTS     (Alternate 7, Push-pull)
 * PD5  - USART2_TX      (Alternate 7, Push-pull)
 * PD6  - USART2_RX      (Alternate 7, Pull-up)
 * PD7  - MS5611 BARO CS (Output Push-Pull, starts HIGH / De-asserted)
 * PD8  - USART3_TX      (Alternate 7, Push-pull)
 * PD9  - USART3_RX      (Alternate 7, Pull-up)
 * PD10 - FM25V FRAM CS  (Output Push-Pull, starts HIGH / De-asserted)
 * PD11 - USART3_CTS     (Alternate 7, Pull-up)
 * PD12 - USART3_RTS     (Alternate 7, Push-pull)
 * PD13 - TIM4_CH2 (AUX5) (Alternate 2, Push-Pull)
 * PD14 - TIM4_CH3 (AUX6) (Alternate 2, Push-Pull)
 * PD15 - MPU-6000 DRDY  (Input Pull-down)
 */
#define VAL_GPIOD_MODER             (PIN_MODE_ALTERNATE(2) | \
                                     PIN_MODE_ALTERNATE(3) | \
                                     PIN_MODE_ALTERNATE(4) | \
                                     PIN_MODE_ALTERNATE(5) | \
                                     PIN_MODE_ALTERNATE(6) | \
                                     PIN_MODE_OUTPUT(7) | \
                                     PIN_MODE_ALTERNATE(8) | \
                                     PIN_MODE_ALTERNATE(9) | \
                                     PIN_MODE_OUTPUT(10) | \
                                     PIN_MODE_ALTERNATE(11) | \
                                     PIN_MODE_ALTERNATE(12) | \
                                     PIN_MODE_ALTERNATE(13) | \
                                     PIN_MODE_ALTERNATE(14) | \
                                     PIN_MODE_INPUT(15))
#define VAL_GPIOD_OTYPER            0x00000000
#define VAL_GPIOD_OSPEEDR           0xFFFFFFFF
#define VAL_GPIOD_PUPDR             (PIN_PUPDR_PULLUP(2) | \
                                     PIN_PUPDR_PULLUP(3) | \
                                     PIN_PUPDR_PULLUP(6) | \
                                     PIN_PUPDR_PULLUP(9) | \
                                     PIN_PUPDR_PULLUP(11) | \
                                     PIN_PUPDR_PULLDOWN(15))
#define VAL_GPIOD_ODR               (PIN_ODR_HIGH(7) | \
                                     PIN_ODR_HIGH(10))
#define VAL_GPIOD_AFRL              (PIN_AFIO_AF(2, 12) | \
                                     PIN_AFIO_AF(3, 7) | \
                                     PIN_AFIO_AF(4, 7) | \
                                     PIN_AFIO_AF(5, 7) | \
                                     PIN_AFIO_AF(6, 7))
#define VAL_GPIOD_AFRH              (PIN_AFIO_AF(8, 7) | \
                                     PIN_AFIO_AF(9, 7) | \
                                     PIN_AFIO_AF(11, 7) | \
                                     PIN_AFIO_AF(12, 7) | \
                                     PIN_AFIO_AF(13, 2) | \
                                     PIN_AFIO_AF(14, 2))

/*
 * GPIOE setup:
 * PE2  - SPI4_SCK           (Alternate 5)
 * PE3  - VDD_3V3_SENSORS_EN (Output Push-Pull, starts HIGH / Enabled)
 * PE5  - SPI4_MISO          (Alternate 5, Pull-up)
 * PE6  - SPI4_MOSI          (Alternate 5)
 * PE9  - TIM1_CH1 (AUX4)    (Alternate 1, Push-Pull)
 * PE11 - TIM1_CH2 (AUX3)    (Alternate 1, Push-Pull)
 * PE12 - FMU B/E LED        (Output Open-Drain, Active LOW -> starts HIGH / OFF)
 * PE13 - TIM1_CH3 (AUX2)    (Alternate 1, Push-Pull)
 * PE14 - TIM1_CH4 (AUX1)    (Alternate 1, Push-Pull)
 */
#define VAL_GPIOE_MODER             (PIN_MODE_ALTERNATE(2) | \
                                     PIN_MODE_OUTPUT(3) | \
                                     PIN_MODE_ALTERNATE(5) | \
                                     PIN_MODE_ALTERNATE(6) | \
                                     PIN_MODE_ALTERNATE(9) | \
                                     PIN_MODE_ALTERNATE(11) | \
                                     PIN_MODE_OUTPUT(12) | \
                                     PIN_MODE_ALTERNATE(13) | \
                                     PIN_MODE_ALTERNATE(14))
#define VAL_GPIOE_OTYPER            (PIN_OTYPE_PUSHPULL(3) | \
                                     PIN_OTYPE_OPENDRAIN(12))
#define VAL_GPIOE_OSPEEDR           0xFFFFFFFF
#define VAL_GPIOE_PUPDR             (PIN_PUPDR_PULLUP(5))
#define VAL_GPIOE_ODR               (PIN_ODR_HIGH(3) | \
                                     PIN_ODR_HIGH(12))
#define VAL_GPIOE_AFRL              (PIN_AFIO_AF(2, 5) | \
                                     PIN_AFIO_AF(5, 5) | \
                                     PIN_AFIO_AF(6, 5))
#define VAL_GPIOE_AFRH              (PIN_AFIO_AF(9, 1) | \
                                     PIN_AFIO_AF(11, 1) | \
                                     PIN_AFIO_AF(13, 1) | \
                                     PIN_AFIO_AF(14, 1))

/*
 * GPIOF, GPIOG, GPIOH, GPIOI setup (all input floating).
 */
#define VAL_GPIOF_MODER             0x00000000
#define VAL_GPIOF_OTYPER            0x00000000
#define VAL_GPIOF_OSPEEDR           0x00000000
#define VAL_GPIOF_PUPDR             0x00000000
#define VAL_GPIOF_ODR               0x00000000
#define VAL_GPIOF_AFRL              0x00000000
#define VAL_GPIOF_AFRH              0x00000000

#define VAL_GPIOG_MODER             0x00000000
#define VAL_GPIOG_OTYPER            0x00000000
#define VAL_GPIOG_OSPEEDR           0x00000000
#define VAL_GPIOG_PUPDR             0x00000000
#define VAL_GPIOG_ODR               0x00000000
#define VAL_GPIOG_AFRL              0x00000000
#define VAL_GPIOG_AFRH              0x00000000

#define VAL_GPIOH_MODER             0x00000000
#define VAL_GPIOH_OTYPER            0x00000000
#define VAL_GPIOH_OSPEEDR           0x00000000
#define VAL_GPIOH_PUPDR             0x00000000
#define VAL_GPIOH_ODR               0x00000000
#define VAL_GPIOH_AFRL              0x00000000
#define VAL_GPIOH_AFRH              0x00000000

#define VAL_GPIOI_MODER             0x00000000
#define VAL_GPIOI_OTYPER            0x00000000
#define VAL_GPIOI_OSPEEDR           0x00000000
#define VAL_GPIOI_PUPDR             0x00000000
#define VAL_GPIOI_ODR               0x00000000
#define VAL_GPIOI_AFRL              0x00000000
#define VAL_GPIOI_AFRH              0x00000000

#if !defined(_FROM_ASM_)
#ifdef __cplusplus
extern "C" {
#endif
  void boardInit(void);
#ifdef __cplusplus
}
#endif
#endif /* _FROM_ASM_ */

#endif /* BOARD_H */
