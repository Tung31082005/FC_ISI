/*
    ChibiOS - Copyright (C) 2006-2026 Giovanni Di Sirio.
    Adapted for Pixhawk 2.4.8 (STM32F427VIT6).
*/

#include "hal.h"
#include "stm32_gpio.h"

typedef struct {
  uint32_t              moder;
  uint32_t              otyper;
  uint32_t              ospeedr;
  uint32_t              pupdr;
  uint32_t              odr;
  uint32_t              afrl;
  uint32_t              afrh;
} gpio_setup_t;

typedef struct {
#if STM32_HAS_GPIOA
  gpio_setup_t          PAData;
#endif
#if STM32_HAS_GPIOB
  gpio_setup_t          PBData;
#endif
#if STM32_HAS_GPIOC
  gpio_setup_t          PCData;
#endif
#if STM32_HAS_GPIOD
  gpio_setup_t          PDData;
#endif
#if STM32_HAS_GPIOE
  gpio_setup_t          PEData;
#endif
#if STM32_HAS_GPIOF
  gpio_setup_t          PFData;
#endif
#if STM32_HAS_GPIOG
  gpio_setup_t          PGData;
#endif
#if STM32_HAS_GPIOH
  gpio_setup_t          PHData;
#endif
#if STM32_HAS_GPIOI
  gpio_setup_t          PIData;
#endif
} gpio_config_t;

static const gpio_config_t gpio_default_config = {
#if STM32_HAS_GPIOA
  {VAL_GPIOA_MODER, VAL_GPIOA_OTYPER, VAL_GPIOA_OSPEEDR, VAL_GPIOA_PUPDR,
   VAL_GPIOA_ODR,   VAL_GPIOA_AFRL,   VAL_GPIOA_AFRH},
#endif
#if STM32_HAS_GPIOB
  {VAL_GPIOB_MODER, VAL_GPIOB_OTYPER, VAL_GPIOB_OSPEEDR, VAL_GPIOB_PUPDR,
   VAL_GPIOB_ODR,   VAL_GPIOB_AFRL,   VAL_GPIOB_AFRH},
#endif
#if STM32_HAS_GPIOC
  {VAL_GPIOC_MODER, VAL_GPIOC_OTYPER, VAL_GPIOC_OSPEEDR, VAL_GPIOC_PUPDR,
   VAL_GPIOC_ODR,   VAL_GPIOC_AFRL,   VAL_GPIOC_AFRH},
#endif
#if STM32_HAS_GPIOD
  {VAL_GPIOD_MODER, VAL_GPIOD_OTYPER, VAL_GPIOD_OSPEEDR, VAL_GPIOD_PUPDR,
   VAL_GPIOD_ODR,   VAL_GPIOD_AFRL,   VAL_GPIOD_AFRH},
#endif
#if STM32_HAS_GPIOE
  {VAL_GPIOE_MODER, VAL_GPIOE_OTYPER, VAL_GPIOE_OSPEEDR, VAL_GPIOE_PUPDR,
   VAL_GPIOE_ODR,   VAL_GPIOE_AFRL,   VAL_GPIOE_AFRH},
#endif
#if STM32_HAS_GPIOF
  {VAL_GPIOF_MODER, VAL_GPIOF_OTYPER, VAL_GPIOF_OSPEEDR, VAL_GPIOF_PUPDR,
   VAL_GPIOF_ODR,   VAL_GPIOF_AFRL,   VAL_GPIOF_AFRH},
#endif
#if STM32_HAS_GPIOG
  {VAL_GPIOG_MODER, VAL_GPIOG_OTYPER, VAL_GPIOG_OSPEEDR, VAL_GPIOG_PUPDR,
   VAL_GPIOG_ODR,   VAL_GPIOG_AFRL,   VAL_GPIOG_AFRH},
#endif
#if STM32_HAS_GPIOH
  {VAL_GPIOH_MODER, VAL_GPIOH_OTYPER, VAL_GPIOH_OSPEEDR, VAL_GPIOH_PUPDR,
   VAL_GPIOH_ODR,   VAL_GPIOH_AFRL,   VAL_GPIOH_AFRH},
#endif
#if STM32_HAS_GPIOI
  {VAL_GPIOI_MODER, VAL_GPIOI_OTYPER, VAL_GPIOI_OSPEEDR, VAL_GPIOI_PUPDR,
   VAL_GPIOI_ODR,   VAL_GPIOI_AFRL,   VAL_GPIOI_AFRH},
#endif
};

static void gpio_init(stm32_gpio_t *gpiop, const gpio_setup_t *config) {

  gpiop->OTYPER  = config->otyper;
  gpiop->OSPEEDR = config->ospeedr;
  gpiop->PUPDR   = config->pupdr;
  gpiop->ODR     = config->odr;
  gpiop->AFRL    = config->afrl;
  gpiop->AFRH    = config->afrh;
  gpiop->MODER   = config->moder;
}

static void stm32_gpio_init(void) {

  rccResetAHB1(STM32_GPIO_EN_MASK);
  rccEnableAHB1(STM32_GPIO_EN_MASK, true);

#if STM32_HAS_GPIOA
  gpio_init(GPIOA, &gpio_default_config.PAData);
#endif
#if STM32_HAS_GPIOB
  gpio_init(GPIOB, &gpio_default_config.PBData);
#endif
#if STM32_HAS_GPIOC
  gpio_init(GPIOC, &gpio_default_config.PCData);
#endif
#if STM32_HAS_GPIOD
  gpio_init(GPIOD, &gpio_default_config.PDData);
#endif
#if STM32_HAS_GPIOE
  gpio_init(GPIOE, &gpio_default_config.PEData);
#endif
#if STM32_HAS_GPIOF
  gpio_init(GPIOF, &gpio_default_config.PFData);
#endif
#if STM32_HAS_GPIOG
  gpio_init(GPIOG, &gpio_default_config.PGData);
#endif
#if STM32_HAS_GPIOH
  gpio_init(GPIOH, &gpio_default_config.PHData);
#endif
#if STM32_HAS_GPIOI
  gpio_init(GPIOI, &gpio_default_config.PIData);
#endif
}

/**
 * @brief   Early initialization code.
 */
void __early_init(void) {

  stm32_gpio_init();
#if defined(BOOT_TRACE) && (BOOT_TRACE == 1)
  /* BOOT_TRACE: FMU B/E LED solid ON while the clock tree is being configured.
   * If the LED stays ON forever the MCU is stuck in stm32_clock_init (HSE/PLL). */
  palClearLine(LINE_LED_BE);
#endif
  stm32_clock_init();
#if defined(BOOT_TRACE) && (BOOT_TRACE == 1)
  palSetLine(LINE_LED_BE);
#endif
}

/**
 * @brief   Board-specific initialization code.
 */
void boardInit(void) {
  /*
   * Explicitly set all SPI1 sensor Chip Selects to HIGH (De-asserted)
   * to guarantee no sensor occupies the SPI1 bus before its driver is initialized.
   */
  palSetLine(LINE_SPI1_CS_MPU);
  palSetLine(LINE_SPI1_CS_BARO);
  palSetLine(LINE_SPI1_CS_L3GD20);
  palSetLine(LINE_SPI1_CS_LSM303);

  /*
   * Enable 3.3V Sensor Power Rail (PE3) by default.
   */
  palSetLine(LINE_VDD_3V3_SENSORS_EN);
}

#if HAL_USE_SDC
/**
 * @brief   SDC card detection.
 */
bool sdc_lld_is_card_inserted(SDCDriver *sdcp) {
  (void)sdcp;
  /* Pixhawk SDIO card detection via protocol */
  return true;
}

/**
 * @brief   SDC card write protection detection.
 */
bool sdc_lld_is_write_protected(SDCDriver *sdcp) {
  (void)sdcp;
  /* MicroSD cards do not have a physical write-protect switch */
  return false;
}
#endif /* HAL_USE_SDC */
