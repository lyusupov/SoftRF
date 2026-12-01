
/* Peripherals */
#define SOC_GPIO_PIN_X2_CONS_RX     SOC_UNUSED_PIN // TBD
#define SOC_GPIO_PIN_X2_CONS_TX     SOC_UNUSED_PIN // TBD

/* TBD */
#define SOC_GPIO_PIN_X2_GNSS_RX     44
#define SOC_GPIO_PIN_X2_GNSS_TX     43

#define SOC_GPIO_PIN_X2_GNSS_PPS    SOC_UNUSED_PIN // TBD

/* SPI */
#define SOC_GPIO_PIN_X2_MOSI        4
#define SOC_GPIO_PIN_X2_MISO        5
#define SOC_GPIO_PIN_X2_SCK         3
#define SOC_GPIO_PIN_X2_SS          6

/* LR2021 */
#define SOC_GPIO_PIN_X2_RST         SOC_UNUSED_PIN // EXP 22
#define SOC_GPIO_PIN_X2_DIO8        7
#define SOC_GPIO_PIN_X2_BUSY        8

/* ST7789 TFT */
#define SOC_GPIO_PIN_X2_TFT_MISO    0 // NC, shared with BOOT
#define SOC_GPIO_PIN_X2_TFT_MOSI    11
#define SOC_GPIO_PIN_X2_TFT_SCK     12
#define SOC_GPIO_PIN_X2_TFT_SS      10
#define SOC_GPIO_PIN_X2_TFT_DC      13
#define SOC_GPIO_PIN_X2_TFT_RST     SOC_UNUSED_PIN // EXP 21
#define SOC_GPIO_PIN_X2_TFT_BUSY    SOC_UNUSED_PIN // TBD
#define SOC_GPIO_PIN_X2_TFT_BL      46

/* I2C bus 1 (TCA6424 IO expander, YSN8900E RTC) */
#define SOC_GPIO_PIN_X2_SDA         17
#define SOC_GPIO_PIN_X2_SCL         18

/* I2C bus 2 (ES8311, ES7243E, SHT4X, LSM6DSO, BMM350) */
#define SOC_GPIO_PIN_X2_SDA2        47
#define SOC_GPIO_PIN_X2_SCL2        48

/* I2S (ES8311, Mic) */
#define SOC_GPIO_PIN_X2_I2S_LRCK    40
#define SOC_GPIO_PIN_X2_I2S_BCK     39
#define SOC_GPIO_PIN_X2_I2S_MCK     38
#define SOC_GPIO_PIN_X2_I2S_DOUT    41
#define SOC_GPIO_PIN_X2_I2S_DIN     42

/* button */
#define SOC_GPIO_PIN_X2_BUTTON      9 // active HIGH

/* YSN8900E RTC */
#define SOC_GPIO_PIN_X2_RTC_INT     45

/* TCA6424 IO Expander */
#define SOC_GPIO_PIN_X2_EXP_INT     2

/* ADC */
#define SOC_GPIO_PIN_X2_BATTERY     1

/* GPIO expansion (TCA6424) */
#define SOC_EXPIO_PIN_X2_BUTTON_UP  0 // active LOW
#define SOC_EXPIO_PIN_X2_BUTTON_DN  1 // active LOW
#define SOC_EXPIO_PIN_X2_BUTTON_L   2 // active LOW
#define SOC_EXPIO_PIN_X2_BUTTON_R   3 // active LOW
#define SOC_EXPIO_PIN_X2_BUTTON_OK  4 // active LOW
#define SOC_EXPIO_PIN_X2_BUTTON_RET 5 // active LOW
#define SOC_EXPIO_PIN_X2_BUTTON_PWR 6
#define SOC_EXPIO_PIN_X2_SD_DET     7
#define SOC_EXPIO_PIN_X2_GNSS_RINT  8
#define SOC_EXPIO_PIN_X2_GNSS_SINT  9
#define SOC_EXPIO_PIN_X2_IMU_INT    10

#define SOC_EXPIO_PIN_X2_SEN_EN     12
#define SOC_EXPIO_PIN_X2_SD_PWR_EN  13
#define SOC_EXPIO_PIN_X2_TFT_PWR_EN 14
#define SOC_EXPIO_PIN_X2_GNSS_VRTC  15
#define SOC_EXPIO_PIN_X2_GNSS_PWR   16
#define SOC_EXPIO_PIN_X2_BAT_ADC_EN 17
#define SOC_EXPIO_PIN_X2_PA_PWR_EN  18

#define SOC_EXPIO_PIN_X2_PWR_HOLD   20
#define SOC_EXPIO_PIN_X2_TFT_RST    21
#define SOC_EXPIO_PIN_X2_RADIO_RST  22
#define SOC_EXPIO_PIN_X2_GNSS_RST   23
