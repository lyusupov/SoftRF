/*
 * Platform_nRF52.h
 * Copyright (C) 2020-2026 Linar Yusupov
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#if defined(ARDUINO_ARCH_NRF52)  || defined(ARDUINO_ARCH_NRF52840) || \
   (defined(ARDUINO_ARCH_ZEPHYR) && defined(NRF52840_XXAA))

#ifndef PLATFORM_NRF52_H
#define PLATFORM_NRF52_H

#include <avr/dtostrf.h>

/* Maximum of tracked flying objects is now SoC-specific constant */
#define MAX_TRACKING_OBJECTS    8

#define DEFAULT_SOFTRF_MODEL    SOFTRF_MODEL_BADGE

#define isValidFix()            isValidGNSSFix()

#define uni_begin()             strip.begin()
#define uni_show()              strip.show()
#define uni_setPixelColor(i, c) strip.setPixelColor(i, c)
#define uni_numPixels()         strip.numPixels()
#define uni_Color(r,g,b)        strip.Color(r,g,b)
#define color_t                 uint32_t

#define snprintf_P              snprintf
#define EEPROM_commit()         {}

// State when LED is litted
#if defined(LED_STATE_ON)
#undef  LED_STATE_ON
#define LED_STATE_ON            (hw_info.model == SOFTRF_MODEL_CARD     || \
                                 hw_info.model == SOFTRF_MODEL_CARD_MK3 || \
                                 hw_info.model == SOFTRF_MODEL_HANDHELD || \
                                 hw_info.model == SOFTRF_MODEL_SOLARIS  || \
                                 hw_info.model == SOFTRF_MODEL_DECENT    ? \
                                 HIGH : LOW)
#else
#define LED_STATE_ON            LOW
#endif /* LED_STATE_ON */

#define SerialOutput            Serial1
#define USBSerial               Serial
#if !defined(ARDUINO_ARCH_ZEPHYR)
#define Serial_GNSS_In          Serial2
#else
#define Serial_GNSS_In          Serial1 /* TBD */
#endif /* ARDUINO_ARCH_ZEPHYR */
#define Serial_GNSS_Out         Serial_GNSS_In
#define UATSerial               Serial1

enum rst_reason {
  REASON_DEFAULT_RST      = 0,  /* normal startup by power on */
  REASON_WDT_RST          = 1,  /* hardware watch dog reset */
  REASON_EXCEPTION_RST    = 2,  /* exception reset, GPIO status won't change */
  REASON_SOFT_WDT_RST     = 3,  /* software watch dog reset, GPIO status won't change */
  REASON_SOFT_RESTART     = 4,  /* software restart ,system_restart , GPIO status won't change */
  REASON_DEEP_SLEEP_AWAKE = 5,  /* wake up from deep-sleep */
  REASON_EXT_SYS_RST      = 6   /* external system reset */
};

enum nRF52_board_id {
  NRF52_NORDIC_PCA10059,        /* reference low power board */
  NRF52_LILYGO_TECHO_REV_0,     /* 20-8-6 */
  NRF52_LILYGO_TECHO_REV_1,     /* 2020-12-12 */
  NRF52_LILYGO_TECHO_REV_2,     /* 2021-3-26 */
  NRF52_LILYGO_TECHO_PLUS,      /* 2025 */
  NRF52_LILYGO_TECHO_CARD,
  NRF52_LILYGO_TIMPULSE_PLUS,
  NRF52_SEEED_T1000E,
  NRF52_SEEED_WIO_L1,
  NRF52_SEEED_T2000,
  NRF52_SEEED_X1,
  NRF52_HELTEC_T114,
  NRF52_HELTEC_T1,
  NRF52_ELECROW_TN_M1,
  NRF52_ELECROW_TN_M3,
  NRF52_ELECROW_TN_M6,
  NRF52_ELECROW_TN_M8,
  NRF52_RADIODDITY_NODARA,
};

enum nRF52_display_id {
  EP_UNKNOWN,
  EP_GDEH0154D67,
  EP_GDEP015OC1,
  EP_DEPG0150BN,
  EP_GDEM0213B74,
  EP_DEPG0213BN,
  TFT_LH114TIF03,
};

typedef struct {
  uint64_t         id;
  nRF52_board_id   rev;
  nRF52_display_id panel;
  uint8_t          tag;
} __attribute__((packed)) prototype_entry_t;

struct rst_info {
  uint32_t reason;
  uint32_t exccause;
  uint32_t epc1;
  uint32_t epc2;
  uint32_t epc3;
  uint32_t excvaddr;
  uint32_t depc;
};

#define VBAT_MV_PER_LSB       (0.73242188F)   // 3.0V ADC range and 12-bit ADC resolution = 3000mV/4096
#define SOC_ADC_VOLTAGE_DIV   (2.0F)          // 100K + 100K voltage divider on VBAT

#if !defined(_PINNUM)
#define _PINNUM(port, pin)    ((port)*32 + (pin))
#endif

#define DFU_MAGIC_SKIP        (0x6d)

#define BMM150_ADDRESS        (0x10)
#define QMA6100P_ADDRESS      (0x12)
#define XL9555_ADDRESS        (0x20) /* A0 = A1 = A2 = LOW */
#define FT6X36_ADDRESS        (0x38)
#define M10Q_ADDRESS          (0x42)
#define BQ27220_ADDRESS       (0x55)
#define DRV2605_ADDRESS       (0x5A)
#define MPU9250_ADDRESS       (0x68)
#define ICM20948_ADDRESS      (0x68)
#define ICM20948_ADDRESS_ALT  (0x69)
#define BME280_ADDRESS        (0x77)
#define BHI260AP_ADDRESS_L    (0x28)
#define BHI260AP_ADDRESS_H    (0x29)
#define AHT20_ADDRESS         (0x38)
#define SC7A20H_ADDRESS_L     (0x18)
#define SC7A20H_ADDRESS_H     (0x19)
#define BMM350_ADDRESS        (0x14)
#define SPA06_ADDRESS         (0x77) /* SDO = HIGH */
#define SGM41562_ADDRESS      (0x03)
#define LSM6DSO_ADDRESS       (0x6A)
#define YSN8900_ADDRESS       (0x32)

#if defined(ARDUINO_ARCH_MBED) || defined(ARDUINO_ARCH_ZEPHYR)
#define PCF8563_SLAVE_ADDRESS (0x51)

#define STR_HELPER(x) #x
#define STR(x) STR_HELPER(x)
#define ARDUINO_CORE_VERSION  STR(CORE_MAJOR) "." STR(CORE_MINOR) "." STR(CORE_PATCH)
#endif /* ARDUINO_ARCH_MBED */

#define MIDI_CHANNEL_TRAFFIC  1
#define MIDI_CHANNEL_VARIO    2

#include "iomap/LilyGO_TEcho.h"
#include "iomap/LilyGO_TEcho_Card.h"
#include "iomap/LilyGO_TImpulse_Plus.h"
#include "iomap/Seeed_T1000E.h"
#include "iomap/Seeed_T2000.h"
#include "iomap/Seeed_Wio_L1.h"
#include "iomap/Seeed_X1.h"
#include "iomap/Heltec_T114.h"
#include "iomap/Heltec_T1.h"
#include "iomap/Elecrow_ThinkNode_M1.h"
#include "iomap/Elecrow_ThinkNode_M3.h"
#include "iomap/Elecrow_ThinkNode_M6.h"
#include "iomap/Elecrow_ThinkNode_M8.h"
#include "iomap/Radioddity_Nodara.h"

#define SOC_GPIO_LED_PCA10059_STATUS    _PINNUM(0,  6) // P0.06
#define SOC_GPIO_LED_PCA10059_GREEN     _PINNUM(1,  9) // P1.09 (Green)
#define SOC_GPIO_LED_PCA10059_RED       _PINNUM(0,  8) // P0.08 (Red)
#define SOC_GPIO_LED_PCA10059_BLUE      _PINNUM(0, 12) // P0.12 (Blue)

#define SOC_GPIO_PIN_STATUS   (hw_info.model == SOFTRF_MODEL_CARD ? SOC_GPIO_LED_T1000_GREEN : \
                               hw_info.model == SOFTRF_MODEL_COZY ? SOC_GPIO_LED_T114_GREEN  : \
                               hw_info.model == SOFTRF_MODEL_HANDHELD ? SOC_GPIO_LED_M1_RED  : \
                               hw_info.model == SOFTRF_MODEL_POCKET  ? SOC_GPIO_LED_M3_GREEN : \
                               hw_info.model == SOFTRF_MODEL_SOLARIS  ? SOC_GPIO_LED_M6_RED  : \
                               hw_info.model == SOFTRF_MODEL_DECENT  ? SOC_GPIO_LED_L1_GREEN : \
                               hw_info.model == SOFTRF_MODEL_CARD_MK2 ? SOC_UNUSED_PIN       : \
                               hw_info.model == SOFTRF_MODEL_CARD_MK3 ? SOC_GPIO_LED_X1_GREEN: \
                               hw_info.model == SOFTRF_MODEL_STYLUS   ? SOC_UNUSED_PIN       : \
                               hw_info.model == SOFTRF_MODEL_NODARA  ? SOC_GPIO_LED_ND_GREEN : \
                               hw_info.revision == 0 ? SOC_GPIO_LED_TECHO_REV_0_GREEN : \
                               hw_info.revision == 1 ? SOC_GPIO_LED_TECHO_REV_1_GREEN : \
                               hw_info.revision == 2 ? SOC_GPIO_LED_TECHO_REV_2_GREEN : \
                               SOC_GPIO_LED_PCA10059_STATUS)

#define SOC_GPIO_LED_USBMSC   (hw_info.model == SOFTRF_MODEL_CARD  ? SOC_GPIO_LED_T1000_RED  : \
                               hw_info.model == SOFTRF_MODEL_COZY     ? SOC_UNUSED_PIN       : \
                               hw_info.model == SOFTRF_MODEL_HANDHELD ? SOC_GPIO_LED_M1_BLUE : \
                               hw_info.model == SOFTRF_MODEL_POCKET   ? SOC_GPIO_LED_M3_RED  : \
                               hw_info.model == SOFTRF_MODEL_SOLARIS  ? SOC_GPIO_LED_M6_BLUE : \
                               hw_info.model == SOFTRF_MODEL_CARD_MK2 ? SOC_UNUSED_PIN       : \
                               hw_info.model == SOFTRF_MODEL_CARD_MK3 ? SOC_GPIO_LED_X1_RED  : \
                               hw_info.model == SOFTRF_MODEL_STYLUS   ? SOC_UNUSED_PIN       : \
                               hw_info.model == SOFTRF_MODEL_NODARA   ? SOC_UNUSED_PIN       : \
                               hw_info.revision == 0 ? SOC_GPIO_LED_TECHO_REV_0_RED : \
                               hw_info.revision == 1 ? SOC_GPIO_LED_TECHO_REV_1_RED : \
                               hw_info.revision == 2 ? SOC_GPIO_LED_TECHO_REV_2_RED : \
                               SOC_GPIO_LED_PCA10059_RED)

#define SOC_GPIO_LED_BLE      (hw_info.model == SOFTRF_MODEL_CARD     ? SOC_UNUSED_PIN       : \
                               hw_info.model == SOFTRF_MODEL_COZY     ? SOC_UNUSED_PIN       : \
                               hw_info.model == SOFTRF_MODEL_HANDHELD ? SOC_UNUSED_PIN       : \
                               hw_info.model == SOFTRF_MODEL_POCKET   ? SOC_GPIO_LED_M3_BLUE : \
                               hw_info.model == SOFTRF_MODEL_SOLARIS  ? SOC_UNUSED_PIN       : \
                               hw_info.model == SOFTRF_MODEL_CARD_MK2 ? SOC_UNUSED_PIN       : \
                               hw_info.model == SOFTRF_MODEL_CARD_MK3 ? SOC_GPIO_LED_X1_BLUE : \
                               hw_info.model == SOFTRF_MODEL_STYLUS   ? SOC_UNUSED_PIN       : \
                               hw_info.model == SOFTRF_MODEL_NODARA   ? SOC_GPIO_LED_ND_BLUE : \
                               hw_info.revision == 0 ? SOC_GPIO_LED_TECHO_REV_0_BLUE : \
                               hw_info.revision == 1 ? SOC_GPIO_LED_TECHO_REV_1_BLUE : \
                               hw_info.revision == 2 ? SOC_GPIO_LED_TECHO_REV_2_BLUE : \
                               SOC_GPIO_LED_PCA10059_BLUE)

#define SOC_GPIO_PIN_GNSS_PPS (hw_info.model == SOFTRF_MODEL_BADGE    ? \
                               SOC_GPIO_PIN_GNSS_TECHO_PPS :            \
                               hw_info.model == SOFTRF_MODEL_COZY     ? \
                               SOC_GPIO_PIN_GNSS_T114_PPS :             \
                               hw_info.model == SOFTRF_MODEL_CARD     ? \
                               SOC_GPIO_PIN_GNSS_T1000_PPS :            \
                               hw_info.model == SOFTRF_MODEL_HANDHELD ? \
                               SOC_GPIO_PIN_GNSS_M1_PPS :               \
                               hw_info.model == SOFTRF_MODEL_POCKET   ? \
                               SOC_GPIO_PIN_GNSS_M3_PPS :               \
                               hw_info.model == SOFTRF_MODEL_SOLARIS  ? \
                               SOC_GPIO_PIN_GNSS_M6_PPS :               \
                               hw_info.model == SOFTRF_MODEL_CARD_MK2 ? \
                               SOC_GPIO_PIN_GNSS_TEC_PPS :              \
                               hw_info.model == SOFTRF_MODEL_CARD_MK3 ? \
                               SOC_GPIO_PIN_GNSS_X1_PPS :               \
                               hw_info.model == SOFTRF_MODEL_NODARA   ? \
                               SOC_GPIO_PIN_GNSS_ND_PPS :               \
                               hw_info.model == SOFTRF_MODEL_DECENT   ? \
                               SOC_GPIO_PIN_GNSS_L1_PPS : SOC_UNUSED_PIN)

#define SOC_GPIO_PIN_PCA10059_MOSI      _PINNUM(0, 22) // P0.22
#define SOC_GPIO_PIN_PCA10059_MISO      _PINNUM(0, 13) // P0.13
#define SOC_GPIO_PIN_PCA10059_SCK       _PINNUM(0, 14) // P0.14

#define SOC_GPIO_PIN_WB_MOSI            _PINNUM(1, 12) // P1.12
#define SOC_GPIO_PIN_WB_MISO            _PINNUM(1, 13) // P0.13
#define SOC_GPIO_PIN_WB_SCK             _PINNUM(1, 11) // P1.11
#define SOC_GPIO_PIN_WB_SS              _PINNUM(1, 10) // P1.10

/* SX1262 or SX1276 */
#define SOC_GPIO_PIN_PCA10059_RST       _PINNUM(0, 15) // P0.15

#define SOC_GPIO_PIN_WB_RST             _PINNUM(1,  6) // P1.06
#define SOC_GPIO_PIN_WB_DIO1            _PINNUM(1, 15) // P1.15
#define SOC_GPIO_PIN_WB_BUSY            _PINNUM(1, 14) // P1.14

/* RF antenna switch */
#define SOC_GPIO_PIN_WB_TXEN            _PINNUM(1,  7) // P1.07
#define SOC_GPIO_PIN_WB_RXEN            _PINNUM(1,  5) // P1.05

/* buttons */
#define SOC_GPIO_PIN_PCA10059_BUTTON    _PINNUM(1,  6) // P1.06

#define EXCLUDE_WIFI
#define EXCLUDE_ETHERNET
//#define EXCLUDE_OTA
//#define USE_ARDUINO_WIFI
//#define USE_WIFI_NINA         false
//#define USE_WIFI_CUSTOM       true

//#include <WiFiEspAT.h>

//#define SPIWIFI               WiFiSPI
//#define SPIWIFI_SS            _PINNUM(0, 6)
//#define ESP32_RESETN          _PINNUM(1, 3)
//#define SPIWIFI_ACK           _PINNUM(0,15)
//#define ESP32_GPIO0           -1
//#include <WiFiNINA.h>
//#include <WiFiNINA_Generic.h>
//#define Serial_setDebugOutput(x) ({})
//#define WIFI_STA_TIMEOUT      20000

#define EXCLUDE_CC13XX
//#define EXCLUDE_TEST_MODE
//#define EXCLUDE_SOFTRF_HEARTBEAT
//#define EXCLUDE_LK8EX1

/*
 * One of use cases for Solaris Edition is a long term continous operation
 * from solar and rechargable battery power sources.
 * Enforce a restart of the device when it's uptime is more than 46 days
 * to prevent millis() rollover.
 */
#define TAKE_CARE_OF_MILLIS_ROLLOVER

//#define EXCLUDE_GNSS_UBLOX
#define EXCLUDE_GNSS_SONY
#define EXCLUDE_GNSS_MTK
//#define EXCLUDE_GNSS_GOKE     /* 'Air530' GK9501 GPS/GLO/BDS (GAL inop.) */
//#define EXCLUDE_GNSS_AT65     /* Quectel L76K */
#define EXCLUDE_GNSS_UC65
//#define EXCLUDE_GNSS_AG33

/* Component                         Cost */
/* -------------------------------------- */
//#define USE_NMEALIB              //  +  8 kb
#define USE_NMEA_CFG               //  +    kb
#define USE_SKYVIEW_CFG            //  +    kb
#define EXCLUDE_BMP180             //  -  2 kb
//#define EXCLUDE_BMP280           //  -    kb
#define EXCLUDE_BMP5XX             //  -    kb
#define EXCLUDE_BME680             //  -    kb
#define EXCLUDE_BME280AUX          //  -    kb
#define EXCLUDE_MPL3115A2          //  -  1 kb
//#define EXCLUDE_SPA06            //  -  5 kb
//#define EXCLUDE_NRF905           //  -    kb
//#define EXCLUDE_MAVLINK          //  -    kb
//#define EXCLUDE_UATM             //  -    kb
#define EXCLUDE_EGM96              //  - 16 kb
//#define EXCLUDE_LED_RING         //  -    kb

#define USE_BASICMAC
//#define EXCLUDE_SX1276           //  -  3 kb

#define USE_EPAPER                 //  +    kb
#define EPD_ASPECT_RATIO_1C1
#define EPD_ASPECT_RATIO_2C1
#define USE_EPD_TASK

//#define EXCLUDE_OGNTP
#define USE_OGN_ENCRYPTION
//#define EXCLUDE_FANET
//#define EXCLUDE_P3I
#define ENABLE_ADSL
#define ENABLE_PROL
//#define EXCLUDE_ES1090
//#define EXCLUDE_UAT978
//#define ENABLE_UAT_UPLINK

#define USE_TIME_SLOTS

/* Experimental */
//#define USE_WEBUSB_SERIAL
//#define USE_WEBUSB_SETTINGS
//#define USE_USB_MIDI
#define USE_PWM_SOUND
//#define USE_GDL90_MSL
//#define USE_IBEACON
//#define EXCLUDE_NUS
//#define EXCLUDE_IMU
#if !defined(ARDUINO_ARCH_MBED) && !defined(ARDUINO_ARCH_ZEPHYR)
#define USE_BLE_MIDI
#define ENABLE_REMOTE_ID
#define USE_EXT_I2S_DAC
#define USE_TFT
#define USE_RADIOLIB
//#define EXCLUDE_LR11XX
#if defined(USE_RADIOLIB)
#include <BuildOpt.h>
#if RADIOLIB_VERSION_MAJOR <= 7 && RADIOLIB_VERSION_MINOR < 6
#define EXCLUDE_LR20XX
#endif /* RADIOLIB_VERSION */
#endif /* USE_RADIOLIB */
#define EXCLUDE_CC1101
#define EXCLUDE_SI443X
#define EXCLUDE_SI446X
#define EXCLUDE_SX1231
#define EXCLUDE_SX1280
//#define ENABLE_RECORDER
//#define ENABLE_NFC
//#define EXCLUDE_BLUETOOTH
#else
#undef USE_EPAPER
//#define EXCLUDE_BLUETOOTH
#define USE_ARDUINOBLE
#define EXCLUDE_IMU
#define EXCLUDE_BME280AUX
#if defined(ARDUINO_ARCH_ZEPHYR)
#define EXCLUDE_BLUETOOTH
#define EXCLUDE_EEPROM
#undef USE_NMEALIB
#define USE_RADIOLIB
#define EXCLUDE_LR20XX
#endif /* ARDUINO_ARCH_ZEPHYR */
#endif /* ARDUINO_ARCH_MBED */

#define EXCLUDE_BHI260             //  -117 kb
#define USE_BHI260_RAM_FW

#define EXCLUDE_WIP

#define USE_OLED                   //  +  7 kb
#define EXCLUDE_OLED_BARO_PAGE
//#define EXCLUDE_OLED_049         //  -  2 kb

/* FTD-012 data port protocol version 8 and 9 */
#define PFLAA_EXT1_FMT  ",%d,%d,%d"
#define PFLAA_EXT1_ARGS ,Container[i].no_track,data_source,Container[i].rssi

#if defined(USE_PWM_SOUND)
#define SOC_GPIO_PIN_BUZZER   (nRF52_board == NRF52_SEEED_T1000E  ? SOC_GPIO_PIN_T1000_BUZZER     : \
                               nRF52_board == NRF52_SEEED_X1 ? SOC_GPIO_PIN_X1_BUZZER             : \
                               nRF52_board == NRF52_ELECROW_TN_M1 ? SOC_GPIO_PIN_M1_BUZZER        : \
                               nRF52_board == NRF52_ELECROW_TN_M3 ? SOC_GPIO_PIN_M3_BUZZER        : \
                               nRF52_board == NRF52_ELECROW_TN_M8 ? SOC_GPIO_PIN_M8_BUZZER        : \
                               nRF52_board == NRF52_SEEED_WIO_L1  ? SOC_GPIO_PIN_L1_BUZZER        : \
                               nRF52_board == NRF52_LILYGO_TECHO_PLUS ? SOC_GPIO_PIN_TECHO_BUZZER : \
                               nRF52_board == NRF52_LILYGO_TECHO_CARD ? SOC_GPIO_PIN_TEC_BUZZER   : \
                               hw_info.rf != RF_IC_SX1262 ? SOC_UNUSED_PIN           : \
                               hw_info.revision == 1 ? SOC_GPIO_PIN_TECHO_REV_1_DIO0 : \
                               hw_info.revision == 2 ? SOC_GPIO_PIN_TECHO_REV_2_DIO0 : \
                               SOC_UNUSED_PIN)

#define ALARM_TONE_HZ         2480 // seems to be the best value for 27 mm piezo buzzer
#else
#define SOC_GPIO_PIN_BUZZER   SOC_UNUSED_PIN
#endif /* USE_PWM_SOUND */

#if !defined(EXCLUDE_LED_RING)
#include <Adafruit_NeoPixel.h>

extern Adafruit_NeoPixel strip;
#endif /* EXCLUDE_LED_RING */

#if !defined(PIN_SERIAL2_RX) && !defined(PIN_SERIAL2_TX) && !defined(ARDUINO_ARCH_ZEPHYR)
extern Uart Serial2;
#endif

extern const char *nRF5x_Device_Manufacturer;
extern const char *nRF5x_Device_Model;
extern const char *Hardware_Revision;

#if defined(USE_EPAPER)
typedef void EPD_Task_t;
#endif /* USE_EPAPER */

#if defined(USE_TFT)
#define LV_HOR_RES                      (135) // Horizontal
#define LV_VER_RES                      (240) // Vertical
#endif /* USE_TFT */

#if defined(USE_OLED)
#define U8X8_OLED_I2C_BUS_TYPE          U8X8_SSD1315_128X64_NONAME_HW_I2C

extern bool nRF52_OLED_probe_func();

#define plat_oled_probe_func            nRF52_OLED_probe_func
#endif /* USE_OLED */

#endif /* PLATFORM_NRF52_H */

#endif /* ARDUINO_ARCH_NRF52 */
