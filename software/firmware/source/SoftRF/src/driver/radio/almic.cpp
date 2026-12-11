/*
 * almic.cpp
 * Copyright (C) 2017-2026 Linar Yusupov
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
#if defined(ARDUINO)
#include <SPI.h>
#endif /* ARDUINO */

#include "../RF.h"

#if !defined(EXCLUDE_SX12XX)
/*
 * Arduino-LMIC/BASICMAC
 * SX12XX-specific code
 */

#include "../EEPROM.h"
#include "../Battery.h"

#ifndef RadioSPI
#define RadioSPI        SPI
#endif

extern size_t RF_tx_size;

static bool sx1276_probe(void);
static bool sx1262_probe(void);
static void sx12xx_setup(void);
static void sx12xx_channel(int8_t);
static bool sx12xx_receive(void);
static bool sx12xx_transmit(void);
static void sx1276_shutdown(void);
static void sx1262_shutdown(void);

const rfchip_ops_t sx1276_ops = {
  RF_IC_SX1276,
  "SX127x",
  sx1276_probe,
  sx12xx_setup,
  sx12xx_channel,
  sx12xx_receive,
  sx12xx_transmit,
  sx1276_shutdown
};

#if defined(USE_BASICMAC)
const rfchip_ops_t sx1262_ops = {
  RF_IC_SX1262,
  "SX126x",
  sx1262_probe,
  sx12xx_setup,
  sx12xx_channel,
  sx12xx_receive,
  sx12xx_transmit,
  sx1262_shutdown
};
#endif /* USE_BASICMAC */

osjob_t sx12xx_txjob;
osjob_t sx12xx_timeoutjob;

static void sx12xx_tx_func (osjob_t* job);
static void sx12xx_rx_func (osjob_t* job);
static void sx12xx_rx(osjobcb_t func);

static bool sx12xx_receive_complete = false;
bool sx12xx_receive_active = false;
static bool sx12xx_transmit_complete = false;

static int8_t sx12xx_channel_prev = (int8_t) -1;

#if defined(USE_BASICMAC)
void os_getDevEui (u1_t* buf) { }
u1_t os_getRegion (void) { return REGCODE_EU868; }
#else
#if !defined(DISABLE_INVERT_IQ_ON_RX)
#error This example requires DISABLE_INVERT_IQ_ON_RX to be set. Update \
       config.h in the lmic library to set it.
#endif
#endif

#define SX1276_RegVersion          0x42 // common

static u1_t sx1276_readReg (u1_t addr) {
#if defined(USE_BASICMAC)
    hal_spi_select(1);
#else
    hal_pin_nss(0);
#endif
    hal_spi(addr & 0x7F);
    u1_t val = hal_spi(0x00);
#if defined(USE_BASICMAC)
    hal_spi_select(0);
#else
    hal_pin_nss(1);
#endif
    return val;
}

static bool sx1276_probe()
{
  u1_t v, v_reset;

  SoC->SPI_begin();

  lmic_hal_init (nullptr);

  // manually reset radio
  hal_pin_rst(0); // drive RST pin low
  hal_waitUntil(os_getTime()+ms2osticks(1)); // wait >100us

  v_reset = sx1276_readReg(SX1276_RegVersion);

  hal_pin_rst(2); // configure RST pin floating!
  hal_waitUntil(os_getTime()+ms2osticks(5)); // wait 5ms

  v = sx1276_readReg(SX1276_RegVersion);

  pinMode(lmic_pins.nss, INPUT);
  RadioSPI.end();

  if (v == 0x12 || v == 0x13) {

    if (v_reset == 0x12 || v_reset == 0x13) {
      RF_SX12XX_RST_is_connected = false;
    }

    return true;
  } else {
    return false;
  }
}

#if defined(USE_BASICMAC)

#define SX126X_CMD_WRITE_REGISTER           0x0D
#define SX126X_CMD_READ_REGISTER            0x1D
#define SX126X_CMD_SET_RX                   0x82
#define SX126X_CMD_PRAM_UPDATE              0xD9
#define SX126X_CMD_SET_SPECTR_SCAN_PARAMS   0x9B

#define SX126X_REG_VERSION_STRING           0x0320
#define SX126X_REG_SPECTRAL_SCAN_RESULT     0x0401
#define SX126X_REG_PATCH_UPDATE_ENABLE      0x0610
#define SX126X_REG_LORASYNCWORDLSB          0x0741
#define SX126X_REG_SPECTRAL_SCAN_STATUS     0x07CD
#define SX126X_REG_RSSI_AVG_WINDOW          0x089B
#define SX126X_REG_PATCH_MEMORY_BASE        0x8000

#define SX126X_DEF_LORASYNCWORDLSB          0x24
#define SX126X_PATCH_UPDATE_DISABLED        0b00000000
#define SX126X_PATCH_UPDATE_ENABLED         0b00010000

#define SX126X_RX_TIMEOUT_NONE              0x000000
#define SX126X_RX_TIMEOUT_INF               0xFFFFFF

#define SX126X_SPECTRAL_SCAN_NONE           0x00
#define SX126X_SPECTRAL_SCAN_ONGOING        0x0F
#define SX126X_SPECTRAL_SCAN_ABORTED        0xF0
#define SX126X_SPECTRAL_SCAN_COMPLETED      0xFF

#define SX126X_SPECTRAL_SCAN_RES_SIZE       (33)

static void sx1262_ReadRegs(uint16_t addr, uint8_t* data, uint8_t len) {
  hal_spi_select(1);
  hal_pin_busy_wait();
  hal_spi(SX126X_CMD_READ_REGISTER);
  hal_spi(addr >> 8);
  hal_spi(addr);
  hal_spi(0x00); // NOP
  for (uint8_t i = 0; i < len; i++) {
      data[i] = hal_spi(0x00);
  }
  hal_spi_select(0);
}

static uint8_t sx1262_ReadReg(uint16_t addr) {
  uint8_t val;
  sx1262_ReadRegs(addr, &val, 1);
  return val;
}

static void sx1262_WriteRegs(uint16_t addr, uint8_t* data, uint8_t len) {
  hal_spi_select(1);
  hal_pin_busy_wait();
  hal_spi(SX126X_CMD_WRITE_REGISTER);
  hal_spi(addr >> 8);
  hal_spi(addr);
  for (uint8_t i = 0; i < len; i++) {
      hal_spi(data[i]);
  }
  hal_spi_select(0);
}

static void sx1262_WriteReg(uint16_t addr, uint8_t data) {
  sx1262_WriteRegs(addr, &data, 1);
}

// the following is a binary patch to the SX1262
// this patch is needed to enable spectral scan functionality
const uint32_t sx126x_patch[] PROGMEM = {
    0x337fe1, 0x337fdb, 0x337fd5, 0x337fcf, 0x3a7fc8, 0x3f3fff,
    0x0378ff, 0x0379ff, 0x3a7fb7, 0x16a901, 0x16a801, 0x23ffff,
    0x0378ff, 0x0379ff, 0x3a7faf, 0x16a901, 0x16a801, 0x23ffff,
    0x0378ff, 0x0379ff, 0x3a7f34, 0x16a901, 0x16a801, 0x23ffff,
    0x0378ff, 0x0379ff, 0x3a7e80, 0x16a901, 0x16a801, 0x23ffff,
    0x0378ff, 0x0379ff, 0x3a7fc3, 0x16a901, 0x16a801, 0x337fc9,
    0x0378ff, 0x0379ff, 0x3a7fc0, 0x16a901, 0x16a801, 0x337fc9,
    0x0378ff, 0x0379ff, 0x3a7fbd, 0x16a901, 0x16a801, 0x337fc9,
    0x0378ff, 0x0379ff, 0x3a7fba, 0x16a901, 0x16a801, 0x337fc9,
    0x23ffff, 0x0ea1fc, 0x0ea0df, 0x0eafc9, 0x02cf0e, 0x23ffff,
    0x0eacff, 0x0eabff, 0x23ffff, 0x0eacff, 0x0eabff, 0x23ffff,
    0x0eacff, 0x0eabff, 0x23ffff, 0x0eacff, 0x0eabff, 0x23ffff,
    0x0378ff, 0x0379ff, 0x3a7fc8, 0x0eacfd, 0x0eabff, 0x16a901,
    0x16a801, 0x23ffff, 0x0374ff, 0x0375ff, 0x0378ff, 0x0379ff,
    0x16affe, 0x0ea5ff, 0x0ea465, 0x1dbb04, 0x0e1bfd, 0x307fa3,
    0x1caf00, 0x327fa0, 0x0eacf7, 0x0eabff, 0x337f3a, 0x1cad04,
    0x0eacfe, 0x0eabff, 0x0dbfdd, 0x307f97, 0x0dafcc, 0x0defbb,
    0x0dbfdd, 0x347f9b, 0x0eecef, 0x0caffc, 0x04ade8, 0x0cbdcd,
    0x01bde8, 0x04abe8, 0x0ebbbf, 0x01bbe8, 0x04abe8, 0x0ebbdf,
    0x01bbe8, 0x1ca800, 0x0ea9ff, 0x04abe3, 0x0e2b01, 0x01bbe3,
    0x04abee, 0x0e2b01, 0x01bbee, 0x1ca202, 0x1ca301, 0x02f300,
    0x02f201, 0x0ea064, 0x0ea1f7, 0x18ab00, 0x367f58, 0x0ea041,
    0x0ea1f7, 0x18ab00, 0x1c1b03, 0x317f3f, 0x1ea201, 0x1ea300,
    0x0cb23f, 0x327f4a, 0x1cab04, 0x0eaefe, 0x0dbfbb, 0x307f6c,
    0x0dafee, 0x0dbfbb, 0x347f6f, 0x04abee, 0x0cbbeb, 0x01bbee,
    0x0eacff, 0x0eabff, 0x0c1b9f, 0x327f64, 0x0c1c8f, 0x317f5c,
    0x3fffff, 0x0d1fcc, 0x0d5fbb, 0x0c1b9f, 0x327f5d, 0x0c1c8f,
    0x357f63, 0x0ea064, 0x0ea1f7, 0x18ab00, 0x327f7c, 0x1cad04,
    0x0eacfe, 0x0dbfdd, 0x307f51, 0x0dafcc, 0x0dbfdd, 0x347f54,
    0x0d8fcb, 0x04acee, 0x0c2bcb, 0x01bbee, 0x0eacfd, 0x0eabff,
    0x337f3a, 0x1cad04, 0x0eacfe, 0x0dbfdd, 0x307f43, 0x0dafcc,
    0x0dbfdd, 0x347f46, 0x0d8fcb, 0x04acee, 0x0c2bcb, 0x337f6a,
    0x0cb23f, 0x367f75, 0x0dbf22, 0x0dff33, 0x337f75, 0x16af02,
    0x16a901, 0x16a801, 0x16a501, 0x16a401, 0x23ffff, 0x0374ff,
    0x0375ff, 0x0378ff, 0x0379ff, 0x16afe0, 0x0ea5ff, 0x0ea465,
    0x1ca802, 0x0ea9ff, 0x0eafff, 0x02ff00, 0x0eaff7, 0x02ff01,
    0x0eafef, 0x02ff02, 0x0eafe7, 0x02ff03, 0x0eafdf, 0x02ff04,
    0x0eafd7, 0x02ff05, 0x0eafcf, 0x02ff06, 0x0eafc7, 0x02ff07,
    0x0eafbf, 0x02ff08, 0x0eafb7, 0x02ff09, 0x0eafaf, 0x02ff0a,
    0x0eafa7, 0x02ff0b, 0x0eaf9f, 0x02ff0c, 0x0eaf97, 0x02ff0d,
    0x0eaf8f, 0x02ff0e, 0x0eaf87, 0x02ff0f, 0x0eaf7f, 0x02ff10,
    0x0eaf77, 0x02ff11, 0x0eaf6f, 0x02ff12, 0x0eaf67, 0x02ff13,
    0x0eaf5f, 0x02ff14, 0x0eaf57, 0x02ff15, 0x0eaf4f, 0x02ff16,
    0x0eaf47, 0x02ff17, 0x0eaf3f, 0x02ff18, 0x0eaf37, 0x02ff19,
    0x0eaf2f, 0x02ff1a, 0x0eaf27, 0x02ff1b, 0x0eaf1f, 0x02ff1c,
    0x0eaf17, 0x02ff1d, 0x0eaf0f, 0x02ff1e, 0x0eaf07, 0x02ff1f,
    0x04abee, 0x0e2b01, 0x01bbee, 0x0eacff, 0x0eabff, 0x0cafc0,
    0x0ec0ff, 0x0cafb1, 0x0ed1fb, 0x0eafff, 0x02cf00, 0x0d1fcc,
    0x0d5fbb, 0x0e1bff, 0x327edb, 0x0e1c00, 0x347ee6, 0x0ea2ff,
    0x0ea3ff, 0x0ea032, 0x0ea1f8, 0x0eaff0, 0x02cf00, 0x0ea064,
    0x0ea1f7, 0x18ad00, 0x1c1300, 0x327ece, 0x1c1201, 0x317e9b,
    0x0e1dff, 0x367e9b, 0x0ea041, 0x0ea1f7, 0x18ab00, 0x0eebdf,
    0x0cafbc, 0x0eabff, 0x0ccccc, 0x0cdbbb, 0x0cafc0, 0x0ec0ff,
    0x0cafb1, 0x0ed1fb, 0x18ab01, 0x0eacff, 0x18ae02, 0x0eadff,
    0x0ccecc, 0x0cddbb, 0x0d1fcc, 0x0d5fbb, 0x0cafbe, 0x0eadff,
    0x02ce01, 0x02cc02, 0x0d1f22, 0x0d5f33, 0x0ea064, 0x0ea1f7,
    0x18ad00, 0x0eacff, 0x0eabff, 0x0c1b9f, 0x327ea9, 0x0c1c8f,
    0x317ea1, 0x3fffff, 0x0d1fcc, 0x0d5fbb, 0x0c1b9f, 0x327ea2,
    0x0c1c8f, 0x357ea8, 0x1c1300, 0x327e9e, 0x1c1201, 0x317e9b,
    0x0e1dff, 0x327ecb, 0x0e1dff, 0x367e90, 0x0ea032, 0x0ea1f8,
    0x0eaf00, 0x02cf00, 0x0ea1fb, 0x0ea0ff, 0x0eaf00, 0x02cf00,
    0x337e88, 0x0ea032, 0x0ea1f8, 0x0eaf0f, 0x02cf00, 0x0ea1fb,
    0x0ea0ff, 0x0eaf0f, 0x02cf00, 0x0eacfd, 0x0eabff, 0x16af20,
    0x16a901, 0x16a801, 0x16a501, 0x16a401, 0x23ffff, 0x0eacf7,
    0x0eabff, 0x23ffff
};

static void sx1262_setRx(uint32_t timeout) {
  const uint8_t data[] = { (uint8_t)((timeout >> 16) & 0xFF),
                           (uint8_t)((timeout >>  8) & 0xFF),
                           (uint8_t)(timeout         & 0xFF) };
  hal_spi_select(1);
  hal_pin_busy_wait();
  hal_spi(SX126X_CMD_SET_RX);
  for (uint8_t i = 0; i < sizeof(data); i++) {
      hal_spi(data[i]);
  }
  hal_spi_select(0);
}

static void sx1262_SS_Start(uint16_t numSamples, uint8_t window, uint8_t interval) {
  // set the RSSI window size
  sx1262_WriteReg(SX126X_REG_RSSI_AVG_WINDOW, window);

  // start Rx with infinite timeout
  sx1262_setRx(SX126X_RX_TIMEOUT_INF);

  // now set the actual spectral scan parameters
  const uint8_t data[3] = { (uint8_t)((numSamples >> 8) & 0xFF), (uint8_t)(numSamples & 0xFF), interval };
  hal_spi_select(1);
  hal_pin_busy_wait();
  hal_spi(SX126X_CMD_SET_SPECTR_SCAN_PARAMS);
  for (uint8_t i = 0; i < sizeof(data); i++) {
      hal_spi(data[i]);
  }
  hal_spi_select(0);
}

static bool sx1262_SS_GetStatus() {
  uint8_t status = sx1262_ReadReg(SX126X_REG_SPECTRAL_SCAN_STATUS);

  if(status == SX126X_SPECTRAL_SCAN_COMPLETED) {
    return(true);
  }

  return(false);
}

static void sx1262_SS_GetResult(uint16_t* results) {
  // read the raw results
  uint8_t data[2*SX126X_SPECTRAL_SCAN_RES_SIZE];

  sx1262_ReadRegs(SX126X_REG_SPECTRAL_SCAN_RESULT, data, 2*SX126X_SPECTRAL_SCAN_RES_SIZE);

  // convert it
  for(uint8_t i = 0; i < SX126X_SPECTRAL_SCAN_RES_SIZE; i++) {
    results[i] = ((uint16_t)data[i*2] << 8) | ((uint16_t)data[i*2 + 1]);
  }
}

/*
 * The little CPU inside the SX1262 can read its RSSI register much faster
 * than the ESP32 can ask for it over SPI. Semtech's spectral-scan program
 * already starts this CPU and reports completion. Replace its scan loop.
 */
enum { SAMPLES = 256, HISTORY = 84, AVERAGE = 80 };
enum { ENTRY = 299, RETURN = 358, WARM = ENTRY+9, ROLL = ENTRY+16, POST = ENTRY+40 };

#define MOV(reg,value)    (0x0ea000u | ((reg)<<8) | ((value)^255))
#define JUMP(target,cond) (0x300000u | ((cond)<<16) | ((0x8000+(target))^0xffff))
#define READ              0x18ab00  /* R3 = [I0]. A smaller byte means more RF power. */
#define STORE             0x035b01  /* [I1++] = R3 */
#define ADD_LOW           0x0ccbee
#define ADD_CARRY         0x0d5ddd
#define AHEAD             (0x0ec200 | (AVERAGE^255))
#define ADVANCE           (0x0e3200 | ((AVERAGE-1)^255))
#define PUSH              0x02db00
#define NOP               0x3fffff

static const uint32_t CR816_loop[] PROGMEM = {
    MOV(0,0xbe), MOV(1,8),             /* I0 reads RSSI at 0x08be. */
    MOV(2,0), MOV(3,4),                /* I1 writes the 256-byte page at 0x0400. */
    MOV(4,0xc1), MOV(5,6),             /* I2 reads the ESP32's threshold. */
    MOV(14,0), MOV(13,0), MOV(12,AVERAGE),

    /* Fill the moving sum once. From then on subtract one old byte and add
     * one new byte. Only the low address byte wraps, like an 8-bit cursor. */
    READ, STORE, ADD_LOW, ADD_CARRY, 0x0dbccc, JUMP(WARM,2), MOV(2,0),
    READ, 0x1a3e00, 0x0dfddd, AHEAD, PUSH, ADVANCE, ADD_LOW, ADD_CARRY,
    0x0cafdc, 0x1c1e00, 0x1c5c01, JUMP(ROLL,0),

    /* Latch the crossing position. Keep exactly 12 instructions between
     * every pair of reads, including across the branch into the tail. */
    READ, AHEAD, 0x0caf2e, 0x02ee02, PUSH, ADVANCE, MOV(12,SAMPLES-HISTORY-1),
    NOP, NOP, NOP, NOP, NOP,
    READ, AHEAD, PUSH, ADVANCE, NOP, NOP, NOP, NOP, NOP, NOP, 0x0dbccc, JUMP(POST,2),

    /* The vendor's completion routine uses page byte zero. Save it first. */
    MOV(2,0), 0x1aab00, 0x02eb03, JUMP(RETURN,3)
};

static uint32_t sampler_word(unsigned index, bool test) {
    if (index < ENTRY || index >= ENTRY+sizeof(CR816_loop)/sizeof(*CR816_loop))
        return pgm_read_dword(&sx126x_patch[index]);
    /* During self-test, read a writable register instead of live RF. */
    if (test && index == ENTRY) return MOV(0,0xc0);
    if (test && index == ENTRY+1) return MOV(1,6);
    return pgm_read_dword(&CR816_loop[index-ENTRY]);
}

static void sx1262_uploadPatch() {
#if 0
  uint8_t ver_pre[16];
  sx1262_ReadRegs(SX126X_REG_VERSION_STRING, ver_pre, 16);
  Serial.print("Pre-update version string: ");
  Serial.println((char *) ver_pre);

  sx1262_WriteReg(SX126X_REG_PATCH_UPDATE_ENABLE, SX126X_PATCH_UPDATE_ENABLED);

  uint8_t data[4];
  for(uint32_t i = 0; i < sizeof(sx126x_patch) / sizeof(uint32_t); i++) {
    uint32_t bin = sampler_word(i, false);
    data[0] = (bin >> 24) & 0xFF;
    data[1] = (bin >> 16) & 0xFF;
    data[2] = (bin >>  8) & 0xFF;
    data[3] =  bin        & 0xFF;
    sx1262_WriteRegs(SX126X_REG_PATCH_MEMORY_BASE + i*sizeof(uint32_t), data,
                     sizeof(uint32_t));
  }

  sx1262_WriteReg(SX126X_REG_PATCH_UPDATE_ENABLE, SX126X_PATCH_UPDATE_DISABLED);

  // update
  hal_spi_select(1);
  hal_pin_busy_wait();
  hal_spi(SX126X_CMD_PRAM_UPDATE);
  hal_spi(0x00); // NOP
  hal_spi_select(0);

  uint8_t ver_post[16];
  sx1262_ReadRegs(SX126X_REG_VERSION_STRING, ver_post, 16);
  Serial.print("Post-update version string: ");
  Serial.println((char *) ver_post);
#endif
}

static bool sx1262_probe()
{
  bool rval = false;
  u1_t v, v_reset;

  SoC->SPI_begin();

  lmic_hal_init (nullptr);

  // manually reset radio
  hal_pin_rst(0); // drive RST pin low
  hal_waitUntil(os_getTime()+ms2osticks(1)); // wait >100us

  v_reset = sx1262_ReadReg(SX126X_REG_LORASYNCWORDLSB);

  hal_pin_rst(2); // configure RST pin floating!
  hal_waitUntil(os_getTime()+ms2osticks(5)); // wait 5ms

  v = sx1262_ReadReg(SX126X_REG_LORASYNCWORDLSB);

  u1_t fanet_sw_lsb = ((fanet_proto_desc.syncword[0]  & 0x0F) << 4) | 0x04;
  if (v == SX126X_DEF_LORASYNCWORDLSB || v == fanet_sw_lsb) {

    if (v_reset == SX126X_DEF_LORASYNCWORDLSB || v == fanet_sw_lsb) {
      RF_SX12XX_RST_is_connected = false;
    }

    rval = true;
  }

  pinMode(lmic_pins.nss, INPUT);
  RadioSPI.end();

  return rval;
}
#endif

static void sx12xx_channel(int8_t channel)
{
  if (channel != -1 && channel != sx12xx_channel_prev) {
    uint32_t frequency = RF_FreqPlan.getChanFrequency((uint8_t) channel);
    int8_t fc = settings->freq_corr;

    if (LMIC.protocol->type == RF_PROTOCOL_LEGACY) {
      nRF905_band_t nrf_band;
      uint32_t nrf_freq_resolution;

      nrf_band = (frequency >= 844800000UL ? NRF905_BAND_868 : NRF905_BAND_433);
      nrf_freq_resolution = (nrf_band == NRF905_BAND_433 ? 100000UL : 200000UL);
      frequency -= (frequency % nrf_freq_resolution);
    }

    //Serial.print("frequency: "); Serial.println(frequency);

    if (sx12xx_receive_active) {
      os_radio(RADIO_RST);
      sx12xx_receive_active = false;
    }

    if (rf_chip->type == RF_IC_SX1276) {
      /* correction of not more than 30 kHz is allowed */
      if (fc > 30) {
        fc = 30;
      } else if (fc < -30) {
        fc = -30;
      };
    } else {
      /* Most of SX1262 designs use TCXO */
      fc = 0;
    }

#if defined(ENABLE_PROL)
    if (LMIC.protocol->type == RF_PROTOCOL_APRS) {
      frequency = 433775000UL;
    }
#endif /* ENABLE_PROL */

    /* Actual RF chip's channel registers will be updated before each Tx or Rx session */
    LMIC.freq = frequency + (fc * 1000);
    //LMIC.freq = 868200000UL;

    sx12xx_channel_prev = channel;
  }
}

static void sx12xx_setup()
{
  SoC->SPI_begin();

#if defined(USE_RADIOLIB)
  if (lmic_pins.dio[0] != LMIC_UNUSED_PIN) {
    lmic_pins.dio[0] = LMIC_UNUSED_PIN;
  }
#endif /* USE_RADIOLIB */

  // initialize runtime env
  os_init (nullptr);

  // Reset the MAC state. Session and pending data transfers will be discarded.
  LMIC_reset();

#if defined(USE_BASICMAC)
  if (rf_chip->type == RF_IC_SX1262) {
    sx1262_uploadPatch();
  }
#endif /* USE_BASICMAC */

  switch (settings->rf_protocol)
  {
  case RF_PROTOCOL_OGNTP:
    LMIC.protocol   = &ogntp_proto_desc;
    protocol_encode = &ogntp_encode;
    protocol_decode = &ogntp_decode;
    break;
  case RF_PROTOCOL_P3I:
    LMIC.protocol   = &p3i_proto_desc;
    protocol_encode = &p3i_encode;
    protocol_decode = &p3i_decode;
    break;
  case RF_PROTOCOL_FANET:
    LMIC.protocol   = &fanet_proto_desc;
    protocol_encode = &fanet_encode;
    protocol_decode = &fanet_decode;
    break;
#if defined(ENABLE_PROL)
  case RF_PROTOCOL_APRS:
    LMIC.protocol   = &prol_proto_desc;
    protocol_encode = &aprs_encode;
    protocol_decode = &aprs_decode;
    break;
#endif /* ENABLE_PROL */
#if defined(ENABLE_ADSL)
  case RF_PROTOCOL_ADSL_860:
    LMIC.protocol   = &adsl_proto_desc;
    protocol_encode = &adsl_encode;
    protocol_decode = &adsl_decode;
    break;
#endif /* ENABLE_ADSL */
  case RF_PROTOCOL_LEGACY:
  default:
    LMIC.protocol   = &legacy_proto_desc;
    protocol_encode = &legacy_encode;
    protocol_decode = &legacy_decode;
    /*
     * Enforce legacy protocol setting for SX1276
     * if other value (UAT) left in EEPROM from other (UATM) radio
     */
    settings->rf_protocol = RF_PROTOCOL_LEGACY;
    break;
  }

  RF_FreqPlan.setPlan(settings->band, settings->rf_protocol);

#if defined(USE_FEM)
  bool has_fem = (hw_info.model    == SOFTRF_MODEL_MIDI &&
                  hw_info.revision == 23) ||
                  hw_info.model    == SOFTRF_MODEL_PRIME_MK4 ?
                 true : false;
#endif /* USE_FEM */

  switch(settings->txpower)
  {
  case RF_TX_POWER_FULL:

    /* Load regional max. EIRP at first */
    LMIC.txpow = RF_FreqPlan.MaxTxPower;

#if defined(USE_FEM)
    if (has_fem == true) {
      if (hw_info.model == SOFTRF_MODEL_PRIME_MK4) {
        if (LMIC.txpow > 32) LMIC.txpow = 32;
      } else {
        if (LMIC.txpow > 28) LMIC.txpow = 28;
      }
    } else
#endif /* USE_FEM */
    {
      if (rf_chip->type == RF_IC_SX1262) {
        /* SX1262 is unable to give more than 22 dBm */
        if (LMIC.txpow > 22)
          LMIC.txpow = 22;
      } else {
        /* SX1276 is unable to give more than 20 dBm */
        if (LMIC.txpow > 20)
          LMIC.txpow = 20;
      }

#if 1
      /*
       * Enforce Tx power limit until confirmation
       * that RFM95W is doing well
       * when antenna is not connected
       */
      if (LMIC.txpow > 17)
        LMIC.txpow = 17;
#endif
    }

    /* Enforce Tx power limit for a limb-worn (handheld or wristband) device */
#if 0
    if (hw_info.model == SOFTRF_MODEL_BADGE ||
        hw_info.model == SOFTRF_MODEL_BRACELET) {
      if (settings->band == RF_BAND_US &&
          LMIC.txpow > 13) {
        LMIC.txpow = 13; /* d = 0.5 cm */
      }
    }
#endif
    break;
  case RF_TX_POWER_OFF:
  case RF_TX_POWER_LOW:
  default:
    LMIC.txpow = 2; /* 2 dBm is minimum for RFM95W on PA_BOOST pin */
    break;
  }

#if defined(USE_FEM)
  if (hw_info.model == SOFTRF_MODEL_MIDI && hw_info.revision == 23) {
    const uint16_t tx_gain[22] = { 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14,
                                   14, 13, 13, 13, 12, 12, 11, 10, 9, 8, 7 };
    uint16_t tx_gain_num = 22;
    for (int radio_dbm = 0; radio_dbm < tx_gain_num; radio_dbm++) {
        if (((radio_dbm + tx_gain[radio_dbm]) > LMIC.txpow) ||
            ((radio_dbm == (tx_gain_num - 1)) && ((radio_dbm + tx_gain[radio_dbm]) <= LMIC.txpow))) {
            LMIC.txpow -= tx_gain[radio_dbm];
            break;
        }
    }
  } else if (hw_info.model == SOFTRF_MODEL_PRIME_MK4) {
    LMIC.txpow -= 12; /* HM06S006P */
  }
#endif /* USE_FEM */
}

static void sx12xx_setvars()
{
  if (LMIC.protocol && LMIC.protocol->modulation_type == RF_MODULATION_TYPE_LORA) {
    LMIC.datarate = LMIC.protocol->bitrate;
    LMIC.syncword = LMIC.protocol->syncword[0];
  } else {
    LMIC.datarate = DR_FSK;
  }

#if defined(USE_BASICMAC)

#define updr2rps  LMIC_updr2rps

  // LMIC.rps = MAKERPS(sf, BW250, CR_4_5, 0, 0);

  LMIC.noRXIQinversion = true;
  LMIC.rxsyms = 100;

#endif /* USE_BASICMAC */

  // This sets CR 4/5, BW125 (except for DR_SF7B, which uses BW250)
  LMIC.rps = updr2rps(LMIC.datarate);

  if (LMIC.protocol && LMIC.protocol->type == RF_PROTOCOL_FANET) {
    /* for only a few nodes around, increase the coding rate to ensure a more robust transmission */
    LMIC.rps = setCr(LMIC.rps, CR_4_8);

    if (RF_FreqPlan.Bandwidth == RF_RX_BANDWIDTH_SS_250KHZ) {
      LMIC.rps = setBw(LMIC.rps, BW500);
    } else if (RF_FreqPlan.Bandwidth == RF_RX_BANDWIDTH_SS_62KHZ) {
      LMIC.rps = setBw(LMIC.rps, BW125);
    }

#if defined(ENABLE_PROL)
  } else if (LMIC.protocol && LMIC.protocol->type == RF_PROTOCOL_APRS) {
    LMIC.rps = setCr(LMIC.rps, CR_4_5);
    LMIC.rps = setBw(LMIC.rps, BW125);
#endif /* ENABLE_PROL */
  }
}

static bool sx12xx_receive()
{
  bool success = false;

  sx12xx_receive_complete = false;

  if (!sx12xx_receive_active) {
    if (settings->power_save & POWER_SAVE_NORECEIVE) {
      LMIC_shutdown();
    } else {
      sx12xx_setvars();
      sx12xx_rx(sx12xx_rx_func);
    }
    sx12xx_receive_active = true;
  }

  if (sx12xx_receive_complete == false) {
    // execute scheduled jobs and events
    os_runstep();
  };

  if (sx12xx_receive_complete == true) {

    u1_t size = LMIC.dataLen - LMIC.protocol->payload_offset - LMIC.protocol->crc_size;

    if (size > sizeof(RxBuffer)) {
      size = sizeof(RxBuffer);
    }

#if defined(ENABLE_PROL)
    if (settings->rf_protocol == RF_PROTOCOL_APRS) {
      /*
       * APRS-over-LoRa header
       */
      if (LMIC.frame[0] == '<'  &&
          LMIC.frame[1] == 0xFF &&
          LMIC.frame[2] == 0x01) {
        if (size < sizeof(RxBuffer)) {
          RxBuffer[size  ] = 0;
        } else {
          RxBuffer[size-1] = 0;
        }
      } else {
        // Serial.println("RX: invalid PRoL header");
        return success;
      }
    }
#endif /* ENABLE_PROL */

    for (u1_t i=0; i < size; i++) {
        RxBuffer[i] = LMIC.frame[i + LMIC.protocol->payload_offset];
    }

    RF_last_rssi = LMIC.rssi;
    rx_packets_counter++;
    success = true;
  }

  return success;
}

static bool sx12xx_transmit()
{
    bool success = true;

    sx12xx_transmit_complete = false;
    sx12xx_receive_active = false;

    sx12xx_setvars();
    os_setCallback(&sx12xx_txjob, sx12xx_tx_func);

    unsigned long tx_timeout = LMIC.protocol ? (LMIC.protocol->air_time + 25) : 60;

#if defined(USE_SOFTSPI)
    tx_timeout += tx_timeout;
#endif

#if defined(USE_BASICMAC)
    if (rf_chip->type == RF_IC_SX1262 && lmic_pins.busy == LMIC_UNUSED_PIN) {
      tx_timeout += 200;
    }
#endif

    unsigned long tx_start   = millis();

    while (sx12xx_transmit_complete == false) {
      if ((millis() - tx_start) > tx_timeout) {
        os_radio(RADIO_RST);
        success = false;
        //Serial.println("TX timeout");
        break;
      }

      // execute scheduled jobs and events
      os_runstep();

      yield();
    };

  return success;
}

static void sx1276_shutdown()
{
  LMIC_shutdown();

  RadioSPI.end();
}

#if defined(USE_BASICMAC)
static void sx1262_shutdown()
{
  os_init (nullptr);
  sx126x_ll_ops.radio_sleep();
  delay(1);

  RadioSPI.end();
}
#endif /* USE_BASICMAC */

// Enable rx mode and call func when a packet is received
static void sx12xx_rx(osjobcb_t func) {
  LMIC.osjob.func = func;
  LMIC.rxtime = os_getTime(); // RX _now_
  // Enable "continuous" RX for LoRa only (e.g. without a timeout,
  // still stops after receiving a packet)
  os_radio(LMIC.protocol &&
           LMIC.protocol->modulation_type == RF_MODULATION_TYPE_LORA ?
           RADIO_RXON : RADIO_RX);
  //Serial.println("RX");
}

static void sx12xx_rx_func (osjob_t* job) {

  u1_t crc8, pkt_crc8;
  u2_t crc16, pkt_crc16;
  u1_t i;

  // SX1276 is in SLEEP after IRQ handler, Force it to enter RX mode
  sx12xx_receive_active = false;

  /* FANET (LoRa) LMIC IRQ handler may deliver empty packets here when CRC is invalid. */
  if (LMIC.dataLen == 0) {
    return;
  }

  switch (LMIC.protocol->crc_type)
  {
  case RF_CHECKSUM_TYPE_GALLAGER:
  case RF_CHECKSUM_TYPE_CRC_MODES:
  case RF_CHECKSUM_TYPE_NONE:
     /* crc16 left not initialized */
    break;
  case RF_CHECKSUM_TYPE_CRC8_107:
    crc8 = 0x71;     /* seed value */
    break;
  case RF_CHECKSUM_TYPE_CCITT_0000:
    crc16 = 0x0000;  /* seed value */
    break;
  case RF_CHECKSUM_TYPE_CCITT_FFFF:
  default:
    crc16 = 0xffff;  /* seed value */
    break;
  }

  //Serial.print("Got ");
  //Serial.print(LMIC.dataLen);
  //Serial.println(" bytes");

  switch (LMIC.protocol->type)
  {
  case RF_PROTOCOL_LEGACY:
    /* take in account NRF905/FLARM "address" bytes */
    crc16 = update_crc_ccitt(crc16, 0x31);
    crc16 = update_crc_ccitt(crc16, 0xFA);
    crc16 = update_crc_ccitt(crc16, 0xB6);
    break;
  case RF_PROTOCOL_P3I:
  case RF_PROTOCOL_OGNTP:
  case RF_PROTOCOL_ADSL_860:
  default:
    break;
  }

  for (i = LMIC.protocol->payload_offset;
       i < (LMIC.dataLen - LMIC.protocol->crc_size);
       i++)
  {

    switch (LMIC.protocol->crc_type)
    {
    case RF_CHECKSUM_TYPE_GALLAGER:
    case RF_CHECKSUM_TYPE_CRC_MODES:
    case RF_CHECKSUM_TYPE_NONE:
      break;
    case RF_CHECKSUM_TYPE_CRC8_107:
      update_crc8(&crc8, (u1_t)(LMIC.frame[i]));
      break;
    case RF_CHECKSUM_TYPE_CCITT_FFFF:
    case RF_CHECKSUM_TYPE_CCITT_0000:
    default:
      crc16 = update_crc_ccitt(crc16, (u1_t)(LMIC.frame[i]));
      break;
    }

    switch (LMIC.protocol->whitening)
    {
    case RF_WHITENING_NICERF:
      LMIC.frame[i] ^= pgm_read_byte(&whitening_pattern[i - LMIC.protocol->payload_offset]);
      break;
    case RF_WHITENING_MANCHESTER:
    case RF_WHITENING_NONE:
    default:
      break;
    }

#if DEBUG
    Serial.printf("%02x", (u1_t)(LMIC.frame[i]));
#endif
  }

  switch (LMIC.protocol->crc_type)
  {
  case RF_CHECKSUM_TYPE_NONE:
    sx12xx_receive_complete = true;
    break;
  case RF_CHECKSUM_TYPE_GALLAGER:
    if (LDPC_Check((uint8_t  *) &LMIC.frame[0])) {
#if DEBUG
      Serial.printf(" %02x%02x%02x%02x%02x%02x is wrong FEC",
        LMIC.frame[i], LMIC.frame[i+1], LMIC.frame[i+2],
        LMIC.frame[i+3], LMIC.frame[i+4], LMIC.frame[i+5]);
#endif
      sx12xx_receive_complete = false;
    } else {
      sx12xx_receive_complete = true;
    }
    break;
  case RF_CHECKSUM_TYPE_CRC_MODES:
#if defined(ENABLE_ADSL)
    if (ADSL_Packet::checkPI((uint8_t  *) &LMIC.frame[0], LMIC.dataLen)) {
      sx12xx_receive_complete = false;
    } else
#endif /* ENABLE_ADSL */
    {
      sx12xx_receive_complete = true;
    }
    break;
  case RF_CHECKSUM_TYPE_CRC8_107:
    pkt_crc8 = LMIC.frame[i];
#if DEBUG
    if (crc8 == pkt_crc8 ) {
      Serial.printf(" %02x is valid crc", pkt_crc8);
    } else {
      Serial.printf(" %02x is wrong crc", pkt_crc8);
    }
#endif
    if (crc8 == pkt_crc8) {
      sx12xx_receive_complete = true;
    } else {
      sx12xx_receive_complete = false;
    }
    break;
  case RF_CHECKSUM_TYPE_CCITT_FFFF:
  case RF_CHECKSUM_TYPE_CCITT_0000:
  default:
    pkt_crc16 = (LMIC.frame[i] << 8 | LMIC.frame[i+1]);
#if DEBUG
    if (crc16 == pkt_crc16 ) {
      Serial.printf(" %04x is valid crc", pkt_crc16);
    } else {
      Serial.printf(" %04x is wrong crc", pkt_crc16);
    }
#endif
    if (crc16 == pkt_crc16) {
      sx12xx_receive_complete = true;
    } else {
      sx12xx_receive_complete = false;
    }
    break;
  }

#if DEBUG
  Serial.println();
#endif

}

// Transmit the given string and call the given function afterwards
static void sx12xx_tx(unsigned char *buf, size_t size, osjobcb_t func) {

  u1_t crc8;
  u2_t crc16;

  switch (LMIC.protocol->crc_type)
  {
  case RF_CHECKSUM_TYPE_GALLAGER:
  case RF_CHECKSUM_TYPE_CRC_MODES:
  case RF_CHECKSUM_TYPE_NONE:
     /* crc16 left not initialized */
    break;
  case RF_CHECKSUM_TYPE_CRC8_107:
    crc8 = 0x71;     /* seed value */
    break;
  case RF_CHECKSUM_TYPE_CCITT_0000:
    crc16 = 0x0000;  /* seed value */
    break;
  case RF_CHECKSUM_TYPE_CCITT_FFFF:
  default:
    crc16 = 0xffff;  /* seed value */
    break;
  }
  
  os_radio(RADIO_RST); // Stop RX first
  delay(1); // Wait a bit, without this os_radio below asserts, apparently because the state hasn't changed yet

  LMIC.dataLen = 0;

  switch (LMIC.protocol->type)
  {
  case RF_PROTOCOL_LEGACY:
    /* take in account NRF905/FLARM "address" bytes */
    crc16 = update_crc_ccitt(crc16, 0x31);
    crc16 = update_crc_ccitt(crc16, 0xFA);
    crc16 = update_crc_ccitt(crc16, 0xB6);
    break;
  case RF_PROTOCOL_P3I:
    /* insert Net ID */
    LMIC.frame[LMIC.dataLen++] = (u1_t) ((LMIC.protocol->net_id >> 24) & 0x000000FF);
    LMIC.frame[LMIC.dataLen++] = (u1_t) ((LMIC.protocol->net_id >> 16) & 0x000000FF);
    LMIC.frame[LMIC.dataLen++] = (u1_t) ((LMIC.protocol->net_id >>  8) & 0x000000FF);
    LMIC.frame[LMIC.dataLen++] = (u1_t) ((LMIC.protocol->net_id >>  0) & 0x000000FF);
    /* insert byte with payload size */
    LMIC.frame[LMIC.dataLen++] = LMIC.protocol->payload_size;

    /* insert byte with CRC-8 seed value when necessary */
    if (LMIC.protocol->crc_type == RF_CHECKSUM_TYPE_CRC8_107) {
      LMIC.frame[LMIC.dataLen++] = crc8;
    }

    break;
#if 1
  case RF_PROTOCOL_APRS:
    /*
     * APRS-over-LoRa header
     */
    LMIC.frame[LMIC.dataLen++] = (u1_t) '<';
    LMIC.frame[LMIC.dataLen++] = (u1_t) 0xFF;
    LMIC.frame[LMIC.dataLen++] = (u1_t) 0x01;
    break;
#endif
  case RF_PROTOCOL_OGNTP:
  case RF_PROTOCOL_ADSL_860:
  default:
    break;
  }

  for (u1_t i=0; i < size; i++) {

    switch (LMIC.protocol->whitening)
    {
    case RF_WHITENING_NICERF:
      LMIC.frame[LMIC.dataLen] = buf[i] ^ pgm_read_byte(&whitening_pattern[i]);
      break;
    case RF_WHITENING_MANCHESTER:
    case RF_WHITENING_NONE:
    default:
      LMIC.frame[LMIC.dataLen] = buf[i];
      break;
    }

    switch (LMIC.protocol->crc_type)
    {
    case RF_CHECKSUM_TYPE_GALLAGER:
    case RF_CHECKSUM_TYPE_CRC_MODES:
    case RF_CHECKSUM_TYPE_NONE:
      break;
    case RF_CHECKSUM_TYPE_CRC8_107:
      update_crc8(&crc8, (u1_t)(LMIC.frame[LMIC.dataLen]));
      break;
    case RF_CHECKSUM_TYPE_CCITT_FFFF:
    case RF_CHECKSUM_TYPE_CCITT_0000:
    default:
      crc16 = update_crc_ccitt(crc16, (u1_t)(LMIC.frame[LMIC.dataLen]));
      break;
    }

    LMIC.dataLen++;
  }

  switch (LMIC.protocol->crc_type)
  {
  case RF_CHECKSUM_TYPE_GALLAGER:
  case RF_CHECKSUM_TYPE_CRC_MODES:
  case RF_CHECKSUM_TYPE_NONE:
    break;
  case RF_CHECKSUM_TYPE_CRC8_107:
    LMIC.frame[LMIC.dataLen++] = crc8;
    break;
  case RF_CHECKSUM_TYPE_CCITT_FFFF:
  case RF_CHECKSUM_TYPE_CCITT_0000:
  default:
    LMIC.frame[LMIC.dataLen++] = (crc16 >>  8) & 0xFF;
    LMIC.frame[LMIC.dataLen++] = (crc16      ) & 0xFF;
    break;
  }

  LMIC.osjob.func = func;
  os_radio(RADIO_TX);
  //Serial.println("TX");
}

static void sx12xx_txdone_func (osjob_t* job) {
  sx12xx_transmit_complete = true;
}

static void sx12xx_tx_func (osjob_t* job) {

  if (RF_tx_size > 0) {
    sx12xx_tx((unsigned char *) &TxBuffer[0], RF_tx_size, sx12xx_txdone_func);
  }
}
#endif /* EXCLUDE_SX12XX */
