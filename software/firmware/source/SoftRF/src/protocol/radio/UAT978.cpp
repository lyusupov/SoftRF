/*
 * Protocol_UAT978.cpp
 *
 * Decoder for UAT 978 MHz ADS-B radio protocol
 * Copyright (C) 2019-2026 Linar Yusupov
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

#include <stdint.h>

#include <protocol.h>

#include "../../../SoftRF.h"
#include "../../driver/RF.h"
#include "../../driver/EEPROM.h"
#include "../data/GDL90.h"

const rf_proto_desc_t uat978_proto_desc = {
  .name            = {'U','A','T', 0},
  .type            = RF_PROTOCOL_ADSB_UAT,
  .modulation_type = RF_MODULATION_TYPE_2FSK,
  .preamble_type   = UAT978_PREAMBLE_TYPE,
  .preamble_size   = UAT978_PREAMBLE_SIZE,
  .syncword        = UAT978_SYNCWORD_ADSB,
  .syncword_size   = UAT978_SYNCWORD_SIZE,
  .net_id          = 0x0000, /* not in use */
  .payload_type    = RF_PAYLOAD_DIRECT,
  .payload_size    = UAT978_PAYLOAD_SIZE_DL,
  .payload_offset  = 0,
  .crc_type        = UAT978_CRC_TYPE,
  .crc_size        = UAT978_CRC_SIZE_DL,

  .bitrate         = RF_BITRATE_1042KBPS,
  .deviation       = RF_FREQUENCY_DEVIATION_312_5KHZ,
  .whitening       = RF_WHITENING_NONE,
  .bandwidth       = RF_RX_BANDWIDTH_SS_1567KHZ,

  .air_time        = UAT978_AIR_TIME,

#if defined(ENABLE_UAT_UPLINK) && defined(USE_TIME_SLOTS)
  .tm_type         = RF_TIMING_2SLOTS_PPS_SYNC,
#else
  .tm_type         = RF_TIMING_INTERVAL,
#endif /* ENABLE_UAT_UPLINK */
  .tx_interval_min = UAT978_TX_INTERVAL_MIN,
  .tx_interval_max = UAT978_TX_INTERVAL_MAX,
  .slot0           = {  6, 182},
  .slot1           = {194, 994},
};

static struct uat_adsb_mdb mdb_down;
#if defined(ENABLE_UAT_UPLINK)
static struct uat_uplink_mdb mdb_up;
#endif /* ENABLE_UAT_UPLINK */

bool uat978_decode(void *pkt, ufo_t *this_aircraft, ufo_t *fop) {
#if defined(ENABLE_UAT_UPLINK) && defined(USE_TIME_SLOTS)
  if (RF_Time_Slots.current == 0) {
    uat_decode_uplink_mdb((uint8_t *) pkt, &mdb_up);
    // uat_display_uplink_mdb(&mdb_up);

    if (settings->gdl90 != GDL90_OFF) {
      /* FIFO - TODO */
      extern GDL90_Msg_Uplink_t Uplink;

      Uplink.ToR = 0xFFFFFF; /* ToR value is not valid */
      memcpy(Uplink.Payload, pkt, sizeof(Uplink.Payload));
    }

    return false;
  } else
#endif /* ENABLE_UAT_UPLINK */
  {
    uat_decode_adsb_mdb((uint8_t *) pkt, &mdb_down);
    // uat_display_adsb_mdb(&mdb_down);

    fop->protocol      = RF_PROTOCOL_ADSB_UAT;

    fop->addr          = mdb_down.address;
    fop->latitude      = mdb_down.lat;
    fop->longitude     = mdb_down.lon;

    switch (mdb_down.altitude_type)
    {
    case ALT_GEO:
      fop->altitude    = mdb_down.altitude / _GPS_FEET_PER_METER;
      break;
    case ALT_BARO:
      fop->pressure_altitude = mdb_down.altitude / _GPS_FEET_PER_METER;
      if (this_aircraft->pressure_altitude != 0.0) {
        fop->altitude  = fop->pressure_altitude -
                        this_aircraft->pressure_altitude +
                        this_aircraft->altitude;
      }
      break;
    case ALT_INVALID:
    default:
      /* TBD */
      break;
    }

    fop->aircraft_type = GDL90_TO_AT(mdb_down.emitter_category);
    fop->course        = mdb_down.track;
    fop->speed         = mdb_down.speed;
    fop->vs            = mdb_down.vert_rate;
    fop->hdop          = 0; /* TBD */

    fop->addr_type     = ADDR_TYPE_ICAO;
    fop->timestamp     = this_aircraft->timestamp;

    fop->stealth       = false;
    fop->no_track      = false;

    fop->ns[0] = 0; fop->ns[1] = 0;
    fop->ns[2] = 0; fop->ns[3] = 0;
    fop->ew[0] = 0; fop->ew[1] = 0;
    fop->ew[2] = 0; fop->ew[3] = 0;

    /* sizeof(mdb_down.callsign) = 9 ; sizeof(fop->callsign) = 8 */
    memcpy(fop->callsign, mdb_down.callsign, sizeof(fop->callsign));

    return true;
  }
}

size_t uat978_encode(void *pkt, ufo_t *this_aircraft) {

  /* No Tx on 978 MHz until the system will eventually become certified */

  return (0);
}
