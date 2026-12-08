/*
 * GDL90Helper.cpp
 * Copyright (C) 2019-2026 Linar Yusupov
 *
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
#include <TinyGPS++.h>
#include <TimeLib.h>

#include "SoCHelper.h"
#include "GDL90Helper.h"
#include "EEPROMHelper.h"
#include "NMEAHelper.h"
#include "TrafficHelper.h"
#include "WiFiHelper.h"

extern "C" {
#include <gdl90.h>
}

#define GDL90_RINGBUF_SIZE  sizeof(gdl_message_escaped_t)

unsigned long GDL90_HeartBeat_Count = 0;

static unsigned long GDL90_Data_TimeMarker = 0;
static unsigned long GDL90_HeartBeat_TimeMarker = 0;
static unsigned long GDL90_OwnShip_TimeMarker = 0;
static unsigned char gdl90_ringbuf[GDL90_RINGBUF_SIZE];
static unsigned long gdl90buf_head = 0;
static unsigned char prev_c = 0;

static gdl_message_t message;
static gdl_message_escaped_t escapedMsg;

gdl90_msg_heartbeat heartbeat;
gdl90_msg_traffic_report_t gdl_traffic;
gdl90_msg_traffic_report_t ownship;
gdl90_msg_ownship_geo_altitude geo_altitude;

const uint8_t gdl90_to_aircraft_type[] PROGMEM = {
	AIRCRAFT_TYPE_UNKNOWN,
	AIRCRAFT_TYPE_POWERED,
	AIRCRAFT_TYPE_POWERED,
	AIRCRAFT_TYPE_JET,
	AIRCRAFT_TYPE_JET,
	AIRCRAFT_TYPE_JET,
	AIRCRAFT_TYPE_POWERED,
	AIRCRAFT_TYPE_HELICOPTER,
	AIRCRAFT_TYPE_RESERVED,
	AIRCRAFT_TYPE_GLIDER,
	AIRCRAFT_TYPE_BALLOON,
	AIRCRAFT_TYPE_PARACHUTE,
	AIRCRAFT_TYPE_HANGGLIDER,
	AIRCRAFT_TYPE_RESERVED,
	AIRCRAFT_TYPE_UAV,
	AIRCRAFT_TYPE_RESERVED
};

static void GDL90_Parse_Character(char c)
{
    unsigned int gdl90buf_tail;
    size_t msg_size;

    if (c == GDL90_CONTROL_ESCAPE) {
      prev_c = c;
      return;
    } else if (prev_c == GDL90_CONTROL_ESCAPE) {
      prev_c = c;
      gdl90_ringbuf[gdl90buf_head % GDL90_RINGBUF_SIZE] = c ^ GDL90_ESCAPE_BYTE;
    } else {
      prev_c = c;
      gdl90_ringbuf[gdl90buf_head % GDL90_RINGBUF_SIZE] = c;
    }

    gdl90buf_head++;

    msg_size = 1 /* flag */ + 1 /* id */ + GDL90_MSG_LEN_HEARTBEAT + 2 /* FC */ + 1 /* flag */;
    gdl90buf_tail = gdl90buf_head - msg_size;
    if (c == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[ gdl90buf_tail    % GDL90_RINGBUF_SIZE] == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[(gdl90buf_tail+1) % GDL90_RINGBUF_SIZE] == MSG_ID_HEARTBEAT) {

      unsigned char *buf = (unsigned char *) &message;
      for (uint16_t i=0; i < msg_size; i++) {
          buf[i] = gdl90_ringbuf[(gdl90buf_tail + i) % GDL90_RINGBUF_SIZE];
      }

      gdl90_escape_message_for_tx(&message, &escapedMsg);
      GDL90_Out(escapedMsg.data, escapedMsg.length);

      if (decode_gdl90_heartbeat(&message, &heartbeat)) {

//      print_gdl90_heartbeat(&heartbeat);

        GDL90_HeartBeat_TimeMarker = millis();

        GDL90_HeartBeat_Count++;
      }
    }

    msg_size = 1 /* flag */ + 1 /* id */ + GDL90_MSG_LEN_OWNSHIP_GEOMETRIC + 2 /* FC */ + 1 /* flag */;
    gdl90buf_tail = gdl90buf_head - msg_size;
    if (c == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[ gdl90buf_tail    % GDL90_RINGBUF_SIZE] == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[(gdl90buf_tail+1) % GDL90_RINGBUF_SIZE] == MSG_ID_OWNSHIP_GEOMETRIC) {

      unsigned char *buf = (unsigned char *) &message;
      for (uint16_t i=0; i < msg_size; i++) {
          buf[i] = gdl90_ringbuf[(gdl90buf_tail + i) % GDL90_RINGBUF_SIZE];
      }

      gdl90_escape_message_for_tx(&message, &escapedMsg);
      GDL90_Out(escapedMsg.data, escapedMsg.length);

      decode_gdl90_ownship_geo_altitude(&message, &geo_altitude);
//    print_gdl90_ownship_geo_altitude(&geo_altitude);
    }

    msg_size = 1 /* flag */ + 1 /* id */ + GDL90_MSG_LEN_TRAFFIC_REPORT + 2 /* FC */ + 1 /* flag */;
    gdl90buf_tail = gdl90buf_head - msg_size;
    if (c == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[ gdl90buf_tail    % GDL90_RINGBUF_SIZE] == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[(gdl90buf_tail+1) % GDL90_RINGBUF_SIZE] == MSG_ID_TRAFFIC_REPORT) {

      unsigned char *buf = (unsigned char *) &message;
      for (uint16_t i=0; i < msg_size; i++) {
          buf[i] = gdl90_ringbuf[(gdl90buf_tail + i) % GDL90_RINGBUF_SIZE];
      }

      gdl90_escape_message_for_tx(&message, &escapedMsg);
      GDL90_Out(escapedMsg.data, escapedMsg.length);

      if (decode_gdl90_traffic_report(&message, &gdl_traffic)) {

//      print_gdl90_traffic_report(&gdl_traffic);

        fo = EmptyFO;

        fo.ID          = gdl_traffic.address;
        fo.IDType      = gdl_traffic.addressType == ADS_B_WITH_ICAO_ADDRESS ?
                                          ADDR_TYPE_ICAO : ADDR_TYPE_ANONYMOUS;

        fo.latitude    = gdl_traffic.latitude;
        fo.longitude   = gdl_traffic.longitude;
        fo.altitude    = gdl_traffic.altitude  / _GPS_FEET_PER_METER;

        fo.AlarmLevel  = gdl_traffic.trafficAlertStatus == TRAFFIC_ALERT ?
                                            ALARM_LEVEL_LOW : ALARM_LEVEL_NONE;
        fo.Track       = gdl_traffic.trackOrHeading;           // degrees
        fo.ClimbRate   = gdl_traffic.verticalVelocity/ (_GPS_FEET_PER_METER * 60.0);
        fo.TurnRate    = 0;
        fo.GroundSpeed = gdl_traffic.horizontalVelocity * _GPS_MPS_PER_KNOT;
        fo.AcftType    = GDL90_TO_AT(gdl_traffic.emitterCategory);

        memcpy(fo.callsign, gdl_traffic.callsign, sizeof(fo.callsign));

        fo.timestamp   = now();

        for (int i=0; i < MAX_TRACKING_OBJECTS; i++) {

          if (Container[i].ID == fo.ID) {
            Container[i] = fo;
            Traffic_Update(i);
            break;
          } else {
            if (now() - Container[i].timestamp > ENTRY_EXPIRATION_TIME) {
              Container[i] = fo;
              Traffic_Update(i);
              break;
            }
          }
        }
      }
    }

    msg_size = 1 /* flag */ + 1 /* id */ + GDL90_MSG_LEN_OWNSHIP_REPORT + 2 /* FC */ + 1 /* flag */;
    gdl90buf_tail = gdl90buf_head - msg_size;
    if (c == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[ gdl90buf_tail    % GDL90_RINGBUF_SIZE] == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[(gdl90buf_tail+1) % GDL90_RINGBUF_SIZE] == MSG_ID_OWNSHIP_REPORT) {

      unsigned char *buf = (unsigned char *) &message;
      for (uint16_t i=0; i < msg_size; i++) {
          buf[i] = gdl90_ringbuf[(gdl90buf_tail + i) % GDL90_RINGBUF_SIZE];
      }

      gdl90_escape_message_for_tx(&message, &escapedMsg);
      GDL90_Out(escapedMsg.data, escapedMsg.length);

      if (decode_gdl90_traffic_report(&message, &ownship)) {

//      print_gdl90_traffic_report(&ownship);

        ThisAircraft.ID          = ownship.address;
        ThisAircraft.IDType      = ownship.addressType == ADS_B_WITH_ICAO_ADDRESS ?
                                          ADDR_TYPE_ICAO : ADDR_TYPE_ANONYMOUS;

        ThisAircraft.latitude    = ownship.latitude;
        ThisAircraft.longitude   = ownship.longitude;
        ThisAircraft.altitude    = ownship.altitude  / _GPS_FEET_PER_METER;

        ThisAircraft.AlarmLevel  = ownship.trafficAlertStatus == TRAFFIC_ALERT ?
                                            ALARM_LEVEL_LOW : ALARM_LEVEL_NONE;
        ThisAircraft.Track       = ownship.trackOrHeading;           // degrees
        ThisAircraft.ClimbRate   = ownship.verticalVelocity/ (_GPS_FEET_PER_METER * 60.0);
        ThisAircraft.TurnRate    = 0;
        ThisAircraft.GroundSpeed = ownship.horizontalVelocity * _GPS_MPS_PER_KNOT;
        ThisAircraft.AcftType    = GDL90_TO_AT(ownship.emitterCategory);

        memcpy(ThisAircraft.callsign, ownship.callsign, sizeof(ThisAircraft.callsign));

        ThisAircraft.timestamp   = now();

        GDL90_OwnShip_TimeMarker = millis();
      }
    }

    msg_size = 1 /* flag */ + 1 /* id */ + GDL90_MSG_LEN_UPLINK_DATA + 2 /* FC */ + 1 /* flag */;
    gdl90buf_tail = gdl90buf_head - msg_size;
    if (c == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[ gdl90buf_tail    % GDL90_RINGBUF_SIZE] == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[(gdl90buf_tail+1) % GDL90_RINGBUF_SIZE] == MSG_ID_UPLINK_DATA) {

      unsigned char *buf = (unsigned char *) &message;
      for (uint16_t i=0; i < msg_size; i++) {
          buf[i] = gdl90_ringbuf[(gdl90buf_tail + i) % GDL90_RINGBUF_SIZE];
      }

      gdl90_escape_message_for_tx(&message, &escapedMsg);
      GDL90_Out(escapedMsg.data, escapedMsg.length);
    }

#if defined(DO_GDL90_FF_EXT)
    msg_size = 1 /* flag */ + 1 /* id */ + GDL90_MSG_LEN_FOREFLIGHT + 2 /* FC */ + 1 /* flag */;
    gdl90buf_tail = gdl90buf_head - msg_size;
    if (c == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[ gdl90buf_tail    % GDL90_RINGBUF_SIZE] == GDL90_FLAG_BYTE &&
        gdl90_ringbuf[(gdl90buf_tail+1) % GDL90_RINGBUF_SIZE] == MSG_ID_FOREFLIGHT) {

      unsigned char *buf = (unsigned char *) &message;
      for (uint16_t i=0; i < msg_size; i++) {
          buf[i] = gdl90_ringbuf[(gdl90buf_tail + i) % GDL90_RINGBUF_SIZE];
      }

      gdl90_escape_message_for_tx(&message, &escapedMsg);
      GDL90_Out(escapedMsg.data, escapedMsg.length);
    }
#endif /* DO_GDL90_FF_EXT */
}

void GDL90_setup()
{
  if (settings->m.protocol == PROTOCOL_GDL90) {

    gdl90_crcInit();

    switch (settings->m.connection)
    {
    case CON_SERIAL_MAIN:
    case CON_SERIAL_AUX:
      uint32_t SerialBaud;

      switch (settings->m.baudrate)
      {
      case B4800:
        SerialBaud = 4800;
        break;
      case B9600:
        SerialBaud = 9600;
        break;
      case B19200:
        SerialBaud = 19200;
        break;
      case B57600:
        SerialBaud = 57600;
        break;
      case B115200:
        SerialBaud = 115200;
        break;
      case B2000000:
        SerialBaud = 2000000;
        break;
      case B38400:
      default:
        SerialBaud = 38400;
        break;
      }

      SoC->swSer_begin(SerialBaud);
      break;
    case CON_BLUETOOTH:
#if 0
      if (SoC->Bluetooth_ops) {
        SoC->Bluetooth_ops->setup();
      }
#endif
      break;
    case CON_USB:
    case CON_NONE:
    case CON_WIFI_UDP:
    default:
      break;
    }

    GDL90_HeartBeat_TimeMarker = GDL90_Data_TimeMarker = millis();
  }
}

void GDL90_loop()
{
  size_t size;

  switch (settings->m.connection)
  {
  case CON_SERIAL_MAIN:
    while (SerialInput.available() > 0) {
      char c = SerialInput.read();
//      Serial.print(c);
      GDL90_Parse_Character(c);
      GDL90_Data_TimeMarker = millis();
    }
    break;
  case CON_SERIAL_AUX:
    /* read data from Type-C USB port */
    while (Serial.available() > 0) {
      char c = Serial.read();
//        Serial.print(c);
      GDL90_Parse_Character(c);
      GDL90_Data_TimeMarker = millis();
    }
    break;
  case CON_USB:
    /* read data from Type-C USB port in Host mode */
    if (SoC->USB_ops) {
      while (SoC->USB_ops->available() > 0) {
        char c = SoC->USB_ops->read();
//        Serial.print(c);
        GDL90_Parse_Character(c);
        GDL90_Data_TimeMarker = millis();
      }
    }
    break;
  case CON_WIFI_UDP:
    size = SoC->WiFi_Receive_UDP((uint8_t *) UDPpacketBuffer, sizeof(UDPpacketBuffer));
    if (size > 0) {
      for (size_t i=0; i < size; i++) {
//        Serial.print(UDPpacketBuffer[i]);
        GDL90_Parse_Character(UDPpacketBuffer[i]);
      }
      GDL90_Data_TimeMarker = millis();
    }
    break;
  case CON_BLUETOOTH:
    if (SoC->Bluetooth_ops) {
      while (SoC->Bluetooth_ops->available() > 0) {
        char c = SoC->Bluetooth_ops->read();
//        Serial.print(c);
        GDL90_Parse_Character(c);
        GDL90_Data_TimeMarker = millis();
      }
    }
    break;
  case CON_NONE:
  default:
    break;
  }
}

bool GDL90_isConnected()
{
  return (GDL90_Data_TimeMarker > DATA_TIMEOUT &&
         (millis() - GDL90_Data_TimeMarker) < DATA_TIMEOUT);
}

bool GDL90_hasHeartBeat()
{
  return (GDL90_HeartBeat_TimeMarker > GDL90_EXP_TIME &&
         (millis() - GDL90_HeartBeat_TimeMarker) < GDL90_EXP_TIME);
}

bool GDL90_hasOwnShip()
{
  return (GDL90_OwnShip_TimeMarker > GDL90_EXP_TIME &&
         (millis() - GDL90_OwnShip_TimeMarker) < GDL90_EXP_TIME);
}

void GDL90_Out(byte *buf, size_t size)
{
  if (size > 0) {
    switch(settings->m.data_dest)
    {
    case GDL90_UART:
    case GDL90_USB:
      Serial.write(buf, size);
      break;
    case GDL90_UDP:
      {
        SoC->WiFi_transmit_UDP(GDL90_DST_PORT, buf, size);
      }
      break;
    case GDL90_BLUETOOTH:
      {
        if (SoC->Bluetooth_ops) {
          SoC->Bluetooth_ops->write(buf, size);
        }
      }
      break;
    case GDL90_TCP:
    case GDL90_OFF:
    default:
      break;
    }
  }
}
