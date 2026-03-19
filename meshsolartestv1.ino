/* Heltec Automation LoRaWAN DHT11 Temperature & Humidity Sensor
 *
 * Function:
 * 1. Reads DHT11 ONCE at startup before LoRaWAN initializes
 * 2. Keeps sending until gateway RX increments (downlink received)
 * 3. Stops transmission once confirmed by downlink
 *
 * HelTec AutoMation, Chengdu, China
 * 成都惠利特自动化科技有限公司
 * www.heltec.org
 */

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_TinyUSB.h>
#include "heltec_nrf_lorawan.h"
#include <DHT.h>

/* DHT11 Setup - pin 32 confirmed working */
#define DHT_PIN 32
#define DHT_TYPE DHT11
DHT dht(DHT_PIN, DHT_TYPE);

/* Store sensor readings taken at startup */
float storedTempF = 0.0;
float storedHumidity = 0.0;
bool sensorReadingValid = false;

/* Track if gateway has received our packet (downlink = gateway RX incremented) */
bool gatewayReceived = false;

/* OTAA para*/
uint8_t devEui[] = { 0x22, 0x32, 0x33, 0x00, 0x00, 0x99, 0xaa, 0x04 };
uint8_t appEui[] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
uint8_t appKey[] = { 0x88, 0x88, 0x88, 0x88, 0x88, 0x88, 0x88, 0x88, 0x88, 0x88, 0x88, 0x88, 0x88, 0x88, 0x88, 0x88 };

/* ABP para*/
uint8_t nwkSKey[] = { 0xEB, 0x69, 0x68, 0x56, 0xA3, 0x3E, 0xCD, 0x77, 0xFC, 0x57, 0xE9, 0xA9, 0x1D, 0xA4, 0xF3, 0x78 };
uint8_t appSKey[] = { 0xE2, 0x68, 0x47, 0x8F, 0xED, 0x72, 0x7F, 0xE3, 0xE4, 0xBF, 0x3B, 0xEF, 0x66, 0xAE, 0x06, 0x91 };
uint32_t devAddr = (uint32_t)0x260C5B85;

/*LoraWan channelsmask, channel 0 = 902.3MHz to match gateway*/
uint16_t userChannelsMask[6] = { 0x0001,0x0000,0x0000,0x0000,0x0000,0x0000 };

/*LoraWan region*/
LoRaMacRegion_t loraWanRegion = LORAMAC_REGION_US915;

/*LoraWan Class*/
DeviceClass_t loraWanClass = CLASS_A;

/*Duty cycle in ms - 10 seconds for faster retries*/
uint32_t appTxDutyCycle = 10000;

/*OTAA or ABP*/
bool overTheAirActivation = false;

/*ADR disabled to maintain DR0*/
bool loraWanAdr = false;

/*Confirmed messages - needed to detect downlink*/
bool isTxConfirmed = true;

/*Application port*/
uint8_t appPort = 2;

uint8_t confirmedNbTrials = 8;

/* Called automatically when downlink received from TTN/gateway */
void downLinkDataHandle(McpsIndication_t *mcpsIndication) {
  gatewayReceived = true;
  Serial.println("==========================");
  Serial.println("Gateway RX confirmed!");
  Serial.println("Data received by TTN.");
  Serial.println("Stopping transmission.");
  Serial.println("==========================");
}

/* Prepares the payload using stored sensor values */
static void prepareTxFrame(uint8_t port) {
  if (!sensorReadingValid) {
    Serial.println("No valid sensor reading!");
    appDataSize = 4;
    appData[0] = 0x00;
    appData[1] = 0x00;
    appData[2] = 0x00;
    appData[3] = 0x00;
    return;
  }

  Serial.print("Sending - Temp: ");
  Serial.print(storedTempF);
  Serial.print(" F  Humidity: ");
  Serial.print(storedHumidity);
  Serial.println("%");

  int16_t tempInt = (int16_t)(storedTempF * 10);
  int16_t humInt  = (int16_t)(storedHumidity * 10);

  appDataSize = 4;
  appData[0] = (tempInt >> 8) & 0xFF;
  appData[1] = tempInt & 0xFF;
  appData[2] = (humInt >> 8) & 0xFF;
  appData[3] = humInt & 0xFF;
}

void setup() {
  // Read DHT11 first before LoRaWAN starts
  pinMode(DHT_PIN, INPUT_PULLUP);
  dht.begin();
  delay(2000);

  storedHumidity = dht.readHumidity();
  storedTempF = dht.readTemperature(true);

  if (isnan(storedHumidity) || isnan(storedTempF)) {
    sensorReadingValid = false;
  } else {
    sensorReadingValid = true;
  }

  // Now initialize board and LoRaWAN
  boardInit(LORA_DEBUG_ENABLE, LORA_DEBUG_SERIAL_NUM, 115200);
  debug_printf("start\r\n");

  if (sensorReadingValid) {
    Serial.print("DHT11 - Temp: ");
    Serial.print(storedTempF);
    Serial.print(" F  Humidity: ");
    Serial.print(storedHumidity);
    Serial.println("%");
  } else {
    Serial.println("DHT11 read failed!");
  }

  Serial.println("Sending until gateway RX increments...");
}

void loop() {
  while(1);
  // Stop once gateway has received our packet
  if (gatewayReceived) {
    while(1);
  }

  switch (deviceState) {
    case DEVICE_STATE_INIT:
      {
        LoRaWAN.init(loraWanClass, loraWanRegion);
        LoRaWAN.setDefaultDR(0);
        break;
      }
    case DEVICE_STATE_JOIN:
      {
        LoRaWAN.join();
        break;
      }
    case DEVICE_STATE_SEND:
      {
        prepareTxFrame(appPort);
        LoRaWAN.send();
        deviceState = DEVICE_STATE_CYCLE;
        break;
      }
    case DEVICE_STATE_CYCLE:
      {
        txDutyCycleTime = appTxDutyCycle + randr(-APP_TX_DUTYCYCLE_RND, APP_TX_DUTYCYCLE_RND);
        LoRaWAN.cycle(txDutyCycleTime);
        deviceState = DEVICE_STATE_SLEEP;
        break;
      }
    case DEVICE_STATE_SLEEP:
      {
        LoRaWAN.sleep(loraWanClass);
        break;
      }
    default:
      {
        deviceState = DEVICE_STATE_INIT;
        break;
      }
  }
}
