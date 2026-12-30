/*
 * File       Class for remote of Freenove Hexapod Robot
 * Author     Ethan Pan @ Freenove (support@freenove.com)
 * Date       2023/09/19
 * Version    V12.6
 * Copyright  Copyright © Freenove (http://www.freenove.com)
 * License    Creative Commons Attribution ShareAlike 3.0
 *            (http://creativecommons.org/licenses/by-sa/3.0/legalcode)
 * -----------------------------------------------------------------------------------------------*/

#if defined(ARDUINO_AVR_UNO)

#include "FNHRRemote.h"

FNHRRemote::FNHRRemote() {}

void FNHRRemote::Start()
{
  StartPins();
  StartRF24();
  lastChangeBodyHeightValue = analogRead(pot2Pin);
  lastS2Value = digitalRead(s2Pin);
  lastS3Value = digitalRead(s3Pin);
  gaitSyncBurst = 10;
  Serial.begin(115200);
}

void FNHRRemote::StartPins()
{
  pinMode(joystickZPin, INPUT);
  pinMode(s1Pin, INPUT);
  pinMode(s2Pin, INPUT);
  pinMode(s3Pin, INPUT);
  pinMode(led1Pin, OUTPUT);
  pinMode(led2Pin, OUTPUT);
  pinMode(led3Pin, OUTPUT);
}

void FNHRRemote::StartRF24()
{
  pinMode(12, INPUT_PULLUP);
  rf24.begin();
  rf24.setRetries(3, 15);
  rf24.setPALevel(RF24_PA_LOW, false);
  rf24.setDataRate(RF24_1MBPS);
  rf24.enableDynamicPayloads();
  rf24.setAutoAck(true);
  rf24.setChannel(rf24Channel);
  rf24.openWritingPipe(rf24Address);
  rf24.openReadingPipe(1, rf24Address);
  rf24.stopListening();
}

bool FNHRRemote::PollUsbDongle()
{
  bool handledFrame = false;
  while (Serial.available() > 0)
  {
    byte inByte = Serial.read();
    if (inByte == Orders::transStart)
      serialInDataCounter = 0;
    if (serialInDataCounter < outDataSize)
      serialInData[serialInDataCounter++] = inByte;
    else
      serialInDataCounter = 0;

    if (inByte == Orders::transEnd && serialInDataCounter >= 3 && serialInData[0] == Orders::transStart)
    {
      handledFrame = true;
      usbDongleActiveUntilMillis = millis() + usbDongleHoldMs;
      bool ack = false;
      if (rf24.isChipConnected())
      {
        if (!rf24ChipInitialized)
        {
          StartRF24();
          rf24ChipInitialized = true;
        }
        ack = rf24.write(serialInData, serialInDataCounter);
        digitalWrite(led3Pin, ack ? HIGH : LOW);
        lastRf24Connected = ack;
      }
      else
      {
        digitalWrite(led3Pin, LOW);
        lastRf24Connected = false;
        rf24ChipInitialized = false;
      }
      byte resp[3] = { Orders::transStart, (byte)(ack ? Orders::echo : Orders::requestEcho), Orders::transEnd };
      Serial.write(resp, 3);
      serialInDataCounter = 0;
    }
  }
  return handledFrame;
}

void FNHRRemote::Update()
{
  // If a PC / Note 9 is streaming Freenove frames over USB, act as a low-latency
  // USB-to-nRF24L01+ radio dongle and pause local joystick polling until idle.
  PollUsbDongle();
  if ((long)(usbDongleActiveUntilMillis - millis()) > 0)
    return;

  int pot1Value = analogRead(pot1Pin);
  int pot2Value = analogRead(pot2Pin);
  int joystickXValue = analogRead(joystickXPin);
  int joystickYValue = analogRead(joystickYPin);
  bool joystickZValue = digitalRead(joystickZPin);
  bool s1Value = digitalRead(s1Pin);
  bool s2Value = digitalRead(s2Pin);
  bool s3Value = digitalRead(s3Pin);

  bool singleClickTriggered = false;
  unsigned long nowMs = millis();

  if (!joystickZValue && lastJoystickZValue)
  {
    if (pendingSingleClick && (nowMs - lastClickMillis <= doubleClickWindowMs))
    {
      pendingSingleClick = false;
      resetHoldUntilMillis = nowMs + resetHoldDurationMs;
    }
    else
    {
      pendingSingleClick = true;
      lastClickMillis = nowMs;
    }
  }
  else if (pendingSingleClick && (nowMs - lastClickMillis > doubleClickWindowMs))
  {
    pendingSingleClick = false;
    singleClickTriggered = true;
  }

  rf24OutDataCounter = 0;

  rf24OutData[rf24OutDataCounter++] = Orders::transStart;

  if ((long)(resetHoldUntilMillis - nowMs) > 0)
  {
    wasCrawling = false;
    rf24OutData[rf24OutDataCounter++] = Orders::requestBootState;
  }
  else if (!s1Value)
  {
    int joystickLength = sqrt(pow(joystickXValue - 512, 2) + pow(joystickYValue - 512, 2));

    if (s3Value != lastS3Value)
      gaitSyncBurst = 10;

    if (gaitSyncBurst > 0)
    {
      gaitSyncBurst--;
      rf24OutData[rf24OutDataCounter++] = Orders::requestActionGroup;
      rf24OutData[rf24OutDataCounter++] = (!s3Value) ? 3 : 1; // S3 ON = Wave gait (3), S3 OFF = Tripod gait (1)
    }
    else if (s2Value != lastS2Value)
    {
      wasCrawling = false;
      rf24OutData[rf24OutDataCounter++] = Orders::requestCrawl;
      rf24OutData[rf24OutDataCounter++] = 64;
      rf24OutData[rf24OutDataCounter++] = 64;
      rf24OutData[rf24OutDataCounter++] = 64;
    }
    else if (joystickLength > joystickIgnoredLength)
    {
      wasCrawling = true;
      rf24OutData[rf24OutDataCounter++] = Orders::requestCrawl;
      if (s2Value)
      {
        rf24OutData[rf24OutDataCounter++] = map(joystickXValue, 0, 1023, 60, -60) + 64;
        rf24OutData[rf24OutDataCounter++] = map(joystickYValue, 0, 1023, 60, -60) + 64;
        rf24OutData[rf24OutDataCounter++] = 0 + 64;
      }
      else
      {
        rf24OutData[rf24OutDataCounter++] = 0 + 64;
        rf24OutData[rf24OutDataCounter++] = map(joystickYValue, 0, 1023, 60, -60) + 64;
        rf24OutData[rf24OutDataCounter++] = map(joystickXValue, 0, 1023, -18, 18) + 64;
      }
    }
    else if (wasCrawling)
    {
      wasCrawling = false;
      rf24OutData[rf24OutDataCounter++] = Orders::requestCrawl;
      rf24OutData[rf24OutDataCounter++] = 64;
      rf24OutData[rf24OutDataCounter++] = 64;
      rf24OutData[rf24OutDataCounter++] = 64;
    }
    else if (singleClickTriggered)
      rf24OutData[rf24OutDataCounter++] = Orders::requestSwitchMode;
    else
    {
      if (abs(pot2Value - lastChangeBodyHeightValue) > potIgnoredLength)
      {
        rf24OutData[rf24OutDataCounter++] = Orders::requestChangeBodyHeight;
        rf24OutData[rf24OutDataCounter++] = map(pot2Value, 0, 1023, 0, 35) + 64;
        lastChangeBodyHeightValue = pot2Value;
      }
      else
      {
        rf24OutData[rf24OutDataCounter++] = Orders::requestEcho;
      }
    }
  }
  else if (!s2Value)
  {
    if (s3Value)
    {
      rf24OutData[rf24OutDataCounter++] = Orders::requestMoveBody;
      rf24OutData[rf24OutDataCounter++] = map(joystickXValue, 0, 1023, 30, -30) + 64;
      rf24OutData[rf24OutDataCounter++] = map(joystickYValue, 0, 1023, 30, -30) + 64;
      rf24OutData[rf24OutDataCounter++] = map(pot2Value, 0, 1023, 0, 45) + 64;
      lastMoveBodyJoystickXValue = joystickXValue;
      lastMoveBodyJoystickYValue = joystickYValue;
    }
    else
    {
      rf24OutData[rf24OutDataCounter++] = Orders::requestTwistBody;

      rf24OutData[rf24OutDataCounter++] = map(lastMoveBodyJoystickXValue, 0, 1023, 30, -30) + 64;
      rf24OutData[rf24OutDataCounter++] = map(lastMoveBodyJoystickYValue, 0, 1023, 30, -30) + 64;
      rf24OutData[rf24OutDataCounter++] = map(pot2Value, 0, 1023, 0, 45) + 64;

      float x = map(joystickYValue, 0, 1023, 10, -10);
      float y = map(joystickXValue, 0, 1023, -10, 10);
      float z = map(pot1Value, 0, 1023, 10, -10);

      rf24OutData[rf24OutDataCounter++] = x + 64;
      rf24OutData[rf24OutDataCounter++] = y + 64;
      rf24OutData[rf24OutDataCounter++] = z + 64;
    }
  }
  else if (!s3Value)
  {
    // S3 ON (with S1 OFF, S2 OFF) -> Interactive Climbing Mode:
    //   Pull stick BACK  -> rear legs face back, body shifts back, angle tail down & raise front 2 legs
    //   Push stick FWD   -> shift body forward, plant front 2 legs down, push forward & up
    //   Joystick click   -> smoothly re-center all 6 legs
    int yCmd = map(joystickYValue, 0, 1023, 60, -60);
    if (singleClickTriggered)
    {
      rf24OutData[rf24OutDataCounter++] = Orders::requestClimbPose;
      rf24OutData[rf24OutDataCounter++] = 64;
    }
    else if (yCmd < -20)
    {
      rf24OutData[rf24OutDataCounter++] = Orders::requestClimbPose;
      rf24OutData[rf24OutDataCounter++] = 64 - 1;
    }
    else if (yCmd > 20)
    {
      rf24OutData[rf24OutDataCounter++] = Orders::requestClimbPose;
      rf24OutData[rf24OutDataCounter++] = 64 + 1;
    }
    else
    {
      rf24OutData[rf24OutDataCounter++] = Orders::requestEcho;
    }
  }
  else
    rf24OutData[rf24OutDataCounter++] = Orders::requestEcho;

  lastJoystickZValue = joystickZValue;
  lastS2Value = s2Value;
  lastS3Value = s3Value;

  rf24OutData[rf24OutDataCounter++] = Orders::transEnd;

  unsigned long millisNow = lastRf24WriteMillis;
  while (millisNow - lastRf24WriteMillis < rf24WriteInterval)
    millisNow = millis();
  lastRf24WriteMillis = millisNow;

  if (rf24.isChipConnected())
  {
    if (!rf24ChipInitialized)
    {
      StartRF24();
      rf24ChipInitialized = true;
    }
    if (rf24.write(rf24OutData, rf24OutDataCounter))
    {
      digitalWrite(led3Pin, HIGH);
      lastRf24Connected = true;
//    Serial.print("OK: ");                         // For debugging.
//    Serial.print(millis() - lastRf24WriteMillis); // For debugging.
//    Serial.println("ms");                         // For debugging.
    }
    else
    {
      digitalWrite(led3Pin, LOW);
      lastRf24Connected = false;
//    Serial.print("                NG: ");         // For debugging.
//    Serial.print(millis() - lastRf24WriteMillis); // For debugging.
//    Serial.println("ms");                         // For debugging.
    }

    analogWrite(led1Pin, map(pot1Value, 0, 1023, 0, 255));
    analogWrite(led2Pin, map(pot2Value, 0, 1023, 0, 255));
  }
  else
  {
    if (millisNow % (rf24BlinkInterval * 2) < rf24BlinkInterval)
    {
      digitalWrite(led1Pin, LOW);
      digitalWrite(led2Pin, HIGH);
    }
    else
    {
      digitalWrite(led1Pin, HIGH);
      digitalWrite(led2Pin, LOW);
    }

    digitalWrite(led3Pin, LOW);
    lastRf24Connected = false;
    rf24ChipInitialized = false;
  }
}

void FNHRRemote::Set(byte byte0, byte byte1, byte byte2, byte byte3, byte byte4)
{
  rf24Address[0] = byte0;
  rf24Address[1] = byte1;
  rf24Address[2] = byte2;
  rf24Address[3] = byte3;
  rf24Address[4] = byte4;
}

void FNHRRemote::SetChannel(byte channel)
{
  channel = constrain(channel, 0, 125);
  rf24Channel = channel;
}

#endif
