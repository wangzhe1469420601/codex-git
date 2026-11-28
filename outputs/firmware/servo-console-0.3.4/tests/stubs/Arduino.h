#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <string>
#include <deque>
#include <vector>
inline uint32_t fake_clock=0;
inline uint32_t millis(){return fake_clock;}
inline void delay(unsigned value){fake_clock+=value;}
constexpr int LOW=0,HIGH=1,OUTPUT=1,SERIAL_8N1=0;
inline void digitalWrite(int,int){}
inline void pinMode(int,int){}
inline int ledcSetup(int,int,int){return 1;}
inline void ledcAttachPin(int,int){}
inline void ledcWrite(int,int){}
struct FakeSerial {
  std::deque<uint8_t> incoming;
  std::vector<uint8_t> sent;
  void begin(int,int=0,int=0,int=0){}
  int available(){return int(incoming.size());}
  int read(){if(incoming.empty())return -1;auto value=incoming.front();incoming.pop_front();return value;}
  size_t write(uint8_t value){sent.push_back(value);return 1;}
  size_t write(const uint8_t* data,size_t size){sent.insert(sent.end(),data,data+size);return size;}
  void println(){write('\n');}
};
inline FakeSerial Serial,Serial1;
