#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define A4 18
#define A5 19
#define A6 20
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
typedef const char __FlashStringHelper;
#define F(x) (x)
#define constrain(a,lo,hi) ((a)<(lo)?(lo):((a)>(hi)?(hi):(a)))
#define min(a,b) ((a)<(b)?(a):(b))
#define max(a,b) ((a)>(b)?(a):(b))
extern int simRead(int pin); extern unsigned long simUs; extern int pwmv[20]; extern int dirv[20];
inline int analogRead(uint8_t p){return simRead(p);} inline void analogWrite(uint8_t p,int v){pwmv[p]=v;}
inline void digitalWrite(uint8_t p,uint8_t v){dirv[p]=v;} inline void pinMode(uint8_t,uint8_t){}
inline unsigned long micros(){simUs+=50;return simUs;} inline unsigned long millis(){return micros()/1000;}
inline void delay(unsigned long ms){simUs+=ms*1000;}
struct SerialT{ std::string in; void begin(long){} int available(){return in.size();} int read(){int c=in[0];in.erase(0,1);return c;}
 template<class T> void print(T){} template<class T> void println(T){} void print(float,int){} void println(float,int){} void println(){} };
extern SerialT Serial;
void setup(); void loop();
