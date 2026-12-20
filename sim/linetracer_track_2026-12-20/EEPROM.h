#pragma once
#include <string.h>
struct EEPROMClass { unsigned char m[1024]; EEPROMClass(){memset(m,0xFF,sizeof m);}
 template<class T> void put(int a,const T&v){memcpy(m+a,&v,sizeof v);} template<class T> void get(int a,T&v){memcpy(&v,m+a,sizeof v);} };
static EEPROMClass EEPROM;
