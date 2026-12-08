#pragma once
#include "main.h"

// Both linker scripts reserve the last 128 KiB sector. No erase during use.
constexpr unsigned homeCalibrationWords=128U*1024U/sizeof(uint32_t);
extern "C" volatile uint32_t ctht_flash_words[homeCalibrationWords];

namespace HomeCalibration {
struct Profile {
  uint8_t verified=0;
  uint8_t activeHigh=0;
};

// One append per changed profile. Tag identifies the PC10/11/12 layout and
// format; a word and its complement reject partial programming on power loss.
inline uint32_t encode(Profile profile) {
  const uint16_t data=static_cast<uint16_t>(0xc740U | (profile.activeHigh<<3) | profile.verified);
  return (static_cast<uint32_t>(data)<<16) | static_cast<uint16_t>(~data);
}
inline Profile decode(uint32_t word) {
  const auto data=static_cast<uint16_t>(word>>16);
  if((data&0xffc0U)!=0xc740U || static_cast<uint16_t>(word)!=static_cast<uint16_t>(~data))
    return {};
  Profile profile{static_cast<uint8_t>(data&7U),static_cast<uint8_t>((data>>3)&7U)};
  if(profile.activeHigh & ~profile.verified) return {};
  return profile;
}
class Log {
public:
  Profile load() {
    next_=0;
    while(next_<homeCalibrationWords && ctht_flash_words[next_]!=UINT32_MAX) ++next_;
    return next_?decode(ctht_flash_words[next_-1]):Profile{};
  }
  bool save(Profile profile) {
    const uint32_t word=encode(profile);
    if(next_ && ctht_flash_words[next_-1]==word) return true;
    if(!next_ && !profile.verified) return true;
    if(next_==homeCalibrationWords || HAL_FLASH_Unlock()!=HAL_OK) return false;
    volatile uint32_t *slot=&ctht_flash_words[next_];
    const auto status=HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,reinterpret_cast<uintptr_t>(slot),word);
    const auto locked=HAL_FLASH_Lock();
    FLASH_FlushCaches();
    const uint32_t actual=*slot;
    if(actual!=UINT32_MAX) ++next_; // Never reprogram a torn word.
    return status==HAL_OK && locked==HAL_OK && actual==word;
  }
private:
  unsigned next_=0;
};
}
