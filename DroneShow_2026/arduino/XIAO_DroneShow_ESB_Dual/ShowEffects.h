#pragma once
#include "OpeningAndRhythm.h"
#include "ApprovedParts.h"

// Unified music clock. No flight-controller or music-player commands.
namespace LedShow {
static const uint8_t kLedCount=16;
static const double kDuration=121.032018;
static const double kCountOrigin=.336;
static const double kCountSeconds=180.0/176.0;
static const double kLedStart=kCountOrigin+8*kCountSeconds;
inline void copyPart(const PixelSink &sink,Rgb result[kLedCount]) {
  for(uint8_t i=0;i<kLedCount;++i)result[i]=sink.frame[i];
}
inline void renderFrame(double time,Rgb result[kLedCount],double brightness=.65) {
  if(!isfinite(time)||!isfinite(brightness)||time<0||time>=kDuration){for(uint8_t i=0;i<kLedCount;++i)result[i]={0,0,0};return;}
  brightness=brightness<0?0:brightness>1?1:brightness;
  if(time<kCountOrigin+16*kCountSeconds || (time>=kCountOrigin+60*kCountSeconds && time<kCountOrigin+80*kCountSeconds)) {
    ApprovedReference::LedShow::Rgb original[kLedCount];
    ApprovedReference::LedShow::renderFrame(time,original,brightness);
    for(uint8_t i=0;i<kLedCount;++i)result[i]={original[i].r,original[i].g,original[i].b};
  } else if(time<kCountOrigin+32*kCountSeconds) {
    WavePart::BRIGHTNESS=brightness;WavePart::renderWave(time-(kCountOrigin+16*kCountSeconds));copyPart(WavePart::strip,result);
  } else if(time<kCountOrigin+48*kCountSeconds) {
    HelixPart::BRIGHTNESS=brightness;HelixPart::renderHelix(time-(kCountOrigin+32*kCountSeconds));copyPart(HelixPart::strip,result);
  } else if(time<kCountOrigin+60*kCountSeconds) {
    MelodyPart::BRIGHTNESS=brightness;MelodyPart::renderMelody(time-(kCountOrigin+48*kCountSeconds));copyPart(MelodyPart::strip,result);
  } else if(time<kCountOrigin+96*kCountSeconds) {
    ChorusPart::BRIGHTNESS=brightness;ChorusPart::renderChorus(time-(kCountOrigin+80*kCountSeconds));copyPart(ChorusPart::strip,result);
  } else {
    EndingPart::BRIGHTNESS=brightness;EndingPart::renderEnding(time-(kCountOrigin+96*kCountSeconds));copyPart(EndingPart::strip,result);
  }
}
inline Rgb rgb(double time,uint8_t i,double brightness=.65){if(i>=kLedCount)return {0,0,0};Rgb frame[kLedCount];renderFrame(time,frame,brightness);return frame[i];}
}
