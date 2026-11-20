#pragma once
#include <stdint.h>
#include <math.h>
// Approved opening, blue bloom and colorful rhythm retained unchanged.
namespace ApprovedReference {

// User-edited melody events. LED indices are zero based. Do not re-extract.
namespace LedShow {
struct Note { double time; uint8_t led; };
static const Note kNotes[] = {
  {49.4269090909091, 4},
  {49.5164, 4},
  {50.0452, 0},
  {50.2148, 4},
  {50.3745, 6},
  {50.9033, 0},
  {51.0729, 2},
  {51.2325, 6},
  {51.4221, 7},
  {51.9309, 0},
  {52.6094, 12},
  {52.769, 11},
  {52.9486, 7},
  {53.1083, 2},
  {53.4475, 4},
  {53.6071, 4},
  {54.1559, 0},
  {54.3055, 4},
  {54.4652, 6},
  {55.0039, 0},
  {55.1636, 2},
  {55.3232, 6},
  {55.5228, 7},
  {55.7024, 4},
  {57.0293, 12},
  {57.199, 11},
  {57.3785, 7},
  {57.5282, 4},
  {57.7078, 4},
  {58.2466, 0},
  {58.3962, 4},
  {58.5559, 6},
  {59.0946, 0},
  {59.2443, 2},
  {59.4139, 6},
  {59.5835, 7},
  {59.9128, 0},
  {60.7708, 9},
  {60.9504, 7},
  {61.2996, 2},
  {61.4493, 6},
  {61.6588, 2},
};
static const uint8_t kNoteCount = sizeof(kNotes)/sizeof(kNotes[0]);
}

// Standalone LED effects. All times are seconds from the start of the music.
namespace LedShow {
static const uint8_t kLedCount = 16;
static const double kDuration = 121.032018;
static const double kCountOrigin = 0.336;
static const double kCountSeconds = 180.0 / 176.0;
static const double kLedStart = kCountOrigin + 8.0 * kCountSeconds;
static const double kPi = 3.14159265358979323846;
struct Sample { double hue, saturation, lightness, level; };
struct Rgb { uint8_t r, g, b; };
struct Cue { double count; uint8_t kind; double h1, h2; };
enum Effect { OFF, PIANO, WAVE, TRIPLE, MELODY, BLOOM, RHYTHM, PETALS, BREATHE, SWING, FINALE };
static const Cue cues[] = {
  {0,OFF,210,220}, {8,PIANO,205,225}, {16,WAVE,190,310},
  {32,TRIPLE,185,215}, {48,MELODY,210,210}, {60,BLOOM,215,215},
  {64,RHYTHM,215,215}, {80,PETALS,310,40}, {88,BREATHE,285,320},
  {92,SWING,190,310}, {100,WAVE,305,40}, {108,FINALE,35,310}
};
inline double lo(double a, double b) { return a < b ? a : b; }
inline double hi(double a, double b) { return a > b ? a : b; }
inline double clamp01(double x) { return hi(0.0, lo(1.0, x)); }
inline double mod(double x, double n) { return fmod(fmod(x,n)+n,n); }
inline double distance(double a, double b) { return lo(mod(a-b,16), mod(b-a,16)); }
inline double squareValue(double x) { return x*x; }

inline Sample sampleRaw(double time, uint8_t i, double brightness=0.65) {
  if (i >= kLedCount || !isfinite(time) || !isfinite(brightness)) return {0,0,0,0};
  const double count=hi(0,(time-kCountOrigin)/kCountSeconds);
  const uint8_t cueCount=sizeof(cues)/sizeof(cues[0]);
  uint8_t k=0;
  while(k+1<cueCount && count>=cues[k+1].count) ++k;
  const Cue &c=cues[k];
  const double b=count-c.count;
  const double sub=.5+.5*cos(6*kPi*b);
  double v=.15, h=c.h1;
  switch(c.kind) {
    case OFF: v=0;h=215;break;
    case RHYTHM: {
      const double beat=b<.12 ? 1 : squareValue(.5+.5*cos(2*kPi*b));
      const double core=mod(b*4,16), relative=mod(i-core+8,16)-8;
      const double halo=exp(-squareValue(relative)/(2*1.55*1.55));
      h=215+b*12+relative*360/16;
      v=(.40+.60*halo)*(.76+.24*beat);
      break;
    }
    case BLOOM: {
      const double p=clamp01(b/4), release=clamp01((b-3.78)/.22);
      h=0;v=(.015+.885*p*p*(3-2*p))*(1-.88*release*release*(3-2*release));
      break;
    }
    case MELODY: {
      const double local=(time-49.42690909090909)/kCountSeconds;
      const bool dark=(local>=3&&local<4)||(local>=7&&local<8)||(local>=11&&local<12);
      v=0;h=210;
      if(!dark) for(uint8_t n=0;n<kNoteCount;++n) {
        if(kNotes[n].led!=i) continue;
        const double age=time-kNotes[n].time;
        if(age>=0&&age<1.2) v=hi(v,(1-exp(-age/.065))*exp(-age/.40)*1.3);
      }
      break;
    }
    case PIANO: {
      const double elapsed=hi(0,time-kLedStart), travel=elapsed/kCountSeconds*4, head=mod(travel,16);
      const double behind=mod(head-i,16), age=behind*kCountSeconds/4;
      const double particle=.88*exp(-squareValue(distance(i,head))/1.8);
      const double tail=behind<=travel+.00001 ? .48*(1-exp(-age/.18))*exp(-age/1.15) : 0;
      const double blend=clamp01((count-16)/2), emerge=blend*blend*(3-2*blend);
      const double second=mod(head+8,16), age2=mod(second-i,16)*kCountSeconds/4;
      v=(1-exp(-elapsed/1.15))*(.08+particle+tail)+emerge*(.88*exp(-squareValue(distance(i,second))/1.8)+.48*(1-exp(-age2/.18))*exp(-age2/1.15));
      h=340+lo(1,age/1.5)*50*(1-emerge);
      break;
    }
    case WAVE: {
      v=.15+.75*(.5+.5*cos(i/16.0*2*kPi-b*kPi/2));h=c.h1+(c.h2-c.h1)*i/15.0;
      if(c.count==16) { const double p=clamp01((b-i/15.0*.35)/1.65);v*=p*p*(3-2*p); }
      break;
    }
    case TRIPLE: case FINALE: {
      double peak=0;
      for(uint8_t j=0;j<3;++j) peak=hi(peak,exp(-squareValue(distance(i,b*(c.kind==FINALE?3:2)+16.0*j/3))/2));
      v=.15+.7*peak+.12*sub;
      const double cold[3]={185,215,250}, warm[3]={c.h1,c.h2,45};
      h=(c.kind==TRIPLE?cold:warm)[i%3];
      break;
    }
    case PETALS: v=.12+.8*(.5+.5*cos((i/4-b)*kPi/2));h=c.h1+(c.h2-c.h1)*(i/4)/3.0;break;
    case BREATHE: v=.12+.5*(.5-.5*cos(kPi*b));h+=i*2;break;
    case SWING: {
      const double x=.5+.5*sin(kPi*b);v=.15+.7*(i<8?x:1-x);h=i<8?c.h1:c.h2;break;
    }
  }
  const double since=time-(kCountOrigin+15*kCountSeconds), until=(kCountOrigin+16*kCountSeconds)-time;
  const double white=since<0?0:(1-exp(-since/.065))*exp(-since/.52)*1.48;
  const double fade=clamp01(until/.38);
  const double w=lo(1,(since>=0&&until>.22)?white*fade*lo(1,(until-.22)/.20):0);
  if(since>=0&&until>0) v=until<=.22?0:v*exp(-since/.065);
  v=v*(1-w)+.94*w;
  v*=clamp01((kDuration-time)/.65);
  if(time>=kDuration) v=0;
  // Pure saturated colors; mix white only for the intentional chime/melody.
  const double saturation=c.kind==MELODY?0:100*(1-w);
  const double lightness=c.kind==MELODY?96:50+42*w;
  return {mod(h,360),saturation,lightness,clamp01(v)*clamp01(brightness)};
}

inline Sample surround(const Sample raw[kLedCount], uint8_t i) {
  const Sample &center=raw[i];
  double level=center.level,x=0,y=0,total=0,saturation=0,lightness=0;
  for(int offset=-2;offset<=2;++offset) {
    const Sample &source=raw[(i+offset+16)%16];
    const double spread=offset==0?1:(offset==1||offset==-1)?.42:.14;
    const double weight=source.level*spread,angle=source.hue*kPi/180;
    level=hi(level,weight);x+=cos(angle)*weight;y+=sin(angle)*weight;
    saturation+=source.saturation*weight;lightness+=source.lightness*weight;total+=weight;
  }
  if(total<=0) return center;
  return {mod(atan2(y,x)*180/kPi,360),saturation/total,lightness/total,level};
}
inline Sample sample(double time, uint8_t i, double brightness=0.65) {
  if(i>=kLedCount) return {0,0,0,0};
  Sample raw[kLedCount];
  for(uint8_t j=0;j<kLedCount;++j) raw[j]=sampleRaw(time,j,brightness);
  return surround(raw,i);
}
inline uint8_t channel(double n, const Sample &s) {
  const double l=s.lightness/100, a=s.saturation/100*lo(l,1-l), k=mod(n+s.hue/30,12);
  const double value=l-a*hi(-1,lo(k-3,lo(9-k,1)));
  return static_cast<uint8_t>(floor(clamp01(value*s.level)*255+.5));
}
inline Rgb rgb(double time, uint8_t i, double brightness=0.65) {
  const Sample s=sample(time,i,brightness);
  return {channel(0,s),channel(8,s),channel(4,s)};
}
inline void renderFrame(double time, Rgb result[kLedCount], double brightness=0.65) {
  Sample raw[kLedCount];
  for(uint8_t i=0;i<kLedCount;++i) raw[i]=sampleRaw(time,i,brightness);
  for(uint8_t i=0;i<kLedCount;++i) {
    const Sample s=surround(raw,i);
    result[i]={channel(0,s),channel(8,s),channel(4,s)};
  }
}
} // namespace LedShow

}
