#pragma once
#include <stdint.h>
#include <math.h>
#include <string.h>
namespace LedShow {
struct Rgb { uint8_t r,g,b; };
struct PixelSink { Rgb frame[16]; void clear(){memset(frame,0,sizeof(frame));} void show(){} void setPixelColor(uint16_t i,uint8_t r,uint8_t g,uint8_t b){if(i<16)frame[i]={r,g,b};} };
}

namespace WavePart {
using LedShow::PixelSink;
static PixelSink strip;
static const uint8_t LED_COUNT = 16;

static double BRIGHTNESS = 0.65;
static const double COUNT_SECONDS = 180.0 / 176.0; // 「1・2・3」で1カウント
static const double PART_COUNTS = 16.0;
static const double PART_SECONDS = PART_COUNTS * COUNT_SECONDS;
static const uint32_t FRAME_MS = 20;
static const double PI_VALUE = 3.14159265358979323846;

// 調整するならここ：色の幅と動く速さ。
static const double HUE_WIDTH = 55.0;        // 深紅335度〜純赤0度〜橙30度の豊かな赤系グラデーション
static const double COLOR_LAP_COUNTS = 8.0; // 8カウントで色の帯が1周
static const double START_HUE = 335.0;       // 色相範囲の下限（深紅）
static const double FADE_IN_COUNTS = 2.0;
static const double FADE_OUT_SECONDS = 0.35;

double waveMin(double a,double b){return a<b?a:b;}
double waveMax(double a,double b){return a>b?a:b;}
double waveClamp(double x){return waveMax(0.0,waveMin(1.0,x));}
double waveMod(double x,double n){return fmod(fmod(x,n)+n,n);}

uint8_t waveChannel(double n,double hue,double level){
  // 彩度100%・HSL明度50%。色を薄める白成分を加えない。
  const double k=waveMod(n+hue/30.0,12.0);
  const double value=.5-.5*waveMax(-1.0,waveMin(k-3.0,waveMin(9.0-k,1.0)));
  return static_cast<uint8_t>(floor(waveClamp(value*level)*255.0+.5));
}

void allOff(){strip.clear();strip.show();}

void renderWave(double elapsed){
  if(elapsed<0||elapsed>=PART_SECONDS){allOff();return;}
  const double b=elapsed/COUNT_SECONDS;
  double hues[LED_COUNT],levels[LED_COUNT];
  for(uint8_t i=0;i<LED_COUNT;++i){
    // 時間bによって色相も動く。明るさだけの変化にはしない。
    const double colorPhase=2*PI_VALUE*(i/static_cast<double>(LED_COUNT)-b/COLOR_LAP_COUNTS);
    hues[i]=START_HUE+HUE_WIDTH*(.5-.5*cos(colorPhase));
    const double movingWave=.15+.75*(.5+.5*cos(i/16.0*2*PI_VALUE-b*PI_VALUE/2));
    // 暗い状態から、順番にじんわり立ち上がる。
    const double p=waveClamp((b-i/15.0*.35)/(FADE_IN_COUNTS-.35));
    const double appear=p*p*(3-2*p);
    const double finish=waveClamp((PART_SECONDS-elapsed)/FADE_OUT_SECONDS);
    levels[i]=movingWave*appear*finish*BRIGHTNESS;
  }
  for(uint8_t i=0;i<LED_COUNT;++i){
    double level=levels[i],x=0,y=0,total=0;
    // 隣へ42%、その隣へ14%の余光を広げ、色もなじませる。
    for(int offset=-2;offset<=2;++offset){
      const uint8_t j=(i+offset+LED_COUNT)%LED_COUNT;
      const double spread=offset==0?1.0:(offset==1||offset==-1)?.42:.14;
      const double weight=levels[j]*spread;
      level=waveMax(level,weight);
      const double angle=hues[j]*PI_VALUE/180.0;
      x+=cos(angle)*weight;y+=sin(angle)*weight;total+=weight;
    }
    const double hue=total>0?waveMod(atan2(y,x)*180.0/PI_VALUE,360.0):hues[i];
    strip.setPixelColor(i,waveChannel(0,hue,level),waveChannel(8,hue,level),waveChannel(4,hue,level));
  }
  strip.show();
}


}

namespace HelixPart {
using LedShow::PixelSink;
static PixelSink strip;
static const uint8_t LED_COUNT = 16;

static double BRIGHTNESS = 0.65;
static const double COUNT_SECONDS = 180.0 / 176.0; // 「1・2・3」で1カウント
static const double PART_COUNTS = 16.0;
static const double PART_SECONDS = PART_COUNTS * COUNT_SECONDS;
static const uint32_t FRAME_MS = 20;
static const double PI_VALUE = 3.14159265358979323846;

// 前半は色の付いた三つの光が追いかける。後半は一粒ずつ点灯を足す。
static const double CHASE_COUNTS = 12.0;
static const double CHASE_LAP_COUNTS = 4.0;
static const double HUE_LOW = 0.0;    // 純赤〜橙赤の範囲（線形平均で0/360跨ぎしない範囲）
static const double HUE_HIGH = 22.0;
static const double RESET_DARK_SECONDS = 0.12;

double waveMin(double a,double b){return a<b?a:b;}
double waveMax(double a,double b){return a>b?a:b;}
double waveClamp(double x){return waveMax(0.0,waveMin(1.0,x));}
double waveMod(double x,double n){return fmod(fmod(x,n)+n,n);}

uint8_t waveChannel(double n,double hue,double level){
  // 彩度100%・HSL明度50%。色を薄める白成分を加えない。
  const double k=waveMod(n+hue/30.0,12.0);
  const double value=.5-.5*waveMax(-1.0,waveMin(k-3.0,waveMin(9.0-k,1.0)));
  return static_cast<uint8_t>(floor(waveClamp(value*level)*255.0+.5));
}

void allOff(){strip.clear();strip.show();}

void renderHelix(double elapsed){
  if(elapsed<0){allOff();return;}
  const double b=elapsed/COUNT_SECONDS;
  if(b>=CHASE_COUNTS){
    // 最後の4カウント：青白の帯と柔らかい先頭が回り、通った場所に光が残る。
    const double local=elapsed-CHASE_COUNTS*COUNT_SECONDS;
    const double active=waveMax(0,local-RESET_DARK_SECONDS);
    const double progress=waveClamp(active/(4*COUNT_SECONDS-RESET_DARK_SECONDS-.15));
    const double appear=waveClamp(active/.14),startFade=appear*appear*(3-2*appear);
    const double front=-1.5+19.0*progress;
    for(uint8_t i=0;i<LED_COUNT;++i){
      const double filled=1.0/(1.0+exp(-(front-i)*2.4));
      const double distance=i-front,halo=exp(-(distance*distance)/(2*1.25*1.25));
      const double level=BRIGHTNESS*startFade*waveMin(1.0,.76*filled+.30*halo);
      // 赤を基調に、細めの赤白い帯を1周回す。色をLED番号へ固定しない。
      const double palette=.5+.5*cos(2*PI_VALUE*(i/16.0-progress));
      const double white=palette*palette*palette*palette;
      strip.setPixelColor(i,
        static_cast<uint8_t>(floor(255*level+.5)),
        static_cast<uint8_t>(floor(255*level*(.08+.84*white)+.5)),
        static_cast<uint8_t>(floor(255*level*(.04+.81*white)+.5)));
    }
    strip.show();return;
  }
  double hues[LED_COUNT],levels[LED_COUNT];
  const double appear=waveClamp(elapsed/.45);
  const double exit=waveClamp((CHASE_COUNTS-b)/.18);
  for(uint8_t i=0;i<LED_COUNT;++i){
    double total=0,hueTotal=0,peak=0;
    for(uint8_t j=0;j<3;++j){
      const double head=waveMod(b*LED_COUNT/CHASE_LAP_COUNTS+j*LED_COUNT/3.0,LED_COUNT);
      const double d=waveMin(waveMod(i-head,16),waveMod(head-i,16));
      const double glow=exp(-(d*d)/(2*1.15*1.15));
      // 色は固定LEDではなく、移動する光の塊に付ける。
      const double headHue=waveMax(HUE_LOW,waveMin(HUE_HIGH,2+j*8+4*sin(b*PI_VALUE/6+j)));
      total+=glow;hueTotal+=glow*headHue;peak=waveMax(peak,glow);
    }
    hues[i]=total>0?hueTotal/total:0;
    levels[i]=(.065+.88*peak)*appear*exit*BRIGHTNESS;
  }
  for(uint8_t i=0;i<LED_COUNT;++i){
    double level=levels[i],hueSum=0,total=0;
    for(int offset=-2;offset<=2;++offset){
      const uint8_t j=(i+offset+LED_COUNT)%LED_COUNT;
      const double spread=offset==0?1.0:(offset==1||offset==-1)?.42:.14;
      const double weight=levels[j]*spread;
      level=waveMax(level,weight);hueSum+=hues[j]*weight;total+=weight;
    }
    const double hue=total>0?hueSum/total:hues[i];
    strip.setPixelColor(i,waveChannel(0,hue,level),waveChannel(8,hue,level),waveChannel(4,hue,level));
  }
  strip.show();
}


}

namespace MelodyPart {
using LedShow::PixelSink;
static PixelSink strip;
static const uint8_t LED_COUNT = 16;

static double BRIGHTNESS = 0.65;
static const double COUNT_SECONDS = 180.0 / 176.0; // 「1・2・3」で1カウント
static const double PART_COUNTS = 12.0;
static const double PART_SECONDS = PART_COUNTS * COUNT_SECONDS;
static const uint32_t FRAME_MS = 20;
static const double PI_VALUE = 3.14159265358979323846;

// よく鳴る音をリング全体へ分散。音程ごとの位置は再生中に変えない。
static const double BLUE_PEAK = 0.95;
struct MelodyNote { double time; uint8_t led; uint8_t midi; }; // LEDは0始まり
static const MelodyNote notes[] = {
  {0, 8, 76},
  {0.0894909090909053, 8, 76},
  {0.618290909090909, 0, 72},
  {0.787890909090905, 8, 76},
  {0.947590909090906, 4, 78},
  {1.47639090909091, 0, 72},
  {1.64599090909091, 12, 74},
  {1.80559090909091, 4, 78},
  {1.99519090909091, 2, 79},
  {2.50399090909091, 0, 72},
  {3.18249090909091, 14, 84},
  {3.34209090909091, 6, 83},
  {3.52169090909091, 2, 79},
  {3.68139090909091, 12, 74},
  {4.02059090909091, 8, 76},
  {4.18019090909091, 8, 76},
  {4.72899090909091, 0, 72},
  {4.87859090909091, 8, 76},
  {5.03829090909091, 4, 78},
  {5.57699090909091, 0, 72},
  {5.73669090909091, 12, 74},
  {5.89629090909091, 4, 78},
  {6.0958909090909, 2, 79},
  {6.27549090909091, 8, 76},
  {7.60239090909091, 14, 84},
  {7.77209090909091, 6, 83},
  {7.95159090909091, 2, 79},
  {8.10129090909091, 8, 76},
  {8.28089090909091, 8, 76},
  {8.81969090909091, 0, 72},
  {8.96929090909091, 8, 76},
  {9.12899090909091, 4, 78},
  {9.66769090909091, 0, 72},
  {9.81739090909091, 12, 74},
  {9.98699090909091, 4, 78},
  {10.1565909090909, 2, 79},
  {10.4858909090909, 0, 72},
  {11.3438909090909, 10, 81},
  {11.5234909090909, 2, 79},
  {11.8726909090909, 12, 74},
  {12.0223909090909, 4, 78},
  {12.2318909090909, 12, 74},
};
static const uint8_t NOTE_COUNT=sizeof(notes)/sizeof(notes[0]);

double waveMin(double a,double b){return a<b?a:b;}
double waveMax(double a,double b){return a>b?a:b;}
double waveClamp(double x){return waveMax(0.0,waveMin(1.0,x));}
double waveMod(double x,double n){return fmod(fmod(x,n)+n,n);}

uint8_t waveChannel(double n,double hue,double level){
  // 彩度100%・HSL明度50%。色を薄める白成分を加えない。
  const double k=waveMod(n+hue/30.0,12.0);
  const double value=.5-.5*waveMax(-1.0,waveMin(k-3.0,waveMin(9.0-k,1.0)));
  return static_cast<uint8_t>(floor(waveClamp(value*level)*255.0+.5));
}

void allOff(){strip.clear();strip.show();}

void renderMelody(double elapsed){
  if(elapsed<0||elapsed>=PART_SECONDS){allOff();return;}
  const double local=elapsed/COUNT_SECONDS;
  // 削除した音は復活させない。4・8・12カウントは余韻も含めて全消灯。
  const bool noNotes=(local>=3&&local<4)||(local>=7&&local<8)||(local>=11&&local<12);
  // 消灯を挟んだら、その前に始まった音の余韻を復活させない。
  const double resetTime=local>=8?8*COUNT_SECONDS:local>=4?4*COUNT_SECONDS:0;
  double blue[LED_COUNT]={0};
  if(!noNotes)for(uint8_t n=0;n<NOTE_COUNT;++n){
    if(notes[n].time<resetTime)continue;
    const double age=elapsed-notes[n].time;
    if(age>=0&&age<3.0){
      for(int offset=-2;offset<=2;++offset){
        const uint8_t ring=(notes[n].led+offset+LED_COUNT)%LED_COUNT;
        const int distance=offset<0?-offset:offset;
        const double gain=distance==0?1.0:distance==1?.62:.23;
        const double attack=distance==0?.035:distance==1?.065:.10;
        const double decay=distance==0?.45:distance==1?.70:1.00;
        const double end=waveClamp((3.0-age)/.8);
        const double softEnd=end*end*(3-2*end);
        const double amount=gain*waveClamp((1-exp(-age/attack))*exp(-age/decay)*1.65)*softEnd;
        blue[ring]=waveMax(blue[ring],amount);
      }
    }
  }
  // 完全消灯カウントの前に余韻を滑らかに落とし、境目で切らない。
  double release=1.0;
  for(uint8_t boundary=3;boundary<=11;boundary+=4){
    const double remaining=boundary*COUNT_SECONDS-elapsed;
    if(remaining>=0&&remaining<.40){
      const double p=waveClamp(remaining/.40);
      release=waveMin(release,p*p*(3-2*p));
    }
  }
  for(uint8_t i=0;i<LED_COUNT;++i){
    const double amount=blue[i]*release;
    const double r=BLUE_PEAK*amount,g=.06*BLUE_PEAK*amount,b=0;
    strip.setPixelColor(i,
      static_cast<uint8_t>(floor(255*BRIGHTNESS*r+.5)),
      static_cast<uint8_t>(floor(255*BRIGHTNESS*g+.5)),
      static_cast<uint8_t>(floor(255*BRIGHTNESS*b+.5)));
  }
  strip.show();
}


}

namespace ChorusPart {
using LedShow::PixelSink;
static PixelSink strip;
static const uint8_t LED_COUNT = 16;

static double BRIGHTNESS = 0.65;
static const double COUNT_SECONDS = 180.0 / 176.0; // 「1・2・3」で1カウント
static const double PART_COUNTS = 16.0;
static const double PART_SECONDS = PART_COUNTS * COUNT_SECONDS;
static const uint32_t FRAME_MS = 20;
static const double PI_VALUE = 3.14159265358979323846;

// 虹色は流し続け、明るい波は両側へ開いて反対側で合流・戻る。
static const double COLOR_LAP_COUNTS = 8.0;
static const double SURGE_CYCLE_COUNTS = 4.0;
static const double HALO_WIDTH = 1.35;

double waveMin(double a,double b){return a<b?a:b;}
double waveMax(double a,double b){return a>b?a:b;}
double waveClamp(double x){return waveMax(0.0,waveMin(1.0,x));}
double waveMod(double x,double n){return fmod(fmod(x,n)+n,n);}

uint8_t waveChannel(double n,double hue,double level){
  // 彩度100%・HSL明度50%。色を薄める白成分を加えない。
  const double k=waveMod(n+hue/30.0,12.0);
  const double value=.5-.5*waveMax(-1.0,waveMin(k-3.0,waveMin(9.0-k,1.0)));
  return static_cast<uint8_t>(floor(waveClamp(value*level)*255.0+.5));
}

void allOff(){strip.clear();strip.show();}

void renderChorus(double elapsed){
  if(elapsed<0||elapsed>=PART_SECONDS){allOff();return;}
  const double b=elapsed/COUNT_SECONDS;
  // 0→8→0の距離を滑らかに往復。カウントごとの一斉点滅は重ねない。
  const double radius=4.0-4.0*cos(2*PI_VALUE*b/SURGE_CYCLE_COUNTS);
  const double enter=waveClamp(elapsed/.18),exit=waveClamp((PART_SECONDS-elapsed)/.35);
  const double envelope=enter*enter*(3-2*enter)*exit*exit*(3-2*exit);
  for(uint8_t i=0;i<LED_COUNT;++i){
    const double distance=waveMin(static_cast<double>(i),16.0-i);
    const double delta=distance-radius;
    const double swell=exp(-(delta*delta)/(2*HALO_WIDTH*HALO_WIDTH));
    const double level=BRIGHTNESS*(.30+.68*swell)*envelope;
    // 赤・橙・黄・緑・青・紫を一度に配置。色の帯が独立して移動する。
    const double hue=waveMod(10+i*360.0/LED_COUNT-b*360.0/COLOR_LAP_COUNTS,360.0);
    strip.setPixelColor(i,waveChannel(0,hue,level),waveChannel(8,hue,level),waveChannel(4,hue,level));
  }
  strip.show();
}


}

namespace EndingPart {
using LedShow::PixelSink;
static PixelSink strip;
static const uint8_t LED_COUNT = 16;

static double BRIGHTNESS = 0.65;
static const double COUNT_SECONDS = 180.0 / 176.0; // 「1・2・3」で1カウント
static const double MUSIC_START_SECONDS = .336 + 96 * COUNT_SECONDS;
static const double MUSIC_END_SECONDS = 121.032018;
static const double PART_SECONDS = MUSIC_END_SECONDS - MUSIC_START_SECONDS;
static const uint32_t FRAME_MS = 20;
static const double PI_VALUE = 3.14159265358979323846;

// 後でまとめるときも、この区間の曲上の時刻は変えない。
static const double LAP_COUNTS = 4.0;
static const double FINAL_FADE_SECONDS = 4.0;
static const double FINAL_DARK_SECONDS = 1.0;

double waveMin(double a,double b){return a<b?a:b;}
double waveMax(double a,double b){return a>b?a:b;}
double waveClamp(double x){return waveMax(0.0,waveMin(1.0,x));}
double waveMod(double x,double n){return fmod(fmod(x,n)+n,n);}

uint8_t waveChannel(double n,double hue,double level){
  // 彩度100%・HSL明度50%。色を薄める白成分を加えない。
  const double k=waveMod(n+hue/30.0,12.0);
  const double value=.5-.5*waveMax(-1.0,waveMin(k-3.0,waveMin(9.0-k,1.0)));
  return static_cast<uint8_t>(floor(waveClamp(value*level)*255.0+.5));
}

void allOff(){strip.clear();strip.show();}

void renderEnding(double elapsed){
  const double darkAt=PART_SECONDS-FINAL_DARK_SECONDS;
  if(elapsed<0||elapsed>=darkAt){allOff();return;}
  const double b=elapsed/COUNT_SECONDS,head=waveMod(b*LED_COUNT/LAP_COUNTS,LED_COUNT);
  const double whiteHead=waveMod(head+4,LED_COUNT),other=waveMod(head+8,LED_COUNT);
  const double in=waveClamp(elapsed/.30),out=waveClamp((darkAt-elapsed)/FINAL_FADE_SECONDS);
  const double envelope=in*in*(3-2*in)*out*out*(3-2*out);
  for(uint8_t i=0;i<LED_COUNT;++i){
    const double da=waveMin(waveMod(i-head,16),waveMod(head-i,16));
    const double db=waveMin(waveMod(i-other,16),waveMod(other-i,16));
    const double dw=waveMin(waveMod(i-whiteHead,16),waveMod(whiteHead-i,16));
    const double glowA=exp(-(da*da)/(2*1.5*1.5)),glowB=exp(-(db*db)/(2*1.5*1.5));
    const double white=exp(-(dw*dw)/(2*.85*.85));
    const double level=BRIGHTNESS*(.18+.78*waveMax(glowA,waveMax(glowB,.9*white)))*envelope;
    const double hue=355+20*sin(2*PI_VALUE*(i/16.0-b/LAP_COUNTS));
    const double r=waveChannel(0,hue,level)*(1-white)+255*level*white;
    const double g=waveChannel(8,hue,level)*(1-white)+255*level*white;
    const double blue=waveChannel(4,hue,level)*(1-white)+255*level*white;
    strip.setPixelColor(i,static_cast<uint8_t>(floor(r+.5)),static_cast<uint8_t>(floor(g+.5)),static_cast<uint8_t>(floor(blue+.5)));
  }
  strip.show();
}


}
