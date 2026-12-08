/*
 * Combined PPG + two-channel piezo acquisition for Raspberry Pi display.
 *
 * Retains the PPG filter chain from ppg_final_code.ino and the piezo
 * Butterworth filters/reference subtraction from sketch_oct6a.ino.
 *
 * PPG A: MAX3010x-compatible sensor, I2C GPIO 21/22
 * PPG B: MAX3010x-compatible sensor, I2C GPIO 17/16
 * Piezo main/reference: MCP6004 conditioned outputs to GPIO34/GPIO35.
 * Both analog outputs must be biased near 1.65 V. Do not connect a bare
 * piezo disc directly to an ESP32 ADC input.
 *
 * Serial at 115200 baud, one line every 40 ms while running:
 *
 * DATA,time,IR_A,PPG_A,contact_A,AC_RMS_A,PI_A,IR_B,PPG_B,contact_B,
 * AC_RMS_B,PI_B,piezo_clean,piezo_RMS,piezo_P2P
 * Pi commands (newline terminated): START and RESTART.
 * Acquisition is paused until START.
 */
#include <Arduino.h>
#include <Wire.h>
#include "MAX30105.h"
#include <math.h>
#include <string.h>

// PPG hardware and processing settings (preserved from the working sketch).
#define SDA_PIN 21
#define SCL_PIN 22
#define PPG_B_SDA_PIN 17
#define PPG_B_SCL_PIN 16
constexpr uint32_t CONTACT_THRESHOLD = 30000UL;
constexpr uint32_t PLOT_INTERVAL_MS = 40;
constexpr uint32_t SIGNAL_HOLD_MS = 160;
const double NOMINAL_DT = 0.040;
const double HP_CUTOFF_HZ = 0.8;
const double LP_CUTOFF_HZ = 5.0;
const double HP_TAU = 1.0 / (2.0 * PI * HP_CUTOFF_HZ);
const double LP_TAU = 1.0 / (2.0 * PI * LP_CUTOFF_HZ);
const double ENVELOPE_TAU_S = 1.5;
const double DISPLAY_BASELINE_TAU_S = 2.0;
const double PPG_POLARITY = -1.0;

MAX30105 sensorA;
MAX30105 sensorB;
TwoWire PPGWireB = TwoWire(1);

struct ChannelFilter {

  double dcBaseline, lowPass, amplitudeEnvelope, displayBaseline;
  double moving[2];
  uint8_t movingIndex, movingCount;
  double acSumSq;
  uint16_t acCount;
  float acRms, perfusionIndex;
  bool initialized;
};
ChannelFilter filterA = {}, filterB = {};
uint32_t lastSampleMsA = 0, lastSampleMsB = 0, lastPlotMs = 0;
uint32_t rawValueA = 0, rawValueB = 0, lastGoodMsA = 0, lastGoodMsB = 0;
double plotValueA = 0.0, plotValueB = 0.0;

// Piezo settings and processing from sketch_oct6a.ino.
constexpr uint8_t PIEZO_MAIN_PIN = 34, PIEZO_REF_PIN = 35;
constexpr uint32_t PIEZO_SAMPLE_US = 1000;
constexpr float PIEZO_SAMPLE_HZ = 1000.0f;
constexpr uint8_t PIEZO_OVERSAMPLE = 4;
constexpr float PIEZO_HP_HZ = 0.5f, PIEZO_LP_HZ = 4.0f;
constexpr float PIEZO_REF_GAIN_LIMIT = 3.0f;
enum FilterType : uint8_t { FILTER_LP, FILTER_HP };
struct Biquad { double b0, b1, b2, a1, a2, z1, z2; };
Biquad piezoHighPass[2][2], piezoLowPass[2][2];
double piezoBaseline[2] = {2048.0, 2048.0};
float medianOld[2] = {0.0f, 0.0f}, medianNew[2] = {0.0f, 0.0f};
uint8_t medianWarmup[2] = {0, 0};
float piezoRefGain = 1.0f;
uint32_t nextPiezoSampleUs = 0;
float piezoMain = 0.0f, piezoRef = 0.0f, piezoClean = 0.0f;
double piezoRmsSumSq = 0.0;
uint16_t piezoRmsCount = 0;
float piezoRms = 0.0f;
float piezoP2P = 0.0f, piezoWindowMin = 0.0f, piezoWindowMax = 0.0f;
uint16_t piezoWindowCount = 0;
bool acquisitionRunning = false;
char commandLine[20];
uint8_t commandLength = 0;

void resetChannel(ChannelFilter &f) {
  f = {};
  f.amplitudeEnvelope = 1.0;
}

double processChannel(ChannelFilter &f, double raw, double dt) {
  if (dt < 0.005 || dt > 0.20) dt = NOMINAL_DT;
  const double alphaHP = dt / (HP_TAU + dt);
  const double alphaLP = dt / (LP_TAU + dt);
  const double alphaEnvelope = dt / (ENVELOPE_TAU_S + dt);
  const double alphaDisplayBaseline = dt / (DISPLAY_BASELINE_TAU_S + dt);

  if (!f.initialized) {
     f.dcBaseline = raw; f.lowPass = 0.0; f.amplitudeEnvelope = 1.0;
     f.displayBaseline = 0.0; f.initialized = true;
  }
  f.dcBaseline += alphaHP * (raw - f.dcBaseline);
  const double highPass = raw - f.dcBaseline;
  f.lowPass += alphaLP * (highPass - f.lowPass);
  f.acSumSq += f.lowPass * f.lowPass;
  if (++f.acCount >= 100) {
     f.acRms = sqrt(f.acSumSq / f.acCount);
     f.perfusionIndex = f.dcBaseline > 0.0 ? 100.0f * f.acRms / f.dcBaseline : 0.0f;
     f.acSumSq = 0.0;
     f.acCount = 0;
  }
  f.amplitudeEnvelope += alphaEnvelope * (fabs(f.lowPass) - f.amplitudeEnvelope);
  double normalized = PPG_POLARITY * f.lowPass / fmax(2.0 * f.amplitudeEnvelope, 1.0);
  normalized = constrain(normalized, -1.5, 1.5);
  f.displayBaseline += alphaDisplayBaseline * (normalized - f.displayBaseline);
  const double centered = (normalized - f.displayBaseline) * 1000.0;
  f.moving[f.movingIndex] = centered;
  f.movingIndex = (f.movingIndex + 1) % 2;
  if (f.movingCount < 2) f.movingCount++;
  double average = 0.0;
  for (uint8_t i = 0; i < f.movingCount; ++i) average += f.moving[i];
  return average / f.movingCount;
}

void designPiezoBiquad(Biquad &f, FilterType type, double fc, double q) {
  const double w0 = 2.0 * M_PI * fc / PIEZO_SAMPLE_HZ;
  const double c = cos(w0), alpha = sin(w0) / (2.0 * q);
  double b0, b1, b2;
  if (type == FILTER_LP) { b0 = (1.0 - c) / 2.0; b1 = 1.0 - c; b2 = b0; }
  else { b0 = (1.0 + c) / 2.0; b1 = -(1.0 + c); b2 = b0; }
  const double a0 = 1.0 + alpha;
  f.b0 = b0/a0; f.b1 = b1/a0; f.b2 = b2/a0;
  f.a1 = -2.0*c/a0; f.a2 = (1.0-alpha)/a0; f.z1 = f.z2 = 0.0;
}

inline double stepPiezoBiquad(Biquad &f, double x) {
  const double y = f.b0*x + f.z1;
  f.z1 = f.b1*x - f.a1*y + f.z2;
  f.z2 = f.b2*x - f.a2*y;
  return y;

}

void designPiezoFilters() {
  const double q4[2] = {0.5411961, 1.3065630};
  for (uint8_t ch=0; ch<2; ++ch) for (uint8_t stage=0; stage<2; ++stage) {
    designPiezoBiquad(piezoHighPass[ch][stage], FILTER_HP, PIEZO_HP_HZ, q4[stage]);
    designPiezoBiquad(piezoLowPass[ch][stage], FILTER_LP, PIEZO_LP_HZ, q4[stage]);
  }
}

float readPiezoAdcAverage(uint8_t pin) {
  uint32_t sum = 0;
  for (uint8_t i=0; i<PIEZO_OVERSAMPLE; ++i) sum += analogRead(pin);
  return (float)sum / PIEZO_OVERSAMPLE;
}

float median3(uint8_t ch, float x) {
  const float a=medianOld[ch], b=medianNew[ch];
  medianOld[ch]=b; medianNew[ch]=x;
  if (medianWarmup[ch] < 2) { ++medianWarmup[ch]; return x; }
  const float lo=fminf(a,fminf(b,x)), hi=fmaxf(a,fmaxf(b,x));
  return a+b+x-lo-hi;
}

float filteredPiezo(uint8_t ch, float raw) {
  double x = (double)raw - piezoBaseline[ch];
  for (uint8_t i=0; i<2; ++i) x=stepPiezoBiquad(piezoHighPass[ch][i],x);
  for (uint8_t i=0; i<2; ++i) x=stepPiezoBiquad(piezoLowPass[ch][i],x);
  return median3(ch,(float)x);
}

void calibratePiezoBaselines() {
  double sums[2] = {0.0,0.0};
  const uint8_t pins[2] = {PIEZO_MAIN_PIN,PIEZO_REF_PIN};
  for (uint16_t n=0; n<1000; ++n) {
    const uint32_t until = micros()+PIEZO_SAMPLE_US;
    while ((int32_t)(micros()-until)<0) {}
    sums[0]+=readPiezoAdcAverage(pins[0]);
    sums[1]+=readPiezoAdcAverage(pins[1]);
  }
  piezoBaseline[0]=sums[0]/1000.0; piezoBaseline[1]=sums[1]/1000.0;
  Serial.printf("STATUS,PIEZO_BASELINE,%.1f,%.1f\n", piezoBaseline[0], piezoBaseline[1]);
}

void processPiezoSample() {
  piezoMain=filteredPiezo(0,readPiezoAdcAverage(PIEZO_MAIN_PIN));
  piezoRef=filteredPiezo(1,readPiezoAdcAverage(PIEZO_REF_PIN));
  piezoClean=piezoMain-piezoRefGain*piezoRef;
  piezoRmsSumSq+=(double)piezoClean*piezoClean;
  if (piezoWindowCount == 0) piezoWindowMin = piezoWindowMax = piezoClean;
  if (piezoClean < piezoWindowMin) piezoWindowMin = piezoClean;
  if (piezoClean > piezoWindowMax) piezoWindowMax = piezoClean;
  ++piezoWindowCount;
  if (++piezoRmsCount>=1000) {
    piezoRms=sqrt(piezoRmsSumSq/piezoRmsCount);
    piezoRmsSumSq=0.0; piezoRmsCount=0;
    piezoP2P=piezoWindowMax-piezoWindowMin;
    piezoWindowCount=0;
  }
}

void emitData(uint32_t now) {
  Serial.printf("DATA,%lu,%lu,%.1f,%u,%.2f,%.4f,%lu,%.1f,%u,%.2f,%.4f,%.3f,%.3f,%.3f\n",
    (unsigned long)now, (unsigned long)rawValueA, plotValueA, rawValueA>=CONTACT_THRESHOLD,
    filterA.acRms, filterA.perfusionIndex, (unsigned long)rawValueB, plotValueB,
    rawValueB>=CONTACT_THRESHOLD, filterB.acRms, filterB.perfusionIndex,
    piezoClean,piezoRms,piezoP2P);
}

void resetAcquisitionState() {
  resetChannel(filterA); resetChannel(filterB);
  sensorA.clearFIFO(); sensorB.clearFIFO();
  rawValueA=rawValueB=0; plotValueA=plotValueB=0;
  lastSampleMsA=lastSampleMsB=lastGoodMsA=lastGoodMsB=0;
  for (uint8_t ch=0; ch<2; ++ch) {
    for (uint8_t stage=0; stage<2; ++stage) {
      piezoHighPass[ch][stage].z1=piezoHighPass[ch][stage].z2=0.0;
      piezoLowPass[ch][stage].z1=piezoLowPass[ch][stage].z2=0.0;
    }
    medianOld[ch]=medianNew[ch]=0.0f; medianWarmup[ch]=0;
  }
  piezoMain=piezoRef=piezoClean=piezoRms=piezoP2P=0.0f;
  piezoRmsSumSq=0.0; piezoRmsCount=piezoWindowCount=0;
  nextPiezoSampleUs=micros()+PIEZO_SAMPLE_US;
  lastPlotMs=millis();
}

void handleCommands() {
  while (Serial.available()) {
    const char c=(char)Serial.read();
    if (c=='\r') continue;

    if (c=='\n') {
      commandLine[commandLength]='\0';
      if (strcmp(commandLine,"START")==0 || strcmp(commandLine,"RESTART")==0) {
        resetAcquisitionState();
        acquisitionRunning=true;
        Serial.println("STATUS,RUNNING");
      } else if (strcmp(commandLine,"STOP")==0) {
        acquisitionRunning=false;
        Serial.println("STATUS,PAUSED");
      }
      commandLength=0;
    } else if (commandLength < sizeof(commandLine)-1) {
      commandLine[commandLength++]=c;
    } else commandLength=0;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  analogReadResolution(12);
  analogSetPinAttenuation(PIEZO_MAIN_PIN,ADC_11db);
  analogSetPinAttenuation(PIEZO_REF_PIN,ADC_11db);
  pinMode(PIEZO_MAIN_PIN,INPUT); pinMode(PIEZO_REF_PIN,INPUT);
  designPiezoFilters();

Serial.println("STATUS,PIEZO_BASELINE_CALIBRATION,KEEP_SETUP_STILL");
  calibratePiezoBaselines();

  Wire.begin(SDA_PIN,SCL_PIN); Wire.setClock(400000);
  PPGWireB.begin(PPG_B_SDA_PIN,PPG_B_SCL_PIN);
  PPGWireB.setClock(400000);
  if (!sensorA.begin(Wire,I2C_SPEED_FAST)) {
    Serial.println("STATUS,SENSOR_A_NOT_FOUND");
    while (true) delay(1000);
  }
  if (!sensorB.begin(PPGWireB,I2C_SPEED_FAST)) {
    Serial.println("STATUS,SENSOR_B_NOT_FOUND");
    while (true) delay(1000);
  }
  const byte ledBrightness=60, sampleAverage=4, ledMode=2;
  const int sampleRate=100, pulseWidth=411, adcRange=4096;

sensorA.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);

sensorB.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
  sensorA.setPulseAmplitudeRed(ledBrightness);
sensorA.setPulseAmplitudeGreen(0);

  sensorB.setPulseAmplitudeRed(ledBrightness);
sensorB.setPulseAmplitudeGreen(0);
  sensorA.clearFIFO(); sensorB.clearFIFO();
  nextPiezoSampleUs=micros()+PIEZO_SAMPLE_US;
  acquisitionRunning=false;
  Serial.println("STATUS,READY");
}

void loop() {
  handleCommands();
  if (!acquisitionRunning) {
    static uint32_t lastReadyNotice = 0;
    if (millis() - lastReadyNotice >= 1000) {
      lastReadyNotice = millis();
      Serial.println("STATUS,READY");
    }
    return;
  }
  // Service I2C FIFOs continuously; the piezo ADC scheduler never waits here.
  sensorA.check(); sensorB.check();
  while (sensorA.available()) {
    rawValueA=sensorA.getFIFOIR(); sensorA.nextSample();
    const uint32_t now=millis();
    if (rawValueA>=CONTACT_THRESHOLD) {
      const double dt=lastSampleMsA ? (double)(now-lastSampleMsA)/1000.0 : NOMINAL_DT;
      plotValueA=processChannel(filterA,(double)rawValueA,dt);
      lastGoodMsA=now; lastSampleMsA=now;
    } else { resetChannel(filterA); plotValueA=0; lastGoodMsA=lastSampleMsA=0; }
  }
  while (sensorB.available()) {
    rawValueB=sensorB.getFIFOIR(); sensorB.nextSample();
    const uint32_t now=millis();
    if (rawValueB>=CONTACT_THRESHOLD) {
      const double dt=lastSampleMsB ? (double)(now-lastSampleMsB)/1000.0 : NOMINAL_DT;
      plotValueB=processChannel(filterB,(double)rawValueB,dt);
      lastGoodMsB=now; lastSampleMsB=now;
    } else { resetChannel(filterB); plotValueB=0; lastGoodMsB=lastSampleMsB=0; }
  }
  const uint32_t now=millis();
  if (!lastGoodMsA || now-lastGoodMsA>SIGNAL_HOLD_MS)
plotValueA=0;
  if (!lastGoodMsB || now-lastGoodMsB>SIGNAL_HOLD_MS)
plotValueB=0;
  if ((int32_t)(micros()-nextPiezoSampleUs)>=0) {
    nextPiezoSampleUs+=PIEZO_SAMPLE_US;
    processPiezoSample();
  }

    if (now-lastPlotMs>=PLOT_INTERVAL_MS) {
      lastPlotMs=now; emitData(now);
    }
}
