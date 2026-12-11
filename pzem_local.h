#pragma once

#include <PZEM004Tv30.h>
#include "firmware.h"
#include "data_types.h"  // CT_RATIO is defined once here

extern HardwareSerial SerialPZEM_N;
extern PZEM004Tv30 pzemN;

extern float voltage, current, power, energy, frequency, pf;
extern bool meterValid;

inline void initLocalPZEM()
{
  SerialPZEM_N.begin(9600, SERIAL_8N1, PZEM_RX_PIN, PZEM_TX_PIN);
}

// Reads the PZEM on the switched output.
//
// One bad read keeps the last good values (a single noisy frame is not a
// power cut). The PZEM is powered from the output it measures, so it stops
// answering whenever the output is off; after PZEM_MAX_FAILED_READS failures
// in a row V/I/P/F/PF are reported as 0 so the dashboard does not show stale
// voltage on a dead output. Energy keeps its last value: it is a counter.
inline void readMeter(PZEM004Tv30 &pzem,
                      float &V, float &I, float &P, float &E,
                      float &F, float &PF)
{
  static int failedReads = 0;

  float rawV = pzem.voltage();

  if (isnan(rawV) || rawV <= 0)
  {
    meterValid = false;
    if (++failedReads >= PZEM_MAX_FAILED_READS)
    {
      failedReads = PZEM_MAX_FAILED_READS;
      V = I = P = F = PF = 0;
    }
    return;
  }

  failedReads = 0;

  float rawI = pzem.current();
  float rawP = pzem.power();
  float rawE = pzem.energy();
  float rawF = pzem.frequency();
  float rawPF = pzem.pf();

  V = rawV;
  I = isnan(rawI) ? 0 : rawI * CT_RATIO;
  P = isnan(rawP) ? 0 : rawP * CT_RATIO;
  if (!isnan(rawE)) E = rawE * CT_RATIO;   // a NaN must not zero the counter
  F = isnan(rawF) ? 0 : rawF;
  PF = isnan(rawPF) ? 0 : rawPF;

  meterValid = true;
}
