#pragma once

#include <Arduino.h>
#if defined(ESP8266)
#include <Esp.h>
#endif

/**
 * TCS3200 color sensor (S0/S1 frequency scaling, S2/S3 filter select, OUT = square wave).
 * Filter table per datasheet: R(0,0) B(0,1) Clear(1,0) G(1,1).
 *
 * ESP8266: default scaling is 2% so OUT frequency stays slow enough for pulseIn / edge
 * counting. If readings are too low in dim light, try setScalingScale20() or
 * setScaling100() after begin() (brighter → higher Hz → may need shorter timeouts).
 */
class TCS3200 {
 public:
  enum Channel { CH_RED = 0, CH_GREEN = 1, CH_BLUE = 2, CH_CLEAR = 3 };

  TCS3200(uint8_t pinS0, uint8_t pinS1, uint8_t pinS2, uint8_t pinS3, uint8_t pinOut)
      : s0_(pinS0), s1_(pinS1), s2_(pinS2), s3_(pinS3), out_(pinOut) {}

  void begin() {
    pinMode(s0_, OUTPUT);
    pinMode(s1_, OUTPUT);
    pinMode(s2_, OUTPUT);
    pinMode(s3_, OUTPUT);
    pinMode(out_, INPUT);
    setScaling2Percent();
  }

  void setScalingPowerDown() {
    digitalWrite(s0_, LOW);
    digitalWrite(s1_, LOW);
  }

  void setScaling2Percent() {
    digitalWrite(s0_, LOW);
    digitalWrite(s1_, HIGH);
  }

  void setScalingScale20() {
    digitalWrite(s0_, HIGH);
    digitalWrite(s1_, LOW);
  }

  void setScaling100() {
    digitalWrite(s0_, HIGH);
    digitalWrite(s1_, HIGH);
  }

  uint32_t readChannel(Channel ch) {
    applyChannel(ch);
    delay(settleMs_);
    readFrequencyHzOnce();
    yield();

    const uint32_t a = readFrequencyHzOnce();
    yield();
    const uint32_t b = readFrequencyHzOnce();
    yield();
    const uint32_t c = readFrequencyHzOnce();
    return median3(a, b, c);
  }

  /**
   * Web polling: one sample + short edge-count fallback (pulseIn path is same as readChannel).
   * Calibration should use readChannel() (full median + long edge gate when light is dim).
   */
  uint32_t readChannelFast(Channel ch) {
    applyChannel(ch);
    delay(settleMs_);
    uint32_t v = readFrequencyHzOnce(true);
    yield();
    if (v == 0) {
      v = readFrequencyHzOnce(true);
      yield();
    }
    if (v == 0)
      v = readFrequencyHzEdgeCount(fastEdgeGateMs_);
    return v;
  }

  /**
   * Tiny read for background sampling (boot /api cache). Tight edge timing with one yield mid-gate
   * when gate ≥4 ms so lwIP can run — do not yield every N GPIO iterations (N is far too small).
   */
  uint32_t readChannelTiny(Channel ch, uint16_t gateMs = 1) {
    (void)gateMs;
    applyChannel(ch);
    delay(3);
    yield();

    // Stable ESP8266 boot sampler: avoid tight digitalRead loops.
    // Maximum block is about 6 ms total; if the sensor is dark/disconnected, return 0 quickly.
    const unsigned long tinyTimeoutUs = 3000UL;
    const unsigned long tHigh = pulseIn(out_, HIGH, tinyTimeoutUs);
    yield();
    const unsigned long tLow = pulseIn(out_, LOW, tinyTimeoutUs);
    yield();

    if (tHigh > 0 && tLow > 0) {
      const unsigned long period = tHigh + tLow;
      if (period > 0) return 1000000UL / period;
    }
    return 0;
  }

  void readRgb888(uint8_t& r, uint8_t& g, uint8_t& b) {
    uint32_t cr = readChannel(CH_RED);
    uint32_t cg = readChannel(CH_GREEN);
    uint32_t cb = readChannel(CH_BLUE);
    uint32_t cw = readChannel(CH_CLEAR);
    if (cw < 1) cw = 1;
    r = static_cast<uint8_t>(min(255UL, cr * 255UL / cw));
    g = static_cast<uint8_t>(min(255UL, cg * 255UL / cw));
    b = static_cast<uint8_t>(min(255UL, cb * 255UL / cw));
  }

  void setSettleMs(uint8_t ms) { settleMs_ = ms; }

  /** Longer gate (ms) for edge-count fallback when pulseIn returns 0 (very dim). */
  void setEdgeGateMs(uint16_t ms) { edgeGateMs_ = ms; }

  void setPulseHalfTimeoutUs(unsigned long us) { pulseHalfTimeoutUs_ = us; }

  /** Max time for edge-count fallback in readChannelFast only (default 45 ms). */
  void setFastEdgeGateMs(uint16_t ms) { fastEdgeGateMs_ = ms; }

 private:
  static uint32_t median3(uint32_t a, uint32_t b, uint32_t c) {
    if (a > b) {
      uint32_t t = a;
      a = b;
      b = t;
    }
    if (b > c) {
      uint32_t t = b;
      b = c;
      c = t;
    }
    if (a > b) {
      uint32_t t = a;
      a = b;
      b = t;
    }
    return b;
  }

  void applyChannel(Channel ch) {
    switch (ch) {
      case CH_RED:
        setFilter(false, false);
        break;
      case CH_BLUE:
        setFilter(false, true);
        break;
      case CH_CLEAR:
        setFilter(true, false);
        break;
      case CH_GREEN:
      default:
        setFilter(true, true);
        break;
    }
  }

  void setFilter(bool s2, bool s3) {
    digitalWrite(s2_, s2 ? HIGH : LOW);
    digitalWrite(s3_, s3 ? HIGH : LOW);
  }

  /**
   * One frequency sample: period via pulseIn, else rising-edge count.
   * @param fastEdge If true, cap edge-count window (dim light) so /api/sensor stays fast.
   */
  uint32_t readFrequencyHzOnce(bool fastEdge = false) {
    const unsigned long halfUs =
        fastEdge ? min(pulseHalfTimeoutUs_, 80000UL) : pulseHalfTimeoutUs_;
    unsigned long tHigh = pulseIn(out_, HIGH, halfUs);
    yield();
    unsigned long tLow = pulseIn(out_, LOW, halfUs);
    yield();
    if (tHigh > 0 && tLow > 0) {
      const unsigned long period = tHigh + tLow;
      if (period > 0) return 1000000UL / period;
    }
    tHigh = pulseIn(out_, LOW, halfUs);
    yield();
    tLow = pulseIn(out_, HIGH, halfUs);
    yield();
    if (tHigh > 0 && tLow > 0) {
      const unsigned long period = tHigh + tLow;
      if (period > 0) return 1000000UL / period;
    }
    const uint16_t gate = fastEdge ? fastEdgeGateMs_ : edgeGateMs_;
    return readFrequencyHzEdgeCount(gate);
  }

  uint32_t readFrequencyHzEdgeCount(uint16_t ms) {
    if (ms == 0) return 0;
    const uint32_t t0 = millis();
    uint32_t rising = 0;
    int last = digitalRead(out_);
    uint32_t iter = 0;
    while (millis() - t0 < ms) {
      yield();
#if defined(ESP8266)
      // Tight GPIO loops + yield() can still trip the soft WDT; explicit feed keeps boot sampling alive.
      if ((++iter & 0xFFu) == 0u) ESP.wdtFeed();
#endif
      const int v = digitalRead(out_);
      if (v && !last) rising++;
      last = v;
    }
    return (rising * 1000UL) / ms;
  }

  /** Rising edges counted over `ms` milliseconds (no yield — keep ms short). */
  uint32_t countRisingEdgesTightMs(uint16_t ms) {
    if (ms == 0) return 0;
    const uint32_t t0 = millis();
    uint32_t rising = 0;
    int last = digitalRead(out_);
    while (millis() - t0 < ms) {
      const int v = digitalRead(out_);
      if (v && !last) rising++;
      last = v;
    }
    return rising;
  }

  /**
   * Hz from edge count over ~`ms` wall time. Uses a tight loop; if ms ≥ 4, splits the gate and yields
   * once between halves so the web stack gets time without destroying the reading (unlike yielding
   * every few digitalRead iterations).
   */
  uint32_t readFrequencyHzEdgeCountBusy(uint16_t ms) {
    if (ms == 0) return 0;
    uint32_t rising;
    if (ms >= 4) {
      const uint16_t a = ms / 2;
      const uint16_t b = ms - a;
      rising = countRisingEdgesTightMs(a);
      yield();
#if defined(ESP8266)
      ESP.wdtFeed();
#endif
      rising += countRisingEdgesTightMs(b);
    } else {
      rising = countRisingEdgesTightMs(ms);
    }
    return (rising * 1000UL) / ms;
  }

  uint8_t s0_, s1_, s2_, s3_, out_;
  uint8_t settleMs_{35};
  uint16_t edgeGateMs_{150};
  uint16_t fastEdgeGateMs_{45};
  /** Max µs per half-period wait in pulseIn (400ms was starving the HTTP server + WiFi stack). */
  unsigned long pulseHalfTimeoutUs_{150000UL};
};
