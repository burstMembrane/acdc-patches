import("stdfaust.lib");

// ------------------------------------------------------------
// Utility
// ------------------------------------------------------------

ms2samp(ms) = ms * (ma.SR / 1000.0);
clipDelay(n, d) = min(n, max(0, d));
delayFunction(n, d) = @(clipDelay(n, d));

filterLength = 256;
movingAvg(x) = par(i, filterLength, x@(i)) :> _ / filterLength;

tapeSat(drive) = *(drive) : ma.tanh : /(ma.tanh(drive));
headBump = _;
tapeTone(cut) = fi.highpass(1, 60) : fi.lowpass(1, cut);
repeatTone(cut) = fi.highpass(1, 90) : fi.lowpass(1, cut) : fi.lowpass(1, cut * 0.8);

// ------------------------------------------------------------
// User params
// ------------------------------------------------------------

delMs      = hslider("delay(ms)", 320, 20, 1200, 1) : si.smoo;
feedback   = vslider("feedback[style:knob]", 0.55, 0, 0.95, 0.001) : si.smoo;
drive      = vslider("drive[style:knob]", 1.8, 0.5, 6.0, 0.01) : si.smoo;
toneCut    = hslider("tone/cutoff[unit:Hz]", 5200, 1200, 12000, 1) : si.smoo;
wowAmtMs   = hslider("wow[unit:ms]", 0.9, 0, 4.0, 0.01) : si.smoo;
flutterMs  = hslider("flutter[unit:ms]", 0.18, 0, 1.5, 0.001) : si.smoo;
hissAmt    = hslider("hiss", 0.008, 0, 0.05, 0.0001) : si.smoo;
wet        = hslider("wet", 0.45, 0, 1, 0.001) : si.smoo;
dry        = hslider("dry", 0.9, 0, 1, 0.001) : si.smoo;

// ------------------------------------------------------------
// Tape-style transport modulation
// ------------------------------------------------------------

wow =
    (os.osc(0.22) * wowAmtMs)
  + ((no.noise : fi.lowpass(1, 0.35)) * (wowAmtMs * 0.35));

flutter =
    (os.osc(4.7) * flutterMs)
  + (os.osc(6.9) * flutterMs * 0.55)
  + ((no.noise : fi.lowpass(1, 12)) * (flutterMs * 0.35));

scrape = (no.noise : fi.lowpass(1, 25)) * 0.05;

baseDelaySamp = ms2samp(delMs);
modDelaySamp  = ms2samp(wow + flutter + scrape) : movingAvg;
delayTotal    = int(baseDelaySamp + modDelaySamp);

// ------------------------------------------------------------
// Noise
// ------------------------------------------------------------

hiss = no.noise : fi.highpass(1, 2500) : fi.lowpass(1, 11000) : *(hissAmt);

// ------------------------------------------------------------
// Delay core
// ------------------------------------------------------------

maxDelay = 96000;

// one input, one output
delayLoop = + ~ (delayFunction(maxDelay, delayTotal)
              : tapeSat(drive)
              : repeatTone(toneCut)
              : headBump
              : *(feedback));

monoTape(x) = out
with {
  inColoured = x : tapeSat(drive * 0.6) : tapeTone(toneCut);
  delayed    = inColoured : delayLoop
                         : delayFunction(maxDelay, delayTotal)
                         : tapeSat(drive * 0.85)
                         : tapeTone(toneCut)
                         : headBump;
  out        = (x * dry) + ((delayed + hiss) * wet);
};

process = monoTape(_) <: _, _;