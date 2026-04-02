import("stdfaust.lib");

// ============================================================
// TAPE DELAY -- Physical Modeling Edition
//
// Physical models adapted from AnalogTapeModel
// (Jatin Chowdhury, CCRMA Stanford):
//
//   Hysteresis:  Jiles-Atherton magnetic model with Langevin
//                saturation and forward Euler integration
//   Loss:        Spacing/gap loss + head bump resonance
//   Transport:   Ornstein-Uhlenbeck wow + 3-harmonic flutter
//   Degradation: Stochastic chew with power-law dropout
// ============================================================

// -----------------------------------------------------------
// Utility
// -----------------------------------------------------------
ms2samp(ms) = ms * ma.SR / 1000.0;
maxDelay = 96000;

// -----------------------------------------------------------
// LANGEVIN FUNCTION
// L(x)  = coth(x) - 1/x
// L'(x) = 1/x^2 - coth^2(x) + 1
//
// The Langevin function describes the ideal (anhysteretic)
// magnetization curve. Compared to tanh it has a softer knee
// onset (more gradual harmonic introduction) and approaches
// +/-1 asymptotically via the coth overshoot term.
// Small-x Taylor branch avoids the coth(0) singularity.
// -----------------------------------------------------------
langevin(x) = ba.if(abs(x) < 1e-4,
              x / 3.0,
              1.0 / ma.tanh(x) - 1.0 / x);

langevin_d(x) = ba.if(abs(x) < 1e-4,
                1.0 / 3.0,
                1.0 / (x * x) - 1.0 / (th * th) + 1.0)
with { th = ma.tanh(x); };

// -----------------------------------------------------------
// JILES-ATHERTON HYSTERESIS PROCESSOR
//
// Models the nonlinear, history-dependent magnetization of
// tape oxide. Unlike a memoryless waveshaper the output
// depends on both the current input AND the direction of
// magnetization change, producing asymmetric even harmonics
// and the warm compression character of real tape.
//
// Physical parameters (AnalogTapeModel values):
//   M_s   = saturation magnetization (tape formulation)
//   a     = shape / sensitivity (Langevin argument scale)
//   c     = reversibility in [0,1] (hysteresis loop width)
//   alpha = inter-domain coupling  (1.6e-3, fixed)
//
// Integration: forward Euler with T-cancellation.
// H_d = (H-H_prev)/T multiplied by step T cancels, leaving
// just the sample difference.  Avoids large intermediates and
// makes the model sample-rate independent to first order.
// -----------------------------------------------------------
hysteresis(drive, sat, width) =
    hystCore ~ si.bus(2) : /(M_s) : max(-1.5) : min(1.5)
with {
    M_s   = 0.5 + 1.5 * (1.0 - sat);
    a     = M_s / max(0.01, 0.01 + 6.0 * drive);
    c     = max(0.01, sqrt(max(0.0, 1.0 - width)) - 0.01);
    nc    = 1.0 - c;
    alpha = 1.6e-3;

    // 3 inputs  (H_prev, M_prev, H)
    // 3 outputs (H, M_new, M_new)
    //   first two fed back via ~ si.bus(2), third is block output
    hystCore(H_prev, M_prev, H) = H, M_new, M_new
    with {
        H_delta = H - H_prev;

        Q       = (H + alpha * M_prev) / a;
        L       = langevin(Q);
        Ld      = langevin_d(Q);
        M_diff  = M_s * L - M_prev;

        delta   = ba.if(H_delta >= 0, 1.0, -1.0);
        delta_M = ba.if(M_diff  >= 0, 1.0, -1.0);

        // Reversible component (anhysteretic susceptibility)
        L_prime = M_s * c / a * Ld;

        // Irreversible component (pinning / coercivity)
        kap1 = nc * delta;
        f1d  = nc * delta * (kap1 - alpha * M_diff);
        f1   = ba.if(abs(f1d) > 1e-12,
                     M_diff * (kap1 + delta_M) / f1d,
                     0.0);

        f3   = max(1e-6, abs(1.0 - L_prime * alpha));

        // Euler step (T already cancelled)
        dM    = H_delta * (f1 + c * L_prime) / f3;
        M_raw = M_prev + dM;

        // Stability: NaN guard + clamp
        M_safe = ba.if(M_raw != M_raw, 0.0, M_raw);
        M_new  = max(-3.0, min(3.0, M_safe));
    };
};

// -----------------------------------------------------------
// TAPE LOSS FILTER
// Models head-tape spacing loss as cascaded lowpass rolloff
// and the head bump resonance from proximity coupling.
// Derived from AnalogTapeModel LossFilter spacing/gap model.
//
// cut:  base cutoff frequency (Hz)
// age:  virtual head wear 0-1 (increases loss, bump)
// -----------------------------------------------------------
tapeLoss(cut, age) =
    fi.lowpass(2, fc) : fi.lowpass(1, fc * 1.5) : headBump
with {
    fc       = max(800, cut * (1.0 - age * 0.6));
    bumpFreq = max(40, 80 + 60 * age);
    bumpBW   = bumpFreq * 0.4;
    bumpGain = 1.5 + age * 3.0;
    headBump = fi.peak_eq(bumpGain, bumpFreq, bumpBW);
};

// Feedback-path loss: progressively darker per repeat,
// highpass prevents bass buildup in recirculation.
repeatLoss(cut, age) =
    fi.highpass(1, 80 + 80 * age)
  : tapeLoss(cut * 0.8, min(1.0, age * 1.2));

// -----------------------------------------------------------
// ORNSTEIN-UHLENBECK PROCESS
// Mean-reverting correlated noise modeling the inertial drift
// of a tape transport capstan / reel motor.
//   dy = theta * (0 - y) * dt + sigma * sqrt(delta) * dW
// From AnalogTapeModel WowProcess / OHProcess.
// -----------------------------------------------------------
ouProcess(theta, sigma) = tick ~ _ : fi.lowpass(1, 10)
with {
    dt    = 1.0 / ma.SR;
    scale = 1.0 / sqrt(sqrt(ma.SR));
    tick(y) = y + theta * (0.0 - y) * dt
            + scale * sigma * no.noise;
};

// -----------------------------------------------------------
// MULTI-HARMONIC FLUTTER
// Three phase-offset harmonics model capstan/roller mechanical
// irregularity.  The non-trivial harmonic ratios produce the
// quasi-periodic warble characteristic of real flutter.
// From AnalogTapeModel FlutterProcess.
// -----------------------------------------------------------
flutterHarmonics(rate, depth) = (h1 + h2 + h3) * depth
with {
    freq = max(0.1, 0.1 * pow(1000.0, rate));
    h1   = os.osc(freq);
    h2   = os.osc(2.0 * freq) * 0.35;
    h3   = os.osc(3.0 * freq) * 0.43;
};

// -----------------------------------------------------------
// CHEW / DROPOUT
// Stochastic tape degradation. Random crinkle events trigger
// power-law distortion (signal dropout) and gain reduction.
// Power > 1 compresses |x| < 1 toward zero -- quiet passages
// drop out while loud transients pass relatively intact.
// From AnalogTapeModel ChewProcessor / Dropout.
// -----------------------------------------------------------
chewProcess(depth, freq) = _ * gain : dropout
with {
    trigger = (no.noise : abs) < (freq * 0.015);
    env     = trigger : si.smooth(ba.tau2pole(0.008));
    gain    = 1.0 - env * depth * 0.4;
    power   = 1.0 + depth * 1.5 * env;
    dropout(x) = ma.signum(x)
               * pow(abs(x) + 1e-12, power);
};

// ============================================================
// Parameters
//
// [0]-[3]: Hardware knobs  (PARAMETER_A through D on ACDC)
// [4]+:    MIDI CC mapped  (PARAMETER_E onward)
// ============================================================
delMs       = hslider("[0]delay(ms)", 320, 20, 1200, 1)
            : si.smoo;
feedback    = hslider("[1]feedback[style:knob]", 0.55, 0, 0.95, 0.001)
            : si.smoo;
drive       = hslider("[2]drive[style:knob]", 1.8, 0.5, 6.0, 0.01)
            : si.smoo;
wet         = hslider("[3]mix[style:knob]", 0.45, 0, 1, 0.001)
            : si.smoo;
saturation  = hslider("[4]saturation[style:knob]", 0.5, 0, 1, 0.01)
            : si.smoo;
hystWidth   = hslider("[5]width[style:knob]", 0.7, 0, 1, 0.01)
            : si.smoo;
toneCut     = hslider("[6]tone[unit:Hz]", 5200, 1200, 12000, 1)
            : si.smoo;
headAge     = hslider("[7]age", 0.3, 0, 1, 0.01)
            : si.smoo;
wowDepthMs  = hslider("[8]wow[unit:ms]", 0.9, 0, 4.0, 0.01)
            : si.smoo;
flutterMs   = hslider("[9]flutter[unit:ms]", 0.18, 0, 1.5, 0.001)
            : si.smoo;
flutterRate = hslider("[10]flutter rate", 0.5, 0, 1, 0.01)
            : si.smoo;
chewAmt     = hslider("[11]chew", 0.15, 0, 1, 0.01)
            : si.smoo;
hissAmt     = hslider("[12]hiss", 0.008, 0, 0.05, 0.0001)
            : si.smoo;
dry         = hslider("[13]dry", 0.9, 0, 1, 0.001)
            : si.smoo;

// ============================================================
// Transport Modulation
// ============================================================

// Wow: primary sine + Ornstein-Uhlenbeck correlated drift
wow = (os.osc(0.22) + ouProcess(21, 1.0) * 0.35) * wowDepthMs;

// Flutter: three-harmonic capstan model
flutter = flutterHarmonics(flutterRate, flutterMs);

// Mechanical scrape: very-low-frequency random noise
scrape = (no.noise : fi.lowpass(1, 25)) * 0.05;

// Composite modulated delay (smoothed to prevent zipper noise)
baseDelaySamp = ms2samp(delMs);
modDelaySamp  = ms2samp(wow + flutter + scrape)
              : fi.lowpass(1, 50);
totalDelay    = max(1, min(maxDelay - 1,
                    baseDelaySamp + modDelaySamp));

// ============================================================
// Tape Noise
// ============================================================
hiss = no.noise
     : fi.highpass(1, 2500)
     : fi.lowpass(1, 11000)
     : *(hissAmt);

// ============================================================
// Colour Blocks
// ============================================================

// Input colour: light hysteresis print + head loss
inputColour = hysteresis(drive * 0.6, saturation, hystWidth)
            : fi.dcblocker
            : tapeLoss(toneCut, headAge);

// Repeat colour: heavier saturation per pass + chew dropout
repeatColour = hysteresis(drive, saturation * 0.9, hystWidth * 0.85)
             : fi.dcblocker
             : repeatLoss(toneCut, headAge)
             : chewProcess(chewAmt, chewAmt * 0.5);

// Output colour: final loss shaping
outputColour = tapeLoss(toneCut * 0.9, min(1.0, headAge * 1.1));

// ============================================================
// Delay Core (fractional delay for smooth modulation)
// ============================================================
delayLoop = + ~ (de.fdelay(maxDelay, totalDelay)
              : repeatColour
              : *(feedback));

// ============================================================
// Process
// ============================================================
monoTape(x) = out
with {
    inColoured = x : inputColour;

    delayed = inColoured
            : delayLoop
            : de.fdelay(maxDelay, totalDelay)
            : outputColour;

    out = (x * dry) + ((delayed + hiss) * wet);
};

process = monoTape(_) <: _, _;
