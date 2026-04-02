#pragma once

#include "Patch.h"
#include "ACDC.h"
#include "Nonlinearity.hpp"
#include "BiquadFilter.h"
#include "DcBlockingFilter.h"
#include "SmoothValue.h"
#include "InterpolatingCircularBuffer.h"
#include "daisysp.h"

using namespace daisysp;

class TapeDelayPatch : public Patch {
    // Knobs (ACDC PARAMETER_A-D)
    static constexpr PatchParameterId P_TIME = PARAMETER_A;
    static constexpr PatchParameterId P_FEEDBACK = PARAMETER_B;
    static constexpr PatchParameterId P_CHARACTER = PARAMETER_C;
    static constexpr PatchParameterId P_MIX = PARAMETER_D;

    // MIDI-only extended controls (AE+ avoids AA-AD which drive input LEDs)
    static constexpr PatchParameterId P_WOW_RATE = PARAMETER_AE;
    static constexpr PatchParameterId P_FLUTTER_RATE = PARAMETER_AF;
    static constexpr PatchParameterId P_SATURATION = PARAMETER_AG;
    static constexpr PatchParameterId P_TONE = PARAMETER_AH;

    ACDC acdc;

    // Delay lines (Hermite interpolation for clean modulated reads)
    using DelayBuffer = InterpolatingCircularFloatBuffer<HERMITE_INTERPOLATION>;
    DelayBuffer* delayL;
    DelayBuffer* delayR;
    size_t maxDelay;

    // Tape saturation (ADAA prevents aliasing accumulation in feedback)
    AntialiasedTanhSaturator* satL;
    AntialiasedTanhSaturator* satR;

    // BBD clock-rate lowpass: 4th order (2 cascaded biquad stages)
    // Models the 5th-order MN3007 reconstruction filter more faithfully
    BiquadFilter* bbdLPL;
    BiquadFilter* bbdLPR;

    // Feedback highpass (prevents bass buildup in recirculation)
    BiquadFilter* fbHPL;
    BiquadFilter* fbHPR;

    // Output de-emphasis (gentle treble rolloff on wet signal)
    BiquadFilter* deEQL;
    BiquadFilter* deEQR;

    // DC blocking
    StereoDcBlockingFilter* dcIn;
    StereoDcBlockingFilter* dcOut;

    // Wow & flutter modulation
    Oscillator wowLFO;
    Oscillator flutterLFO;
    Jitter flutterJitter;

    // Smoothed parameters
    SmoothFloat smoothTime;
    SmoothFloat smoothFeedback;
    SmoothFloat smoothCharacter;
    SmoothFloat smoothMix;

    // Feedback state
    float fbSampleL;
    float fbSampleR;
    bool frozen;

    // Hysteresis state: previous wet samples for derivative tracking
    // (approximates Jiles-Atherton H_d term from AnalogTapeModel)
    float prevWetL;
    float prevWetR;

    // BBD companding state: power-law envelope followers
    // (models NE571/SA571 compander from BBDDelay vendor code)
    float compEnvL;
    float compEnvR;

public:
    TapeDelayPatch()
        : acdc(this)
        , fbSampleL(0)
        , fbSampleR(0)
        , frozen(false)
        , prevWetL(0)
        , prevWetR(0)
        , compEnvL(0.001f)
        , compEnvR(0.001f)
        , smoothTime(0.98f)
        , smoothFeedback(0.98f)
        , smoothCharacter(0.98f)
        , smoothMix(0.98f)
    {
        float sr = getSampleRate();
        maxDelay = 2 * (size_t)sr; // 2 seconds

        registerParameter(P_TIME, "Time");
        registerParameter(P_FEEDBACK, "Feedback");
        registerParameter(P_CHARACTER, "Character");
        registerParameter(P_MIX, "Mix");
        registerParameter(P_WOW_RATE, "Wow Rate");
        registerParameter(P_FLUTTER_RATE, "Flutter Rate");
        registerParameter(P_SATURATION, "Saturation");
        registerParameter(P_TONE, "Tone");

        setParameterValue(P_TIME, 0.25f);
        setParameterValue(P_FEEDBACK, 0.4f);
        setParameterValue(P_CHARACTER, 0.3f);
        setParameterValue(P_MIX, 0.5f);
        setParameterValue(P_WOW_RATE, 0.3f);
        setParameterValue(P_FLUTTER_RATE, 0.3f);
        setParameterValue(P_SATURATION, 0.5f);
        setParameterValue(P_TONE, 0.7f);

        // Delay lines (heap-allocated to external SRAM)
        delayL = DelayBuffer::create(maxDelay);
        delayR = DelayBuffer::create(maxDelay);

        // Antialiased tanh saturators
        satL = AntialiasedTanhSaturator::create();
        satR = AntialiasedTanhSaturator::create();

        // BBD lowpass: 2 cascaded stages = 4th order
        // Approximates the steep rolloff of real MN3007 reconstruction filters
        bbdLPL = BiquadFilter::create(sr, 2);
        bbdLPR = BiquadFilter::create(sr, 2);
        fbHPL = BiquadFilter::create(sr);
        fbHPR = BiquadFilter::create(sr);
        deEQL = BiquadFilter::create(sr);
        deEQR = BiquadFilter::create(sr);

        // De-emphasis: gentle treble rolloff on delay output
        deEQL->setHighShelf(3000.0f, -3.0f);
        deEQR->setHighShelf(3000.0f, -3.0f);

        // DC blocking
        dcIn = StereoDcBlockingFilter::create(0.995f);
        dcOut = StereoDcBlockingFilter::create(0.995f);

        // Wow LFO: slow sine
        wowLFO.Init(sr);
        wowLFO.SetWaveform(Oscillator::WAVE_SIN);
        wowLFO.SetFreq(1.0f);
        wowLFO.SetAmp(1.0f);

        // Flutter LFO: faster triangle
        flutterLFO.Init(sr);
        flutterLFO.SetWaveform(Oscillator::WAVE_TRI);
        flutterLFO.SetFreq(5.0f);
        flutterLFO.SetAmp(1.0f);

        // Jitter: random flutter component
        flutterJitter.Init(sr);
        flutterJitter.SetCpsMin(3.0f);
        flutterJitter.SetCpsMax(12.0f);
        flutterJitter.SetAmp(0.3f);
    }

    ~TapeDelayPatch() {
        DelayBuffer::destroy(delayL);
        DelayBuffer::destroy(delayR);
        AntialiasedTanhSaturator::destroy(satL);
        AntialiasedTanhSaturator::destroy(satR);
        BiquadFilter::destroy(bbdLPL);
        BiquadFilter::destroy(bbdLPR);
        BiquadFilter::destroy(fbHPL);
        BiquadFilter::destroy(fbHPR);
        BiquadFilter::destroy(deEQL);
        BiquadFilter::destroy(deEQR);
        StereoDcBlockingFilter::destroy(dcIn);
        StereoDcBlockingFilter::destroy(dcOut);
    }

    void buttonChanged(PatchButtonId bid, uint16_t value, uint16_t samples) override {
        if (bid == BUTTON_1 && value == ON)
            frozen = !frozen;
    }

    void processAudio(AudioBuffer& audio) override {
        const int size = audio.getSize();
        const float sr = getSampleRate();
        FloatArray inL = audio.getSamples(ACDC::AUDIO_L);
        FloatArray inR = audio.getSamples(ACDC::AUDIO_R);

        // Smooth parameters
        smoothTime = getParameterValue(P_TIME);
        smoothFeedback = getParameterValue(P_FEEDBACK);
        smoothCharacter = getParameterValue(P_CHARACTER);
        smoothMix = getParameterValue(P_MIX);

        // CV modulation
        float cvTime = acdc.readCV(audio, ACDC::CV_IN_1);
        float cvFB = acdc.readCV(audio, ACDC::CV_IN_2);

        // Map time parameter to 50ms-2000ms
        float timeParam = smoothTime + cvTime * 0.3f;
        timeParam = timeParam > 1.0f ? 1.0f : (timeParam < 0.0f ? 0.0f : timeParam);
        float baseDelaySec = 0.05f + timeParam * 1.95f;
        float baseDelaySamples = baseDelaySec * sr;

        // Feedback 0-95%
        float fbParam = smoothFeedback + cvFB * 0.3f;
        fbParam = fbParam > 0.95f ? 0.95f : (fbParam < 0.0f ? 0.0f : fbParam);

        float charParam = (float)smoothCharacter;

        // Extended MIDI params
        float satDrive = getParameterValue(P_SATURATION);
        float wowRate = getParameterValue(P_WOW_RATE);
        float flutterRate = getParameterValue(P_FLUTTER_RATE);
        float toneParam = getParameterValue(P_TONE);

        // Character decomposition: blends saturation, wow/flutter, and filter warmth
        float charSat = satDrive * (0.3f + 0.7f * charParam);
        float charWow = charParam * charParam;
        float charFlutter = charParam * 0.5f;

        // Configure wow & flutter rates
        wowLFO.SetFreq(0.3f + wowRate * 1.7f);
        flutterLFO.SetFreq(3.0f + flutterRate * 5.0f);

        // BBD lowpass: cutoff = k / delay_time
        // Models real BBD bandwidth dependence on clock rate.
        // Q slightly above Butterworth for the resonance peak seen in
        // real MN3007/MN3207 reconstruction filters (vendor BBDDelay FilterSpec).
        float bbdCutoff = 400.0f / baseDelaySec;
        bbdCutoff = bbdCutoff < 800.0f ? 800.0f : (bbdCutoff > 12000.0f ? 12000.0f : bbdCutoff);
        bbdCutoff *= (0.5f + toneParam);
        bbdCutoff = bbdCutoff > 16000.0f ? 16000.0f : bbdCutoff;
        bbdLPL->setLowPass(bbdCutoff, 0.8f);
        bbdLPR->setLowPass(bbdCutoff, 0.8f);

        // Feedback highpass: scales with feedback to fight bass buildup
        float hpCutoff = 60.0f + 120.0f * fbParam * fbParam;
        fbHPL->setHighPass(hpCutoff, FilterStage::BUTTERWORTH_Q);
        fbHPR->setHighPass(hpCutoff, FilterStage::BUTTERWORTH_Q);

        // DC block input
        dcIn->process(audio, audio);

        float dcBias = charSat * 0.05f;
        float maxDelayF = (float)(maxDelay - 4);
        float baseSatGain = 1.0f + charSat * 2.0f;

        // Companding attack/release coefficients
        // (models NE571 power-law envelope, vendor BBDCompander: |x|^1.25)
        static constexpr float compAttack = 0.002f;
        static constexpr float compRelease = 0.0004f;
        static constexpr float compFloor = 0.0001f;
        static constexpr float compMakeup = 0.25f;   // -12dB into delay
        static constexpr float expRestore = 4.0f;     // +12dB out of delay

        // Constant-power mix
        float mixVal = (float)smoothMix;
        float dryGain = sqrtf(1.0f - mixVal);
        float wetGain = sqrtf(mixVal);

        float bufSizeL = (float)delayL->getSize();
        float bufSizeR = (float)delayR->getSize();

        for (int i = 0; i < size; ++i) {
            // Generate per-sample modulation
            float wow = wowLFO.Process() * charWow * 0.003f;
            float flutter = flutterLFO.Process() * charFlutter * 0.001f;
            float jit = flutterJitter.Process() * charFlutter * 0.0005f;
            float mod = wow + flutter + jit;

            // Modulated delay times (R offset +2% with inverted mod for stereo width)
            float delayL_samples = baseDelaySamples * (1.0f + mod);
            float delayR_samples = baseDelaySamples * 1.02f * (1.0f - mod * 0.7f);
            delayL_samples = delayL_samples < 24.0f ? 24.0f : (delayL_samples > maxDelayF ? maxDelayF : delayL_samples);
            delayR_samples = delayR_samples < 24.0f ? 24.0f : (delayR_samples > maxDelayF ? maxDelayF : delayR_samples);

            // Sum input with feedback
            float delInL = inL[i] + fbSampleL;
            float delInR = inR[i] + fbSampleR;

            // --- BBD Companding: compress before delay ---
            // Power-law envelope follower (vendor BBDAverager: |x|^1.25)
            float envInL = fabsf(delInL);
            envInL *= sqrtf(sqrtf(envInL)); // approximate |x|^1.25 = |x| * |x|^0.25
            float envCoeffL = envInL > compEnvL ? compAttack : compRelease;
            compEnvL += envCoeffL * (envInL - compEnvL);
            float compGainL = compMakeup / fmaxf(compEnvL, compFloor);

            float envInR = fabsf(delInR);
            envInR *= sqrtf(sqrtf(envInR));
            float envCoeffR = envInR > compEnvR ? compAttack : compRelease;
            compEnvR += envCoeffR * (envInR - compEnvR);
            float compGainR = compMakeup / fmaxf(compEnvR, compFloor);

            delInL *= compGainL;
            delInR *= compGainR;

            // Write to delay (skip when frozen to hold buffer content)
            if (!frozen) {
                delayL->write(delInL);
                delayR->write(delInR);
            }

            // Read at modulated position (Hermite interpolated)
            float readPosL = (float)delayL->getWriteIndex() - delayL_samples + bufSizeL;
            float readPosR = (float)delayR->getWriteIndex() - delayR_samples + bufSizeR;
            float wetL = delayL->readAt(readPosL);
            float wetR = delayR->readAt(readPosR);

            // --- BBD Companding: expand after delay ---
            wetL *= compEnvL * expRestore;
            wetR *= compEnvR * expRestore;

            // BBD clock-rate lowpass (4th order, slight resonance)
            wetL = bbdLPL->process(wetL);
            wetR = bbdLPR->process(wetR);

            // --- Tape saturation with hysteresis approximation ---
            // Track signal derivative (approximates Jiles-Atherton H_d term).
            // Fast-changing signals get more drive; asymmetry follows signal direction.
            float dWetL = wetL - prevWetL;
            float dWetR = wetR - prevWetR;
            prevWetL = wetL;
            prevWetR = wetR;

            // Derivative modulates drive (transients saturate harder, like real tape)
            float hystDriveL = baseSatGain * (1.0f + fabsf(dWetL) * 4.0f);
            float hystDriveR = baseSatGain * (1.0f + fabsf(dWetR) * 4.0f);

            // Derivative modulates bias direction (asymmetry flips with signal slope)
            float hystBiasL = dcBias * (1.0f + dWetL * 10.0f);
            float hystBiasR = dcBias * (1.0f + dWetR * 10.0f);

            wetL = satL->process((wetL + hystBiasL) * hystDriveL) - hystBiasL;
            wetR = satR->process((wetR + hystBiasR) * hystDriveR) - hystBiasR;

            // Feedback highpass
            wetL = fbHPL->process(wetL);
            wetR = fbHPR->process(wetR);

            // Store feedback for next sample
            fbSampleL = wetL * fbParam;
            fbSampleR = wetR * fbParam;

            // De-emphasis treble rolloff on wet output
            wetL = deEQL->process(wetL);
            wetR = deEQR->process(wetR);

            // Constant-power dry/wet mix
            inL[i] = inL[i] * dryGain + wetL * wetGain;
            inR[i] = inR[i] * dryGain + wetR * wetGain;
        }

        // DC block output (removes saturation bias residue)
        dcOut->process(audio, audio);

        // LED metering
        acdc.meterInputLED(0, audio, ACDC::AUDIO_L);
        acdc.meterInputLED(1, audio, ACDC::AUDIO_R);
        acdc.setInputLED(2, timeParam);
        acdc.setInputLED(3, fbParam);
        acdc.meterOutputLED(0, audio, ACDC::AUDIO_L);
        acdc.meterOutputLED(1, audio, ACDC::AUDIO_R);
        acdc.setOutputLED(2, charParam);
        acdc.setOutputLED(3, mixVal);

        // CV outputs: feedback amount and delay time
        acdc.writeCV(audio, ACDC::CV_OUT_1, fbParam);
        acdc.writeCV(audio, ACDC::CV_OUT_2, timeParam);

        setButton(BUTTON_1, frozen ? ON : OFF);
    }
};
