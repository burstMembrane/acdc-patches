#ifndef __ACDC_H__
#define __ACDC_H__

#include "Patch.h"

class ACDC {
    Patch* patch;

    static constexpr PatchParameterId INPUT_LEDS[4] = {
        PARAMETER_AA, PARAMETER_AB, PARAMETER_AC, PARAMETER_AD
    };
    static constexpr PatchParameterId OUTPUT_LEDS[4] = {
        PARAMETER_BA, PARAMETER_BB, PARAMETER_BC, PARAMETER_BD
    };

public:
    static constexpr int CV_IN_1 = 2;
    static constexpr int CV_IN_2 = 3;
    static constexpr int CV_OUT_1 = 2;
    static constexpr int CV_OUT_2 = 3;
    static constexpr int AUDIO_L = 0;
    static constexpr int AUDIO_R = 1;
    static constexpr float LED_GREEN_MAX = 0.97f;

    explicit ACDC(Patch* p) : patch(p) {}

    float readCV(AudioBuffer& audio, int channel) {
        float v = fabsf(audio.getSamples(channel)[0]);
        return v > 1.0f ? 1.0f : v;
    }

    float readCVRaw(AudioBuffer& audio, int channel) {
        return fabsf(audio.getSamples(channel)[0]);
    }

    void writeCV(AudioBuffer& audio, int channel, float value) {
        audio.getSamples(channel).setAll(value);
    }

    void setInputLED(int index, float level) {
        patch->setParameterValue(INPUT_LEDS[index], level);
    }

    void setOutputLED(int index, float level) {
        patch->setParameterValue(OUTPUT_LEDS[index], level);
    }

    float rmsLevel(AudioBuffer& audio, int channel, float gain = 4.0f) {
        float level = audio.getSamples(channel).getRms() * gain;
        return level > 1.0f ? 1.0f : level;
    }

    void meterInputLED(int index, AudioBuffer& audio, int channel, float gain = 4.0f) {
        setInputLED(index, rmsLevel(audio, channel, gain));
    }

    void meterOutputLED(int index, AudioBuffer& audio, int channel, float gain = 4.0f) {
        setOutputLED(index, rmsLevel(audio, channel, gain));
    }

    static float greenOnly(float level) {
        return level * LED_GREEN_MAX;
    }
};

#endif // __ACDC_H__
