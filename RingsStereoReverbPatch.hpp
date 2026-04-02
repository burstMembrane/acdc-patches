#include "DattorroStereoReverb.hpp"
#include "Patch.h"
#include "Nonlinearity.hpp"
#include "SmoothValue.h"
#include "ACDC.h"

#define P_DECAY PARAMETER_A
#define P_DIFFUSION PARAMETER_B
#define P_DAMP PARAMETER_C
#define P_AMOUNT PARAMETER_D
#define P_MOD PARAMETER_AE
#define P_GAIN PARAMETER_AF

// Longer tank delays for more delay-like character at low diffusion
const size_t acdc_delays[] = {
    150, 214, 319, 527,       // input diffusers L
    126, 191, 344, 569,       // input diffusers R
    8728, 10760, 18004,       // tank delays L (4x rings)
    10100, 8788, 25248,       // tank delays R (4x rings)
};

using Saturator = AntialiasedThirdOrderPolynomial;
using RingsReverb = DattorroStereoReverb<>;

class RingsStereoReverbPatch : public Patch {
public:
    ACDC acdc;
    RingsReverb* reverb;
    SmoothFloat gain = SmoothFloat(0.99);
    SmoothFloat reverb_amount = SmoothFloat(0.99);
    SmoothFloat reverb_diffusion = SmoothFloat(0.99);
    SmoothFloat reverb_decay = SmoothFloat(0.98);
    SmoothFloat reverb_damping = SmoothFloat(0.98);
    SmoothFloat ext_mod = SmoothFloat(0.98);
    bool max_reverb = false;
    Saturator* saturators[2];

    RingsStereoReverbPatch() : acdc(this) {
        registerParameter(P_AMOUNT, "Mix");
        setParameterValue(P_AMOUNT, 0.75);
        registerParameter(P_DECAY, "Decay");
        setParameterValue(P_DECAY, 0.7);
        registerParameter(P_DIFFUSION, "Diffusion");
        setParameterValue(P_DIFFUSION, 0.7);
        registerParameter(P_DAMP, "Brightness");
        setParameterValue(P_DAMP, 0.7);
        registerParameter(P_MOD, "Exp");
        setParameterValue(P_MOD, 0.0);
        registerParameter(P_GAIN, "Gain");
        setParameterValue(P_GAIN, 1.0);
        reverb = RingsReverb::create(getBlockSize(), getSampleRate(), acdc_delays);
        reverb->setModulation(4460, 40, 6261, 50);
        saturators[0] = Saturator::create();
        saturators[1] = Saturator::create();
    }
    ~RingsStereoReverbPatch() {
        RingsReverb::destroy(reverb);
        Saturator::destroy(saturators[0]);
        Saturator::destroy(saturators[1]);
    }
    void buttonChanged(PatchButtonId bid, uint16_t value, uint16_t samples) override {
        if (bid == BUTTON_1 && value)
            max_reverb = !max_reverb;
    }
    void processAudio(AudioBuffer& buffer) {
        gain = getParameterValue(P_GAIN) * 0.5;
        buffer.multiply(gain);

        // CV modulation
        float cvTankSize = acdc.readCV(buffer, ACDC::CV_IN_1);
        float cvDamp = acdc.readCV(buffer, ACDC::CV_IN_2);

        float tankScale = 0.1f + cvTankSize * 0.9f;
        reverb->setTankSize(tankScale);

        ext_mod = getParameterValue(P_MOD);
        reverb_amount = getParameterValue(P_AMOUNT);
        reverb->setAmount(reverb_amount);
        float raw_decay = getParameterValue(P_DECAY);
        raw_decay += (0.998f - raw_decay) * ext_mod;
        reverb_decay = max_reverb ? 0.997f : raw_decay;
        reverb->setDecay(reverb_decay);

        float raw_diffusion = getParameterValue(P_DIFFUSION);
        reverb_diffusion = raw_diffusion * raw_diffusion;
        reverb->setDiffusion(reverb_diffusion);

        float raw_damping = getParameterValue(P_DAMP) + cvDamp * 0.3f;
        if (raw_damping > 0.998f) raw_damping = 0.998f;
        raw_damping += (0.998f - raw_damping) * ext_mod;
        reverb_damping = max_reverb ? 0.997f : raw_damping;
        reverb->setDamping(reverb_damping);
        reverb->process(buffer, buffer);

        for (int i = 0; i < 2; i++) {
            FloatArray t = buffer.getSamples(i);
            saturators[i]->process(t, t);
        }

        // LEDs
        acdc.meterInputLED(0, buffer, ACDC::AUDIO_L);
        acdc.meterInputLED(1, buffer, ACDC::AUDIO_R);
        acdc.setInputLED(2, cvTankSize);
        acdc.setInputLED(3, cvDamp);
        acdc.meterOutputLED(0, buffer, ACDC::AUDIO_L);
        acdc.meterOutputLED(1, buffer, ACDC::AUDIO_R);
    }
};
