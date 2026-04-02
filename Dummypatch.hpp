#include "Patch.h"

class DummyPatch : public Patch {
public:
    DummyPatch() {}
    void processAudio(AudioBuffer& buffer) {
        // pass-through
    }
};
