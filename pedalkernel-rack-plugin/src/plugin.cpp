#include "rack.hpp"
#include "pedalkernel_rack_abi.h"

#include <cmath>
#include <cstdint>
#include <vector>

using namespace rack;

Plugin *pluginInstance;

struct PassiveStage : engine::Module {
    enum InputIds { AUDIO_INPUT, NUM_INPUTS };
    enum OutputIds { AUDIO_OUTPUT, NUM_OUTPUTS };
    enum LightIds { ERROR_LIGHT, NUM_LIGHTS };

    std::vector<uint8_t> source;
    PkRackHandle *processor = nullptr;
    bool failed = true;

    PassiveStage() {
        config(0, NUM_INPUTS, NUM_OUTPUTS, NUM_LIGHTS);
        configInput(AUDIO_INPUT, "Audio/CV voltage");
        configOutput(AUDIO_OUTPUT, "Processed voltage");
        configBypass(AUDIO_INPUT, AUDIO_OUTPUT);
        source = system::readFile(asset::plugin(pluginInstance, "res/passive_stage.pedal"));
    }

    ~PassiveStage() override {
        pk_rack_destroy(processor);
    }

    void onSampleRateChange(const SampleRateChangeEvent &event) override {
        if (source.empty()) {
            failed = true;
            return;
        }
        const PkRackCreateResult next =
            pk_rack_create(source.data(), source.size(), event.sampleRate);
        if (next.status != PK_RACK_OK) {
            failed = true;
            return;
        }
        pk_rack_destroy(processor);
        processor = next.handle;
        failed = false;
    }

    void process(const ProcessArgs &args) override {
        (void)args;
        float output = 0.0f;
        if (processor != nullptr && !failed) {
            output = pk_rack_process(processor, inputs[AUDIO_INPUT].getVoltage());
            if (!std::isfinite(output)) {
                output = 0.0f;
                failed = true;
            }
        }
        outputs[AUDIO_OUTPUT].setVoltage(output);
        lights[ERROR_LIGHT].setBrightness(failed ? 1.0f : 0.0f);
    }
};

struct PanelLegend : widget::Widget {
    PanelLegend() {
        box.size = Vec(90, 380);
    }

    void draw(const DrawArgs &args) override {
        if (!APP || !APP->window || !APP->window->uiFont) return;
        nvgFontFaceId(args.vg, APP->window->uiFont->handle);
        nvgTextAlign(args.vg, NVG_ALIGN_CENTER | NVG_ALIGN_MIDDLE);
        nvgFillColor(args.vg, nvgRGB(232, 236, 235));
        auto label = [&](float y, float size, const char *text) {
            nvgFontSize(args.vg, size);
            nvgText(args.vg, 45, y, text, nullptr);
        };
        label(27, 9, "PEDALKERNEL");
        label(62, 12, "WDF");
        label(88, 7, "PASSIVE STAGE");
        label(137, 8, "INPUT");
        label(211, 8, "ERROR");
        label(307, 8, "OUTPUT");
        label(352, 7, "EXPERIMENTAL");
    }
};

struct PassiveStageWidget : app::ModuleWidget {
    explicit PassiveStageWidget(PassiveStage *module) {
        setModule(module);
        setPanel(createPanel(asset::plugin(pluginInstance, "res/panel.svg")));
        addChild(createWidget<PanelLegend>(Vec(0, 0)));
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(15.24, 36)), module,
                                                  PassiveStage::AUDIO_INPUT));
        addChild(createLightCentered<MediumLight<RedLight>>(mm2px(Vec(15.24, 65)),
                                                           module, PassiveStage::ERROR_LIGHT));
        addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(15.24, 94)), module,
                                                    PassiveStage::AUDIO_OUTPUT));
    }
};

Model *modelPassiveStage = createModel<PassiveStage, PassiveStageWidget>("PassiveStage");

void init(Plugin *plugin) {
    pluginInstance = plugin;
    plugin->addModel(modelPassiveStage);
}
