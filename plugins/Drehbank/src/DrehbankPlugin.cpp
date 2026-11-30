// DrehbankPlugin.cpp - Drehbank: a dual-filter filterbank in the manner of the Sherman Filterbank 2, as an insert
// effect for MPC OS 3.10.1+ (Force, MPC Live/One/X/Key), built on Akai's MPC Plugin SDK (framework/mpc_plugin.h).
//
// SPDX-License-Identifier: MIT
//
// Signal path (drehbank_core.h, per side):
//   in -> INPUT -> HI BOOST/CUT -> soft clip -> filter 1 -> filter 2 (SER) or both from the input (PAR)
//      -> X-MIX F1..F2 -> AM -> ENV > VCA -> DRIVE (clip at +-0.9) -> DC blocker -> OUTPUT -> MIX with the dry signal
// Each filter: SVF, SHAPE fades LP - BP - HP, -B / -B+LH fades on to the inverted band and to L+H-B; RESO 100 screams
// at a bounded level. Cutoffs move by envelope (INPUT level / MIDI / LFO trigger, or FOLLOW), LFO, audio-rate FM, key
// tracking. STEREO: true stereo (two filter pairs), MONO, or SPLIT (F1 left, F2 right).
//
// Beyond the SDK:
//   * Control In (alsa_port.h): an own ALSA port, because the MPC gives effects no MIDI. CCs on CONTROL CH set the
//     parameters (cc_param() below), notes trigger the envelope (TRIGGER = MIDI) and drive KEY TRACK.
//   * 32 preset slots = the VST programs 1..32 (the Force's PRESET list); program 0 "- aktuell -" changes nothing,
//     because the host selects program 0 on every load. Slots 1-20 hold factory sounds until SAVE overwrites them.
//     PRESET / LOAD / SAVE on the PRESET page; saved slots live in <plugin folder>/UserBank/drehbank_presets.txt.
//     A preset never changes CONTROL CH. A program re-pick right after a project load is ignored (open-mpc
//     docs/SDK-PORTING.md section 3), so a project keeps the settings it was saved with.
//   * Parameter 0 is OUTPUT (the host nudges parameter 0 on every load; the core smooths OUTPUT over 30 ms).

#include "mpc_plugin.h"
#include "drehbank_core.h"
#include "alsa_port.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <sys/stat.h>
#include <vector>

namespace {

enum Params {
    kOutput,                                     // 0: harmless when the host nudges it
    kFreq1, kReso1, kShape1, kMinusB1,           // FILTER 1
    kFreq2, kReso2, kShape2, kMinusB2,           // FILTER 2
    kHarm, kRoute, kXMix, kStereo,               // BANK
    kInput, kDrive, kMix,                        // levels (OUTPUT is parameter 0)
    kTrig, kSense, kEnvF1, kEnvF2,               // envelope trigger and depth
    kAttack, kDecay, kSustain, kRelease,         // ADSR
    kLfoRate, kLfoSync, kLfoShape, kLfoRetrig,   // LFO
    kLfoF1, kLfoF2, kVca, kFm,                   // LFO depths, ENV > VCA, FM
    kFmSrc, kAm, kAmSrc, kHiBoost,               // FM / AM sources, input shelf
    kTrack, kCtlCh, kSlot, kLoad, kSave,         // MIDI and presets
    kNumParams
};

const int kSlots = 32;
const double kSyncBeats[12] = {0, 16, 8, 4, 2, 1, 0.5, 0.25, 0.125, 2.0 / 3, 1.0 / 3, 1.0 / 6};

// knob laws (0..100 -> real units)
float cutoffHz(float v) { return 20.0f * std::pow(900.0f, v * 0.01f); }      // 20 Hz .. 18 kHz
float lfoHz(float v) { return 0.05f * std::pow(1000.0f, v * 0.01f); }        // 0.05 .. 50 Hz
float attackS(float v) { return 0.0005f * std::pow(10000.0f, v * 0.01f); }   // 0.5 ms .. 5 s
float timeS(float v) { return 0.005f * std::pow(1000.0f, v * 0.01f); }       // 5 ms .. 5 s
float senseDb(float v) { return -6.0f - 0.54f * v; }                         // -6 .. -60 dB

// Factory sounds: "id=plain;" over the start values (the ids are the parameter ids below)
struct Factory { const char *name, *state; };
const Factory kFactory[] = {
    {"INIT SWEEP", ""},
    {"SENSE WAH", "freq1=30;reso1=72;shape1=50;freq2=70;reso2=20;shape2=0;route=0;xmix=10;envf1=70;trig=0;sense=55;attack=10;decay=40;sustain=0;release=30;"},
    {"ACID SCREAM", "freq1=42;reso1=88;shape1=0;freq2=80;reso2=30;shape2=0;input=22;hiboost=2;xmix=0;envf1=55;trig=0;sense=60;attack=5;decay=38;sustain=10;release=25;output=-14;"},
    {"TALKING TWINS", "freq1=48;reso1=80;shape1=50;reso2=80;shape2=50;harm=4;route=1;xmix=50;lfof1=35;lfoshape=5;lfosync=7;input=10;output=3;"},
    {"SINGING HARMONICS", "freq1=40;reso1=96;shape1=50;reso2=94;shape2=50;harm=3;route=1;stereo=2;input=12;lfof1=12;lforate=30;output=0;"},
    {"FM SCREAMER", "freq1=55;reso1=85;shape1=0;freq2=75;reso2=40;shape2=100;fmamt=60;fmsrc=0;input=18;xmix=20;output=-13;"},
    {"CROSS FM METAL", "freq1=60;reso1=70;shape1=50;freq2=58;reso2=90;shape2=50;route=1;fmamt=70;fmsrc=1;xmix=80;stereo=2;output=4;"},
    {"RING DRONE", "freq1=50;reso1=60;shape1=50;freq2=65;reso2=60;shape2=0;amamt=80;amsrc=1;route=1;xmix=50;lfof1=20;lforate=15;mix=80;output=6;"},
    {"TEMPO GATE 16", "freq1=70;reso1=20;shape1=0;freq2=85;shape2=0;vca=95;trig=2;lfosync=7;attack=2;decay=30;sustain=0;release=10;envf1=30;output=3;"},
    {"TRANCE GATE 8", "freq1=75;reso1=35;freq2=85;vca=90;amamt=0;trig=2;lfosync=6;lfoshape=4;attack=5;decay=50;sustain=40;release=15;output=3;"},
    {"SLOW SWEEP 4 BAR", "freq1=45;reso1=75;shape1=0;freq2=70;reso2=50;shape2=50;lfof1=60;lfof2=-40;lfosync=1;lfoshape=1;"},
    {"S&H BLIPS", "freq1=55;reso1=85;shape1=50;freq2=75;shape2=0;lfof1=55;lfoshape=5;lfosync=7;xmix=0;"},
    {"PHASE NOTCH", "freq1=45;reso1=40;shape1=50;notch1=100;freq2=60;reso2=40;shape2=50;notch2=100;harm=2;lfof1=50;lfoshape=0;lforate=25;xmix=100;mix=50;output=-3;"},
    {"DRUM CRUSH", "drive=18;input=34;hiboost=2;freq1=72;reso1=55;shape1=0;freq2=85;shape2=50;reso2=45;route=1;xmix=40;mix=70;output=-12;"},
    {"TELEPHONE", "hiboost=0;freq1=56;reso1=40;shape1=50;freq2=78;reso2=10;shape2=0;xmix=0;input=12;"},
    {"FOLLOW WAH", "freq1=30;reso1=70;shape1=50;freq2=60;shape2=0;xmix=0;trig=3;sense=55;envf1=75;attack=30;release=40;output=6;"},
    {"MIDI TRACK LEAD", "freq1=35;reso1=97;shape1=50;freq2=60;reso2=30;shape2=0;xmix=0;trig=1;track=2;envf1=30;attack=5;decay=45;sustain=40;release=30;input=10;output=0;"},
    {"HI CUT SUB", "hiboost=0;freq1=35;reso1=50;shape1=0;freq2=40;reso2=30;shape2=0;input=14;xmix=50;output=-10;"},
    {"AM TREMOLO", "freq1=85;reso1=10;freq2=90;reso2=10;amamt=70;amsrc=0;lfosync=6;lfoshape=0;"},
    {"NOISE FM GRIT", "freq1=62;reso1=78;shape1=50;freq2=82;shape2=0;fmamt=45;fmsrc=2;input=16;xmix=20;mix=75;output=2;"},
};
const int kNumFactory = (int)(sizeof kFactory / sizeof kFactory[0]);
static_assert(sizeof kFactory / sizeof kFactory[0] <= 32, "more factory sounds than slots");

bool isBank(int i) { return i == kSlot || i == kLoad || i == kSave; }   // never in a preset
bool isSetup(int i) { return i == kCtlCh; }                              // the setup, not the sound

double nowSeconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

class Drehbank : public mpc::Plugin
{
public:
    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo i;
        i.name = "Drehbank";
        i.vendor = "lunarscraper";
        i.uniqueId = MPC_FOURCC('D', 'r', 'b', 'k');   // == "uid" in plugin.json
        i.version = 100;                               // 0.1.0 (as plugin.json "version")
        i.isInstrument = false;
        i.numInputs = 2;
        i.numOutputs = 2;
        i.tailSamples = 0;                             // unknown: resonance and release ring on
        return i;
    }

    Drehbank() : mpc::Plugin(makeInfo())
    {
        using namespace mpc;
        const std::vector<std::string> harm = {"FREE", "EQUAL", "x1.5", "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x16"};
        const std::vector<std::string> sync = {"FREE", "4 BAR", "2 BAR", "1 BAR", "1/2", "1/4", "1/8", "1/16", "1/32", "1/4T", "1/8T", "1/16T"};
        std::vector<std::string> ch = {"OFF"};
        for (int c = 1; c <= 16; c++) ch.push_back(std::to_string(c));
        addParam(floatParam("output", "Output", -24.0f, 12.0f, 0.0f, "", 1));
        addParam(floatParam("freq1", "Freq 1", 0.0f, 100.0f, 62.0f, "", 0));
        addParam(floatParam("reso1", "Reso 1", 0.0f, 100.0f, 35.0f, "", 0));
        addParam(floatParam("shape1", "Shape 1", 0.0f, 100.0f, 0.0f, "", 0));
        addParam(floatParam("notch1", "-B 1", 0.0f, 100.0f, 0.0f, "", 0));
        addParam(floatParam("freq2", "Freq 2", 0.0f, 100.0f, 72.0f, "", 0));
        addParam(floatParam("reso2", "Reso 2", 0.0f, 100.0f, 25.0f, "", 0));
        addParam(floatParam("shape2", "Shape 2", 0.0f, 100.0f, 50.0f, "", 0));
        addParam(floatParam("notch2", "-B 2", 0.0f, 100.0f, 0.0f, "", 0));
        addParam(choiceParam("harm", "Harmonics", harm, 0));
        addParam(choiceParam("route", "Routing", {"SER", "PAR"}, 0));
        addParam(floatParam("xmix", "X-Mix", 0.0f, 100.0f, 50.0f, "", 0));
        addParam(choiceParam("stereo", "Stereo", {"MONO", "STEREO", "SPLIT"}, 1));
        addParam(floatParam("input", "Input", 0.0f, 36.0f, 6.0f, "", 0));
        addParam(floatParam("drive", "Drive", 0.0f, 30.0f, 0.0f, "", 0));
        addParam(floatParam("mix", "Mix", 0.0f, 100.0f, 100.0f, "", 0));
        addParam(choiceParam("trig", "Trigger", {"INPUT", "MIDI", "LFO", "FOLLOW"}, 0));
        addParam(floatParam("sense", "Sense", 0.0f, 100.0f, 50.0f, "", 0));
        addParam(floatParam("envf1", "Env > F1", -100.0f, 100.0f, 0.0f, "", 0));
        addParam(floatParam("envf2", "Env > F2", -100.0f, 100.0f, 0.0f, "", 0));
        addParam(floatParam("attack", "Attack", 0.0f, 100.0f, 25.0f, "", 0));
        addParam(floatParam("decay", "Decay", 0.0f, 100.0f, 45.0f, "", 0));
        addParam(floatParam("sustain", "Sustain", 0.0f, 100.0f, 30.0f, "", 0));
        addParam(floatParam("release", "Release", 0.0f, 100.0f, 45.0f, "", 0));
        addParam(floatParam("lforate", "LFO Rate", 0.0f, 100.0f, 43.0f, "", 0));
        addParam(choiceParam("lfosync", "LFO Sync", sync, 0));
        addParam(choiceParam("lfoshape", "LFO Shape", {"SINE", "TRI", "SAW", "RAMP", "SQUARE", "S&H"}, 0));
        addParam(boolParam("lforet", "LFO Retrig", false));
        addParam(floatParam("lfof1", "LFO > F1", -100.0f, 100.0f, 0.0f, "", 0));
        addParam(floatParam("lfof2", "LFO > F2", -100.0f, 100.0f, 0.0f, "", 0));
        addParam(floatParam("vca", "Env > VCA", 0.0f, 100.0f, 0.0f, "", 0));
        addParam(floatParam("fmamt", "FM", 0.0f, 100.0f, 0.0f, "", 0));
        addParam(choiceParam("fmsrc", "FM Source", {"INPUT", "F1", "NOISE"}, 0));
        addParam(floatParam("amamt", "AM", 0.0f, 100.0f, 0.0f, "", 0));
        addParam(choiceParam("amsrc", "AM Source", {"LFO", "F1", "INPUT"}, 0));
        addParam(choiceParam("hiboost", "Hi Boost", {"CUT", "FLAT", "BOOST"}, 1));
        addParam(choiceParam("track", "Key Track", {"OFF", "HALF", "FULL"}, 0));
        Param c = choiceParam("ctlch", "Control Ch", ch, 11); c.automatable = false; addParam(c);
        Param s = intParam("slot", "Preset", 1, kSlots, 1); s.automatable = false; addParam(s);
        Param l = boolParam("load", "Load", false); l.automatable = false; addParam(l);
        Param v = boolParam("save", "Save", false); v.automatable = false; addParam(v);
        if (numParams() != kNumParams) mpc::log("Drehbank: parameter count mismatch");

        for (int i = 0; i < kNumParams; i++) notify_[i].store(false);
        loadBank();
        // VST programs: 0 = no change, 1..32 = the slots (names refreshed when a slot is saved)
        addProgram("- aktuell -", defaults());
        for (int n = 0; n < kSlots; n++) addProgram(slotTitle(n).c_str(), slotValues(n));
        alsa_.open("Drehbank");
    }

    ~Drehbank() override { alsa_.close(); }

    void prepare(double sampleRate, int /*maxBlockSize*/) override
    {
        dsp_.setSampleRate((float)sampleRate);
        dirty_.store(true);
    }

    void reset() override { dsp_.reset(); dirty_.store(true); }

    void parameterChanged(int index, float plain) override
    {
        if (index == kLoad || index == kSave) {
            const bool down = plain >= 0.5f;
            bool &was = index == kLoad ? loadDown_ : saveDown_;
            if (down && !was) {
                const int n = mpc::clamp(getInt(kSlot), 1, kSlots) - 1;
                if (index == kLoad) loadSlot(n); else saveSlot(n);
                release_[index == kLoad ? 0 : 1].store(true);   // the button springs back in the next block
            }
            was = down;
            return;
        }
        dirty_.store(true);
    }

    // The Force's PRESET list (the custom dispatcher at the end of the file sends effSetProgram here)
    void selectProgram(int prog)
    {
        if (prog < 0 || prog > kSlots) return;
        // the host re-picks the saved program right after a project load: keep the project's own settings
        if (prog == currentProgram_ && nowSeconds() - chunkLoadedAt_ < 2.0) return;
        currentProgram_ = prog;
        if (prog == 0) return;
        set(kSlot, (float)prog);   // PRESET follows, also onto an empty slot (SAVE then stores there)
        notify_[kSlot].store(true);
        displayPending_.store(true);
        loadSlot(prog - 1);
    }
    // effSetProgramName: only a saved slot has a line in the file to carry the name
    void renameProgram(const char *name)
    {
        const int n = currentProgram_ - 1;
        if (n < 0 || n >= kSlots || name == nullptr) return;
        std::lock_guard<std::mutex> lk(bankLock_);
        if (bank_[n].empty()) return;
        std::string nm(name);
        for (char &ch : nm) if (ch == '\t' || ch == '\n' || ch == '\r') ch = ' ';
        names_[n] = nm.substr(0, 23);
        writeBankLocked();
        programs_[(size_t)n + 1].name = names_[n];
    }
    void noteChunkLoad() { chunkLoadedAt_ = nowSeconds(); }

    void saveExtraState(std::vector<uint8_t> &out) override
    {
        char buf[32];
        const int len = std::snprintf(buf, sizeof buf, "prog=%d;", currentProgram_);
        out.assign(buf, buf + len);
    }
    void loadExtraState(const uint8_t *data, size_t size) override
    {
        std::string t(reinterpret_cast<const char *>(data), size);
        const size_t at = t.find("prog=");
        if (at != std::string::npos) {
            const int v = std::atoi(t.c_str() + at + 5);
            if (v >= 0 && v <= kSlots) currentProgram_ = v;
        }
    }

    void process(mpc::ProcessContext &ctx) override
    {
        alsa_.poll([this](const drehbank::MidiIn &m) { controlIn(m.status, m.d1, m.d2); });
        if (dirty_.exchange(false)) configure();

        const auto &tr = ctx.transport;
        const double bpm = tr.tempoValid && tr.bpm > 20 && tr.bpm < 1000 ? tr.bpm : 120.0;
        const double inc = bpm / 60.0 / ctx.sampleRate;
        const bool playing = tr.valid && tr.playing && tr.ppqValid;
        const double beat0 = playing ? tr.ppqPos : freeBeat_;
        freeBeat_ = beat0 + inc * ctx.numFrames;
        if (freeBeat_ > 1e7) freeBeat_ = 0;

        const float *inL = ctx.inputs[0];
        const float *inR = ctx.numInputs > 1 ? ctx.inputs[1] : ctx.inputs[0];
        float *outL = ctx.outputs[0];
        float *outR = ctx.numOutputs > 1 ? ctx.outputs[1] : ctx.outputs[0];
        if (ctx.numFrames > 0) dsp_.process(p_, inL, inR, outL, outR, (uint32_t)ctx.numFrames, beat0, inc, playing);
        for (int c = 0; c < ctx.numOutputs && c < 2; c++) {
            float *y = ctx.outputs[c];
            for (int i = 0; i < ctx.numFrames; i++) {
                if (!(y[i] > -100.0f && y[i] < 100.0f)) y[i] = 0;   // never NaN out of the plugin
                const float a = std::fabs(y[i]);                     // output safety above -3 dBFS, never above 0.99
                if (a > 0.7f) {
                    const float t = std::fmin((a - 0.7f) / 0.3f, 3.0f), t2 = t * t;
                    y[i] = std::copysign(0.7f + 0.29f * t * (27 + t2) / (27 + 9 * t2), y[i]);
                }
            }
        }

        // report what changed by itself (CCs, LOAD, the buttons springing back); one display update after a load
        for (int b = 0; b < 2; b++)
            if (release_[b].exchange(false)) { setNormalised(b == 0 ? kLoad : kSave, 0.0f); notify_[b == 0 ? kLoad : kSave].store(true); }
        bool any = false;
        for (int i = 0; i < kNumParams; i++)
            if (notify_[i].exchange(false)) { notifyHostParameterChanged(i); any = true; }
        if (updateWait_ > 0) updateWait_ -= ctx.numFrames;
        if (displayPending_.load() && updateWait_ <= 0) {
            displayPending_.store(false);
            updateWait_ = (int)(ctx.sampleRate * 0.05);
            requestDisplayUpdate();
        }
        (void)any;
    }

    bool formatValue(int index, float v, std::string &out) override
    {
        char b[48];
        switch (index) {
        case kOutput: std::snprintf(b, sizeof b, "%+.1f dB", v); break;
        case kFreq1: hz(b, sizeof b, cutoffHz(v)); break;
        case kFreq2:
            if (getInt(kHarm) > 0) std::snprintf(b, sizeof b, "= F1 %s", param(kHarm).choices[(size_t)mpc::clamp(getInt(kHarm), 0, 11)].c_str());
            else hz(b, sizeof b, cutoffHz(v));
            break;
        case kShape1: case kShape2: fade(b, sizeof b, v, "LP", "BP", "HP"); break;
        case kMinusB1: case kMinusB2: fade(b, sizeof b, v, "SHAPE", "-B", "-B+LH"); break;
        case kInput: case kDrive: std::snprintf(b, sizeof b, "+%d dB", (int)std::lround(v)); break;
        case kXMix: {
            const int u = (int)std::lround(v);
            if (u == 0) std::snprintf(b, sizeof b, "F1");
            else if (u == 100) std::snprintf(b, sizeof b, "F2");
            else std::snprintf(b, sizeof b, "%d/%d", 100 - u, u);
            break;
        }
        case kEnvF1: case kEnvF2: case kLfoF1: case kLfoF2: std::snprintf(b, sizeof b, "%+d", (int)std::lround(v)); break;
        case kLfoRate:
            if (getInt(kLfoSync) > 0) std::snprintf(b, sizeof b, "SYNC %s", param(kLfoSync).choices[(size_t)mpc::clamp(getInt(kLfoSync), 0, 11)].c_str());
            else if (lfoHz(v) < 1) std::snprintf(b, sizeof b, "%.2f Hz", lfoHz(v));
            else hz(b, sizeof b, lfoHz(v));
            break;
        case kAttack: secs(b, sizeof b, attackS(v)); break;
        case kDecay: case kRelease: secs(b, sizeof b, timeS(v)); break;
        case kSense: std::snprintf(b, sizeof b, "%d dB", (int)std::lround(senseDb(v))); break;
        case kSlot: {
            const int n = mpc::clamp((int)std::lround(v), 1, kSlots) - 1;
            std::snprintf(b, sizeof b, "%s", slotTitle(n).c_str());
            break;
        }
        case kLoad: case kSave: b[0] = 0; break;
        case kMix: case kReso1: case kReso2: case kSustain: case kVca: case kFm: case kAm:
            std::snprintf(b, sizeof b, "%d %%", (int)std::lround(v)); break;
        default: return false;
        }
        out = b;
        return true;
    }

    // ---- for the offline test ----
    void testControl(int status, int d1, int d2) { controlIn((uint8_t)status, (uint8_t)d1, (uint8_t)d2); }

private:
    void configure()
    {
        drehbank::Params &p = p_;
        p.f1 = get(kFreq1) * 0.01f; p.f2 = get(kFreq2) * 0.01f;
        p.res1 = get(kReso1) * 0.01f; p.res2 = get(kReso2) * 0.01f;
        p.shape1 = get(kShape1) * 0.01f; p.shape2 = get(kShape2) * 0.01f;
        p.notch1 = get(kMinusB1) * 0.01f; p.notch2 = get(kMinusB2) * 0.01f;
        p.harm = mpc::clamp(getInt(kHarm), 0, 11);
        p.route = mpc::clamp(getInt(kRoute), 0, 1);
        p.xmix = get(kXMix) * 0.01f;
        p.stereo = mpc::clamp(getInt(kStereo), 0, 2);
        p.inDb = get(kInput);
        p.driveDb = get(kDrive);
        p.mix = get(kMix) * 0.01f;
        p.outDb = get(kOutput);
        p.trig = mpc::clamp(getInt(kTrig), 0, 3);
        p.threshDb = senseDb(get(kSense));
        p.envF1 = get(kEnvF1) * 0.01f; p.envF2 = get(kEnvF2) * 0.01f;
        p.attackS = attackS(get(kAttack));
        p.decayS = timeS(get(kDecay));
        p.sustain = get(kSustain) * 0.01f;
        p.releaseS = timeS(get(kRelease));
        p.lfoHz = lfoHz(get(kLfoRate));
        p.lfoBeats = kSyncBeats[mpc::clamp(getInt(kLfoSync), 0, 11)];
        p.lfoShape = mpc::clamp(getInt(kLfoShape), 0, 5);
        p.lfoRetrig = getBool(kLfoRetrig);
        p.lfoF1 = get(kLfoF1) * 0.01f; p.lfoF2 = get(kLfoF2) * 0.01f;
        p.vca = get(kVca) * 0.01f;
        p.fm = get(kFm) * 0.01f; p.fm *= p.fm;   // fine at the bottom, wild at the top
        p.fmSrc = mpc::clamp(getInt(kFmSrc), 0, 2);
        p.am = get(kAm) * 0.01f;
        p.amSrc = mpc::clamp(getInt(kAmSrc), 0, 2);
        p.hi = mpc::clamp(getInt(kHiBoost), 0, 2);
        p.track = mpc::clamp(getInt(kTrack), 0, 2) * 0.5f;
    }

    // ---- Control In: CCs on CONTROL CH -> parameters, notes -> envelope / key tracking ----
    //   20 freq 1   21 reso 1   22 shape 1  23 freq 2   24 reso 2   25 shape 2  26 harmonics 27 routing
    //   28 input    29 hi boost 30 x-mix    31 mix      32 output   33 stereo   34 env>vca   35 -B 1  36 -B 2  37 drive
    //   40 fm       41 fm src   42 am       43 am src   44 env>f1   45 env>f2   46 lfo>f1    47 lfo>f2
    //   50 lfo rate 51 lfo sync 52 lfo shape 53 retrig  54 attack   55 decay    56 sustain   57 release
    //   58 trigger  59 sense    60 key track
    static int ccParam(int cc)
    {
        static const int A[15] = {kFreq1, kReso1, kShape1, kFreq2, kReso2, kShape2, kHarm, kRoute, kInput, kHiBoost, kXMix, kMix, kOutput, kStereo, kVca};
        static const int B[8] = {kFm, kFmSrc, kAm, kAmSrc, kEnvF1, kEnvF2, kLfoF1, kLfoF2};
        static const int C[11] = {kLfoRate, kLfoSync, kLfoShape, kLfoRetrig, kAttack, kDecay, kSustain, kRelease, kTrig, kSense, kTrack};
        if (cc >= 20 && cc <= 34) return A[cc - 20];
        if (cc == 35) return kMinusB1;
        if (cc == 36) return kMinusB2;
        if (cc == 37) return kDrive;
        if (cc >= 40 && cc <= 47) return B[cc - 40];
        if (cc >= 50 && cc <= 60) return C[cc - 50];
        return -1;
    }
    void controlIn(uint8_t status, uint8_t d1, uint8_t d2)
    {
        const int ch = getInt(kCtlCh);   // 0 = OFF
        if (ch == 0 || (status & 0x0F) != ch - 1) return;
        d1 &= 0x7F; d2 &= 0x7F;
        const uint8_t type = status & 0xF0;
        if (type == 0x90 && d2 > 0) { noteOn(d1); return; }
        if (type == 0x80 || type == 0x90) { noteOff(d1); return; }
        if (type != 0xB0) return;
        if (d1 == 123 || d1 == 120) { nheld_ = 0; dsp_.allNotesOff(); return; }
        const int i = ccParam(d1);
        if (i < 0) return;
        const mpc::Param &pr = param(i);
        float n = d2 / 127.0f;
        if (pr.kind == mpc::Param::Kind::Choice && pr.choices.size() > 1) {
            const float k = (float)(pr.choices.size() - 1);
            n = std::round(n * k) / k;
        } else if (pr.kind == mpc::Param::Kind::Bool) n = d2 >= 64 ? 1.0f : 0.0f;
        setNormalised(i, n);
        notify_[i].store(true);
    }
    void noteOn(int note)
    {
        removeHeld(note);
        if (nheld_ == 16) { std::memmove(held_, held_ + 1, 15 * sizeof(int)); nheld_--; }
        held_[nheld_++] = note;
        dsp_.noteOn(note);
    }
    void noteOff(int note)
    {
        removeHeld(note);
        if (nheld_ == 0) dsp_.allNotesOff();
        else dsp_.setKey(held_[nheld_ - 1]);   // back to the note still held: the filters follow, no new attack
    }
    void removeHeld(int note)
    {
        for (int k = 0; k < nheld_; k++)
            if (held_[k] == note) { std::memmove(held_ + k, held_ + k + 1, (size_t)(nheld_ - k - 1) * sizeof(int)); nheld_--; return; }
    }

    // ---- presets ----
    std::vector<float> defaults() const
    {
        std::vector<float> v((size_t)kNumParams);
        for (int i = 0; i < kNumParams; i++) v[(size_t)i] = param(i).def;
        return v;
    }
    // "id=plain;" pairs over the start values
    std::vector<float> valuesOf(const std::string &state) const
    {
        std::vector<float> v = defaults();
        for (size_t pos = 0; pos < state.size();) {
            const size_t semi = state.find(';', pos);
            if (semi == std::string::npos) break;
            const std::string kv = state.substr(pos, semi - pos);
            pos = semi + 1;
            const size_t eq = kv.find('=');
            if (eq == std::string::npos) continue;
            const std::string id = kv.substr(0, eq);
            for (int i = 0; i < kNumParams; i++)
                if (param(i).id == id && !isBank(i) && !isSetup(i)) { v[(size_t)i] = (float)std::atof(kv.c_str() + eq + 1); break; }
        }
        return v;
    }
    std::string stateString()
    {
        std::string t;
        char b[64];
        for (int i = 0; i < kNumParams; i++) {
            if (isBank(i) || isSetup(i)) continue;
            std::snprintf(b, sizeof b, "%s=%.4f;", param(i).id.c_str(), (double)get(i));
            t += b;
        }
        return t;
    }
    std::vector<float> slotValues(int n)
    {
        std::string st;
        { std::lock_guard<std::mutex> lk(bankLock_); st = bank_[n]; }
        if (!st.empty()) return valuesOf(st);
        if (n < kNumFactory) return valuesOf(kFactory[n].state);
        return defaults();
    }
    std::string slotTitle(int n)
    {
        std::lock_guard<std::mutex> lk(bankLock_);
        char b[40];
        if (bank_[n].empty()) {
            if (n < kNumFactory) std::snprintf(b, sizeof b, "%02d %s", n + 1, kFactory[n].name);
            else std::snprintf(b, sizeof b, "%02d (leer)", n + 1);
            return b;
        }
        if (!names_[n].empty()) { std::snprintf(b, sizeof b, "%02d %s", n + 1, names_[n].c_str()); return b; }
        std::snprintf(b, sizeof b, "%02d Drehbank", n + 1);
        return b;
    }
    bool slotFilled(int n)
    {
        std::lock_guard<std::mutex> lk(bankLock_);
        return !bank_[n].empty() || n < kNumFactory;
    }
    void loadSlot(int n)
    {
        if (n < 0 || n >= kSlots || !slotFilled(n)) return;   // an empty slot leaves the sound alone
        const std::vector<float> v = slotValues(n);
        for (int i = 0; i < kNumParams; i++) {
            if (isBank(i) || isSetup(i)) continue;
            set(i, v[(size_t)i]);
            notify_[i].store(true);
        }
        set(kSlot, (float)(n + 1));
        notify_[kSlot].store(true);
        currentProgram_ = n + 1;
        displayPending_.store(true);
    }
    void saveSlot(int n)
    {
        if (n < 0 || n >= kSlots) return;
        const std::string st = stateString();
        {
            std::lock_guard<std::mutex> lk(bankLock_);
            bank_[n] = st;
            if (names_[n].empty() && n < kNumFactory) names_[n] = kFactory[n].name;   // an edited factory sound keeps its name
            writeBankLocked();
        }
        programs_[(size_t)n + 1].name = slotTitle(n);
        programs_[(size_t)n + 1].plainValues = valuesOf(st);
        currentProgram_ = n + 1;
        displayPending_.store(true);
    }
    // <plugin folder>/UserBank/drehbank_presets.txt ("slot<TAB>name<TAB>state" per saved slot); DREHBANK_PRESETS overrides
    // (offline test). Inside the plugin folder, so a copy into "VST2 Plugins" next to it finds it; a new version copied
    // over the folder keeps it (the release workflow marks UserBank as user data).
    void loadBank()
    {
        if (const char *env = std::getenv("DREHBANK_PRESETS")) bankPath_ = env;
        else {
            const std::string folder = mpc::detail::computePluginFolder();   // not pluginFolder(): no static std::string
            bankDir_ = (folder.empty() ? std::string("/tmp") : folder) + "/UserBank";
            bankPath_ = bankDir_ + "/drehbank_presets.txt";
        }
        std::lock_guard<std::mutex> lk(bankLock_);
        std::FILE *f = std::fopen(bankPath_.c_str(), "r");
        if (!f) return;
        std::vector<char> line(8192);
        while (std::fgets(line.data(), (int)line.size(), f)) {
            char *s = line.data();
            s[std::strcspn(s, "\r\n")] = 0;
            char *t1 = std::strchr(s, '\t');
            char *t2 = t1 ? std::strchr(t1 + 1, '\t') : nullptr;
            const int idx = std::atoi(s);
            if (!t2 || idx < 1 || idx > kSlots) continue;
            *t1 = *t2 = 0;
            names_[idx - 1] = t1 + 1;
            bank_[idx - 1] = t2 + 1;
        }
        std::fclose(f);
    }
    bool writeBankLocked()   // whole file via a temp file: a power cut can't leave half a bank
    {
        if (!bankDir_.empty()) ::mkdir(bankDir_.c_str(), 0755);
        const std::string tmp = bankPath_ + ".tmp";
        std::FILE *f = std::fopen(tmp.c_str(), "w");
        if (!f) return false;
        for (int i = 0; i < kSlots; i++)
            if (!bank_[i].empty()) std::fprintf(f, "%d\t%s\t%s\n", i + 1, names_[i].c_str(), bank_[i].c_str());
        return std::fclose(f) == 0 && std::rename(tmp.c_str(), bankPath_.c_str()) == 0;
    }

    static void hz(char *b, size_t n, float v)
    {
        if (v >= 1000) std::snprintf(b, n, "%.2f kHz", v / 1000);
        else if (v >= 100) std::snprintf(b, n, "%.0f Hz", v);
        else std::snprintf(b, n, "%.1f Hz", v);
    }
    static void secs(char *b, size_t n, float s)
    {
        if (s < 0.01f) std::snprintf(b, n, "%.1f ms", s * 1000);
        else if (s < 1) std::snprintf(b, n, "%.0f ms", s * 1000);
        else std::snprintf(b, n, "%.2f s", s);
    }
    // a three-point fade 0..100 as "A", "A>B 40", "B", "B>C 70", "C"
    static void fade(char *b, size_t n, float v, const char *A, const char *B, const char *C)
    {
        const char *T[3] = {A, B, C};
        const float pos = mpc::clamp(v, 0.0f, 100.0f) * 0.02f;
        const int i0 = mpc::clamp((int)pos, 0, 1), pc = (int)std::lround((pos - (float)i0) * 100.0f);
        if (pc < 3) std::snprintf(b, n, "%s", T[i0]);
        else if (pc > 97) std::snprintf(b, n, "%s", T[i0 + 1]);
        else std::snprintf(b, n, "%s>%s %d", T[i0], T[i0 + 1], pc);
    }

    drehbank::Filterbank dsp_;
    drehbank::Params p_;
    drehbank::AlsaControlIn alsa_;
    std::atomic<bool> dirty_{true};
    std::atomic<bool> notify_[kNumParams];
    std::atomic<bool> release_[2] = {{false}, {false}};
    std::atomic<bool> displayPending_{false};
    int updateWait_ = 0;
    bool loadDown_ = false, saveDown_ = false;
    double freeBeat_ = 0;
    double chunkLoadedAt_ = -100;
    int held_[16] = {0}, nheld_ = 0;
    std::mutex bankLock_;
    std::string bank_[kSlots], names_[kSlots];
    std::string bankPath_, bankDir_;
};

// ---- entry: the SDK's own, with the program opcodes routed to the slot bank -------------------------------------
namespace {
VstIntPtr drehbankDispatcher(AEffect *e, VstInt32 opcode, VstInt32 index, VstIntPtr value, void *ptr, float opt)
{
    Drehbank *d = static_cast<Drehbank *>(mpc::detail::self(e));
    if (d != nullptr) {
        if (opcode == effSetProgram) { d->selectProgram((int)value); return 0; }
        if (opcode == effSetProgramName) { d->renameProgram(static_cast<const char *>(ptr)); return 0; }
        if (opcode == effSetChunk) {
            const VstIntPtr r = mpc::detail::dispatcher(e, opcode, index, value, ptr, opt);
            d->noteChunkLoad();
            return r;
        }
    }
    return mpc::detail::dispatcher(e, opcode, index, value, ptr, opt);
}
}  // namespace

extern "C" MPC_EXPORT AEffect *VSTPluginMain(audioMasterCallback host)
{
    if (host != nullptr && host(nullptr, audioMasterVersion, 0, 0, nullptr, 0.0f) == 0) return nullptr;   // VST1-only host
    AEffect *e = mpc::detail::createEffect(new Drehbank(), host);
    if (e != nullptr) e->dispatcher = &drehbankDispatcher;
    return e;
}

#ifdef DREHBANK_TEST
extern "C" MPC_EXPORT void drehbank_test_control(AEffect *e, int status, int d1, int d2)
{
    static_cast<Drehbank *>(mpc::detail::self(e))->testControl(status, d1, d2);
}
#endif
