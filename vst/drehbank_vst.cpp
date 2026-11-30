/* =============================================================================
 * drehbank_vst.cpp - Drehbank: a dual-filter filterbank in the manner of the Sherman Filterbank 2, as a VST2
 * insert effect for the MPC OS plugin host (Force, MPC Live/One/X/Key), armhf. The DSP is drehbank_core.h.
 * Hand-written plug-in (no wrapper, no SDK), built like mpc-vst-filter's vfilter_vst.cpp:
 *  - CONTROL IN: an own ALSA sequencer port "Control In" (client "Drehbank") subscribes itself to every hardware
 *    MIDI input (also ones plugged in later). On CONTROL CH (OFF, 1-16, start 11): CCs set the parameters
 *    (cc_param() below, README), notes trigger the envelope (TRIGGER = MIDI) and move the filters (KEY TRACK).
 *    A MIDI track can pick the port as its output - an insert effect gets no notes from MPC itself.
 *  - 32 preset slots in the Force's PRESET list and on the PRESET page (LOAD/SAVE), pattern of mpc-vst-rattler:
 *    one text file next to the plugin folder, factory sounds in the first slots until SAVE overwrites them.
 *  - MPC toggles parameter 0 on insert and every STOP: held back and dropped if it ends where it started.
 *  - Only one UpdateDisplay per 50 ms; plain host writes send none (mpc-vst-plugins wrapper fix 2026-10-21).
 * MIT license (see ../LICENSE). No affiliation with Sherman Productions.
 * ========================================================================== */
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <mutex>
#include <string>
#include <vector>

#include "params.h"
#include "popup.h"    /* mpc-vst-plugins wrapper/popup.h, copied into build/ by build.sh */
#include "drehbank_core.h"
#ifndef NO_ALSA
#include <alsa/asoundlib.h>
#endif

/* ---- VST2 ABI (hand-written; no Steinberg SDK) ---------------------------- */
struct AEffect;
typedef intptr_t (*audioMasterCallback)(AEffect *, int32_t, int32_t, intptr_t, void *, float);
struct AEffect {
    int32_t magic;
    intptr_t (*dispatcher)(AEffect *, int32_t, int32_t, intptr_t, void *, float);
    void (*process)(AEffect *, float **, float **, int32_t);
    void (*setParameter)(AEffect *, int32_t, float);
    float (*getParameter)(AEffect *, int32_t);
    int32_t numPrograms, numParams, numInputs, numOutputs, flags;
    intptr_t resvd1, resvd2;
    int32_t initialDelay, realQualities, offQualities;
    float ioRatio;
    void *object, *user;
    int32_t uniqueID, version;
    void (*processReplacing)(AEffect *, float **, float **, int32_t);
    void (*processDoubleReplacing)(AEffect *, double **, double **, int32_t);
    char future[56];
};
enum {
    effOpen = 0, effClose = 1, effSetProgram = 2, effGetProgram = 3, effSetProgramName = 4, effGetProgramName = 5,
    effGetParamLabel = 6, effGetParamDisplay = 7, effGetParamName = 8,
    effSetSampleRate = 10, effSetBlockSize = 11, effMainsChanged = 12, effGetChunk = 23,
    effSetChunk = 24, effProcessEvents = 25, effCanBeAutomated = 26, effGetProgramNameIndexed = 29, effGetPlugCategory = 35,
    effGetEffectName = 45, effGetVendorString = 47, effGetProductString = 48,
    effGetVendorVersion = 49, effCanDo = 51, effGetVstVersion = 58,
};
enum { audioMasterAutomate = 0, audioMasterGetTime = 7, audioMasterUpdateDisplay = 42 };
enum { kVstTransportPlaying = 1 << 1, kVstPpqPosValid = 1 << 9, kVstTempoValid = 1 << 10 };
typedef struct {
    double samplePos, sampleRate, nanoSeconds, ppqPos, tempo, barStartPos, cycleStartPos, cycleEndPos;
    int32_t timeSigNumerator, timeSigDenominator, smpteOffset, smpteFrameRate, samplesToNextClock, flags;
} VstTimeInfo;
enum { effFlagsCanReplacing = 1 << 4, effFlagsProgramChunks = 1 << 5 };

/* ---- the parameters, by key (module.json); IDX[] is their position in the generated PARAMS[] ---- */
enum {
    FREQ1, RESO1, SHAPE1, NOTCH1, FREQ2, RESO2, SHAPE2, NOTCH2, HARM, ROUTE,
    INPUT, HIBOOST, XMIX, MIX, OUTPUT, STEREO, VCA, CTLCH,
    FMAMT, FMSRC, AMAMT, AMSRC, ENVF1, ENVF2, LFOF1, LFOF2,
    LFORATE, LFOSYNC, LFOSHAPE, LFORET, ATTACK, DECAY, SUSTAIN, RELEASE,
    TRIG, SENSE, TRACK, SLOT, LOAD, SAVE, DRIVE, NKEYS
};
static const char *const KEYS[NKEYS] = {
    "freq1", "reso1", "shape1", "notch1", "freq2", "reso2", "shape2", "notch2", "harm", "route",
    "input", "hiboost", "xmix", "mix", "output", "stereo", "vca", "ctlch",
    "fmamt", "fmsrc", "amamt", "amsrc", "envf1", "envf2", "lfof1", "lfof2",
    "lforate", "lfosync", "lfoshape", "lforet", "attack", "decay", "sustain", "release",
    "trig", "sense", "track", "slot", "load", "save", "drive",
};
static int IDX[NKEYS];
static int KEY_OF[NPARAMS];   /* PARAMS[] position -> key enum, -1 = not ours (a popup's hidden open flag) */
static bool is_trigger_key(int k) { return k == LOAD || k == SAVE; }
/* slot and the buttons: never part of a chunk or a preset */
static bool is_bank(int i) { const int k = KEY_OF[i]; return k < 0 || k == SLOT || is_trigger_key(k); }
/* CONTROL CH is a setting of the setup, not of the sound: in the project chunk, never in a preset */
static bool is_setup(int i) { return KEY_OF[i] == CTLCH; }
/* LFO SYNC: cycle length in quarters (0 = FREE, the RATE knob) */
static const double SYNC_BEATS[12] = {0, 16, 8, 4, 2, 1, 0.5, 0.25, 0.125, 2.0 / 3, 1.0 / 3, 1.0 / 6};

struct Plugin {
    AEffect fx;
    audioMasterCallback master = nullptr;
    std::atomic<float> cache[NPARAMS];
    std::atomic<int> notify[NPARAMS];
    float open[NPARAMS] = {0};
    volatile int release[NPARAMS] = {0};
    bool down[NPARAMS] = {false};
    std::atomic<bool> dirty{true};
    std::atomic<int> cur{0};          /* selected preset slot, 0-based */
    std::atomic<bool> has_pend0{false};
    float pend0 = 0, pend0_from = 0;
    drehbank::Filterbank dsp;
    drehbank::Params p;
    float sr = 44100;
    double free_beat = 0;
    std::vector<uint8_t> chunk;
    bool need_update = false;
    int update_wait = 0;
#ifndef NO_ALSA
    snd_seq_t *seq = nullptr;
#endif
    int ctl_port = -1, port_slot = -1;
    int held[16] = {0}, nheld = 0;    /* notes held on Control In (last one wins) */
};

static int param_index(const char *key) {
    for (int i = 0; i < NPARAMS; i++) if (!std::strcmp(PARAMS[i].key, key)) return i;
    return -1;
}
static float clamp01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }
static int clampi(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }
static void copy_str(void *dst, const char *s, size_t max) {
    std::strncpy((char *)dst, s, max - 1);
    ((char *)dst)[max - 1] = 0;
}
static int norm_to_ui(const param_t *p, float n) {
    if (p->nopts) return (int)std::lround(clamp01(n) * (p->nopts - 1));
    return (int)std::lround(p->min + (p->max - p->min) * clamp01(n));
}
static float ui_to_norm(const param_t *p, double v) {
    if (p->nopts) return p->nopts > 1 ? clamp01((float)(v / (p->nopts - 1))) : 0.0f;
    return p->max > p->min ? clamp01((float)((v - p->min) / (p->max - p->min))) : 0.0f;
}
/* a knob at full resolution (the integer range only names its ends), a switch as its index */
static float val_at(Plugin *w, int i) {
    const param_t *p = &PARAMS[i];
    const float n = w->cache[i].load();
    if (p->nopts) return (float)norm_to_ui(p, n);
    return p->min + (p->max - p->min) * clamp01(n);
}
static float val(Plugin *w, int k) { return IDX[k] < 0 ? 0.0f : val_at(w, IDX[k]); }
static int sel(Plugin *w, int k) { return (int)std::lround(val(w, k)); }
static float nrm(Plugin *w, int k) { return IDX[k] < 0 ? 0.0f : w->cache[IDX[k]].load(); }
static void set_val(Plugin *w, int i, double v) {
    if (i < 0) return;
    w->cache[i].store(ui_to_norm(&PARAMS[i], v));
    w->notify[i].store(1);
}
static void start(Plugin *w, int k, double v) { set_val(w, IDX[k], v); }
static void set_norm(Plugin *w, int i, float n) { if (i >= 0) { w->cache[i].store(clamp01(n)); w->notify[i].store(1); } }

struct NoDenormals {
#if defined(__arm__) && defined(__ARM_FP)
    uint32_t old = 0;
    NoDenormals() { asm volatile("vmrs %0, fpscr" : "=r"(old)); asm volatile("vmsr fpscr, %0" : : "r"(old | (1u << 24))); }
    ~NoDenormals() { asm volatile("vmsr fpscr, %0" : : "r"(old)); }
#elif defined(__x86_64__) || defined(__i386__)
    unsigned old = __builtin_ia32_stmxcsr();
    NoDenormals() { __builtin_ia32_ldmxcsr(old | 0x8040); }
    ~NoDenormals() { __builtin_ia32_ldmxcsr(old); }
#endif
};

/* knob laws, shared by configure() and the readouts */
static float cutoff_hz(float n) { return 20.0f * std::pow(900.0f, n); }       /* 20 Hz .. 18 kHz */
static float lfo_hz(float n) { return 0.05f * std::pow(1000.0f, n); }         /* 0.05 .. 50 Hz */
static float attack_s(float n) { return 0.0005f * std::pow(10000.0f, n); }    /* 0.5 ms .. 5 s */
static float time_s(float n) { return 0.005f * std::pow(1000.0f, n); }        /* 5 ms .. 5 s */
static float sense_db(float n) { return -6.0f - 54.0f * n; }                  /* SENSE 0..100 -> threshold -6 .. -60 dB */

static void configure(Plugin *w) {
    drehbank::Params &p = w->p;
    p.f1 = nrm(w, FREQ1); p.f2 = nrm(w, FREQ2);
    p.res1 = val(w, RESO1) / 100.0f; p.res2 = val(w, RESO2) / 100.0f;
    p.shape1 = nrm(w, SHAPE1); p.shape2 = nrm(w, SHAPE2);      /* full resolution: a smooth fade */
    p.notch1 = nrm(w, NOTCH1); p.notch2 = nrm(w, NOTCH2);
    p.harm = clampi(sel(w, HARM), 0, 11);
    p.route = clampi(sel(w, ROUTE), 0, 1);
    p.inDb = val(w, INPUT);
    p.hi = clampi(sel(w, HIBOOST), 0, 2);
    p.xmix = val(w, XMIX) / 100.0f;
    p.mix = val(w, MIX) / 100.0f;
    p.outDb = val(w, OUTPUT);
    p.stereo = clampi(sel(w, STEREO), 0, 2);
    p.vca = val(w, VCA) / 100.0f;
    p.fm = val(w, FMAMT) / 100.0f; p.fm *= p.fm;            /* fine at the bottom, wild at the top */
    p.fmSrc = clampi(sel(w, FMSRC), 0, 2);
    p.am = val(w, AMAMT) / 100.0f;
    p.amSrc = clampi(sel(w, AMSRC), 0, 2);
    p.envF1 = val(w, ENVF1) / 100.0f; p.envF2 = val(w, ENVF2) / 100.0f;
    p.lfoF1 = val(w, LFOF1) / 100.0f; p.lfoF2 = val(w, LFOF2) / 100.0f;
    p.lfoHz = lfo_hz(nrm(w, LFORATE));
    p.lfoBeats = SYNC_BEATS[clampi(sel(w, LFOSYNC), 0, 11)];
    p.lfoShape = clampi(sel(w, LFOSHAPE), 0, 5);
    p.lfoRetrig = sel(w, LFORET) == 1;
    p.attackS = attack_s(nrm(w, ATTACK));
    p.decayS = time_s(nrm(w, DECAY));
    p.sustain = val(w, SUSTAIN) / 100.0f;
    p.releaseS = time_s(nrm(w, RELEASE));
    p.trig = clampi(sel(w, TRIG), 0, 3);
    p.threshDb = sense_db(nrm(w, SENSE));
    p.track = sel(w, TRACK) * 0.5f;
    p.driveDb = val(w, DRIVE);
}

/* the start values: a clean, gentle sweep a fresh instance can be heard with */
static void start_values(Plugin *w) {
    start(w, FREQ1, 62); start(w, RESO1, 35); start(w, SHAPE1, 0); start(w, NOTCH1, 0);
    start(w, FREQ2, 72); start(w, RESO2, 25); start(w, SHAPE2, 50); start(w, NOTCH2, 0);
    start(w, HARM, 0); start(w, ROUTE, 0);
    start(w, INPUT, 6); start(w, HIBOOST, 1); start(w, XMIX, 50); start(w, MIX, 100); start(w, OUTPUT, 0);
    start(w, STEREO, 1); start(w, VCA, 0);
    start(w, FMAMT, 0); start(w, FMSRC, 0); start(w, AMAMT, 0); start(w, AMSRC, 0);
    start(w, ENVF1, 0); start(w, ENVF2, 0); start(w, LFOF1, 0); start(w, LFOF2, 0);
    start(w, LFORATE, 43); start(w, LFOSYNC, 0); start(w, LFOSHAPE, 0); start(w, LFORET, 0);
    start(w, ATTACK, 25); start(w, DECAY, 45); start(w, SUSTAIN, 30); start(w, RELEASE, 45);
    start(w, TRIG, 0); start(w, SENSE, 50); start(w, TRACK, 0);
    start(w, DRIVE, 0);
}

/* ---- state as text: "key=value;" (real values), restored by key: later versions keep old projects loading ---- */
static std::string build_state(Plugin *w, bool with_setup) {
    std::string t;
    char buf[96];
    for (int i = 0; i < NPARAMS; i++) {
        if (is_bank(i) || (!with_setup && is_setup(i))) continue;
        std::snprintf(buf, sizeof buf, "%s=%.4f;", PARAMS[i].key, (double)val_at(w, i));
        t += buf;
    }
    return t;
}
static void apply_state(Plugin *w, const std::string &t, bool with_setup) {
    for (size_t pos = 0; pos < t.size();) {
        size_t semi = t.find(';', pos);
        if (semi == std::string::npos) break;
        std::string kv = t.substr(pos, semi - pos);
        pos = semi + 1;
        size_t eq = kv.find('=');
        if (eq == std::string::npos) continue;
        const std::string key = kv.substr(0, eq);
        if (key == "prog") {
            const int v = std::atoi(kv.c_str() + eq + 1);
            if (with_setup && v >= 0 && v < 32) w->cur.store(v);
            continue;
        }
        const int i = param_index(key.c_str());
        if (i >= 0 && !is_bank(i) && (with_setup || !is_setup(i))) set_val(w, i, std::atof(kv.c_str() + eq + 1));
    }
    w->dirty.store(true);
}

/* ---- preset bank (pattern of mpc-vst-rattler) --------------------------------------------------
 * 32 slots shared by every Drehbank instance, in one text file ("index<TAB>name<TAB>state" per saved slot)
 * next to the plugin folder. The slots are the plugin's VST programs (the Force's PRESET list); the first
 * ones hold factory sounds until SAVE overwrites them. Keys a factory state leaves out stay at the start values. */
#define NSLOTS 32
static std::mutex g_bank_lock;
static bool g_bank_loaded;
static std::string g_slot_chunk[NSLOTS], g_slot_name[NSLOTS], g_bank_path;

static const struct { const char *name, *state; } FACTORY[] = {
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
enum { NFACTORY = (int)(sizeof FACTORY / sizeof FACTORY[0]) };
static_assert(NFACTORY <= NSLOTS, "more factory sounds than slots");

/* Next to the plugin's own folder rather than inside it, so reinstalling the plugin folder keeps the presets;
 * inside it if the parent can't be written. /proc/self/maps has the path. DREHBANK_PRESETS overrides it (test). */
static std::string so_dir() {
    std::string dir;
    if (FILE *f = std::fopen("/proc/self/maps", "r")) {
        char line[1024];
        while (std::fgets(line, sizeof line, f)) {
            char *p = std::strstr(line, "/drehbank.so");
            char *first = std::strchr(line, '/');
            if (!p || !first || first > p) continue;
            dir.assign(first, (size_t)(p - first));
            break;
        }
        std::fclose(f);
    }
    return dir;
}
static void bank_load_locked() {
    if (g_bank_loaded) return;
    g_bank_loaded = true;
    g_bank_path.clear();
    if (const char *env = std::getenv("DREHBANK_PRESETS")) g_bank_path = env;
    else {
        std::string dir = so_dir(), cand[2];
        if (dir.empty()) dir = "/tmp";
        size_t cut = dir.rfind('/');
        cand[0] = (cut != std::string::npos && cut > 0 ? dir.substr(0, cut) : dir) + "/drehbank_presets.txt";
        cand[1] = dir + "/drehbank_presets.txt";
        for (const std::string &c : cand)
            if (FILE *f = std::fopen(c.c_str(), "r")) { std::fclose(f); g_bank_path = c; break; }
        for (int i = 0; i < 2 && g_bank_path.empty(); i++)
            if (FILE *f = std::fopen(cand[i].c_str(), "a")) { std::fclose(f); g_bank_path = cand[i]; }
    }
    if (g_bank_path.empty()) return;
    if (FILE *f = std::fopen(g_bank_path.c_str(), "r")) {
        static char line[4096];
        while (std::fgets(line, sizeof line, f)) {
            line[std::strcspn(line, "\r\n")] = 0;
            char *t1 = std::strchr(line, '\t');
            char *t2 = t1 ? std::strchr(t1 + 1, '\t') : nullptr;
            int idx = std::atoi(line);
            if (!t2 || idx < 1 || idx > NSLOTS) continue;
            *t1 = *t2 = 0;
            g_slot_name[idx - 1] = t1 + 1;
            g_slot_chunk[idx - 1] = t2 + 1;
        }
        std::fclose(f);
    }
}
static bool bank_write_locked() {   /* whole file via a temp file: a power cut can't leave half a bank */
    if (g_bank_path.empty()) return false;
    std::string tmp = g_bank_path + ".tmp";
    FILE *f = std::fopen(tmp.c_str(), "w");
    if (!f) return false;
    for (int i = 0; i < NSLOTS; i++)
        if (!g_slot_chunk[i].empty())
            std::fprintf(f, "%d\t%s\t%s\n", i + 1, g_slot_name[i].c_str(), g_slot_chunk[i].c_str());
    return std::fclose(f) == 0 && std::rename(tmp.c_str(), g_bank_path.c_str()) == 0;
}
static std::string slot_title(int i) {
    std::lock_guard<std::mutex> lk(g_bank_lock);
    char buf[32];
    if (g_slot_chunk[i].empty()) {
        if (i < NFACTORY) return FACTORY[i].name;
        std::snprintf(buf, sizeof buf, "%02d (leer)", i + 1);
        return buf;
    }
    if (!g_slot_name[i].empty()) return g_slot_name[i];
    std::snprintf(buf, sizeof buf, "Drehbank %02d", i + 1);
    return buf;
}
static void slot_load(Plugin *w) {
    const int n = clampi(w->cur.load(), 0, NSLOTS - 1);
    std::string c;
    bool have = false;
    { std::lock_guard<std::mutex> lk(g_bank_lock); c = g_slot_chunk[n]; have = !c.empty(); }
    if (!have && n < NFACTORY) { c = FACTORY[n].state; have = true; }
    if (!have) return;                 /* an empty slot leaves the current sound alone */
    const int ch = IDX[CTLCH] >= 0 ? sel(w, CTLCH) : 0;   /* the setup stays */
    start_values(w);
    if (IDX[CTLCH] >= 0) start(w, CTLCH, ch);
    apply_state(w, c, false);
}
static bool slot_save(Plugin *w) {
    const int n = clampi(w->cur.load(), 0, NSLOTS - 1);
    const std::string c = build_state(w, false);
    std::lock_guard<std::mutex> lk(g_bank_lock);
    g_slot_chunk[n] = c;
    if (g_slot_name[n].empty() && n < NFACTORY) g_slot_name[n] = FACTORY[n].name;   /* an edited factory sound keeps its name */
    return bank_write_locked();
}

/* ---- control by MIDI (Control In) ------------------------------------------------------------------
 * CC on CONTROL CH -> parameter, 0..127 over the whole range (lists take the nearest option):
 *   20 freq 1   21 reso 1   22 shape 1  23 freq 2   24 reso 2   25 shape 2  26 harmonics 27 routing
 *   28 input    29 hi boost 30 x-mix    31 mix      32 output   33 stereo   34 env>vca   35 -B 1     36 -B 2      37 drive
 *   40 fm       41 fm src   42 am       43 am src   44 env>f1   45 env>f2   46 lfo>f1    47 lfo>f2
 *   50 lfo rate 51 lfo sync 52 lfo shape 53 retrig  54 attack   55 decay    56 sustain   57 release
 *   58 trigger  59 sense    60 key track
 * Notes on CONTROL CH: trigger the envelope (TRIGGER = MIDI) and move the filters (KEY TRACK). */
static int cc_param(int cc) {
    static const int A[15] = {FREQ1, RESO1, SHAPE1, FREQ2, RESO2, SHAPE2, HARM, ROUTE, INPUT, HIBOOST, XMIX, MIX, OUTPUT, STEREO, VCA};
    static const int B[8] = {FMAMT, FMSRC, AMAMT, AMSRC, ENVF1, ENVF2, LFOF1, LFOF2};
    static const int C[11] = {LFORATE, LFOSYNC, LFOSHAPE, LFORET, ATTACK, DECAY, SUSTAIN, RELEASE, TRIG, SENSE, TRACK};
    if (cc >= 20 && cc <= 34) return IDX[A[cc - 20]];
    if (cc == 35) return IDX[NOTCH1];
    if (cc == 36) return IDX[NOTCH2];
    if (cc == 37) return IDX[DRIVE];
    if (cc >= 40 && cc <= 47) return IDX[B[cc - 40]];
    if (cc >= 50 && cc <= 60) return IDX[C[cc - 50]];
    return -1;
}
static void note_on(Plugin *w, int note) {
    for (int k = 0; k < w->nheld; k++) if (w->held[k] == note) { std::memmove(w->held + k, w->held + k + 1, (w->nheld - k - 1) * sizeof(int)); w->nheld--; break; }
    if (w->nheld == 16) { std::memmove(w->held, w->held + 1, 15 * sizeof(int)); w->nheld--; }
    w->held[w->nheld++] = note;
    w->dsp.noteOn(note);
}
static void note_off(Plugin *w, int note) {
    for (int k = 0; k < w->nheld; k++) if (w->held[k] == note) { std::memmove(w->held + k, w->held + k + 1, (w->nheld - k - 1) * sizeof(int)); w->nheld--; break; }
    if (w->nheld == 0) w->dsp.allNotesOff();
    else w->dsp.setKey(w->held[w->nheld - 1]);   /* back to the note still held: the filters follow, no new attack */
}
static void control_in(Plugin *w, uint8_t status, uint8_t d1, uint8_t d2) {
    if (IDX[CTLCH] < 0) return;
    const int ch = sel(w, CTLCH);   /* 0 = OFF */
    if (ch == 0 || (status & 0x0F) != ch - 1) return;
    d1 &= 0x7F; d2 &= 0x7F;
    const uint8_t type = status & 0xF0;
    if (type == 0x90 && d2 > 0) { note_on(w, d1); return; }
    if (type == 0x80 || type == 0x90) { note_off(w, d1); return; }
    if (type != 0xB0) return;
    if (d1 == 123 || d1 == 120) { w->nheld = 0; w->dsp.allNotesOff(); return; }
    const int i = cc_param(d1);
    if (i < 0) return;
    const param_t *p = &PARAMS[i];
    float n = d2 / 127.0f;
    if (p->nopts > 1) n = (float)std::lround(n * (p->nopts - 1)) / (p->nopts - 1);
    set_norm(w, i, n);
    w->dirty.store(true);
}

#ifdef NO_ALSA
extern "C" __attribute__((visibility("default"))) void drehbank_dbg_control(AEffect *e, int status, int d1, int d2) {   /* as if it came in on Control In */
    control_in((Plugin *)e->object, (uint8_t)status, (uint8_t)d1, (uint8_t)d2);
}
static void alsa_poll(Plugin *w) { (void)w; }
static void port_open(Plugin *w) { (void)w; }
static void port_close(Plugin *w) { (void)w; }
#else
static std::mutex g_port_lock;
static bool g_port_used[32];
static int port_take() { std::lock_guard<std::mutex> lk(g_port_lock); int n = 0; while (n < 31 && g_port_used[n]) n++; g_port_used[n] = true; return n; }
static void port_give(int n) { std::lock_guard<std::mutex> lk(g_port_lock); if (n >= 0 && n < 32) g_port_used[n] = false; }
/* Subscribe Control In to one hardware MIDI input: readable, exported, HARDWARE type (not other plugins' ports) */
static void ctl_subscribe(Plugin *w, int client, int port) {
    if (client == snd_seq_client_id(w->seq) || client == SND_SEQ_CLIENT_SYSTEM) return;
    snd_seq_port_info_t *pi;
    snd_seq_port_info_alloca(&pi);
    if (snd_seq_get_any_port_info(w->seq, client, port, pi) < 0) return;
    const unsigned cap = snd_seq_port_info_get_capability(pi), type = snd_seq_port_info_get_type(pi);
    if ((cap & (SND_SEQ_PORT_CAP_READ | SND_SEQ_PORT_CAP_SUBS_READ)) != (SND_SEQ_PORT_CAP_READ | SND_SEQ_PORT_CAP_SUBS_READ)) return;
    if (cap & SND_SEQ_PORT_CAP_NO_EXPORT) return;
    if (!(type & SND_SEQ_PORT_TYPE_HARDWARE)) return;
    snd_seq_connect_from(w->seq, w->ctl_port, client, port);
}
static void ctl_subscribe_all(Plugin *w) {
    snd_seq_client_info_t *ci;
    snd_seq_port_info_t *pi;
    snd_seq_client_info_alloca(&ci);
    snd_seq_port_info_alloca(&pi);
    snd_seq_client_info_set_client(ci, -1);
    while (snd_seq_query_next_client(w->seq, ci) >= 0) {
        const int c = snd_seq_client_info_get_client(ci);
        snd_seq_port_info_set_client(pi, c);
        snd_seq_port_info_set_port(pi, -1);
        while (snd_seq_query_next_port(w->seq, pi) >= 0) ctl_subscribe(w, c, snd_seq_port_info_get_port(pi));
    }
}
/* Client names by lowest free slot ("Drehbank", "Drehbank 2", ...), given back on close, so a re-created
 * instance comes back under the same name and the MIDI track sending to it keeps reaching it. */
static void port_open(Plugin *w) {
    if (snd_seq_open(&w->seq, "default", SND_SEQ_OPEN_DUPLEX, SND_SEQ_NONBLOCK) < 0) { w->seq = nullptr; return; }
    const int slot = w->port_slot = port_take();
    char name[32];
    if (slot == 0) std::snprintf(name, sizeof name, "%s", PLUG_NAME);
    else std::snprintf(name, sizeof name, "%s %d", PLUG_NAME, slot + 1);
    snd_seq_set_client_name(w->seq, name);
    w->ctl_port = snd_seq_create_simple_port(w->seq, "Control In", SND_SEQ_PORT_CAP_WRITE | SND_SEQ_PORT_CAP_SUBS_WRITE,
                                             SND_SEQ_PORT_TYPE_MIDI_GENERIC | SND_SEQ_PORT_TYPE_APPLICATION);
    if (w->ctl_port < 0) return;
    snd_seq_connect_from(w->seq, w->ctl_port, SND_SEQ_CLIENT_SYSTEM, SND_SEQ_PORT_SYSTEM_ANNOUNCE);   /* hot-plug */
    ctl_subscribe_all(w);
}
/* audio thread: drain Control In (non-blocking, bounded) */
static void alsa_poll(Plugin *w) {
    if (!w->seq || w->ctl_port < 0) return;
    snd_seq_event_t *ev = nullptr;
    for (int guard = 0; guard < 256 && snd_seq_event_input_pending(w->seq, 1) > 0; guard++) {
        if (snd_seq_event_input(w->seq, &ev) < 0 || !ev) break;
        switch (ev->type) {
        case SND_SEQ_EVENT_CONTROLLER: {
            const int v = ev->data.control.value;
            control_in(w, (uint8_t)(0xB0 | (ev->data.control.channel & 0x0F)), (uint8_t)(ev->data.control.param & 0x7F),
                       (uint8_t)(v < 0 ? 0 : v > 127 ? 127 : v));
            break;
        }
        case SND_SEQ_EVENT_NOTEON:
            control_in(w, (uint8_t)(0x90 | (ev->data.note.channel & 0x0F)), ev->data.note.note & 0x7F, ev->data.note.velocity & 0x7F);
            break;
        case SND_SEQ_EVENT_NOTEOFF:
            control_in(w, (uint8_t)(0x80 | (ev->data.note.channel & 0x0F)), ev->data.note.note & 0x7F, 0);
            break;
        case SND_SEQ_EVENT_PORT_START:
            ctl_subscribe(w, ev->data.addr.client, ev->data.addr.port);
            break;
        default: break;
        }
    }
}
static void port_close(Plugin *w) {
    if (w->seq) {
        snd_seq_close(w->seq);
        w->seq = nullptr;
    }
    port_give(w->port_slot);
    w->port_slot = -1;
}
#endif

static void set_param_now(Plugin *w, int32_t i, float n);
/* MPC sets parameter 0 (FREQ 1) to the far end and straight back on insert and on every STOP (mpc-vst-plugins
 * NOTES 2026-10-10): held until the next block, read or other set; a pair that ends where it started is dropped. */
static void flush_pend0(Plugin *w) {
    if (!w->has_pend0.exchange(false)) return;
    if (std::fabs(w->pend0 - w->pend0_from) > 1e-6f) set_param_now(w, 0, w->pend0);
}

static void processReplacing(AEffect *e, float **in, float **out, int32_t n) {
    Plugin *w = (Plugin *)e->object;
    NoDenormals nd;
    flush_pend0(w);
    alsa_poll(w);
    if (w->dirty.exchange(false)) configure(w);
    const VstTimeInfo *ti = (const VstTimeInfo *)w->master(&w->fx, audioMasterGetTime, 0, kVstPpqPosValid | kVstTempoValid, 0, 0.0f);
    const double tempo = ti && (ti->flags & kVstTempoValid) && ti->tempo > 20 && ti->tempo < 1000 ? ti->tempo : 120.0;
    const double inc = tempo / 60.0 / (double)w->sr;
    const bool playing = ti && (ti->flags & kVstTransportPlaying) && (ti->flags & kVstPpqPosValid);
    double beat0 = playing ? ti->ppqPos : w->free_beat;
    w->free_beat = beat0 + inc * n;
    if (w->free_beat > 1e7) w->free_beat = 0;
    if (n > 0) w->dsp.process(w->p, in[0], in[1], out[0], out[1], (uint32_t)n, beat0, inc, playing);
    for (int c = 0; c < 2; c++) {
        float *y = out[c];
        for (int i = 0; i < n; i++) {
            if (!(y[i] > -100.0f && y[i] < 100.0f)) y[i] = 0;     /* never NaN out of the plugin */
            const float a = std::fabs(y[i]);                       /* output safety above -3 dBFS, never above 0.99 */
            if (a > 0.7f) {
                float t = std::min((a - 0.7f) / 0.3f, 3.0f), t2 = t * t;
                y[i] = std::copysign(0.7f + 0.29f * t * (27 + t2) / (27 + 9 * t2), y[i]);
            }
        }
    }
    bool any = false;
    for (int i = 0; i < NPARAMS; i++) {
        /* a button reports itself released and is ready for the next tap (the Force sends no 0 after a tap) */
        if (w->release[i]) { w->release[i] = 0; w->down[i] = false; any = true; w->master(&w->fx, audioMasterAutomate, i, 0, 0, 0.0f); }
        if (!w->notify[i].exchange(0)) continue;
        any = true;
        w->master(&w->fx, audioMasterAutomate, i, 0, 0, w->cache[i].load());
    }
    if (any) w->need_update = true;
    if (w->update_wait > 0) w->update_wait -= n;
    if (w->update_wait <= 0 && w->need_update) {
        w->need_update = false;
        w->update_wait = (int)(w->sr * 0.05f);
        w->master(&w->fx, audioMasterUpdateDisplay, 0, 0, 0, 0.0f);
    }
}

static void set_param_now(Plugin *w, int32_t i, float n) {
    if (i < 0 || i >= NPARAMS) return;
    const param_t *p = &PARAMS[i];
    if (popup_set(w->open, i, n)) { if (w->open[i] > 0.5f) popup_close_others(w->open, w->release, i); return; }
    const int key = KEY_OF[i];
    if (key == SLOT) {   /* browsing only: LOAD loads, so turning the knob can't wipe what is playing */
        const int v = (int)std::lround(clamp01(n) * (NSLOTS - 1));
        if (v != w->cur.load()) { w->cur.store(v); w->need_update = true; }
        return;
    }
    if (is_trigger_key(key)) {
        const bool d = n > 0.5f, rising = d && !w->down[i];
        w->down[i] = d;
        if (rising) {
            if (key == LOAD) slot_load(w);
            else slot_save(w);
            w->release[i] = 1;
            w->dirty.store(true);
        }
        return;
    }
    bool nudge = false;
    if (p->nopts > 1) {
        float pos = clamp01(n) * (p->nopts - 1);
        if (std::fabs(pos - std::round(pos)) > 0.001f) {
            float cur = w->cache[i].load() * (p->nopts - 1);
            n = (float)clampi((int)std::lround(cur) + (pos > cur ? 1 : -1), 0, p->nopts - 1) / (p->nopts - 1);
            nudge = true;
        }
    }
    w->cache[i].store(clamp01(n));
    w->dirty.store(true);
    if (!nudge) popup_picked(w->open, w->release, i);
}
static void setParameter(AEffect *e, int32_t i, float n) {
    Plugin *w = (Plugin *)e->object;
    if (i == 0) {
        if (!w->has_pend0.load()) w->pend0_from = w->cache[0].load();
        w->pend0 = n;
        w->has_pend0.store(true);
        return;
    }
    flush_pend0(w);
    set_param_now(w, i, n);
}
static float getParameter(AEffect *e, int32_t i) {
    Plugin *w = (Plugin *)e->object;
    if (i < 0 || i >= NPARAMS) return 0.0f;
    flush_pend0(w);
    if (popup_is(i)) return w->open[i];
    const int key = KEY_OF[i];
    if (key == SLOT) return (float)w->cur.load() / (NSLOTS - 1);
    if (is_trigger_key(key)) return 0.0f;
    return w->cache[i].load();
}

/* project chunk: "DRBK1;" + the state (with CONTROL CH) + "prog=<slot>;" */
static intptr_t get_chunk(Plugin *w, void **ptr) {
    std::string t = "DRBK1;" + build_state(w, true);
    char buf[24];
    std::snprintf(buf, sizeof buf, "prog=%d;", w->cur.load());
    t += buf;
    w->chunk.assign(t.begin(), t.end());
    *ptr = w->chunk.data();
    return (intptr_t)w->chunk.size();
}
static intptr_t set_chunk(Plugin *w, const void *data, intptr_t len) {
    if (!data || len < 6) return 0;
    std::string t((const char *)data, (size_t)len);
    t.resize(std::strlen(t.c_str()));
    if (t.compare(0, 6, "DRBK1;")) return 0;
    start_values(w);
    apply_state(w, t.substr(6), true);
    return 1;
}

static void fmt_hz(char *b, size_t n, float hz) {
    if (hz >= 1000) std::snprintf(b, n, "%.2f kHz", hz / 1000);
    else if (hz >= 100) std::snprintf(b, n, "%.0f Hz", hz);
    else std::snprintf(b, n, "%.1f Hz", hz);
}
static void fmt_time(char *b, size_t n, float s) {
    if (s < 0.01f) std::snprintf(b, n, "%.1f ms", s * 1000);
    else if (s < 1) std::snprintf(b, n, "%.0f ms", s * 1000);
    else std::snprintf(b, n, "%.2f s", s);
}
static void display(Plugin *w, int idx, char *buf, size_t n) {
    const param_t *pp = &PARAMS[idx];
    const int key = KEY_OF[idx];
    if (key == SLOT) { std::snprintf(buf, n, "%s", slot_title(clampi(w->cur.load(), 0, NSLOTS - 1)).c_str()); return; }
    if (is_trigger_key(key)) { buf[0] = 0; return; }
    if (popup_is(idx)) {
        const int u = norm_to_ui(pp, w->open[idx]);
        if (pp->nopts) std::snprintf(buf, n, "%s", pp->opts[u]); else std::snprintf(buf, n, "%d", u);
        return;
    }
    const float x = w->cache[idx].load();
    const int u = norm_to_ui(pp, x);
    if (pp->nopts) { std::snprintf(buf, n, "%s", pp->opts[u]); return; }
    switch (key) {
    case FREQ1: fmt_hz(buf, n, cutoff_hz(x)); break;
    case FREQ2:
        if (sel(w, HARM) > 0) std::snprintf(buf, n, "= F1 %s", PARAMS[IDX[HARM]].opts[clampi(sel(w, HARM), 0, 11)]);
        else fmt_hz(buf, n, cutoff_hz(x));
        break;
    case INPUT: case DRIVE: std::snprintf(buf, n, "+%d dB", u); break;
    case NOTCH1: case NOTCH2: {   /* "SHAPE", "SHAPE>-B 40", "-B", "-B>-B+LH 70", "-B+LH" */
        static const char *const T[3] = {"SHAPE", "-B", "-B+LH"};
        const float pos = clamp01(x) * 2.0f;
        const int i0 = clampi((int)pos, 0, 1), pc = (int)std::lround((pos - i0) * 100.0f);
        if (pc < 3) std::snprintf(buf, n, "%s", T[i0]);
        else if (pc > 97) std::snprintf(buf, n, "%s", T[i0 + 1]);
        else std::snprintf(buf, n, "%s>%s %d", T[i0], T[i0 + 1], pc);
        break;
    }
    case OUTPUT: std::snprintf(buf, n, "%+d dB", u); break;
    case XMIX: if (u == 0) std::snprintf(buf, n, "F1"); else if (u == 100) std::snprintf(buf, n, "F2"); else std::snprintf(buf, n, "%d/%d", 100 - u, u); break;
    case ENVF1: case ENVF2: case LFOF1: case LFOF2: std::snprintf(buf, n, "%+d", u); break;
    case LFORATE:
        if (sel(w, LFOSYNC) > 0) std::snprintf(buf, n, "SYNC %s", PARAMS[IDX[LFOSYNC]].opts[clampi(sel(w, LFOSYNC), 0, 11)]);
        else if (lfo_hz(x) < 1) std::snprintf(buf, n, "%.2f Hz", lfo_hz(x));
        else fmt_hz(buf, n, lfo_hz(x));
        break;
    case SHAPE1: case SHAPE2: {   /* "LP", "LP>BP 40", "BP", "BP>HP 70", "HP" */
        static const char *const T[3] = {"LP", "BP", "HP"};
        const float pos = clamp01(x) * 2.0f;
        const int i0 = clampi((int)pos, 0, 1), pc = (int)std::lround((pos - i0) * 100.0f);
        if (pc < 3) std::snprintf(buf, n, "%s", T[i0]);
        else if (pc > 97) std::snprintf(buf, n, "%s", T[i0 + 1]);
        else std::snprintf(buf, n, "%s>%s %d", T[i0], T[i0 + 1], pc);
        break;
    }
    case ATTACK: fmt_time(buf, n, attack_s(x)); break;
    case DECAY: case RELEASE: fmt_time(buf, n, time_s(x)); break;
    case SENSE: std::snprintf(buf, n, "%d dB", (int)std::lround(sense_db(x))); break;
    default: std::snprintf(buf, n, "%d %%", u); break;
    }
}

static intptr_t dispatcher(AEffect *e, int32_t op, int32_t idx, intptr_t v, void *p, float o) {
    Plugin *w = (Plugin *)e->object;
    if (op != effClose) flush_pend0(w);
    switch (op) {
    case effOpen: return 1;
    case effClose: port_close(w); delete w; return 1;
    case effSetProgram:
        if (v >= 0 && v < NSLOTS) { w->cur.store((int)v); slot_load(w); w->dirty.store(true); w->need_update = true; }
        return 0;
    case effGetProgram: return w->cur.load();
    case effGetProgramName: if (p) copy_str(p, slot_title(clampi(w->cur.load(), 0, NSLOTS - 1)).c_str(), 24); return 0;
    case effGetProgramNameIndexed:
        if (idx < 0 || idx >= NSLOTS || !p) return 0;
        copy_str(p, slot_title(idx).c_str(), 24);
        return 1;
    case effSetProgramName: {   /* only a saved slot has a line in the file to carry the name */
        const int n = clampi(w->cur.load(), 0, NSLOTS - 1);
        std::lock_guard<std::mutex> lk(g_bank_lock);
        if (!p || g_slot_chunk[n].empty()) return 0;
        std::string nm((const char *)p);
        for (char &c : nm) if (c == '\t' || c == '\n' || c == '\r') c = ' ';
        g_slot_name[n] = nm.substr(0, 23);
        bank_write_locked();
        return 0;
    }
    case effGetPlugCategory: return 1;   /* kPlugCategEffect */
    case effGetEffectName:
    case effGetProductString: copy_str(p, PLUG_NAME, 32); return 1;
    case effGetVendorString: copy_str(p, PLUG_VENDOR, 32); return 1;
    case effGetVendorVersion: return PLUG_VERSION;
    case effGetVstVersion: return 2400;
    case effCanBeAutomated: return idx >= 0 && idx < NPARAMS && !is_bank(idx);
    case effGetParamName: if (idx >= 0 && idx < NPARAMS) copy_str(p, PARAMS[idx].name, 32); return 1;
    case effGetParamLabel: if (idx >= 0 && idx < NPARAMS) copy_str(p, PARAMS[idx].unit, 8); return 1;
    case effGetParamDisplay: {
        if (idx < 0 || idx >= NPARAMS) return 0;
        char buf[32];
        display(w, idx, buf, sizeof buf);
        copy_str(p, buf, 24);
        return 1;
    }
    case effSetSampleRate:
        if (o > 0) { w->sr = o; w->dsp.setSampleRate(o); w->dirty.store(true); }
        return 1;
    case effSetBlockSize: return 1;
    case effMainsChanged: if (!v) w->dsp.reset(); return 1;
    case effCanDo:
        if (p && !std::strcmp((const char *)p, "receiveVstTimeInfo")) return 1;
        return -1;
    case effGetChunk: return get_chunk(w, (void **)p);
    case effSetChunk: return set_chunk(w, p, v);
    default: return 0;
    }
}

extern "C" __attribute__((visibility("default"))) AEffect *VSTPluginMain(audioMasterCallback master) {
    static std::once_flag once;
    std::call_once(once, [] {
        for (int i = 0; i < NPARAMS; i++) KEY_OF[i] = -1;
        for (int k = 0; k < NKEYS; k++) { IDX[k] = param_index(KEYS[k]); if (IDX[k] >= 0) KEY_OF[IDX[k]] = k; }
    });
    { std::lock_guard<std::mutex> lk(g_bank_lock); bank_load_locked(); }
    Plugin *w = new Plugin();
    w->master = master;
    for (int i = 0; i < NPARAMS; i++) { w->cache[i].store(PARAMS[i].def); w->notify[i].store(0); }
    start_values(w);
    start(w, CTLCH, 11);   /* CONTROL CH 11: clear of V-Filter (12) and the sequencers (13..16) */
    w->dsp.setSampleRate(w->sr);
    port_open(w);
    AEffect *e = &w->fx;
    std::memset(e, 0, sizeof *e);
    e->magic = 0x56737450;
    e->dispatcher = dispatcher;
    e->setParameter = setParameter;
    e->getParameter = getParameter;
    e->processReplacing = processReplacing;
    e->numParams = NPARAMS;
    e->numPrograms = NSLOTS;
    e->numInputs = 2;
    e->numOutputs = 2;
    e->flags = effFlagsCanReplacing | effFlagsProgramChunks;
    e->uniqueID = PLUG_UID;
    e->version = PLUG_VERSION;
    e->object = w;
    return e;
}
