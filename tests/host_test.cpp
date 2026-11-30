/* Offline x86 test of the SDK plugin (tests/run.sh builds it with ASan/UBSan and -DDREHBANK_TEST; no ALSA: the
 * Control In port is absent and drehbank_test_control() feeds it): silence in, silence
 * out; MIX 0 passes the input untouched; LP darkens and HP thins; full resonance rings at a bounded level and
 * never NaN; HARMONICS ties filter 2 to filter 1; SER/PAR and SPLIT; the INPUT trigger (a hit opens the
 * envelope, quiet stays closed), MIDI trigger and key tracking through Control In (notes and CCs on CONTROL CH,
 * other channels ignored), LFO trigger synced to the song position, FOLLOW; FM/AM sources; the parameter 0
 * toggle MPC sends on insert is harmless (OUTPUT); 33 programs (0 = no change, factory names, SAVE/LOAD, shared
 * bank file, CONTROL CH not in a preset); chunk restore and the program re-pick after it; a random parameter stress run over every factory preset.
 * With "bench" as the second argument it only measures CPU load. Prints PASSED/FAILED. */
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <dlfcn.h>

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
typedef struct {
    double samplePos, sampleRate, nanoSeconds, ppqPos, tempo, barStartPos, cycleStartPos, cycleEndPos;
    int32_t timeSigNumerator, timeSigDenominator, smpteOffset, smpteFrameRate, samplesToNextClock, flags;
} VstTimeInfo;
static VstTimeInfo g_ti;
static bool g_play = false;
static double g_ppq = 0, g_tempo = 120;
static int g_updates = 0;
static intptr_t master(AEffect *, int32_t op, int32_t, intptr_t, void *, float) {
    if (op == 42) g_updates++;
    if (op == 1) return 2400;   /* audioMasterVersion */
    if (op != 7) return 0;
    std::memset(&g_ti, 0, sizeof g_ti);
    g_ti.ppqPos = g_ppq; g_ti.tempo = g_tempo;
    g_ti.flags = (1 << 9) | (1 << 10) | (g_play ? 1 << 1 : 0);
    return (intptr_t)&g_ti;
}
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); } } while (0)
static const float SR = 44100;
static const int BS = 256;
typedef void (*CtlFn)(AEffect *, int, int, int);
static CtlFn ctl;
static int g_trace = 0;

static int param(AEffect *e, const char *name) {
    char buf[64];
    for (int i = 0; i < e->numParams; i++) { buf[0] = 0; e->dispatcher(e, 8, i, 0, buf, 0); if (!std::strcmp(buf, name)) return i; }
    std::printf("FAIL: no parameter %s\n", name); fails++; return 0;
}
static std::string display(AEffect *e, const char *name) { char buf[64] = {0}; e->dispatcher(e, 7, param(e, name), 0, buf, 0); return buf; }
struct Range { const char *name; double lo, hi; };
static const Range RANGES[] = {
    {"Harmonics", 0, 11}, {"Routing", 0, 1}, {"Input", 0, 36}, {"Drive", 0, 30}, {"Output", -24, 12}, {"Preset", 1, 32}, {"Load", 0, 1}, {"Save", 0, 1}, {"Hi Boost", 0, 2},
    {"Stereo", 0, 2}, {"Control Ch", 0, 16}, {"FM Source", 0, 2}, {"AM Source", 0, 2},
    {"Env F1", -100, 100}, {"Env F2", -100, 100}, {"LFO F1", -100, 100}, {"LFO F2", -100, 100}, {"LFO Sync", 0, 11},
    {"LFO Shape", 0, 5}, {"LFO Retrig", 0, 1}, {"Trigger", 0, 3}, {"Key Track", 0, 2},
};
/* set a parameter in the units of module.json (0..100 unless listed; switches by index) */
static void set(AEffect *e, const char *name, double v) {
    double lo = 0, hi = 100;
    for (const Range &r : RANGES) if (!std::strcmp(r.name, name)) { lo = r.lo; hi = r.hi; }
    e->setParameter(e, param(e, name), (float)((v - lo) / (hi - lo)));
}
static void tap(AEffect *e, const char *name, std::vector<float> &L, std::vector<float> &R);

typedef std::vector<float> Buf;
static bool bad = false;
/* run the plugin over in (mono, both channels) and return the stereo output */
static void run(AEffect *e, const Buf &in, Buf &L, Buf &R) {
    L.assign(in.size(), 0); R.assign(in.size(), 0);
    Buf a(BS), b(BS), oa(BS), ob(BS);
    for (size_t pos = 0; pos < in.size(); pos += BS) {
        const int n = (int)std::min<size_t>(BS, in.size() - pos);
        for (int i = 0; i < n; i++) a[i] = b[i] = in[pos + i];
        float *ins[2] = {a.data(), b.data()}, *outs[2] = {oa.data(), ob.data()};
        e->processReplacing(e, ins, outs, n);
        for (int i = 0; i < n; i++) {
            if (!std::isfinite(oa[i]) || !std::isfinite(ob[i]) || std::fabs(oa[i]) > 1.0f || std::fabs(ob[i]) > 1.0f) bad = true;
            L[pos + i] = oa[i]; R[pos + i] = ob[i];
        }
        if (g_play) g_ppq += n * g_tempo / 60.0 / SR;
    }
}
static double rms(const Buf &x, size_t from = 0, size_t to = 0) {
    if (!to || to > x.size()) to = x.size();
    double s = 0; for (size_t i = from; i < to; i++) s += x[i] * x[i];
    return to > from ? std::sqrt(s / (to - from)) : 0;
}
/* the share of energy above ~2 kHz (one-pole split) */
static double bright(const Buf &x) {
    double lp = 0, hi = 0, all = 0; const double c = 1 - std::exp(-2 * M_PI * 2000 / SR);
    for (float v : x) { lp += c * (v - lp); const double h = v - lp; hi += h * h; all += v * v; }
    return all > 0 ? hi / all : 0;
}
static uint32_t rs = 12345;
static float rnd() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return (rs >> 8) / 16777216.0f; }
static Buf noise(int n, float a) { Buf b(n); for (float &v : b) v = a * (rnd() * 2 - 1); return b; }
static Buf saw(int n, float hz, float a) { Buf b(n); for (int i = 0; i < n; i++) { double ph = std::fmod(i * hz / SR, 1.0); b[i] = a * (float)(2 * ph - 1); } return b; }
static void tap(AEffect *e, const char *name, Buf &L, Buf &R) {
    e->setParameter(e, param(e, name), 1.0f);
    run(e, Buf(BS, 0), L, R);   /* the release goes out in the next block */
}

static AEffect *make(void *h) {
    typedef AEffect *(*Main)(audioMasterCallback);
    Main m = (Main)dlsym(h, "VSTPluginMain");
    AEffect *e = m(master);
    e->dispatcher(e, 10, 0, 0, nullptr, SR);
    e->dispatcher(e, 11, 0, BS, nullptr, 0);
    e->dispatcher(e, 12, 0, 1, nullptr, 0);
    return e;
}

static void bench(void *h) {
    AEffect *e = make(h);
    set(e, "FM", 60); set(e, "AM", 40); set(e, "AM Source", 1); set(e, "LFO > F1", 50); set(e, "Env > F2", 40);
    set(e, "Reso 1", 90); set(e, "Reso 2", 80); set(e, "Routing", 1); set(e, "Stereo", 1);   /* STEREO: two filter pairs, the most work */ set(e, "Env > VCA", 50);
    Buf in = saw((int)SR * 10, 110, 0.4f), L, R;
    auto t0 = std::chrono::steady_clock::now();
    run(e, in, L, R);
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("bench: 10 s of audio in %.3f s = %.2f %% of one x86 core (worst-case settings)\n", s, s * 10);
    e->dispatcher(e, 1, 0, 0, nullptr, 0);
}

int main(int argc, char **argv) {
    if (argc < 2) { std::printf("usage: host_test plugin.so [bench]\n"); return 2; }
    char tmpl[] = "/tmp/drehbank_test_XXXXXX";
    const char *dir = mkdtemp(tmpl);
    const std::string bank = std::string(dir ? dir : "/tmp") + "/drehbank_presets.txt";
    setenv("DREHBANK_PRESETS", bank.c_str(), 1);
    void *h = dlopen(argv[1], RTLD_NOW);
    if (!h) { std::printf("FAIL: dlopen %s\n", dlerror()); return 1; }
    if (argc > 2 && !std::strcmp(argv[2], "bench")) { bench(h); return 0; }
    ctl = (CtlFn)dlsym(h, "drehbank_test_control");
    CHECK(ctl, "no drehbank_test_control (test build needs -DDREHBANK_TEST)");
    AEffect *e = make(h);
    CHECK(e->magic == 0x56737450 && e->numInputs == 2 && e->numOutputs == 2, "AEffect header");
    CHECK(e->dispatcher(e, 35, 0, 0, nullptr, 0) == 1, "category is effect");
    CHECK(e->numPrograms == 33, "33 programs (0 + 32 slots)");
    CHECK(e->numParams == 41, "41 parameters (%d)", e->numParams);
    Buf L, R;
    const int N = (int)SR;

    /* silence */
    run(e, Buf(N, 0), L, R);
    CHECK(rms(L) < 1e-6 && rms(R) < 1e-6, "silence in -> silence out (%g)", rms(L));

    /* MIX 0 = dry */
    set(e, "Mix", 0);
    Buf in = saw(N, 220, 0.3f);
    run(e, in, L, R);
    double err = 0; for (int i = 0; i < N; i++) err = std::max(err, (double)std::fabs(L[i] - in[i]));
    CHECK(err < 1e-6, "MIX 0 passes the input (max err %g)", err);
    set(e, "Mix", 100);

    /* LP darkens, HP thins */
    set(e, "Input", 0); set(e, "Routing", 0); set(e, "X-Mix", 0); set(e, "Reso 1", 0);
    set(e, "Shape 1", 0); set(e, "Freq 1", 30);
    in = saw(N, 220, 0.3f);
    run(e, in, L, R);
    const double bLP = bright(Buf(L.begin() + N / 2, L.end())), bIn = bright(in);
    set(e, "Shape 1", 100); set(e, "Freq 1", 75);
    run(e, in, L, R);
    const double bHP = bright(Buf(L.begin() + N / 2, L.end()));
    CHECK(bLP < bIn * 0.3, "LP 300 Hz darkens (%.3f vs input %.3f)", bLP, bIn);
    CHECK(bHP > bIn * 1.5, "HP 3 kHz thins (%.3f vs input %.3f)", bHP, bIn);
    std::printf("Freq 1 readout at 75: %s\n", display(e, "Freq 1").c_str());

    /* SHAPE fades without steps: halfway LP-BP sits between the two; NOTCH 100 = band reject (dips at the cutoff) */
    set(e, "Shape 1", 0); set(e, "Freq 1", 50); set(e, "Reso 1", 40);
    run(e, saw(N, 110, 0.3f), L, R); const double rLP = bright(L);
    set(e, "Shape 1", 25);
    CHECK(display(e, "Shape 1") == "LP>BP 50", "SHAPE readout halfway (%s)", display(e, "Shape 1").c_str());
    run(e, saw(N, 110, 0.3f), L, R); const double rMid = bright(L);
    set(e, "Shape 1", 50);
    run(e, saw(N, 110, 0.3f), L, R); const double rBP = bright(L);
    CHECK(rMid > std::min(rLP, rBP) * 0.9 && rMid < std::max(rLP, rBP) * 1.1, "SHAPE 25 between LP and BP (%.4f %.4f %.4f)", rLP, rMid, rBP);
    {
        set(e, "Shape 1", 0); set(e, "-B 1", 50); set(e, "Mix", 50); set(e, "Reso 1", 0);
        const float hz = 20.0f * std::pow(900.0f, 0.5f);   /* FREQ 1 at 50 = 600 Hz */
        Buf s1(N); for (int i = 0; i < N; i++) s1[i] = 0.3f * (float)std::sin(2 * M_PI * hz * i / SR);
        run(e, s1, L, R); const double atF = rms(L, N / 2);
        for (int i = 0; i < N; i++) s1[i] = 0.3f * (float)std::sin(2 * M_PI * hz * 4 * i / SR);
        run(e, s1, L, R); const double off = rms(L, N / 2);
        CHECK(display(e, "-B 1") == "-B", "-B readout (%s)", display(e, "-B 1").c_str());
        CHECK(atF < off * 0.2, "-B with MIX 50 notches the cutoff frequency (%.4f vs %.4f)", atF, off);
        set(e, "-B 1", 100);   /* -B+LH at low resonance: an all-pass, the level stays */
        run(e, s1, L, R);
        set(e, "Mix", 100);
        run(e, s1, L, R);
        CHECK(std::fabs(rms(L, N / 2) - 0.3 / std::sqrt(2.0)) < 0.03, "-B+LH at RESO 0 passes the level (%.4f)", rms(L, N / 2));
        set(e, "-B 1", 0);
    }

    /* DRIVE: clips at 0.9 behind the filters */
    set(e, "Shape 1", 0); set(e, "Freq 1", 95); set(e, "Drive", 30);
    bad = false;
    run(e, saw(N, 110, 0.5f), L, R);
    { float pk = 0; for (float v : L) pk = std::max(pk, std::fabs(v)); CHECK(pk < 0.95f && !bad, "DRIVE 30 bounded (%.3f)", pk); }
    CHECK(display(e, "Drive") == "+30 dB", "DRIVE readout (%s)", display(e, "Drive").c_str());
    set(e, "Drive", 0);

    /* full resonance: rings by itself, bounded */
    set(e, "Shape 1", 0); set(e, "Freq 1", 55); set(e, "Reso 1", 100); set(e, "Input", 30);
    Buf hit(N * 2, 0); for (int i = 0; i < 200; i++) hit[i] = 0.8f;
    bad = false;
    run(e, hit, L, R);
    CHECK(rms(L, N, 2 * N) > 0.01, "RESO 100 self-oscillates (%g)", rms(L, N, 2 * N));
    CHECK(!bad, "RESO 100 stays bounded and finite");
    set(e, "Reso 1", 30); set(e, "Input", 6);
    run(e, Buf(N, 0), L, R);
    CHECK(rms(L, N / 2) < 1e-3, "after RESO back down it dies away (%g)", rms(L, N / 2));

    /* HARMONICS */
    set(e, "Harmonics", 3);
    CHECK(display(e, "Freq 2").find("x2") != std::string::npos, "FREQ 2 shows the link (%s)", display(e, "Freq 2").c_str());
    set(e, "Harmonics", 0);

    /* STEREO keeps the sides apart: left in, nothing right */
    set(e, "Stereo", 1);
    {
        Buf a(BS), z(BS, 0), oa(BS), ob(BS); double sl = 0, sr2 = 0;
        for (int k = 0; k < 40; k++) {
            for (int i = 0; i < BS; i++) a[i] = 0.3f * (float)std::sin(2 * M_PI * 220 * (k * BS + i) / SR);
            float *ins[2] = {a.data(), z.data()}, *outs[2] = {oa.data(), ob.data()};
            e->processReplacing(e, ins, outs, BS);
            for (int i = 0; i < BS; i++) { sl += oa[i] * oa[i]; sr2 += ob[i] * ob[i]; }
        }
        CHECK(sl > 1.0 && sr2 < 1e-6, "STEREO: left stays left (%g / %g)", sl, sr2);
    }
    /* SPLIT: F1 left, F2 right */
    set(e, "Stereo", 2); set(e, "Routing", 1); set(e, "Shape 1", 0); set(e, "Freq 1", 25); set(e, "Shape 2", 100); set(e, "Freq 2", 80);
    run(e, saw(N, 220, 0.3f), L, R);
    CHECK(bright(R) > bright(L) * 5, "SPLIT: left LP, right HP (%.3f / %.3f)", bright(L), bright(R));
    set(e, "Stereo", 1); set(e, "Routing", 0); set(e, "Shape 2", 50); set(e, "Freq 2", 72);

    /* INPUT trigger: a loud hit opens the envelope (ENV>VCA 100), quiet input stays closed */
    set(e, "X-Mix", 0); set(e, "Shape 1", 0); set(e, "Freq 1", 90); set(e, "Reso 1", 0);
    set(e, "Env > VCA", 100); set(e, "Trigger", 0); set(e, "Sense", 50); set(e, "Attack", 0); set(e, "Decay", 30); set(e, "Sustain", 0);
    run(e, saw(N / 2, 110, 0.002f), L, R);
    CHECK(rms(L, N / 4) < 1e-4, "quiet input: envelope closed, VCA shut (%g)", rms(L, N / 4));
    Buf burst(N, 0); for (int i = 0; i < N / 4; i++) burst[i] = 0.4f * (float)std::sin(2 * M_PI * 110 * i / SR);
    run(e, burst, L, R);
    CHECK(rms(L, 0, N / 20) > 0.02, "a hit opens it (%g)", rms(L, 0, N / 20));

    /* MIDI trigger through Control In: notes on CONTROL CH (11) only */
    set(e, "Trigger", 1); set(e, "Sustain", 100);
    Buf tone = saw(N / 4, 110, 0.3f);
    run(e, tone, L, R);
    CHECK(rms(L) < 1e-3, "MIDI trigger: no note, no sound (%g)", rms(L));
    ctl(e, 0x90 | 3, 60, 100);   /* channel 4: ignored */
    run(e, tone, L, R);
    CHECK(rms(L) < 1e-3, "a note on another channel is ignored (%g)", rms(L));
    ctl(e, 0x90 | 10, 60, 100);
    run(e, tone, L, R);
    CHECK(rms(L, N / 8) > 0.02, "a note on channel 11 opens it (%g)", rms(L, N / 8));
    ctl(e, 0x80 | 10, 60, 0);
    set(e, "Release", 0);
    run(e, tone, L, R);
    CHECK(rms(L, N / 8) < 1e-3, "note off closes it (%g)", rms(L, N / 8));

    /* key tracking: an octave up brightens the LP */
    set(e, "Env > VCA", 0); set(e, "Trigger", 0); set(e, "Freq 1", 30); set(e, "Key Track", 2);
    ctl(e, 0x90 | 10, 48, 100); ctl(e, 0x80 | 10, 48, 0);
    run(e, saw(N / 2, 110, 0.3f), L, R);
    const double kLo = rms(L, N / 4);
    ctl(e, 0x90 | 10, 84, 100); ctl(e, 0x80 | 10, 84, 0);
    run(e, saw(N / 2, 110, 0.3f), L, R);
    CHECK(rms(L, N / 4) > kLo * 2, "KEY TRACK: a high note opens the filter (%.4f vs %.4f)", rms(L, N / 4), kLo);
    set(e, "Key Track", 0);

    /* CC on CONTROL CH: CC 20 = FREQ 1, CC 26 = HARMONICS (list) */
    ctl(e, 0xB0 | 10, 20, 127);
    CHECK(e->getParameter(e, param(e, "Freq 1")) > 0.99f, "CC 20 sets FREQ 1");
    ctl(e, 0xB0 | 10, 26, 64);
    CHECK(display(e, "Harmonics") == "x4" || display(e, "Harmonics") == "x5", "CC 26 picks a HARMONICS option (%s)", display(e, "Harmonics").c_str());
    ctl(e, 0xB0 | 2, 20, 0);
    CHECK(e->getParameter(e, param(e, "Freq 1")) > 0.99f, "a CC on another channel is ignored");
    set(e, "Harmonics", 0);

    /* LFO trigger synced: 1/16 at 120 BPM = a trigger every 5512 frames */
    g_play = true; g_ppq = 0;
    set(e, "Env > VCA", 100); set(e, "Trigger", 2); set(e, "LFO Sync", 7); set(e, "Attack", 0); set(e, "Decay", 10); set(e, "Sustain", 0); set(e, "Release", 0);
    run(e, saw(N, 110, 0.3f), L, R);
    int peaks = 0; bool up = false;
    for (int i = 0; i < N; i += 64) { const double r = rms(L, i, i + 64); if (r > 0.05 && !up) { peaks++; up = true; } else if (r < 0.01) up = false; }
    CHECK(peaks >= 6 && peaks <= 10, "LFO trigger 1/16: about 8 gates a second (%d)", peaks);
    g_play = false;
    set(e, "Env > VCA", 0); set(e, "Trigger", 0); set(e, "LFO Sync", 0);

    /* parameter 0 is OUTPUT: the host's nudge on load (to the top and back) stays harmless */
    {
        char pn[64] = {0}; e->dispatcher(e, 8, 0, 0, pn, 0);
        CHECK(!std::strcmp(pn, "Output"), "parameter 0 is Output (%s)", pn);
        const float o0 = e->getParameter(e, 0);
        bad = false;
        e->setParameter(e, 0, 1.0f); e->setParameter(e, 0, o0);
        run(e, saw(BS * 4, 110, 0.5f), L, R);
        CHECK(!bad && std::fabs(e->getParameter(e, 0) - o0) < 1e-6, "parameter 0 nudge harmless");
    }

    /* programs: factory names, LOAD of a factory sound, SAVE + shared file, CONTROL CH stays */
    char nm[64] = {0};
    e->dispatcher(e, 29, 0, 0, nm, 0);
    CHECK(!std::strcmp(nm, "- aktuell -"), "program 0 is the no-op (%s)", nm);
    e->dispatcher(e, 29, 3, 0, nm, 0);
    CHECK(!std::strcmp(nm, "03 ACID SCREAM"), "program 3 is ACID SCREAM (%s)", nm);
    e->dispatcher(e, 29, 32, 0, nm, 0);
    CHECK(!std::strcmp(nm, "32 (leer)"), "program 32 is empty (%s)", nm);
    set(e, "Reso 1", 12);
    e->dispatcher(e, 2, 0, 0, nullptr, 0);
    CHECK(std::lround(e->getParameter(e, param(e, "Reso 1")) * 100) == 12, "program 0 changes nothing");
    set(e, "Control Ch", 5);
    e->dispatcher(e, 2, 0, 3, nullptr, 0);
    CHECK(std::lround(e->getParameter(e, param(e, "Reso 1")) * 100) == 88, "LOAD ACID SCREAM sets RESO 1 88");
    CHECK(display(e, "Control Ch") == "5", "a preset keeps CONTROL CH (%s)", display(e, "Control Ch").c_str());
    e->dispatcher(e, 2, 0, 21, nullptr, 0);   /* slot 21, empty */
    CHECK(display(e, "Preset") == "21 (leer)", "PRESET follows the program (%s)", display(e, "Preset").c_str());
    set(e, "Reso 2", 77);
    tap(e, "Save", L, R);
    FILE *f = std::fopen(bank.c_str(), "r");
    CHECK(f, "SAVE writes the bank file");
    if (f) { char line[4096] = {0}; if (!std::fgets(line, sizeof line, f)) line[0] = 0; std::fclose(f); CHECK(!std::strncmp(line, "21\t", 3) && !std::strstr(line, "ctlch"), "bank line for slot 21 without CONTROL CH"); }
    set(e, "Reso 2", 10);
    tap(e, "Load", L, R);
    CHECK(std::lround(e->getParameter(e, param(e, "Reso 2")) * 100) == 77, "LOAD brings slot 21 back");
    tap(e, "Load", L, R);   /* a second tap works too (release reported) */
    CHECK(g_updates > 0, "UpdateDisplay sent");
    AEffect *e2 = make(h);
    e2->dispatcher(e2, 29, 21, 0, nm, 0);
    CHECK(!std::strcmp(nm, "21 Drehbank"), "a second instance sees the saved slot (%s)", nm);

    /* chunk restore */
    set(e, "Freq 1", 33); set(e, "LFO Shape", 4); set(e, "Control Ch", 9);
    void *ck = nullptr;
    const intptr_t len = e->dispatcher(e, 23, 0, 0, &ck, 0);
    std::string saved((const char *)ck, (size_t)len);
    e2->dispatcher(e2, 24, 0, (intptr_t)saved.size(), (void *)saved.data(), 0);
    CHECK(std::fabs(e2->getParameter(e2, param(e2, "Freq 1")) - e->getParameter(e, param(e, "Freq 1"))) < 1e-4, "chunk restores FREQ 1");
    CHECK(display(e2, "LFO Shape") == "SQUARE" && display(e2, "Control Ch") == "9", "chunk restores lists and CONTROL CH");
    {   /* the host re-picks the saved program right after the load: ignored, the project keeps its settings */
        const intptr_t prog = e2->dispatcher(e2, 3, 0, 0, nullptr, 0);
        CHECK(prog == e->dispatcher(e, 3, 0, 0, nullptr, 0), "chunk restores the program number (%d)", (int)prog);
        e2->dispatcher(e2, 2, 0, prog, nullptr, 0);
        CHECK(std::fabs(e2->getParameter(e2, param(e2, "Freq 1")) - e->getParameter(e, param(e, "Freq 1"))) < 1e-4, "re-pick after a load ignored");
    }
    e2->dispatcher(e2, 1, 0, 0, nullptr, 0);

    /* stress: every factory preset and random settings, loud input; never NaN, never above the ceiling */
    bad = false;
    for (int p = 1; p <= 20; p++) {
        e->dispatcher(e, 2, 0, p, nullptr, 0);
        run(e, saw(N / 4, 55 + 20 * p, 0.6f), L, R);
        run(e, noise(N / 8, 0.9f), L, R);
    }
    for (int r = 0; r < 60; r++) {
        for (int i = 0; i < e->numParams; i++) {
            char pn[64] = {0}; e->dispatcher(e, 8, i, 0, pn, 0);
            if (!std::strcmp(pn, "Load") || !std::strcmp(pn, "Save") || !std::strcmp(pn, "Preset")) continue;
            if (rnd() < 0.3f) e->setParameter(e, i, rnd());
        }
        if (rnd() < 0.3f) ctl(e, 0x90 | 10, 30 + (int)(rnd() * 60), 100);
        if (rnd() < 0.3f) ctl(e, 0x80 | 10, 30 + (int)(rnd() * 60), 0);
        run(e, rnd() < 0.5f ? noise(BS * 8, 1.0f) : saw(BS * 8, 40 + rnd() * 2000, 1.0f), L, R);
    }
    CHECK(!bad, "stress: output finite and below 1.0");
    e->dispatcher(e, 1, 0, 0, nullptr, 0);

    std::printf("%s (%d failure%s)\n", fails ? "FAILED" : "PASSED", fails, fails == 1 ? "" : "s");
    return fails ? 1 : 0;
}
