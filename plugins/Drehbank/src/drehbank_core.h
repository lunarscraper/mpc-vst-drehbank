/* =============================================================================
 * drehbank_core.h - the DSP of Drehbank: a dual-filter "filterbank" in the manner of the Sherman
 * Filterbank 2 (design: Herman Gillis), after Peter Geirnaert's SynthEdit study "Freqrush Filterbank".
 * A new implementation: nothing of the SynthEdit project is used except the idea and its controls.
 *
 * Per channel: INPUT gain (0..36 dB) -> HI BOOST/CUT shelf -> soft clip
 *   -> filter 1 -> filter 2 (SER) or both from the input (PAR) -> X-MIX F1..F2
 *   -> AM (tremolo from the LFO, ring modulation with F1 or with the input) -> VCA by the envelope
 *   -> DRIVE into a clipper (+-0.9) -> DC blocker -> OUTPUT -> MIX with the dry signal
 * STEREO: STEREO = left and right each through their own pair of filters (true stereo, the image stays; one
 * envelope, one LFO, one trigger for both, so the two sides move together); MONO = (L+R)/2 through one pair, the
 * same on both sides (the Sherman is mono); SPLIT = (L+R)/2, filter 1 to the left, filter 2 to the right.
 * Each filter: a trapezoidal state-variable filter (Zavalishin), SHAPE fades LP - BP - HP, -B / -B+LH fades on to the
 * inverted band and to L+H-B (equal-power, after the Pure Data patch AS_SFB v0.1); its band
 * state soft-clipped so full resonance self-oscillates at a fixed level (the Sherman scream) instead of
 * running away. Cutoff in octaves, modulated per sample: envelope, LFO, audio-rate FM (from the input,
 * from filter 1's output, or noise), MIDI key tracking. HARMONICS ties filter 2 to filter 1 by a ratio.
 * Envelope: ADSR triggered by the input level (INPUT, the "SensiTrig"), MIDI notes, the LFO, or FOLLOW
 * (an envelope follower instead of the ADSR, ATTACK/RELEASE as its times).
 * MIT license (see LICENSE in the repository root). No affiliation with Sherman Productions.
 * ========================================================================== */
#pragma once
#include <cmath>
#include <cstdint>

namespace drehbank {

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
/* 2^x, |x| < 20, about 1e-4 relative: integer part by the exponent bits, fraction by a polynomial */
static inline float fast_exp2(float x) {
    x = clampf(x, -20.0f, 20.0f);
    const float fl = std::floor(x), f = x - fl;
    const float p = 1.0f + f * (0.6931472f + f * (0.2402265f + f * (0.0555041f + f * 0.0096181f)));
    union { float f; int32_t i; } u;
    u.i = ((int32_t)fl + 127) << 23;
    return p * u.f;
}
/* tan(x) for 0 <= x <= 1.35 (cutoff up to 0.43 * fs): a Pade form, good to a few % at the top */
static inline float fast_tan(float x) {
    const float x2 = x * x;
    return x * (105.0f - 10.0f * x2) / (105.0f - 45.0f * x2 + x2 * x2);
}
/* soft clip, unity at 0, bounded at +-lim */
static inline float soft(float x, float lim) {
    const float y = x / lim;
    const float a = y < -3.0f ? -1.0f : y > 3.0f ? 1.0f : y * (27.0f + y * y) / (27.0f + 9.0f * y * y);
    return a * lim;
}

/* trapezoidal SVF; the band state is soft-clipped, so a resonance at the top rings at a bounded level */
struct SVF {
    float ic1 = 0, ic2 = 0;
    void reset() { ic1 = ic2 = 0; }
    /* g = tan(pi fc / fs), k = damping (2 = no resonance, 0 = self-oscillation). The outputs are faded with
     * equal-power weights (Mix3 below), as in the Pure Data "AS_SFB" patch's xselect2~:
     *   SHAPE: LP -> BP -> HP (the original's "L - B - H" knob)
     *   -B / -B+LH: that shape -> -B (the band, inverted: with the dry signal at MIX 50 a notch) -> -B+LH (L+H-B: at
     *   low resonance an all-pass, with the dry signal a phaser notch; with resonance a phasey peak) */
    struct Mix3 { float a = 1, b = 0, c = 0; };
    inline float tick(float x, float g, float k, const Mix3 &shape, const Mix3 &minusB) {
        const float a1 = 1.0f / (1.0f + g * (g + k)), a2 = g * a1, a3 = g * a2;
        const float v3 = x - ic2;
        const float v1 = a1 * ic1 + a2 * v3;
        const float v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = soft(2.0f * v1 - ic1, 2.2f);
        ic2 = 2.0f * v2 - ic2;
        if (!(ic2 > -50.0f && ic2 < 50.0f)) { ic1 = ic2 = 0; return 0; }   /* never NaN or blown up */
        const float lp = v2, hp = x - k * v1 - v2;
        const float bp = v1 * (0.35f + 0.5f * (k < 1.0f ? k : 1.0f)) * 1.6f;
        const float y = shape.a * lp + shape.b * bp + shape.c * hp;
        if (minusB.a > 0.9999f) return y;
        const float kb = (k > 0.05f ? k : 0.05f) * v1;   /* the band at unity gain at its centre */
        return minusB.a * y - minusB.b * kb + minusB.c * (lp + hp - kb);
    }
};
/* equal-power fade over three inputs, pos 0..1 (0 = first, 0.5 = second, 1 = third) */
static inline float ep_sin(float t) { return t * (1.5707963f - t * t * (0.6459640f - t * t * 0.0796926f)); }   /* sin(t pi/2) */
static inline SVF::Mix3 mix3(float pos) {
    SVF::Mix3 m; m.a = m.b = m.c = 0;
    const float p = clampf(pos, 0.0f, 1.0f) * 2.0f;
    if (p < 1.0f) { m.a = ep_sin(1.0f - p); m.b = ep_sin(p); }
    else { m.b = ep_sin(2.0f - p); m.c = ep_sin(p - 1.0f); }
    return m;
}

struct Params {
    float inDb = 6;          /* INPUT 0..36 dB */
    int hi = 1;              /* HI: 0 CUT, 1 FLAT, 2 BOOST */
    float f1 = 0.5f, f2 = 0.6f;   /* cutoff knobs 0..1 (20 Hz .. 18 kHz, exponential) */
    float res1 = 0.3f, res2 = 0.3f;
    float shape1 = 0, shape2 = 0.5f;    /* LP 0 .. BP 0.5 .. HP 1 */
    float notch1 = 0, notch2 = 0;       /* -B / -B+LH: 0 = the shape, 0.5 = -B, 1 = -B+LH */
    float driveDb = 0;                  /* DRIVE behind the filters into a clipper (the patch's *~ -> clip~ -0.9 0.9) */
    int harm = 0;            /* 0 FREE, else ratio index */
    int route = 0;           /* 0 SER, 1 PAR */
    float xmix = 0.5f;       /* 0 = filter 1 .. 1 = filter 2 */
    int stereo = 1;          /* 0 MONO, 1 STEREO, 2 SPLIT (F1 left, F2 right) */
    float mix = 1, outDb = 0, vca = 0;
    float fm = 0; int fmSrc = 0;    /* FM 0..1; INPUT, F1, NOISE */
    float am = 0; int amSrc = 0;    /* AM 0..1; LFO, F1, INPUT */
    float envF1 = 0, envF2 = 0, lfoF1 = 0, lfoF2 = 0;   /* -1..1 */
    float lfoHz = 1; double lfoBeats = 0; int lfoShape = 0; bool lfoRetrig = false;   /* lfoBeats > 0 = synced */
    float attackS = 0.005f, decayS = 0.3f, sustain = 0.5f, releaseS = 0.3f;
    int trig = 0;            /* 0 INPUT, 1 MIDI, 2 LFO, 3 FOLLOW */
    float threshDb = -30;    /* the INPUT trigger's threshold (from SENSE) */
    float track = 0;         /* key tracking 0, 0.5, 1 */
};
/* HARMONICS: FREE, EQUAL, 1.5, 2, 3, 4, 5, 6, 7, 8, 9, 16 (filter 2 = filter 1 x ratio) */
static const float HARM_RATIO[12] = {0, 1, 1.5f, 2, 3, 4, 5, 6, 7, 8, 9, 16};

class Filterbank {
public:
    void setSampleRate(float s) {
        sr = s > 1000 ? s : 44100;
        reset();
    }
    void reset() {
        for (Chan &c : ch) c = Chan();
        follow = env = 0; stage = 0; gate = false; trigHold = 0;
        lph = 0; shv = 0; noteHeld = false; keyOct = 0; midiTrig = false;
        sm_o1 = sm_o2 = sm_in = sm_out = sm_x = -1; sm_dr = sm_drc = 1;
    }
    /* MIDI from the Control In port (key tracking, MIDI trigger) */
    void noteOn(int note) { keyOct = (note - 60) / 12.0f; noteHeld = true; midiTrig = true; }
    void setKey(int note) { keyOct = (note - 60) / 12.0f; }
    void allNotesOff() { noteHeld = false; }
    float envelope() const { return env; }
    float lfoValue() const { return lfoOut; }

    /* in/out may alias. beat0/inc: the host's quarter position at the first frame and per frame (synced LFO) */
    void process(const Params &p, const float *inL, const float *inR, float *outL, float *outR, uint32_t n,
                 double beat0, double inc, bool playing) {
        const float isr = 1.0f / sr;
        const float inGain = std::pow(10.0f, p.inDb / 20.0f), outGain = std::pow(10.0f, p.outDb / 20.0f);
        const float shelfG = p.hi == 0 ? 0.3f : p.hi == 2 ? 2.8f : 1.0f;
        const float shelfC = 1.0f - std::exp(-2.0f * 3.14159265f * 2500.0f * isr);
        const float oct1 = std::log2(20.0f) + p.f1 * std::log2(900.0f);
        const float oct2 = p.harm > 0 ? oct1 + std::log2(HARM_RATIO[p.harm]) : std::log2(20.0f) + p.f2 * std::log2(900.0f);
        const float k1 = kOf(p.res1), k2 = kOf(p.res2);
        const float maxOct = std::log2(0.43f * sr), sm = 1.0f - std::exp(-isr / 0.004f);   /* 4 ms knob smoothing */
        const float smO = 1.0f - std::exp(-isr / 0.03f);   /* OUTPUT 30 ms: the host's parameter-0 nudge on load stays inaudible */
        if (sm_o1 < 0) { sm_o1 = oct1; sm_o2 = oct2; sm_in = inGain; sm_out = outGain; sm_x = p.xmix;
                          sm_s1 = p.shape1; sm_s2 = p.shape2; sm_n1 = p.notch1; sm_n2 = p.notch2; }
        const float thr = std::pow(10.0f, p.threshDb / 20.0f), thrOff = thr * 0.5f;
        const float fAtt = 1.0f - std::exp(-isr / (p.trig == 3 ? p.attackS : 0.001f));
        const float fRel = 1.0f - std::exp(-isr / (p.trig == 3 ? p.releaseS : 0.04f));
        const float aRate = isr / (p.attackS > 0.0005f ? p.attackS : 0.0005f);
        const float dCoef = std::exp(-isr / (p.decayS * 0.25f)), rCoef = std::exp(-isr / (p.releaseS * 0.25f));
        const float fcScale = 3.14159265f * isr;
        const float dcC = 1.0f - 2.0f * 3.14159265f * 10.0f * isr;
        const float drG = std::pow(10.0f, p.driveDb / 20.0f);
        const bool driveOn = p.driveDb > 0.05f || sm_dr > 1.001f;
        const int nch = p.stereo == 1 ? 2 : 1;   /* STEREO: two filter pairs; MONO and SPLIT: one, fed (L+R)/2 */
        if (p.trig != 1) midiTrig = false;
        for (uint32_t i = 0; i < n; i++) {
            const float dl = inL[i], dr = inR[i];
            sm_o1 += sm * (oct1 - sm_o1); sm_o2 += sm * (oct2 - sm_o2);
            sm_in += sm * (inGain - sm_in); sm_out += smO * (outGain - sm_out); sm_x += sm * (p.xmix - sm_x);
            sm_dr += sm * (drG - sm_dr); sm_drc = 1.0f / (1.0f + 0.35f * (sm_dr - 1.0f) / sm_dr * 2.0f);   /* partly level-matched */
            sm_s1 += sm * (p.shape1 - sm_s1); sm_s2 += sm * (p.shape2 - sm_s2);
            sm_n1 += sm * (p.notch1 - sm_n1); sm_n2 += sm * (p.notch2 - sm_n2);

            /* LFO: free-running, or locked to the song position (synced, while MPC plays) */
            bool wrapped = false;
            if (p.lfoBeats > 0) {
                const double b = beat0 + inc * i;
                double ph = b / p.lfoBeats;
                ph -= std::floor(ph);
                if (!playing) { lph += (float)(inc / p.lfoBeats); if (lph >= 1) { lph -= 1; wrapped = true; } }
                else { wrapped = ph < lph - 0.5f; lph = (float)ph; }
            } else {
                lph += p.lfoHz * isr;
                if (lph >= 1) { lph -= 1; wrapped = true; }
            }
            if (wrapped) shv = rnd() * 2.0f - 1.0f;
            lfoOut = lfoShape(p.lfoShape, lph);

            /* the trigger and the envelope: one for both sides, from the louder one */
            const float lvl = std::fabs(dl) > std::fabs(dr) ? std::fabs(dl) : std::fabs(dr);
            follow += (lvl > follow ? fAtt : fRel) * (lvl - follow);
            bool trigNow = false;
            if (p.trig == 0) {
                if (trigHold > 0) trigHold--;
                if (!gate && follow > thr && trigHold == 0) { gate = true; trigNow = true; trigHold = (int)(0.03f * sr); }
                else if (gate && follow < thrOff) gate = false;
            } else if (p.trig == 1) {
                if (midiTrig) { trigNow = true; midiTrig = false; }
                gate = noteHeld;
            } else if (p.trig == 2) {
                if (wrapped) trigNow = true;
                gate = lph < 0.5f;
            }
            if (trigNow) { stage = 1; if (p.lfoRetrig && p.lfoBeats <= 0) { lph = 0; lfoOut = lfoShape(p.lfoShape, 0); } }
            if (p.trig == 3) env = clampf(follow / (2.0f * thr), 0.0f, 1.0f);   /* FOLLOW: full at 6 dB over the threshold */
            else {
                if (!gate && stage > 0 && stage < 4) stage = 4;
                switch (stage) {
                case 1: env += aRate * 1.02f; if (env >= 1.0f) { env = 1.0f; stage = 2; } break;
                case 2: env = p.sustain + (env - p.sustain) * dCoef; break;
                case 4: env *= rCoef; if (env < 1e-4f) { env = 0; stage = 0; } break;
                default: break;
                }
            }

            /* the cutoffs without the audio-rate FM (shared by both sides) */
            const float trk = p.track * keyOct;   /* the last note played stays (as on a mono synth) */
            const float base1 = sm_o1 + trk + 6.0f * p.envF1 * env + 4.0f * p.lfoF1 * lfoOut;
            const float base2 = sm_o2 + trk + 6.0f * p.envF2 * env + 4.0f * p.lfoF2 * lfoOut;
            const float nz = p.fmSrc == 2 ? rnd() * 2.0f - 1.0f : 0.0f;
            const float amLfo = 0.5f + 0.5f * lfoOut;
            const float vcaG = p.vca > 0 ? 1.0f - p.vca + p.vca * env : 1.0f;

            const SVF::Mix3 ms1 = mix3(sm_s1), ms2 = mix3(sm_s2), mb1 = mix3(sm_n1), mb2 = mix3(sm_n2);
            float y1s[2] = {0, 0}, y2s[2] = {0, 0}, xs[2] = {0, 0};
            for (int c = 0; c < nch; c++) {
                Chan &C = ch[c];
                float x = (nch == 2 ? (c == 0 ? dl : dr) : 0.5f * (dl + dr)) * sm_in;
                C.shelf += shelfC * (x - C.shelf);
                x = C.shelf + (x - C.shelf) * shelfG;
                x = soft(x, 1.6f);
                const float fmIn = p.fmSrc == 2 ? nz : soft(x, 1.0f);
                const float o1 = clampf(base1 + 4.0f * p.fm * fmIn, 3.0f, maxOct);
                const float y1 = C.F1.tick(x, fast_tan(fast_exp2(o1) * fcScale), k1, ms1, mb1);
                const float fm2 = p.fmSrc == 1 ? soft(y1, 1.0f) : fmIn;   /* F1 source: filter 1 sweeps filter 2 */
                const float o2 = clampf(base2 + 4.0f * p.fm * fm2, 3.0f, maxOct);
                const float y2 = C.F2.tick(p.route == 0 ? y1 : x, fast_tan(fast_exp2(o2) * fcScale), k2, ms2, mb2);
                y1s[c] = y1; y2s[c] = y2; xs[c] = x;
            }
            if (nch == 1) { y1s[1] = y1s[0]; y2s[1] = y2s[0]; xs[1] = xs[0]; }
            float w[2];
            for (int c = 0; c < 2; c++) {
                const float y1 = y1s[c], y2 = y2s[c];
                float v = p.stereo == 2 ? (c == 0 ? y1 : y2) : y1 + sm_x * (y2 - y1);
                if (p.am > 0) {   /* AM: tremolo from the LFO, else ring modulation */
                    const float m = p.amSrc == 0 ? amLfo : p.amSrc == 1 ? soft(y1 * 1.5f, 1.0f) : soft(xs[c] * 1.5f, 1.0f);
                    v *= 1.0f - p.am + p.am * m * (p.amSrc == 0 ? 1.0f : 1.6f);
                }
                v *= vcaG;
                if (driveOn) { const float d = v * sm_dr; v = d > 0.9f ? 0.9f : d < -0.9f ? -0.9f : d; v *= sm_drc; }
                Chan &C = ch[c];   /* DC blocker (asymmetric AM/FM): one per output side */
                const float y = v - C.dcx + dcC * C.dcy; C.dcx = v; C.dcy = y;
                w[c] = y * sm_out;
            }
            outL[i] = dl + p.mix * (w[0] - dl);
            outR[i] = dr + p.mix * (w[1] - dr);
        }
        for (Chan &c : ch) if (!(c.dcy > -100.0f && c.dcy < 100.0f)) c.dcy = 0;
        if (nch == 1) { ch[1].F1 = ch[0].F1; ch[1].F2 = ch[0].F2; ch[1].shelf = ch[0].shelf; }   /* a switch to STEREO starts in step */
    }

private:
    static float kOf(float res) {   /* RESO 0..1 -> damping: 2 (none) .. a touch below 0 (rings by itself) */
        const float r = clampf(res, 0.0f, 1.0f);
        return 2.0f * std::pow(1.0f - r, 1.4f) - 0.03f * r * r * r * r * r * r * r * r;
    }
    float lfoShape(int s, float ph) const {
        switch (s) {
        case 1: return ph < 0.5f ? 4.0f * ph - 1.0f : 3.0f - 4.0f * ph;      /* TRI */
        case 2: return 1.0f - 2.0f * ph;                                      /* SAW (down) */
        case 3: return 2.0f * ph - 1.0f;                                      /* RAMP (up) */
        case 4: return ph < 0.5f ? 1.0f : -1.0f;                              /* SQUARE */
        case 5: return shv;                                                   /* S&H */
        default: return std::sin(6.2831853f * ph);                            /* SINE */
        }
    }
    float rnd() { uint32_t x = rs; x ^= x << 13; x ^= x >> 17; x ^= x << 5; rs = x; return (x >> 8) * (1.0f / 16777216.0f); }

    struct Chan { SVF F1, F2; float shelf = 0, dcx = 0, dcy = 0; };
    float sr = 44100;
    Chan ch[2];
    float follow = 0, env = 0; int stage = 0; bool gate = false; int trigHold = 0;
    float lph = 0, shv = 0, lfoOut = 0;
    float keyOct = 0; bool noteHeld = false, midiTrig = false;
    float sm_o1 = -1, sm_o2 = -1, sm_in = -1, sm_out = -1, sm_x = -1;
    float sm_dr = 1, sm_drc = 1;
    float sm_s1 = 0, sm_s2 = 0, sm_n1 = 0, sm_n2 = 0;   /* SHAPE / NOTCH, smoothed: no clicks while turning */
    uint32_t rs = 0x2545F491u;
};

}  // namespace drehbank
