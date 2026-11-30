# mpc-vst-drehbank

Drehbank: a dual-filter **filterbank in the manner of the Sherman Filterbank 2** as a VST2 **insert effect** for the
Akai MPC OS plugin host (Force, MPC Live/One/X/Key). Its controls follow Peter Geirnaert's free SynthEdit study
"Freqrush Filterbank" (2008, CC BY-SA 3.0); the skin is silver like that panel. A new implementation in C++: none of the
SynthEdit project is used, only the idea. Not an emulation of the hardware circuit. Sherman Filterbank is a trademark
of Sherman Productions (design: Herman Gillis); no affiliation.

Signal path (`vst/drehbank_core.h`), per side:

input -> **INPUT** (0..+36 dB) -> **HI BOOST/CUT** -> soft clip -> **filter 1** -> **filter 2** (SER) or both from
the input (PAR) -> **X-MIX** F1..F2 -> **AM** -> **ENV > VCA** -> **DRIVE** (0..+30 dB into a clipper at +-0.9, as in the Pd patch) -> **OUTPUT** -> **MIX**
with the dry signal.

**STEREO** (page BANK): **STEREO** (start value) = left and right each through their own pair of filters - the stereo
image of the synth stays; envelope, LFO and trigger are shared, so both sides move together. **MONO** = (L+R)/2 through
one pair, the same on both sides, like the hardware (half the CPU). **SPLIT** = (L+R)/2, filter 1 left, filter 2 right.

## Pages

- **FILTER**: per filter FREQ, RESO, **SHAPE L-B-H** (fades without steps from low pass through band pass to high pass,
  the original's "L - B - H" knob; the readout shows e.g. "LP>BP 40") and **-B / -B+LH** (the original's second knob:
  fades on from that shape to **-B**, the band inverted - with MIX 50 a notch against the dry signal - and to **-B+LH**,
  L+H-B: at low resonance an all-pass, so with MIX 50 a phaser notch, with resonance a phasey peak). Both fades are
  equal-power, as in the Pure Data patch "AS_SFB v0.1", so the level doesn't dip between the outputs.
  RESO 100 lets a filter ring by itself at a fixed level (the Sherman scream) - it never runs away.
- **BANK**: HARMONICS (FREE, or filter 2 = filter 1 x EQUAL, 1.5, 2, 3 ... 9, 16 - FREQ 2 then shows the link),
  ROUTING SER/PAR, X-MIX, STEREO (MONO, STEREO, SPLIT), INPUT, DRIVE, MIX, OUTPUT.
- **MOD**: FM with FM SOURCE (INPUT = the signal itself sweeps the filters at audio rate, F1 = filter 1's output
  modulates filter 2, NOISE), AM with AM SOURCE (LFO = tremolo, F1 / INPUT = ring modulation), LFO > F1, LFO > F2,
  ENV > VCA.
- **LFO**: RATE (0.05..50 Hz), SYNC (FREE, 4 BAR ... 1/32, triplets - locked to the Force's song position while it
  plays), SHAPE (SINE, TRI, SAW, RAMP, SQUARE, S&H), RETRIG (free LFO restarts on each envelope trigger).
- **ENV**: TRIGGER, SENSE, ENV > F1, ENV > F2 and the ADSR. TRIGGER:
  - INPUT: the input level crosses the SENSE threshold (-6 .. -60 dB): a kick or a synth note fires the ADSR
  - MIDI: notes on CONTROL CH (see below)
  - LFO: every LFO cycle (with SYNC = a tempo gate)
  - FOLLOW: an envelope follower instead of the ADSR (ATTACK/RELEASE = its times, SENSE = its gain)
- **SETUP**: CONTROL CH, KEY TRACK (OFF, HALF, FULL: MIDI notes move both filters, C3 = no shift), HI BOOST/CUT (CUT, FLAT, BOOST).
- **PRESET**: 32 slots, also in the Force's PRESET list. PRESET picks, LOAD loads, SAVE stores. The bank is one text
  file `drehbank_presets.txt` next to the plugin folder (shared by all instances and projects). Slots 1-20 hold factory
  sounds until SAVE overwrites them. A preset never changes CONTROL CH.

## MIDI: the port "Control In"

An insert effect gets no notes from MPC. Drehbank opens its own ALSA port: client **Drehbank** (a second instance
"Drehbank 2" ...), port **Control In**. It subscribes itself to every hardware MIDI input (also ones plugged in later),
and a MIDI track can pick it as its output port (as with Oneiroi FX / V-Filter). Only CONTROL CH counts
(OFF, 1-16, start **11**: clear of V-Filter on 12 and the sequencers on 13-16).

- **Notes**: trigger the envelope (TRIGGER = MIDI) and drive KEY TRACK. Timing is per audio block (a few ms).
- **CCs** (0..127 over the whole range, lists take the nearest option):

| CC | | CC | | CC | |
|---|---|---|---|---|---|
| 20 | Freq 1 | 30 | X-Mix | 46 | LFO > F1 |
| 21 | Reso 1 | 31 | Mix | 47 | LFO > F2 |
| 22 | Shape 1 | 32 | Output | 50 | LFO Rate |
| 23 | Freq 2 | 33 | Stereo | 51 | LFO Sync |
| 24 | Reso 2 | 34 | Env > VCA | 52 | LFO Shape |
| 25 | Shape 2 | 40 | FM | 53 | LFO Retrig |
| 26 | Harmonics | 41 | FM Source | 54 | Attack |
| 27 | Routing | 42 | AM | 55 | Decay |
| 28 | Input | 43 | AM Source | 56 | Sustain |
| 29 | Hi Boost | 44 | Env > F1 | 57 | Release |
| 35 | -B 1 | 36 | -B 2 | 37 | Drive |
| | | 45 | Env > F2 | 58 / 59 / 60 | Trigger / Sense / Key Track |

## Factory presets

INIT SWEEP, SENSE WAH, ACID SCREAM, TALKING TWINS, SINGING HARMONICS, FM SCREAMER, CROSS FM METAL, RING DRONE,
TEMPO GATE 16, TRANCE GATE 8, SLOW SWEEP 4 BAR, S&H BLIPS, PHASE NOTCH, DRUM CRUSH, TELEPHONE, FOLLOW WAH,
MIDI TRACK LEAD (needs notes on Control In), HI CUT SUB, AM TREMOLO, NOISE FM GRIT.

## Build

GitHub Actions: "VST release (draft)" (workflow_dispatch), version 0.1.0, `dry_run` on = zip and skin previews as run
artifacts. Locally: `MPC_VST=../mpc-vst-plugins bash vst/build.sh && bash vst/test.sh` (docker).
`vst/test.sh`: offline x86 test with ASan/UBSan (filters, resonance bounded, triggers, Control In notes and CCs, synced
LFO, parameter-0 toggle, programs, SAVE/LOAD, chunk, stress run over every preset) and a CPU benchmark.

MIT license.
