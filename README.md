# mpc-vst-drehbank

**Drehbank** ist eine Filterbank nach Art der Sherman Filterbank 2, als Insert-Effekt für MPC OS 3.10.1 und neuer
(Force, MPC Live/One/X/Key). Gebaut mit Akais **MPC Plugin SDK 1.1** und gepackt mit den Release-Werkzeugen von
[open-mpc/mpc-vst-plugins](https://github.com/open-mpc/mpc-vst-plugins).

Die Regler folgen Peter Geirnaerts SynthEdit-Studie „Freqrush Filterbank“ (2008, CC BY-SA 3.0). Das stufenlose
Überblenden folgt dem Pure-Data-Patch „AS_SFB v0.1“. Der Code ist ein eigener Neubau in C++, kein Code-Port und keine
Emulation der Hardware-Schaltung. Sherman Filterbank ist eine Marke von Sherman Productions (Entwurf: Herman Gillis).
Es besteht keine Verbindung dazu.

## Klangweg

Pro Seite (`plugins/Drehbank/src/drehbank_core.h`):

Eingang → **INPUT** (0 bis +36 dB) → **HI BOOST/CUT** → Sättigung → **Filter 1** → **Filter 2** (SER) oder beide parallel
vom Eingang (PAR) → **X-MIX** F1/F2 → **AM** → **ENV > VCA** → **DRIVE** (bis +30 dB in einen Clipper bei ±0,9)
→ **OUTPUT** → **MIX** mit dem trockenen Signal.

- **Filter:** Zustandsvariablen-Filter. **SHAPE** blendet stufenlos von Tiefpass über Bandpass zu Hochpass.
  **-B** blendet weiter zum umgedrehten Band (mit MIX 50 eine Kerbe) und zu **-B+LH** (L+H−B: mit MIX 50 ein
  Phaser, mit Resonanz eine phasige Spitze). RESO 100 pfeift von selbst, aber nur bis zu einem festen Pegel.
- **STEREO:** STEREO (Standard) = links und rechts mit je eigenem Filterpaar, das Stereobild bleibt erhalten.
  MONO = wie das Original, halbe Rechenlast. SPLIT = Filter 1 links, Filter 2 rechts.
- **Hüllkurve:** ADSR, ausgelöst vom Eingangspegel (TRIGGER INPUT, Schwelle mit SENSE), von MIDI-Noten oder vom LFO.
  Alternativ FOLLOW, ein Envelope Follower.
- **LFO:** frei laufend oder synchron zum Song (4 Takte bis 1/32, Triolen). Formen SINE, TRI, SAW, RAMP, SQUARE, S&H.
- **Modulation:** FM im Audiobereich (Quelle Eingang, Filter 1 oder Rauschen), AM als Tremolo oder Ringmodulation,
  HARMONICS koppelt Filter 2 an Filter 1 (FREE oder Verhältnis 1:1 bis 16:1), KEY TRACK.

## Seiten

Jede Seite hat bis zu vier Reihen mit je vier Reglern. Eine Reihe ist eine Q-Link-Gruppe.

| Seite | Reihe 1 | Reihe 2 | Reihe 3 | Reihe 4 |
|---|---|---|---|---|
| FILTER | Filter 1: Freq, Reso, Shape, -B | Filter 2: Freq, Reso, Shape, -B | Bank: Harmonics, Routing, X-Mix, Stereo | Pegel: Input, Drive, Mix, Output |
| ENV LFO | Trigger, Sense, Env > F1, Env > F2 | Attack, Decay, Sustain, Release | LFO Rate, LFO Sync, LFO Shape, LFO Retrig | LFO > F1, LFO > F2, Env > VCA |
| MOD | FM, FM Source, AM, AM Source | Hi Boost, Key Track, Control Ch | | |
| PRESET | Preset, Load, Save | | | |

Die Bedienelemente erzeugt der SDK-Generator aus `plugins/Drehbank/ui.json`: schwarze Knöpfe mit blauem Bogen auf
gebürstetem Silber. Die Hintergründe mit den Reihentiteln (`plugins/Drehbank/assets/`) zeichnet
`tools/make_backgrounds.py` (Pillow). Schrift- und Knopfgrößen gibt der SDK-Generator fest vor.

## Presets

- Die **Preset-Liste der Force** zeigt 33 Einträge. „- aktuell -“ ändert nichts (die Force wählt beim Laden Eintrag 0).
  Dann folgen die Plätze **01 bis 32**. Die Plätze 01 bis 20 enthalten Werkspresets, bis du sie mit SAVE überschreibst.
- Auf der Seite **PRESET**: PRESET wählt den Platz, LOAD lädt ihn, SAVE speichert den aktuellen Klang dorthin.
- Gespeichert wird in `<Plugin-Ordner>/UserBank/drehbank_presets.txt`. Beim Update bleibt der Ordner erhalten, solange
  du den Plugin-Ordner nicht vorher löschst.
- Ein Preset ändert nie CONTROL CH. Ein Projekt behält beim Laden seine eigenen Einstellungen.

Werkspresets: INIT SWEEP, SENSE WAH, ACID SCREAM, TALKING TWINS, SINGING HARMONICS, FM SCREAMER, CROSS FM METAL,
RING DRONE, TEMPO GATE 16, TRANCE GATE 8, SLOW SWEEP 4 BAR, S&H BLIPS, PHASE NOTCH, DRUM CRUSH, TELEPHONE, FOLLOW WAH,
MIDI TRACK LEAD (braucht Noten an Control In), HI CUT SUB, AM TREMOLO, NOISE FM GRIT.

## MIDI: der Port „Control In“

Ein Insert-Effekt bekommt von der MPC-Software kein MIDI. Die Drehbank öffnet deshalb einen eigenen ALSA-Port:
Client **Drehbank** (eine zweite Instanz heißt „Drehbank 2“ usw.), Port **Control In**. Eine MIDI-Spur kann ihn als
Ausgang wählen. Außerdem hört der Port automatisch auf alle angeschlossenen MIDI-Controller. Es zählt nur der Kanal
**CONTROL CH** (Seite MOD; Standard 11, damit er nicht mit V-Filter auf 12 und den Sequencern auf 13 bis 16 kollidiert).

- **Noten** lösen die Hüllkurve aus (TRIGGER = MIDI) und verschieben die Filter (KEY TRACK, C3 = keine Verschiebung).
- **CCs** stellen die Regler (0 bis 127 über den ganzen Bereich, Listen springen zur nächsten Option):

| CC | | CC | | CC | |
|---|---|---|---|---|---|
| 20 | Freq 1 | 30 | X-Mix | 46 | LFO > F1 |
| 21 | Reso 1 | 31 | Mix | 47 | LFO > F2 |
| 22 | Shape 1 | 32 | Output | 50 | LFO Rate |
| 23 | Freq 2 | 33 | Stereo | 51 | LFO Sync |
| 24 | Reso 2 | 34 | Env > VCA | 52 | LFO Shape |
| 25 | Shape 2 | 35 | -B 1 | 53 | LFO Retrig |
| 26 | Harmonics | 36 | -B 2 | 54–57 | Attack, Decay, Sustain, Release |
| 27 | Routing | 37 | Drive | 58 | Trigger |
| 28 | Input | 40–43 | FM, FM Source, AM, AM Source | 59 | Sense |
| 29 | Hi Boost | 44, 45 | Env > F1, Env > F2 | 60 | Key Track |

`libasound` wird erst beim Start geladen (dlopen), deshalb braucht der SDK-Build keine ALSA-Bibliothek. Fehlt ALSA,
läuft die Drehbank ohne den Port.

## Bauen

GitHub Actions, Workflow **„VST release (draft)“** (Run workflow): Version `0.1.0`, `dry_run` an.

1. Zuerst läuft der Offline-Test (`tests/run.sh`).
2. Dann baut Akais SDK 1.1 das Plugin für 32 und 64 Bit, erzeugt den Skin und prüft den Ordner.
3. Die Release-Werkzeuge von open-mpc packen die ZIPs. Bei `dry_run` liegen sie unter den Artefakten des Laufs.

Der Workflow holt das SDK 1.1 direkt von Akai (Commit im Workflow festgeschrieben). Open MPC selbst nutzt noch eine
ältere SDK-Version, deren Generator keine Reihen-Gruppen und keine Seitenhintergründe kennt. Sobald Open MPC auf 1.1
umstellt, kann der Workflow wieder dessen fertigen Release-Workflow verwenden.

Für die Force brauchst du die ZIP, deren Name auf **`-mpc-sdk.zip`** endet. Sie enthält den fertigen Ordner
`lunarscraper - VST - Drehbank`.

Lokal: `SDK=<Pfad zu mpc-plugin-builder-sdk> bash tests/run.sh` (braucht g++).

## Installieren auf der Force (MPC OS 3.10.1)

1. Auf der Force: Preferences → Enhancements → **External Plugin Support** einschalten (einmalig).
2. Die `-mpc-sdk.zip` am PC entpacken.
3. Den Ordner `lunarscraper - VST - Drehbank` per WinSCP nach `/media/Volume/VST2 Plugins/` kopieren
   (Laufwerk „Volume“ der Force).
4. Die Force neu starten. Die Drehbank steht dann als Insert-Effekt unter den externen VST-Plugins.

Bei einem Update den neuen Ordner über den alten kopieren, nicht vorher löschen: so bleiben die gespeicherten Presets
in `UserBank/` erhalten.

Wie jeder Effekt aus dem SDK läuft die Drehbank auch auf einem MPC Sample als Knob FX (Freq, Reso, Mix; mit Shift
Shape, Drive, Env).

MIT-Lizenz.
