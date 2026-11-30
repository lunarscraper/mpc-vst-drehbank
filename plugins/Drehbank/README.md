# Drehbank (SDK project)

Akai MPC Plugin SDK project: `plugin.json`, `ui.json`, `src/` (`DrehbankPlugin.cpp` = the `mpc::Plugin`,
`drehbank_core.h` = the DSP, `alsa_port.h` = the own MIDI port "Control In"), `params.lock` (parameter order:
append only). Build: `python3 <sdk>/tools/build.py plugins/Drehbank`. Everything else: the README in the repository root.

CPU: about 1 % of one x86 core in the offline benchmark with every option on (true stereo, FM, AM, both filters
resonant); not yet measured on a Force.
