// alsa_port.h - the Drehbank's own MIDI input "Control In", an ALSA sequencer port.
//
// SPDX-License-Identifier: MIT
//
// Why: the MPC gives an insert effect no MIDI at all (SDK docs/host-contract.md "Effects receive no MIDI").
// A writable ALSA port of its own is listed in a MIDI track's MIDI OUTPUT PORT as "<client> Control In", and the
// track's notes and CCs reach it (Oneiroi FX, V-Filter, Acid FX on the Force; works on MPC OS 3.10.1).
// How (as open-mpc's Percolator does, docs/NOTES.md "A plugin's own ALSA sequencer input port"):
//   * libasound.so.2 is dlopen()ed, so the SDK's zig build needs no ALSA headers or library and the plugin still
//     loads where there is no ALSA (desktop test hosts): the port is then simply absent.
//   * one client per instance, named by the lowest free slot ("Drehbank", "Drehbank 2", ...), freed on close, so
//     a re-created instance keeps the name a MIDI track routes to;
//   * the port subscribes itself to every hardware MIDI input (and ones plugged in later): a controller's CCs
//     reach it without a MIDI track;
//   * read without blocking at the start of each audio block (bounded), no thread.
// The few ALSA types used are declared here; their layout is the kernel's (uapi sound/asequencer.h) and stable.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <mutex>

namespace drehbank {

struct SeqAddr { unsigned char client, port; };
struct SeqEvent {                         // == snd_seq_event_t (28 bytes)
    unsigned char type, flags;
    char tag;
    unsigned char queue;
    unsigned int time[2];
    SeqAddr source, dest;
    union {
        struct { unsigned char channel, note, velocity, off_velocity; unsigned int duration; } note;
        struct { unsigned char channel, u1, u2, u3; unsigned int param; int value; } control;
        SeqAddr addr;
        unsigned int raw32[3];
    } data;
};
static_assert(sizeof(SeqEvent) == 28, "snd_seq_event_t layout");

enum {
    kEvNoteOn = 6, kEvNoteOff = 7, kEvController = 10, kEvPortStart = 63,
    kCapRead = 1 << 0, kCapWrite = 1 << 1, kCapSubsRead = 1 << 5, kCapSubsWrite = 1 << 6, kCapNoExport = 1 << 7,
    kTypeMidiGeneric = 1 << 1, kTypeHardware = 1 << 16, kTypeApplication = 1 << 20,
    kOpenDuplex = 3, kNonblock = 1, kClientSystem = 0, kPortSystemAnnounce = 1,
};

// What arrives on the port, already turned into MIDI bytes: status, data1, data2
struct MidiIn { uint8_t status, d1, d2; };

class AlsaControlIn {
public:
    // name: the client name for the first instance ("Drehbank"); later ones get " 2", " 3", ...
    void open(const char *name) {
        if (!load()) return;
        if (f.open(&seq, "default", kOpenDuplex, kNonblock) < 0) { seq = nullptr; return; }
        slot = takeSlot();
        char client[48];
        if (slot == 0) std::snprintf(client, sizeof client, "%s", name);
        else std::snprintf(client, sizeof client, "%s %d", name, slot + 1);
        f.set_client_name(seq, client);
        port = f.create_simple_port(seq, "Control In", kCapWrite | kCapSubsWrite, kTypeMidiGeneric | kTypeApplication);
        if (port < 0) return;
        f.connect_from(seq, port, kClientSystem, kPortSystemAnnounce);   // hot-plug announcements
        subscribeAll();
    }
    void close() {
        if (seq) { f.close(seq); seq = nullptr; }
        if (slot >= 0) { giveSlot(slot); slot = -1; }
        port = -1;
    }
    ~AlsaControlIn() { close(); }
    bool active() const { return seq != nullptr && port >= 0; }

    // Audio thread, start of a block: drain what is pending (non-blocking, at most `max` events).
    template <typename Fn> void poll(Fn &&handle, int max = 256) {
        if (!active()) return;
        for (int guard = 0; guard < max && f.event_input_pending(seq, 1) > 0; guard++) {
            SeqEvent *ev = nullptr;
            if (f.event_input(seq, &ev) < 0 || !ev) break;
            switch (ev->type) {
            case kEvController: {
                const int v = ev->data.control.value;
                handle(MidiIn{(uint8_t)(0xB0 | (ev->data.control.channel & 0x0F)), (uint8_t)(ev->data.control.param & 0x7F),
                              (uint8_t)(v < 0 ? 0 : v > 127 ? 127 : v)});
                break;
            }
            case kEvNoteOn:
                handle(MidiIn{(uint8_t)(0x90 | (ev->data.note.channel & 0x0F)), (uint8_t)(ev->data.note.note & 0x7F),
                              (uint8_t)(ev->data.note.velocity & 0x7F)});
                break;
            case kEvNoteOff:
                handle(MidiIn{(uint8_t)(0x80 | (ev->data.note.channel & 0x0F)), (uint8_t)(ev->data.note.note & 0x7F), 0});
                break;
            case kEvPortStart:
                subscribe(ev->data.addr.client, ev->data.addr.port);
                break;
            default: break;
            }
        }
    }

private:
    struct Fns {
        int (*open)(void **, const char *, int, int);
        int (*close)(void *);
        int (*set_client_name)(void *, const char *);
        int (*create_simple_port)(void *, const char *, unsigned, unsigned);
        int (*connect_from)(void *, int, int, int);
        int (*client_id)(void *);
        int (*event_input)(void *, SeqEvent **);
        int (*event_input_pending)(void *, int);
        int (*client_info_malloc)(void **);
        void (*client_info_free)(void *);
        void (*client_info_set_client)(void *, int);
        int (*client_info_get_client)(const void *);
        int (*query_next_client)(void *, void *);
        int (*port_info_malloc)(void **);
        void (*port_info_free)(void *);
        void (*port_info_set_client)(void *, int);
        void (*port_info_set_port)(void *, int);
        int (*port_info_get_port)(const void *);
        unsigned (*port_info_get_capability)(const void *);
        unsigned (*port_info_get_type)(const void *);
        int (*query_next_port)(void *, void *);
        int (*get_any_port_info)(void *, int, int, void *);
    };
    bool load() {
        static std::mutex &m = *new std::mutex;   // never destroyed: no static destructor at dlclose (zig/libc++)
        static void *lib = nullptr;
        static bool tried = false, ok = false;
        static Fns shared;
        std::lock_guard<std::mutex> lk(m);
        if (!tried) {
            tried = true;
            lib = dlopen("libasound.so.2", RTLD_NOW | RTLD_LOCAL);   // never closed: other instances use it
            if (lib) {
                bool all = true;
                auto sym = [&](const char *n) { void *p = dlsym(lib, n); if (!p) all = false; return p; };
#define DREHBANK_SYM(field, name) *(void **)&shared.field = sym(name)
                DREHBANK_SYM(open, "snd_seq_open");
                DREHBANK_SYM(close, "snd_seq_close");
                DREHBANK_SYM(set_client_name, "snd_seq_set_client_name");
                DREHBANK_SYM(create_simple_port, "snd_seq_create_simple_port");
                DREHBANK_SYM(connect_from, "snd_seq_connect_from");
                DREHBANK_SYM(client_id, "snd_seq_client_id");
                DREHBANK_SYM(event_input, "snd_seq_event_input");
                DREHBANK_SYM(event_input_pending, "snd_seq_event_input_pending");
                DREHBANK_SYM(client_info_malloc, "snd_seq_client_info_malloc");
                DREHBANK_SYM(client_info_free, "snd_seq_client_info_free");
                DREHBANK_SYM(client_info_set_client, "snd_seq_client_info_set_client");
                DREHBANK_SYM(client_info_get_client, "snd_seq_client_info_get_client");
                DREHBANK_SYM(query_next_client, "snd_seq_query_next_client");
                DREHBANK_SYM(port_info_malloc, "snd_seq_port_info_malloc");
                DREHBANK_SYM(port_info_free, "snd_seq_port_info_free");
                DREHBANK_SYM(port_info_set_client, "snd_seq_port_info_set_client");
                DREHBANK_SYM(port_info_set_port, "snd_seq_port_info_set_port");
                DREHBANK_SYM(port_info_get_port, "snd_seq_port_info_get_port");
                DREHBANK_SYM(port_info_get_capability, "snd_seq_port_info_get_capability");
                DREHBANK_SYM(port_info_get_type, "snd_seq_port_info_get_type");
                DREHBANK_SYM(query_next_port, "snd_seq_query_next_port");
                DREHBANK_SYM(get_any_port_info, "snd_seq_get_any_port_info");
#undef DREHBANK_SYM
                ok = all;
            }
        }
        if (ok) f = shared;
        return ok;
    }
    // Subscribe Control In to one hardware MIDI input: readable, exported, HARDWARE type (not other plugins' ports)
    void subscribe(int client, int p) {
        if (client == f.client_id(seq) || client == kClientSystem) return;
        void *pi = nullptr;
        if (f.port_info_malloc(&pi) < 0 || !pi) return;
        if (f.get_any_port_info(seq, client, p, pi) >= 0) check(pi, client, p);
        f.port_info_free(pi);
    }
    void check(void *pi, int client, int p) {
        const unsigned cap = f.port_info_get_capability(pi), type = f.port_info_get_type(pi);
        if ((cap & (kCapRead | kCapSubsRead)) != (kCapRead | kCapSubsRead)) return;
        if (cap & kCapNoExport) return;
        if (!(type & kTypeHardware)) return;
        f.connect_from(seq, port, client, p);
    }
    void subscribeAll() {
        void *ci = nullptr, *pi = nullptr;
        if (f.client_info_malloc(&ci) < 0 || f.port_info_malloc(&pi) < 0) {
            if (ci) f.client_info_free(ci);
            if (pi) f.port_info_free(pi);
            return;
        }
        f.client_info_set_client(ci, -1);
        while (f.query_next_client(seq, ci) >= 0) {
            const int c = f.client_info_get_client(ci);
            if (c == f.client_id(seq) || c == kClientSystem) continue;
            f.port_info_set_client(pi, c);
            f.port_info_set_port(pi, -1);
            while (f.query_next_port(seq, pi) >= 0) check(pi, c, f.port_info_get_port(pi));
        }
        f.client_info_free(ci);
        f.port_info_free(pi);
    }
    static std::mutex &slotLock() { static std::mutex &m = *new std::mutex; return m; }
    static bool *slots() { static bool used[32] = {false}; return used; }
    static int takeSlot() {
        std::lock_guard<std::mutex> lk(slotLock());
        int n = 0;
        while (n < 31 && slots()[n]) n++;
        slots()[n] = true;
        return n;
    }
    static void giveSlot(int n) { std::lock_guard<std::mutex> lk(slotLock()); if (n >= 0 && n < 32) slots()[n] = false; }

    Fns f{};
    void *seq = nullptr;
    int port = -1, slot = -1;
};

}  // namespace drehbank
