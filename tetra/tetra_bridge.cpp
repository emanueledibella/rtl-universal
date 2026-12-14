// SPDX-License-Identifier: AGPL-3.0-or-later
// One carrier, one decoder process. CU8 stdin -> NDJSON status and clear PCM.
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <poll.h>
#include <string>
#include <unistd.h>
#include <vector>

#include <dsp/channel/rx_vfo.h>
#include "dsp/pi4dqpsk.h"
#include "dsp/dqpsk_sym_extr.h"
#include "dsp/bit_unpacker.h"
extern "C" {
#include "tetra_common.h"
#include "crypto/tetra_crypto.h"
#include "phy/tetra_burst_sync.h"
}

using Clock = std::chrono::steady_clock;
static FILE *events;
static volatile sig_atomic_t stopped = 0;
static void stop(int) { stopped = 1; }

static bool clear_speech(int encryption, int speech, int e2ee, int usage) {
    return encryption == 0 && speech == 1 && e2ee == 0 && usage > 3;
}

static std::string base64(const unsigned char *data, size_t size) {
    const char *alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve((size + 2) / 3 * 4);
    for (size_t i = 0; i < size; i += 3) {
        unsigned value = unsigned(data[i]) << 16;
        if (i + 1 < size) value |= unsigned(data[i + 1]) << 8;
        if (i + 2 < size) value |= data[i + 2];
        out += alphabet[value >> 18];
        out += alphabet[(value >> 12) & 63];
        out += i + 1 < size ? alphabet[(value >> 6) & 63] : '=';
        out += i + 2 < size ? alphabet[value & 63] : '=';
    }
    return out;
}

struct Decoder {
    struct Evidence {
        bool known = false;
        int air = -1, speech = -1, e2ee = -1, usage = -1, last_usage = -1;
        uint32_t ssi = 0, issi = 0;
        Clock::time_point announced{};
    } evidence[4];
    tetra_mac_state mac{};
    tetra_crypto_state crypto{};
    tetra_display_state display{};
    tetra_rx_state rx{};
    fragslot fragments[FRAGSLOT_NR_SLOTS]{};
    Clock::time_point last_valid{};
    unsigned valid_events = 0;
    unsigned audio_frames = 0;
    bool system_seen = false;

    ~Decoder() {
        for (auto &fragment : fragments) free(fragment.msgb);
    }

    explicit Decoder(unsigned hz, int slot) {
        tetra_mac_state_init(&mac);
        tetra_crypto_state_init(&crypto);
        mac.tcs = &crypto;
        mac.t_display_st = &display;
        mac.fragslots = fragments;
        mac.clear_only = true;
        mac.own_carrier_hz = hz;
        mac.listen_timeslot = slot;
        mac.event_ctx = this;
        mac.event_cb = on_event;
        mac.put_voice_data_ctx = this;
        mac.put_voice_data = on_audio;
        for (int i = 0; i < 4; ++i) {
            display.slot_encr[i] = -1;
            display.slot_speech[i] = -1;
            display.slot_e2ee[i] = -1;
        }
        rx.burst_cb_priv = &mac;
        tetra_codec_init_once();
    }

    bool recent() const {
        return valid_events && Clock::now() - last_valid < std::chrono::seconds(3);
    }

    void resource(const tetra_mac_event &event) {
        // A control message sent without radio encryption is not by itself a
        // clear-voice grant. Only a decoded service description establishes it.
        if (event.alloc_hz && event.alloc_hz != mac.own_carrier_hz) return;
        for (int i = 0; i < 4; ++i) {
            bool addressed = event.alloc_hz
                ? (event.alloc_tn_mask & (8 >> i)) != 0 : event.tn == i + 1;
            if (!addressed) continue;
            auto &proof = evidence[i];
            if (event.encr > 0) {
                proof.known = false;
                display.slot_encr[i] = event.encr;
                display.slot_speech[i] = display.slot_e2ee[i] = -1;
            }
            if (event.speech < 0 || event.e2ee < 0) continue;
            proof.known = true;
            proof.air = event.encr;
            proof.speech = event.speech;
            proof.e2ee = event.e2ee;
            proof.usage = event.usage_marker;
            proof.ssi = event.ssi;
            proof.issi = event.issi;
            proof.announced = Clock::now();
            restore(i);
        }
    }

    void restore(int i) {
        const auto &proof = evidence[i];
        display.slot_encr[i] = proof.air;
        display.slot_speech[i] = proof.speech;
        display.slot_e2ee[i] = proof.e2ee;
        display.slot_ssi[i] = proof.ssi;
        display.slot_issi[i] = proof.issi;
    }

    void slot(int i, int usage) {
        auto &proof = evidence[i];
        if (usage <= 3 && proof.last_usage > 3) {
            proof.known = false;
            display.slot_speech[i] = display.slot_e2ee[i] = -1;
        } else if (usage > 3 && proof.last_usage != usage) {
            bool fresh = Clock::now() - proof.announced < std::chrono::seconds(2);
            if (proof.known && fresh && (proof.usage < 0 || proof.usage == usage)) {
                // The upstream decoder discards slot metadata when the usage
                // marker changes. Recover only a recent grant for this carrier.
                restore(i);
            } else {
                proof.known = false;
                display.slot_speech[i] = display.slot_e2ee[i] = -1;
            }
        }
        proof.last_usage = usage;
    }

    static void on_event(void *ctx, const tetra_mac_event *event) {
        auto &self = *static_cast<Decoder *>(ctx);
        // AACH has no CRC-16; it must not by itself establish network validity.
        if (event->kind == TETRA_EV_SYNC || event->kind == TETRA_EV_SYSINFO
            || event->kind == TETRA_EV_RESOURCE) {
            self.last_valid = Clock::now();
            ++self.valid_events;
        }
        if (event->kind == TETRA_EV_SYSINFO) self.system_seen = true;
        if (event->kind == TETRA_EV_RESOURCE) self.resource(*event);
        if (event->kind == TETRA_EV_SLOT && event->tn >= 1 && event->tn <= 4)
            self.slot(event->tn - 1, event->dl_usage);
        if (event->kind == TETRA_EV_RESOURCE && event->alloc_hz
            && event->alloc_hz != self.mac.own_carrier_hz) {
            fprintf(events, "{\"protocol\":\"tetra\",\"event\":\"grant\",\"frequency_hz\":%u,\"slot\":%u,\"usage_marker\":%d,\"encryption\":%d,\"e2ee\":%d,\"speech\":%d}\n",
                event->alloc_hz, event->alloc_tn, event->usage_marker, event->encr, event->e2ee, event->speech);
        }
    }

    static void on_audio(void *ctx, int count, int16_t *pcm) {
        auto &self = *static_cast<Decoder *>(ctx);
        int i = self.mac.phy_time.tn - 1;
        if (i < 0 || i > 3 || !self.recent() || self.display.last_crc_fail
            || !self.evidence[i].known
            || !clear_speech(self.display.slot_encr[i], self.display.slot_speech[i],
                self.display.slot_e2ee[i], self.mac.last_dl_usage[i])) return;
        std::vector<unsigned char> bytes(size_t(count) * 2);
        for (int j = 0; j < count; ++j) {
            bytes[j * 2] = uint16_t(pcm[j]) & 255;
            bytes[j * 2 + 1] = uint16_t(pcm[j]) >> 8;
        }
        ++self.audio_frames;
        fprintf(events, "{\"protocol\":\"tetra\",\"event\":\"audio\",\"slot\":%d,\"sample_rate\":8000,\"pcm_s16le\":\"%s\"}\n",
            i + 1, base64(bytes.data(), bytes.size()).c_str());
    }

    void status() const {
        bool synced = recent() && rx.state == RX_S_LOCKED;
        fprintf(events, "{\"protocol\":\"tetra\",\"event\":\"status\",\"synchronized\":%s,\"valid_events\":%u,\"audio_frames\":%u,\"mcc\":%u,\"mnc\":%u,\"color_code\":%u,\"system_info\":%s,\"air_encryption_capable\":%s,\"slots\":[",
            synced ? "true" : "false", valid_events, audio_frames,
            synced ? mac.cell_mcc : 0, synced ? mac.cell_mnc : 0, synced ? mac.cell_cc : 0,
            synced && system_seen ? "true" : "false",
            display.air_encryption ? "true" : "false");
        for (int i = 0; i < 4; ++i) {
            bool active = synced && mac.last_dl_usage[i] > 3;
            fprintf(events, "%s{\"slot\":%d,\"active\":%s,\"encryption\":%d,\"speech\":%d,\"e2ee\":%d}",
                i ? "," : "", i + 1, active ? "true" : "false",
                synced ? display.slot_encr[i] : -1,
                synced ? display.slot_speech[i] : -1, synced ? display.slot_e2ee[i] : -1);
        }
        fputs("]}\n", events);
    }
};

static int self_test() {
    for (int air = -1; air <= 3; ++air)
        for (int speech = -1; speech <= 1; ++speech)
            for (int e2ee = -1; e2ee <= 1; ++e2ee)
                for (int usage = 0; usage <= 4; ++usage)
                    if (clear_speech(air, speech, e2ee, usage)
                        != (air == 0 && speech == 1 && e2ee == 0 && usage == 4)) return 1;
    const unsigned char pcm[] = {0, 0, 255, 127, 0, 128};
    if (base64(pcm, sizeof(pcm)) != "AAD/fwCA") return 1;
    Decoder decoder(391850000, 0);
    tetra_mac_event grant{};
    grant.kind = TETRA_EV_RESOURCE;
    grant.alloc_hz = 391850000;
    grant.alloc_tn_mask = 4; // slot 2
    grant.encr = 0;
    grant.speech = 1;
    grant.e2ee = 0;
    grant.usage_marker = 7;
    decoder.resource(grant);
    decoder.display.slot_speech[1] = -1; // upstream reset on first traffic
    decoder.slot(1, 7);
    if (!decoder.evidence[1].known || decoder.display.slot_speech[1] != 1) return 1;
    decoder.slot(1, 0); // call released
    decoder.slot(1, 7); // reused marker, no fresh call setup
    if (decoder.evidence[1].known || decoder.display.slot_e2ee[1] != -1) return 1;
    decoder.resource(grant);
    decoder.evidence[1].announced -= std::chrono::seconds(3);
    decoder.slot(1, 8);
    if (decoder.evidence[1].known) return 1;
    grant.alloc_hz = 392025000; // cannot authorize speech on another carrier
    decoder.resource(grant);
    if (decoder.evidence[1].known) return 1;
    puts("TETRA: unknown, encrypted, E2EE and idle audio blocked; clear speech permitted");
    return 0;
}

int main(int argc, char **argv) {
    double rate = 2400000, offset = 0;
    unsigned carrier = 0;
    int slot = 0;
    int grant_slot = 0, grant_usage = -2, grant_age = -1;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--self-test") return self_test();
        if (arg == "--version") { puts("rtl-tetra 1 (CU8 input, NDJSON output)"); return 0; }
        if (i + 1 >= argc) return 2;
        char *end = nullptr;
        double value = strtod(argv[++i], &end);
        if (!end || *end || !std::isfinite(value)) return 2;
        if (arg == "--rate") rate = value;
        else if (arg == "--offset") offset = value;
        // All standard TETRA carrier offsets lie on a 6.25 kHz raster. This
        // nominal identity is distinct from the SDR tuning offset/FLL, so a
        // click a few hundred Hz off-center still matches channel allocations.
        else if (arg == "--carrier" && value >= 10000000 && value <= 1766000000)
            carrier = unsigned(std::llround(value / 6250.0) * 6250);
        else if (arg == "--slot" && value >= 0 && value <= 4 && value == int(value)) slot = int(value);
        else if (arg == "--grant-slot" && value >= 1 && value <= 4 && value == int(value)) grant_slot = int(value);
        else if (arg == "--grant-usage" && value >= -1 && value <= 63 && value == int(value)) grant_usage = int(value);
        else if (arg == "--grant-age-ms" && value >= 0 && value <= 1500 && value == int(value)) grant_age = int(value);
        else return 2;
    }
    if (rate < 36000 || rate > 3200000 || std::abs(offset) + 15000 > rate / 2 || !carrier) return 2;
    if ((grant_slot || grant_usage != -2 || grant_age != -1)
        && (!grant_slot || grant_usage == -2 || grant_age < 0)) return 2;
    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    signal(SIGPIPE, SIG_IGN);
    setenv("TETRA_EVENT_LOG", "/dev/null", 1);
    events = fdopen(dup(STDOUT_FILENO), "w");
    if (!events) return 1;
    setvbuf(events, nullptr, _IOLBF, 0);
    // Keep third-party diagnostics out of the machine-readable output.
    dup2(STDERR_FILENO, STDOUT_FILENO);

    dsp::channel::RxVFO vfo;
    vfo.init(nullptr, rate, 36000, 30000, offset);
    dsp::demod::PI4DQPSK demod;
    const float bandwidth = 0.00628f, damping = 0.707f;
    const float denominator = 1 + 2 * damping * bandwidth + bandwidth * bandwidth;
    demod.init(nullptr, 18000, 36000, 65, .35f, .02f, .01f, .006f,
        4 * bandwidth * bandwidth / denominator, 4 * damping * bandwidth / denominator, .02f);
    dsp::DQPSKSymbolExtractor extractor;
    dsp::BitUnpacker unpacker;
    extractor.init(nullptr);
    unpacker.init(nullptr);
    auto decoder = std::make_unique<Decoder>(carrier, slot);
    if (grant_slot) {
        // A recent, CRC-validated clear D-SETUP from the control carrier can
        // authorize only the allocated slot/usage marker on this traffic carrier.
        tetra_mac_event grant{};
        grant.kind = TETRA_EV_RESOURCE;
        grant.alloc_hz = carrier;
        grant.alloc_tn_mask = 8 >> (grant_slot - 1);
        grant.encr = 0;
        grant.speech = 1;
        grant.e2ee = 0;
        grant.usage_marker = grant_usage;
        decoder->resource(grant);
        decoder->evidence[grant_slot - 1].announced -= std::chrono::milliseconds(grant_age);
    }
    constexpr int block = 16384;
    auto *input = dsp::buffer::alloc<dsp::complex_t>(block);
    auto *filtered = dsp::buffer::alloc<dsp::complex_t>(block);
    auto *symbols = dsp::buffer::alloc<dsp::complex_t>(block);
    std::vector<unsigned char> raw(block * 2), dibits(block), bits(block * 2);
    size_t pending = 0;
    int result = 0;
    auto last_status = Clock::now();
    decoder->status();
    while (!stopped) {
        pollfd fd{STDIN_FILENO, POLLIN, 0};
        int ready = poll(&fd, 1, 250);
        if (ready < 0 && errno != EINTR) { result = 1; break; }
        if (Clock::now() - last_status >= std::chrono::milliseconds(500)) {
            decoder->status();
            last_status = Clock::now();
        }
        if (ready <= 0) continue;
        ssize_t count = read(STDIN_FILENO, raw.data() + pending, raw.size() - pending);
        if (count < 0 && errno == EINTR) continue;
        if (count < 0) { result = 1; break; }
        if (!count) { if (pending) result = 2; break; }
        size_t bytes = size_t(count) + pending;
        int n = int(bytes / 2);
        for (int j = 0; j < n; ++j) input[j] = {
            (float(raw[j * 2]) - 127.5f) / 128.f,
            (float(raw[j * 2 + 1]) - 127.5f) / 128.f};
        pending = bytes % 2;
        if (pending) raw[0] = raw[bytes - 1];
        // Losing a signal must discard call metadata before reacquisition.
        if (decoder->valid_events && !decoder->recent()) {
            decoder = std::make_unique<Decoder>(carrier, slot);
            demod.reset();
            vfo.reset();
        }
        n = vfo.process(n, input, filtered);
        n = demod.process(n, filtered, symbols);
        n = extractor.process(n, symbols, dibits.data());
        n = unpacker.process(n, dibits.data(), bits.data());
        for (int j = 0; j < n; j += 2048)
            tetra_burst_sync_in(&decoder->rx, bits.data() + j, std::min(2048, n - j));
        if (ferror(events)) { result = 1; break; }
    }
    decoder->status();
    dsp::buffer::free(input);
    dsp::buffer::free(filtered);
    dsp::buffer::free(symbols);
    fclose(events);
    return result;
}
