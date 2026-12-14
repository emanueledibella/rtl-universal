# TETRA decoder sources

These source snapshots are part of the repository, not Git submodules. A normal
clone includes them; installation never clones or fetches a GitHub repository.
Only the separate ETSI reference speech codec is downloaded at installation.

| Directory | Upstream revision | Retained notices |
| --- | --- | --- |
| `tetra-demod/` | [martinezpl/sdrpp-tetra-demodulator, b76a491](https://github.com/martinezpl/sdrpp-tetra-demodulator/tree/b76a49114cc82bb7cb3f0184ef89b3c1fcc91865) | GPLv3 `LICENSE`; Osmocom and crypto files retain their AGPL notices and `src/decoder/COPYING` |
| `sdrpp/` | [AlexandreRouma/SDRPlusPlus, 8c9f5ee](https://github.com/AlexandreRouma/SDRPlusPlus/tree/8c9f5ee8fe405775bfcd62c8c8f8c0fc928a64af) | GPLv3 `license` |

The demodulator snapshot contains its DSP sources, the decoder's C sources and
headers, upstream documentation, and patches for a locally downloaded ETSI
codec. SDR++ contributes only the `core/src/dsp` header tree; its application,
modules and hardware drivers are not included or built.

Two decoder files contain the local changes recorded in
[`clear_voice.patch`](../tetra/clear_voice.patch) and
[`sync_events.patch`](../tetra/sync_events.patch):

- Require known clear speech and no E2EE before decoding voice, including calls
  carried on a single-carrier cell's main carrier.
- Report CRC-validated synchronization events to the bridge.

All other copied files are byte-for-byte upstream files. The source manifest
[`tetra-sources.json`](tetra-sources.json) records original revisions and
SHA-256 hashes of both upstream and included files. Copyright notices and
license texts are retained. The standalone `rtl-tetra` bridge is AGPL-3.0-or-later.

The ETSI codec ZIP, extracted sources and compiled binaries are **not included**
here or covered by these GPL/AGPL grants. They remain under `.deps/tetra/`, which
is excluded from Git. `make tetra` downloads the ZIP directly from ETSI, verifies
its SHA-256, applies the bundled patches and compiles locally. Keep a private
backup of the original ZIP to allow reinstalling without reaching ETSI:

```sh
python3 scripts/setup_tetra.py --codec-archive /path/to/en_30039502v010301p0.zip
```

To update a snapshot, review the new upstream revision and licensing, reapply
and review the local patches, regenerate the manifest, and test installation
from an empty dependency cache. Do not copy `.git`, ETSI codec files, build
outputs, or unrelated modules into this directory.
