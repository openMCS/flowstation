# Virtual TETRA mobiles

Software mobiles that register on FlowStation, make group and one-to-one calls and exchange speech with each other,
without RF hardware. They connect at burst-bit level, so everything from the BS slotter upwards runs
unmodified; modulation, RF and the SDR driver are not exercised.

## Run

With the openMCS tetra repository next to this one, from the root of this one (needs cmake, a C compiler, ffmpeg and
alsa-utils):

```bash
../tetra/scripts/setup-deps.sh   # once: SoapySDR and the speech codec into ../tetra/deps, no root
source ../tetra/deps/env.sh      # in every terminal
cargo build -p bluestation-bs -p tetra-virtual-ms --features tetra-virtual-ms/codec

target/debug/bluestation-bs example_config/virtual.toml     # terminal 1
target/debug/virtual-ms --issi 1000001                      # terminal 2
target/debug/virtual-ms --issi 1000002                      # terminal 3
```

Enter presses and releases PTT, `c ISSI` calls one mobile (`d ISSI`: duplex), `a` answers, `h` hangs up or refuses, `q` quits. On one computer, use headphones, or pass
`--file speech.wav` to talk from a file, `--record out.wav` to save what is heard, and `--mute`.

## Test

`cargo test -p tetra-virtual-ms` runs two mobiles against the whole BS stack in memory, including
collisions, bit errors and calls from the network side. No codec is needed.

## Limits

- No SDS, encryption, energy economy or second carrier.
- The UDP port has no authentication. Keep `virtual_bind` on loopback.
- Uplink bursts must reach the BS within about 40 ms of the downlink slot; late ones are dropped.
