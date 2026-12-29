# nt-audio

Ultra-low-latency Linux audio host daemon for [NT-Seamless](https://github.com/PenguinTruck/nt-seamless), bridging Windows guest audio ([nt-shm-agent](https://github.com/PenguinTruck/nt-shm-agent)) over a lock-free QEMU IVSHMEM ring buffer to native Linux audio servers.

## Features

- **Lock-free SPSC IVSHMEM ring**: Reads 48 kHz stereo float32 playback frames and writes microphone capture frames directly from the shared IVSHMEM region (no network sockets, no RDP audio compression).
- **4 pluggable host backends**:
  - `jack` — PipeWire-JACK / JACK2 callback backend (sub-5 ms end-to-end latency, default when available).
  - `pipewire` — Native `libpipewire-0.3` (dlopen'd at runtime).
  - `pulse` — PulseAudio `libpulse-simple` (dlopen'd at runtime).
  - `alsa` — Direct ALSA `libasound` fallback.
- **Adaptive drift-compensating resampler (`audio_dsp.c`)**: PI-controller cubic Hermite resampler keeps playback ring fill locked to the target watermark without audible clicks or pitch wobble across VM/host clock skew.
- **Hot-switchable microphone modes**: Supports `--set-mic auto|shm-vcable|rdp-audin|off` at runtime so users can downgrade from a virtual kernel driver to zero-driver RDP AUDIN when running games with strict kernel anti-cheat.

## v2: Word-Clocked Virtual Intel HDA (`nt-hda-host`)

`nt-hda-host` implements the v2 out-of-process Intel ICH9 High Definition Audio controller (`8086:293E`, Microsoft inbox `hdaudio.sys`, zero custom guest driver, zero VirtIO-Sound fingerprint) over stock QEMU 8.2's built-in `x-pci-proxy-dev` (`mpqemu`) transport:

- **Zero-resampling Word Clock**: PipeWire-JACK's RT callback (`128`/`256` frames @ 48 kHz) directly clocks guest BDL DMA, `LPIB` / `DPLBASE` DMA Position Buffer, and KVM `irqfd` interrupts.
- **Hot-Swap Resilience**: Automatically falls back to a `CLOCK_MONOTONIC` 48 kHz ticker when PipeWire/JACK restarts or switches output devices so Windows `hdaudio.sys` never stalls.
- **14+1 Dynamic Multi-Pin Codec**: Exposes up to 15 independent stereo Output DAC + Pin Complex endpoints (`--slots 1..15`, each with a unique HDA Pin Association so Windows creates distinct WaveRT endpoints) plus 1 stereo Microphone ADC.
- **QMP Live Hot-Plug**: Supports attaching/detaching at runtime onto a Q35 `pcie-pci-bridge` via QMP `getfd` + `device_add`/`device_del`.

```sh
# Hot-plug a 15-slot (14+1) Word-Clocked Intel HDA controller into a running QEMU Q35 VM
pw-jack ./nt-hda-host --qmp /path/to/qmp.sock --bus pci.bridge --slots 15 --name nt-hda
```

See [DESIGN_V2.md](DESIGN_V2.md) for the full v2 architecture.

## Build & Test

Requires `libjack-jackd2-dev` (or PipeWire JACK dev headers) and `libasound2-dev`:

```sh
make
make test
```

## Usage

```sh
# Auto-select lowest-latency backend (JACK -> PipeWire -> PulseAudio -> ALSA)
./nt-audio-host --shm /dev/shm/nt-dev1-ivshmem

# Force a specific backend and target buffer watermark (ms)
./nt-audio-host --shm /dev/shm/nt-dev1-ivshmem --backend jack --target-ms 6

# Query live IVSHMEM audio ring telemetry (JSON)
./nt-audio-host --status /dev/shm/nt-dev1-ivshmem

# Switch microphone transport mode without restarting
./nt-audio-host --set-mic rdp-audin --shm /dev/shm/nt-dev1-ivshmem
```

## License

MIT — see [LICENSE](LICENSE).
