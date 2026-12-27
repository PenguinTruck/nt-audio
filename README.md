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
