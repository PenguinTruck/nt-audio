# nt-audio v2 Design: Word-Clocked Multi-Pin Virtual HDA (`nt-hda`) & Per-App PipeWire Routing

This document captures the next-stage architecture for `nt-audio`, moving from IVSHMEM WASAPI loopback (v1) to hardware Word-Clock-locked, zero-resampling, per-application audio routing on Linux PipeWire/JACK — while preserving 100% Microsoft inbox driver compatibility and anti-cheat safety.

---

## 1. v1.x Immediate Upgrades (Stock Unpatched QEMU)

Before/alongside `nt-hda`, `nt-audio` v1 remains the universal zero-patch backend for stock QEMU distributions:

1. **8-Tap Windowed Sinc Resampler (`src/audio_dsp.c`)**:
   - Upgrade from 2-point linear interpolation to a precomputed-table 8-tap Blackman/Kaiser-windowed sinc filter (~0.073 ms group delay, ~0.1% CPU, eliminates 16–20 kHz high-frequency roll-off and aliasing).
2. **Adaptive Auto-Headroom (Auto Mode Only)**:
   - In `latency_ms == 0` (Auto), start from minimal ring fill, bump headroom by `+64 frames (+1.33 ms)` on real underrun bursts (e.g. VM vCPU scheduling jitter), and slowly relax back down after 20–30 s of zero-xrun playback.
   - Fixed manual latency tiers (`4 / 6 / 10 / 20 ms`) remain strictly locked for deterministic rhythm-game offsets.
3. **Explicit RT Scheduling (`SCHED_FIFO`) + P-Core Semi-Dedicated VM Pinning**:
   - Host `nt-audio-host` runs at `SCHED_FIFO 50` (below PipeWire `88` / DAW `83`, above VM vCPU `10` / normal `TS` tasks) with explicit `pkexec` user authorization (`scripts/install-rt.sh`).

---

## 2. v2 Core Architecture: Out-of-Process Word-Clocked Intel HDA (`nt-hda`)

### Problem with Stock QEMU `ich9-intel-hda`
- Stock QEMU routes `hw/audio/intel-hda.c` through `audio/audio.c`'s generic timer-polled mixing buffer (~20–40 ms latency, unlocked clock vs host audio crystal, no hot-swappable Linux backend).
- Crossing independent VM vs host clocks forces software resampling and an extra cross-clock jitter cushion (~2.67 ms).

### Solution: Custom `nt-hda` Backend Driven by Host Hardware Word Clock
- **Guest side (Zero Custom Driver, Zero VirtIO Fingerprint)**: Emulates a standard Intel PCH High Definition Audio PCIe controller (`8086:293e`, Class `040300`) using Microsoft's inbox signed `hdaudio.sys` (100% anti-cheat safe, works during boot / UAC / Exclusive WASAPI). **VirtIO-Sound (`viosnd.sys`) is explicitly rejected** due to VirtIO driver fingerprinting and inflexible latency/Word-Clock control.
- **Decoupled Out-of-Process PCIe Transport Layer (`nt_hda_transport.h`)**:
  - `nt_hda_core.{h,c}` (Intel HDA register file, CORB/RIRB, 15-DAC Codec, BDL DMA engine) is strictly decoupled from the PCIe proxy transport:
  - **Primary Transport (Stock Ubuntu QEMU 8.2.2 — Zero QEMU Fork)**: Uses stock QEMU's built-in Multi-Process PCIe proxy **`x-pci-proxy-dev`** (`mpqemu` protocol over UNIX socketpair + `SCM_RIGHTS` `memfd` Guest RAM + KVM `irqfd`), requiring **no custom QEMU build**. *(Note: upstream `x-pci-proxy-dev` registers a migration blocker in QEMU 8.2, so VM hibernate/`managedsave` requires detaching/hot-unplugging `x-pci-proxy-dev` or using v1 IVSHMEM mode until `vfio-user-pci` lands.)*
  - **Future Transport**: Plug-in backend for **`vfio-user-pci`** once mainstream distro QEMU ships it, reusing `nt_hda_core` unchanged.
  - **Fallback Transport**: Existing `nt-audio` v1 IVSHMEM WASAPI bridge for environments without `x-pci-proxy-dev` or needing live VM snapshots while audio is attached.
- **Host side (`nt-hda-host` / `nt-audio-host` over shared `memfd` + KVM `irqfd`)**:
  - Reads guest BDL DMA rings directly from guest RAM zero-copy via `MPQEMU_CMD_SYNC_SYSMEM` (`memfd` `mmap`).
  - Uses the active Linux PipeWire / JACK hardware callback as the **Word Clock** to advance `LPIB` and trigger guest interrupts via `eventfd`/`irqfd`.
  - **Result**: ~5.3 ms end-to-end latency, **0 software resampling (Bit-Perfect)** on the primary host output, zero Windows loopback daemon overhead.
  - **Hot-Swap Resilience**: During transient host device switches (e.g. Bluetooth A2DP disconnect/reconnect ~500 ms), `nt-hda` seamlessly falls back to a local `CLOCK_MONOTONIC` tick so Windows `hdaudio.sys` never stalls or times out its DMA stream, then re-locks to the new PipeWire sink.

---

## 3. Per-Process Audio Routing: 14+1 Dynamic Slot Pool

Instead of faking silent control-only streams (which break Linux consumers like OBS Studio, Viper4Linux, EasyEffects, and `qpwgraph`) or relying on Windows `PROCESS_LOOPBACK` (which suffers from 10 ms period floor, single-PID Exclude limit, and mute paradox), `nt-hda` uses the Intel HDA specification's native **Multi-Pin / Multi-DAC Output Streams (up to 15 streams per HDA controller)**:

- **Slot Layout (Single HDA Card)**:
  - `Slot 0` (`Windows Shared`): Always-present default system endpoint & overflow bus.
  - `Slot 1..14`: 14 dedicated hardware WaveRT endpoints sharing the exact same Word Clock.
- **Dynamic Per-App Assignment**:
  - Guest helper assigns each active audio-producing application (grouped by process tree / `.exe` name so multi-process browsers consume only 1 slot) to a free dedicated slot via Windows' native per-app endpoint policy (`IAudioPolicyConfigFactory`).
  - Short transient sounds (< 0.5 s notifications) stay on `Slot 0`.
  - Users can **pin** priority apps (e.g. `Game`, `Discord`, `Spotify`) to guarantee dedicated slots; unpinned slots are reclaimed after ~10 s of silence/exit.
- **Graceful Degradation (Zero Crashes / Zero Silence on 15+ Apps)**:
  - Apps `1..14` get dedicated zero-resample hardware streams.
  - App `15..∞` seamlessly overflows into `Slot 0` (`Windows Shared`) via Windows' native software mixer, retaining per-app volume/mute control via `IAudioSessionManager2` and displaying a non-blocking UI notice.
- **Stable App-Bound PipeWire Node Names**:
  - Linux `nt-audio-host` exposes each slot as a real PipeWire playback node named after the **Windows application** (e.g. `win-LINE`, `win-Minecraft`, `win-Discord` with matching app icon), decoupled from internal slot numbers (`Slot 1..14`).
  - **Guarantee**: Restarting an app never breaks saved OBS audio captures, KDE Volume routing, or `qpwgraph` / WirePlumber patchbay links.
- **Multi-Card Host Routing (Speakers + Wired Headphones + Bluetooth)**:
  - Windows still only needs **one** `nt-hda` device; PipeWire acts as the host crossbar. Apps routed to the primary wired card stay Word-Clock locked (Bit-Perfect); apps dragged to a secondary card (e.g. Bluetooth LDAC) are adaptively resampled by PipeWire per-stream without affecting the primary card.

---

## 4. Bottle Audio Profile Separation

Assuming professional multi-interface studio workloads (`N × 16` channels) and strict kernel anti-cheat gaming do not coexist in the same Bottle:

| Bottle Profile | Target Users | Audio Architecture |
| :--- | :--- | :--- |
| **Standard / Gaming / Streaming** (Default) | Everyday users, gamers, VTubers / streamers (OBS multi-track) | Single-card `nt-hda` (14+1 Word-Clock slot pool, inbox `hdaudio.sys`, anti-cheat safe, `qpwgraph`-ready) |
| **Pro Audio / Studio** (Opt-in Bottle) | Multi-track DAWs / `N × 16` studio routing | Multi-channel IVSHMEM ASIO bridge (32/64 ch to PipeWire-JACK) or direct USB/PCIe interface passthrough |
