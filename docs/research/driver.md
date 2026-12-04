# Wing Simulator HAL driver (T006 spike, T021 production build)

Status:
- The T006 build (shm v1) is installed and passed 48x48 unity loopback in REAPER.
- T021 (shm v2, configurable input delay, crossfaded fallback; section 9) builds and passes its
  host-side tests. It still needs a human reinstall, then `driver/verify.sh` (section 9.6).

## 1. What was built

`driver/` is a C++17 AudioServerPlugIn built on **libASPL v3.1.2** (MIT). CMake FetchContent pins it to tag
`v3.1.2`, commit `47f688ed`.

| Item | Value |
|---|---|
| Bundle | `driver/build/WingSimulator.driver` (universal arm64 + x86_64, ad-hoc signed) |
| Device name / UID | `Wing Simulator` / `WingSimulator_Device_UID` |
| Output (DAW → sim) | 1 stream × 48 ch, float32. Channel names `USB In 1..48` (WING "USB in") |
| Input (sim → DAW) | 1 stream × 48 ch, float32. Channel names `USB Out 1..48` (WING "USB out") |
| Rates | 48000 (default), 44100. A rate change set on either the device or a stream format updates both streams and the shm header |
| Input latency | Input delay D, configurable (default 128 frames; section 9), reported as the input stream latency. It is the daemon's processing window (section 4). Device latency and safety offsets are 0 |
| Visibility | Published only while a daemon heartbeat is fresh; removed from the plug-in's device list 3 s after the daemon goes away (`DevicePresence` in `Driver.cpp`, a 200 ms watcher thread; ctest `driver_smoketest_presence`). Config `AlwaysVisible` (bool) keeps it listed without a daemon |
| Without daemon | While still listed (daemon outage under 3 s, or `AlwaysVisible`): loopback, input(T) = output(T − D). A daemon that appears, stalls, crashes or restarts is crossfaded in/out (section 9) |
| IPC | POSIX shm `/wingsim.audio.v1` (3 MiB). Layout is in `driver/include/wing_shm.h` |

Files:

- `driver/include/wing_shm.h`: versioned C layout and atomic helpers, mirrored by the Rust `wing-shm` crate (T020).
- `driver/src/ShmLink.{hpp,cpp}`: driver-side ring logic. It has no CoreAudio dependency and is safe to call from the real-time thread: no allocation, no locks, and no syscalls except `mach_absolute_time` and, since T020, an `os_sync` wake while the daemon is blocked (section 4.1).
- `crates/wing-shm`: the daemon side in Rust (T020): `Segment`, the `DaemonLink` RT API, and the `gain_client` and `wake_latency` examples.
- `driver/src/Driver.cpp`: the libASPL device, channel names, sample-rate plumbing and IO handler.
- `driver/tools/wing_shm_client.cpp`: a test "daemon". It attaches to the shm and applies a gain (default −1, which inverts polarity).
- `driver/tools/wing_shm_selftest.cpp`: drives `ShmLink` with simulated HAL cycles against a real `wing_shm_client` process.
- `driver/tools/wing_driver_smoketest.cpp`: `dlopen`s the built bundle and drives it through the AudioServerPlugIn C interface with a fake host.
- `driver/tools/wing_hal_probe.cpp`: post-install end-to-end probe through the public CoreAudio API. It plays a DC level 0.01·(c+1) on each output channel and measures the gain on each input channel.
- `driver/build.sh`, `driver/install.sh`, `driver/uninstall.sh`.

### Build and test results (2026-10-25, macOS 26.6.2, CMake 4.4.4, Xcode clang)

```
$ driver/build.sh --test
-- built driver/build/WingSimulator.driver   (valid on disk; x86_64 arm64)
1/2 shm_selftest ......... Passed   (loopback 50688 frames exact; daemon gain -0.5 76288 frames exact,
                                     0 underruns; epoch restart followed; detach -> loopback)
2/2 driver_smoketest ..... Passed   (Initialize, 1 device, 48/48 float32, 44.1k+48k, channel names,
                                     input latency 256, rate change 48k->44.1k->48k reaches streams+shm,
                                     StartIO bumps epoch, 50432 frames exact loopback via DoIOOperation)
```

## 2. IPC mechanism: POSIX shm, and why

Constraint: on current macOS (observed on 26.6.2), third-party HAL plug-ins do not run inside `coreaudiod` itself. They run in a
per-driver helper process, `Core Audio Driver (X.driver)`. That process is
`/System/Library/Frameworks/CoreAudio.framework/XPCServices/com.apple.audio.Core-Audio-Driver-Service.helper.xpc`
and runs as user `_coreaudiod`. On this machine it is visible for `ParrotAudioPlugin.driver`. The helper is
sandboxed. Its entitlements are only `com.apple.private.audio.driver-host` and
`com.apple.security.cs.disable-library-validation`. There is no app-sandbox container and no app groups,
so app-group shm names (`TEAMID.group/...`) do not apply. The helper binary contains the strings
`AudioServerPlugIn_MachServices` and `AudioServerPlugIn_IOKitUserClients` and the message "requires
extending the sandbox for the mach service named %s". This matches
`/System/Library/Sandbox/Profiles/com.apple.audio.coreaudiod.sb`, whose rules
`(allow mach-lookup (extension "com.apple.audio.driver-host.mach-service-name"))` and
`(allow iokit-open (extension "com.apple.audio.driver-host.iokit-user-client-class"))` exist to serve
driver hosts. So the coreaudiod profile is the policy that governs plug-ins.

What that profile (macOS 26.6.2) allows a plug-in to do:

| Mechanism | Verdict | Evidence |
|---|---|---|
| **POSIX shm** (`shm_open`/`mmap`) | **allowed, any name** | `(allow ipc-posix-shm)` is unconditional |
| POSIX named semaphores (`sem_open`) | denied | no `ipc-posix-sem` rule; `deny default` |
| File in `/tmp`, `/Users/Shared`, `~` (mmap file) | denied for write | `file-write*` only allows `/Library/Preferences{,/Audio}`. A test confirmed `fopen("/tmp/…","w")` → EPERM |
| File in `/Library/Preferences/Audio` | allowed for coreaudiod, but the daemon (a normal user) cannot write there without root | profile |
| Mach/XPC service | possible only for names listed in Info.plist `AudioServerPlugIn_MachServices`, and needs a launchd-registered service. That is a heavier lift (Background Music uses it) | profile + helper strings |
| Sockets | `(allow network*)` | works, but is a syscall per buffer on the real-time thread. Rejected |
| `os_sync_wait_on_address` / `os_sync_wake_by_address_any` with `OS_SYNC_*_SHARED` (macOS 14.4+) | not a sandbox operation; works on shm addresses | SDK header present. Candidate wake-up primitive for T020 |

Empirical check (no root): I ran a probe under
`sandbox-exec -f <profile that imports com.apple.audio.coreaudiod.sb + exec of the probe only>`.
- It opened an existing POSIX shm segment created by user `sam`, read-write: **OK**.
- It mapped and wrote it: **OK**.
- It created a new segment: **OK**.
- Writing a file in `/tmp`: **EPERM**.
- Writing a file in `/Users/Shared`: **EPERM**.

macOS pshm quirks found and handled:
- Names are limited to 31 chars (`PSHMNAMLEN`). `/wingsim.audio.v1` fits.
- The creation mode is applied verbatim: umask is not applied, and `0666` with umask 022 stayed `0666`.
- `fchmod()` on a pshm fd returns **EINVAL**, so the mode must be right at `shm_open`. The driver uses `0666` so the daemon (a different uid from `_coreaudiod`) can attach.
- `ftruncate()` works **only once**. A second call returns EINVAL. A segment with a wrong size or version therefore has to be `shm_unlink`ed and recreated.
- Segments persist until `shm_unlink` or reboot, so they survive `coreaudiod` restarts.

Ownership policy:
- The driver attaches to an existing compatible segment, or creates one.
- If shm fails entirely, it falls back to private memory with the same layout, which still gives loopback.
- The daemon attaches. `wing_shm_client --create` lets a daemon create the segment first.
- Security note: mode `0666` means any local user can read or inject audio. That is acceptable for this single-user dev tool and is noted for T021.

Remaining risk: the driver-host helper could in principle apply a stricter profile than coreaudiod.sb. The
`os_log` lines `shm /wingsim.audio.v1 attached` or `shm unavailable (...); loopback only` tell us after
install. If shm turns out to be blocked, the fallback is a Mach service through
`AudioServerPlugIn_MachServices`, which would carry a shm handle or memory entry.

## 3. Shared-memory layout (v2, `wing_shm.h`; T020)

- A 4096-byte header, followed by two planar float32 rings of `48 × 8192` frames each:
  - `to_daemon`: the DAW playback mix.
  - `from_daemon`: what the DAW records.
- Each ring is indexed by **absolute device sample time**: `ring[c][t & 8191]`.
- Each ring has one producer, which publishes `write_time` (the exclusive end) with a release store.
- The header is split into 128-byte lines (Apple silicon cache line) by writer, so the driver and the
  daemon never write the same line:
  - `[0,128)` immutable: magic (release-published last), version, geometry, offsets, `segment_id`
    (unique per creation), `creator_pid`.
  - `[128,256)` driver: `io_epoch`, `sample_rate`, `io_running`, `loopback_active`, `cycle_seq` (wake
    word), `input_frames`, `driver_heartbeat`, `driver_pid`, `input_time`.
  - `[256,384)` daemon: `daemon_heartbeat`, `daemon_pid`, `daemon_waiting`.
  - Two 256-byte ring control blocks, each a producer line (`write_time`, `epoch`) and a consumer line
    (`read_time`, `overruns`, `underruns`).
- Atomics use `__atomic_*` builtins on plain fields, so the header is valid C, C++ and Rust (`AtomicU64` on the same addresses).
- Static asserts pin the offsets in C/C++ and const asserts mirror them in Rust
  (`crates/wing-shm/src/layout.rs`). `crates/wing-shm/tests/layout.rs` compiles the header as C11 and
  C++17 and compares every field offset, size and constant with Rust.
- Version 1 → 2: the name stays `/wingsim.audio.v1`; the driver unlinks and recreates a segment whose
  version differs. A daemon refuses an incompatible segment unless `replace_incompatible` is set, and
  `Segment::is_current()` detects that the name now points at a recreated segment.
- Creation race: the creator publishes `magic` last; an attacher that sees a zero-sized segment or
  `magic == 0` waits up to 100 ms (driver and Rust) before treating it as incompatible.

## 4. Timing contract

- libASPL restarts device sample time at 0 on every StartIO, and the HAL does the same on a rate change.
  At each of these the driver resets `to_daemon.write_time` and then increments `io_epoch` (release store).
  The daemon reacts to a new epoch by skipping its backlog and stamping `from_daemon.epoch`. The driver
  ignores `from_daemon` until that epoch matches.
- WriteMix(T) writes `to_daemon[T..T+n)`. ReadInput(T) reads `from_daemon[T−D..)` when the daemon is
  alive, or `to_daemon[T−D..)` in loopback (D = input delay, 256 before T021, now configurable).
- The delay D is reported as the input stream latency, so REAPER's recording compensation
  stays correct in both modes.
- It gives the daemon a window of roughly the IO buffer plus D frames (≥ 4 ms at 48 kHz with the
  default D = 128 and a 64-frame buffer; section 9.2).
- Frames that are missing or late are delivered as zeros, and `from_daemon.underruns` is incremented.
- The daemon counts as alive if `daemon_heartbeat` is less than 100 ms old. When it exits it sets the
  heartbeat to 0, which switches the driver back to loopback immediately.
- Record-only clients (input IO without output IO, so `to_daemon.write_time` stays put): every
  ReadInput publishes `input_time` (end device time) and `input_frames`. When `input_time >
  to_daemon.write_time` the daemon treats input as silence and produces `from_daemon` up to
  `input_time − D + 2·input_frames`. Verified by the `--record-only` selftest phase (0 underruns).
  Caveat: if a client starts output mid-epoch, the frames the daemon already produced from silence
  are not redone (one short glitch at output start).
- New-epoch resync: the daemon keeps at most 512 frames of what the driver already wrote in the new
  epoch. If it falls more than 4096 frames behind it skips ahead and increments `to_daemon.overruns`.

### 4.1 Daemon wake-up (T020)

The coreaudiod sandbox denies `sem_open`, and Mach services need launchd registration (section 2).
Candidates measured with `cargo run --release -p wing-shm --example wake_latency` (2026-10-25,
M-series, macOS 26.6.2, 1500 cycles of 128 frames at 48 kHz, both threads normal priority, so these
are upper bounds; latency = daemon wake time − driver signal time):

| Mode | p50 | p90 | p99 | max | CPU |
|---|---|---|---|---|---|
| `os_sync_wait_on_address` (SHARED) | 16 µs | 32 µs | 195 µs | 688 µs | 1.8 % |
| os_sync + 50 µs spin | 18 µs | 28 µs | 118 µs | 3.0 ms | 3.8 % |
| poll `nanosleep` 100 µs | 82 µs | 123 µs | 128 µs | 139 µs | 3.2 % |
| poll `nanosleep` 250 µs | 206 µs | 308 µs | 314 µs | 319 µs | 1.3 % |
| poll `nanosleep` 1 ms | 698 µs | 1.24 ms | 1.25 ms | 1.25 ms | 0.6 % |

Choice: **`os_sync_wait_on_address` / `os_sync_wake_by_address_all` with the SHARED flags** on the
header's `cycle_seq` (the public API over `__ulock_wait2`, macOS 14.4+). It is not a sandbox operation
and works on any shm address. Mach semaphores would need a port transfer, which again needs a Mach
service, so they were not pursued.

- Driver (`ShmLink::Signal`): `cycle_seq += 1` (seq_cst) after WriteOutput, after ReadInput in
  record-only mode, and on every new epoch. Then `if daemon_waiting != 0` it calls
  `os_sync_wake_by_address_all`. That is one syscall per cycle on the driver's IO thread, made only
  while the daemon is blocked. This is the same cost class as `semaphore_signal`, which real-time
  audio code uses routinely. It is guarded with `__builtin_available(macOS 14.4)` because the
  deployment target is 13.0.
- Daemon (`DaemonLink::wait`): `daemon_waiting += 1`, re-check `cycle_seq`, then
  `os_sync_wait_on_address_with_timeout`, then `daemon_waiting −= 1` (all seq_cst, Dekker-style; the
  kernel compares the value atomically before sleeping, so no wake is lost). Symbols are resolved via
  `dlsym`. If they are absent, it polls with `nanosleep(100 µs)`.
- Safety net: if three consecutive os_sync waits run to their timeout although `cycle_seq` did
  change (wakes not delivered, for example if the installed driver host turns out to block them), the
  daemon switches to 100 µs polling by itself. It costs about 3 % CPU and has ≤ 140 µs latency, which
  still fits the window (section 4).
- Cross-process wakes are proven by the selftest: the Rust daemon waits with a 10 ms timeout, so
  undelivered wakes would show up as underruns. There were 0. **Not yet verified inside the real
  coreaudiod sandbox** (needs install). After install, check `gain_client` against the real driver: it
  should run at ~1–2 % CPU, and `--status` should show `from_daemon underruns` not increasing.

## 5. Install (human, needs sudo)

Do not run these from an agent. Quit REAPER first, then:

```bash
cd /Users/sam/code/wing-simulator      # or this worktree, before merge
driver/build.sh --test                 # as your user (fetches libASPL, builds, runs ctest)
sudo driver/install.sh
```

`install.sh` does the equivalent of:

```bash
sudo rm -rf /Library/Audio/Plug-Ins/HAL/WingSimulator.driver
sudo cp -R driver/build/WingSimulator.driver /Library/Audio/Plug-Ins/HAL/
sudo chown -R root:wheel /Library/Audio/Plug-Ins/HAL/WingSimulator.driver
sudo launchctl kickstart -k system/com.apple.audio.coreaudiod   # or: sudo killall coreaudiod
```

To uninstall: `sudo driver/uninstall.sh`. It removes the bundle and restarts coreaudiod.

Ad-hoc signing is enough. The driver host has `disable-library-validation`, so it loads plug-ins built
locally (BlackHole is distributed the same way when built from source).

## 6. Post-install verification (no sudo)

Since T021, `driver/verify.sh` runs all of this and more (section 9.6). Manual equivalent:

```bash
log stream --predicate 'subsystem == "com.wingsimulator.driver"' &   # expect "shm /wingsim.audio.v1 attached"
driver/build/wing_hal_probe --info            # PASS 48x48, rates 44100 48000, names USB In/Out n
driver/build/wing_hal_probe                   # loopback: PASS gain 1.0 on all 48 channels
target/release/examples/gain_client --rt &    # Rust daemon stand-in, gain -1, RT thread
                                              #   (cargo build --release -p wing-shm --examples)
target/release/examples/gain_client --status # epoch, heartbeats, write_time advancing, underruns
driver/build/wing_hal_probe --expect-gain -1  # PASS: audio went driver -> shm -> client -> shm -> driver
kill %2                                       # client detaches -> loopback again
driver/build/wing_hal_probe --rate 44100      # PASS at 44.1k
driver/build/wing_hal_probe --rate 48000
```

`wing_hal_probe` captures input, so the terminal app needs Microphone permission (System Settings →
Privacy & Security → Microphone). If `0 input frames` is reported, that permission is the cause.

REAPER check:
1. Preferences → Audio → Device: CoreAudio, set both input and output to "Wing Simulator", 48000.
2. Arm a track on input 1, play a test tone on another track to hw out 1, and record. The recording
   should be the tone, delayed and latency-compensated.
3. With `wing_shm_client` running, the recording should be polarity-inverted.

## 7. REAPER configuration findings (read-only)

`~/Library/Application Support/REAPER/reaper.ini` (REAPER 7.34, macOS arm64):

- `coreaudioindevnew=Scarlett 2i4 USB` and `coreaudiooutdevnew=Scarlett 2i4 USB`. The current device is
  the Scarlett, not a WING. REAPER stores the device by name, so selecting "Wing Simulator" works as soon
  as the device exists.
- `coreaudiosrate=48000` with `coreaudiosrateuse=0`: the rate is not forced, so REAPER follows the device's
  nominal rate. Our default is 48k.
- `coreaudiobs=512` with `coreaudiobsuse=0`: the buffer size is not forced.
- There are no channel-name aliases in the ini, so REAPER will show the driver's names
  (`Output 1 (USB In 1)` …).

Most recently opened project: `lastproject=/Users/sam/Documents/REAPER Media/2025-06-29_AM.RPP`. It is a
48-channel WING multitrack / virtual-soundcheck project. `PBLC_BRIS_WING.RPP` in Recent is on an unmounted
volume.

- `SAMPLERATE 44100 0 0`: the project rate is not enforced.
- 48 record tracks. **Track input n = mono hardware input n**, and **each track has a mono hardware output
  send `HWOUT 1024+(n−1)` = hardware output n**. Inputs and outputs run 1..48 contiguously and 1:1.
- The tracks sit under folder tracks: Band, Drums, Keys 1, Guitar 1, VOX, Spotify, FOH Link, Stream Link.
  The folders have no hardware outputs.
- Send mode (2nd HWOUT field):
  - `1` = pre-FX for 1–9, 17–21, 25–31, 33–35.
  - `0` = post-fader for the rest.
- Every track also has `MAINSEND 1` (sends to master). The master has `MASTERHWOUT 0 …` = stereo hardware out 1/2.

Mapping onto the simulator, with REAPER's device set to "Wing Simulator":

| REAPER | Driver channel | WING (simulated) |
|---|---|---|
| hw output n (track n playback, `HWOUT 1024+n−1`) | output ch n "USB In n" | USB input n. Patch WING channel n source = USB n for virtual soundcheck |
| hw input n (track n record, `REC … n−1`) | input ch n "USB Out n" | USB output n. WING's USB out n is normally patched to channel n direct out / pre-processing |
| master out 1/2 (`MASTERHWOUT 0`) | output ch 1–2 | **collides with USB In 1/2 (Kick, Snare)**: the master mix is summed onto those two WING inputs during playback |

Recommendations for using this project with the simulator:
- Remove the master hardware output (or route it elsewhere) during virtual soundcheck, otherwise
  USB In 1/2 carry Kick/Snare plus the full mix.
- WING-side routing state (USB in n → ch n, ch n → USB out n) belongs to the daemon's scene. That is T024.

## 8. Known limitations / proposed follow-ups

- Done in T020: the daemon is woken through `os_sync_wait_on_address` (section 4.1), and record-only
  clients are clocked from `input_time` (section 4). Still open for T022: run the daemon loop on a
  time-constraint thread and join the device's `os_workgroup`.
- Underrun accounting is per ReadInput call and per client, so it is counted once per input client.
- No volume/mute controls are exposed, on purpose: the device behaves like a USB interface.
- The shm is mode 0666 (any local user can read or inject audio). Still open: verify the daemon uid via
  a handshake.
- Verified on the real system (T006 driver, v1): loading by the driver host, 48x48 unity loopback. Still
  to verify after the T021 reinstall: `driver/verify.sh` (section 9), then a 1 h REAPER run at
  64/128/256 buffers.

## 9. Production build (T021)

### 9.1 Latency, safety offsets, input delay

- Data path: input(T) = source(T − D). D is the **input delay**. It gives the daemon a processing window
  of about one IO buffer plus D frames (section 4).
- Reported to the HAL:
  - input stream latency = D
  - output stream latency = 0
  - device latency = 0 and safety offset = 0, in both scopes
- Why that is correct:
  - There are no converters and no DMA: the data is in memory before the HAL asks for it.
  - In HAL timestamps, a sample written with output time T comes back with input time T + D. So a DAW that
    compensates output + input latency compensates exactly D.
  - With zero safety offsets, the result does not depend on whether a DAW adds safety offsets into its
    compensation.
- Configuration: key `InputDelayFrames` (0..2048) in
  `/Library/Preferences/Audio/com.wingsimulator.driver.plist`. It is read once, when the plug-in loads.
  - That directory is the only preferences path the coreaudiod sandbox lets a plug-in read (`file-read*`
    subpath).
  - `user-preference-read` is granted only for `com.apple.coreaudio`, so the driver reads the file
    directly instead of going through CFPreferences/cfprefsd.
  - To change it:
    ```bash
    sudo defaults write /Library/Preferences/Audio/com.wingsimulator.driver InputDelayFrames -int 1024
    sudo launchctl kickstart -k system/com.apple.audio.coreaudiod
    ```
  - The driver logs `input delay N frames (<source>)` at load.
  - Tests point `$WINGSIM_CONFIG` at their own plist.
- The segment's `input_delay_frames` stays immutable. A driver configured with a different delay treats
  an existing segment as incompatible and recreates it, exactly like a version mismatch, and an attached
  daemon must reattach. No protocol change was needed (still v2).
- `WING_SHM_DEFAULT_INPUT_DELAY_FRAMES` (C) and `DEFAULT_INPUT_DELAY_FRAMES` (Rust) are now 128
  (were 256). A daemon that creates the segment first uses the same default, so the driver does not
  recreate it.

### 9.2 Default delay: measurement

`wing_shm_selftest --sweep` runs the real `ShmLink` on a time-constraint thread at real-time pace, like
the HAL IO thread. If that thread is late by a whole period it skips cycles, as a HAL overload would;
skips are reported separately. The other side is the release Rust `gain_client`. Each buffer size runs
with a generous delay of 1024 frames.

The sweep reports the smallest margin by which daemon data was ahead of what a ReadInput needed
(`min slack`).
- The delay the daemon actually consumed is `1024 − min slack`.
- A value ≤ 0 means the daemon was never even one cycle behind, so one IO buffer of window was enough.

Results (2026-10-25, M-series, macOS 26.6.2, machine busy with other agents' builds, load average about
5–6, 60 s per buffer size unless noted):

| Daemon thread | buf 64 | buf 128 | buf 256 |
|---|---|---|---|
| normal priority, 3 runs × 20 s | 192 / 384 / 320 | 896 / 256 / 128 | ≤ 0 |
| normal priority, run A (cargo build running) | > 1024 (1 late block) | 512 | ≤ 0 |
| normal priority, run B | > 1024 (1 late block) | 640 | ≤ 0 |
| normal priority, run C (HAL-like skipping) | > 1024 (1 late block), 0 driver skips | 512 | ≤ 0 |
| normal priority, run D (buf 64 only) | ≤ 0 | | |
| **time-constraint (`gain_client --rt`)** | **≤ 0** (slack 1088 = D + buf) | **≤ 0** (1152) | **≤ 0** (1280) |

Findings:
- The transport needs no extra delay. With the daemon on a time-constraint thread it was never even one
  cycle behind in 3 minutes under load, so delay 0 would have been glitch-free. Wakes take 7 µs (p50) and
  20 µs (p99) per `wake_latency --attach` against the test driver; see also section 4.1.
- A **normal-priority** daemon is descheduled now and then for 5 to more than 20 ms. Under load, no
  delay below about 1100 frames is glitch-free for it.
- Default chosen: **128 frames** (2.7 ms at 48 kHz, 2.9 ms at 44.1 kHz). The measured minimum for an RT
  daemon is 0, so 128 is headroom for real DSP time (T022's engine, unlike `gain_client`, does work per
  block) and for the DAW's own share of the IO cycle.
- The production daemon must run its loop on a time-constraint thread (T022). `gain_client --rt` stands
  in for it, and `verify.sh` uses it.
- Until then, a normal-priority daemon needs `InputDelayFrames` ≥ 1024. Otherwise its stalls show up as
  click-free fades to loopback.
- At StopIO the driver logs the smallest daemon slack per IO session; `verify.sh` prints it. Use it to
  tune the delay on a given machine.

### 9.3 Fallback and crossfade (`ShmLink::ReadInput`)

- Source selection:
  - **Daemon**: `from_daemon(T − D)`. Requires all of:
    - the daemon is alive (heartbeat younger than 100 ms);
    - it has stamped the current epoch;
    - the block's data is present and lies in its contiguous span.
  - **Fallback**: loopback `to_daemon(T − D)`, or silence where the DAW wrote nothing (record-only, IO
    start).
- Every switch is a linear crossfade of 128 frames (2.7 ms).
  - Frames that a stalled daemon never delivered are replaced by its last delivered sample (held) while it
    fades out, not by zeros, so the fade itself cannot click.
  - After a fallback, the daemon must be on time for 1024 consecutive frames before the driver fades back
    to it. This hysteresis stops flapping.
  - At an epoch start, the first D frames are silence in both sources. The starting source is picked
    without a fade: the daemon if it is alive.
- Stale-data guard: the driver uses only `from_daemon` data written contiguously since it last saw the
  daemon (re)connect. It treats any of these as a reconnect:
  - the heartbeat comes back;
  - `daemon_pid` changes;
  - `write_time` goes backwards;
  - `write_time` jumps by more than 2048 frames plus one buffer between two reads (an overrun resync).

  So a daemon that crashes and restarts within one cycle never makes the driver play its ring's stale
  content.
- `WriteOutput` zero-fills any gap in `to_daemon` (IO start, skipped cycles, output paused while input
  runs). Loopback and the daemon never see audio from a previous IO session (a T006 bug: up to one
  buffer of the previous session at each StartIO).
- Late blocks are counted in `from_daemon.underruns` only when the daemon was the source.
- Several HAL clients read the same cycle. The first `ReadInput` renders and caches the block; the others
  get an identical copy without advancing the crossfade.
- `Revalidate` (at HAL StartIO, IO stopped): if the shm name was removed or now refers to another segment
  (`segment_id`), for example after a daemon recreated it, the driver re-attaches or recreates it. It also
  retries shared memory if it had fallen back to private memory.

### 9.4 Rates, names, logging, copies

- Rates: 44100 and 48000 only (96000 is rejected).
  - A change set on the device or on a stream format updates both streams.
  - `BeginEpoch` then stores `sample_rate`, increments `io_epoch` and `cycle_seq`, and calls the
    os_sync wake. A waiting daemon learns about the new rate immediately.
- Channel names: output n = "USB In n", input n = "USB Out n", for n = 1..48 (WING's point of view).
- Logging: `os_log` (subsystem `com.wingsimulator.driver`) only from non-IO threads:
  - load (config, shm attach / fallback)
  - StartIO (rate, delay, daemon present, re-attach)
  - StopIO (totals of crossfades, late blocks, resyncs, and this session's minimum daemon slack)
  - rate changes

  The IO path only updates relaxed atomic counters.
- Copies:
  - WriteMix transposes the HAL's mixed buffer straight into the shm ring. There is no intermediate
    buffer.
  - ReadInput renders straight into the HAL's buffer.
  - Loops are channel-outer, so the ring side is contiguous.
  - The interleaved↔planar transpose is inherent: HAL buffers are interleaved, and the rings are planar
    for the daemon.
  - The one extra copy is the per-cycle multi-client cache (one memcpy of the input block).

### 9.5 Tests

- `driver/build.sh --test` (ctest):
  - `shm_selftest`: the phases in the file header. Loopback, a new epoch with no stale audio, daemon,
    IO restart, a SIGSTOP stall, and a SIGKILL crash with the from ring scribbled followed by a restart:
    all click-free. Then detach, segment recreation on delay mismatch, and `Revalidate`.
  - `driver_smoketest` and `driver_smoketest_delay` (`--delay 96` via a config plist), through the
    AudioServerPlugIn interface:
    - latency, safety offsets, all 96 channel names, rate changes (epoch + wake), 96 kHz rejected
    - exact loopback
    - a synchronous fake daemon with attach, stall, resume, a one-cycle restart with a garbage gap, and a
      crash: no clicks, no garbage
    - two clients reading identical data
- Mutation checks, run once by hand: with the crossfade step set to 1, both suites report clicks (max
  step 127× the fade slope); with the stale-data guard disabled, the smoketest plays the garbage (12288
  samples).
- `crates/wing-shm/tests/cpp_selftest.rs` runs the extended selftest against the Rust daemon side.

### 9.6 Post-install verification: `driver/verify.sh`

Human steps (needs sudo once):

```bash
# quit REAPER first
driver/build.sh && sudo driver/install.sh
driver/verify.sh
```

`verify.sh` needs no root. It builds the Rust examples and checks the following against the installed
driver:

1. The installed binary is the one in `driver/build`. The driver log shows the shm attach.
2. `wing_hal_probe --info --expect-latency D`: 48x48, names, total input latency D, output 0. The shm is v2
   with delay D.
3. Loopback gain +1 under `--strict` (no HAL overloads, timestamp gaps, glitch frames, or shm underruns).
4. 44.1k and 48k, with the rate visible in the shm header.
5. `gain_client --rt` attached: gain −1 end to end, strict.
6. `wake_latency --attach` observes the driver's `cycle_seq` while the probe runs IO. os_sync wakes must be
   delivered from inside the coreaudiod sandbox, with p99 ≤ 1 ms.
7. 60 s with the daemon path at IO buffers 64, 128 and 256 (`--buffer`, the probe's IOBufferFrameSize),
   strict.
8. With the probe in `--transition` mode, `gain_client` is SIGSTOPped, resumed and SIGKILLed: no clicks.
   Then loopback, then a restarted `gain_client` is picked up.

At the end it prints the driver's StopIO log lines (minimum daemon slack per session). Its exit status is
the number of failed steps.
