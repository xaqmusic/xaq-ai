# The robot's power: the smart plug, the watchers, and how to deploy them

Built 2026-12-05, after run e10 (2026-12-02) burned out the rear-right hip2 servo (channel 7). That run ended in a 3 A
jam. The voltage sag through the lead read as low battery, so benchd froze the run, and a frozen body keeps every
servo holding its position. The Robot HAT has no way to make a servo go slack while it is powered, so the jammed leg
held about 2.9 A until the operator came back.

The fix is a Wi-Fi smart plug on the bench supply's mains, driven only over its local web interface. Switching it off
cuts the whole robot, Pi included. **Everything here is off until you configure it. Nothing has been deployed, and
the real plug has never been switched by this code.**

## What it does

| | when | what happens first | then |
|---|---|---|---|
| **Stuck cut** | robot not running (bench mode with no client holding the servos, or STOPPED in dev/autonomous), no pose move in flight, bus current > **1.5 A** for **5 s** | the stand pose, then the rescue pose; after each one lands, 2 s to settle and the median current | still > 1.5 A: save the brain (if it takes < 2 s), `sync` the Pi, plug off, **latched until you say so** |
| **Hung Pi** | benchd silent ≥ 10 s **and** the plug's own meter ≥ `hung_stall_w` for 5 s | nothing (the Pi can't be asked) | plug off, latched as a stuck cut. **Off until you set `hung_stall_w`** |
| **Idle cut** | no mission session (or its robot stowed), benchd in bench mode, nothing moving, no client holding the servos, for `idle_cut_min` | save the brain (normally none is alive), `sudo systemctl poweroff` over ssh | once the Pi stops answering, plus 5 s: plug off. If it still answers after 90 s, the plug stays on and the event is recorded |
| **Dead-man** | `deadman_s` > 0 | the watcher restarts the plug's own off timer every `deadman_rearm_s` | laptop or Wi-Fi gone for `deadman_s`: the plug switches itself off. A clean watcher exit clears the timer |

Two independent watchers can call a stuck cut:

- **benchd on the Pi** (`--power-cut-url`) is the fast one. It runs the stand → rescue → cut sequence itself and sends
  the plug's off request directly.
- **The laptop** (`crawl power watch`) covers a Pi that has hung. When benchd's frame shows benchd's own watchdog is
  on, the laptop moves nothing. It only cuts, without moving the robot, if the robot is still stuck
  `benchd_backstop_s` (60 s) after the laptop first saw it.

**Restoring power:**

| after | `crawl power on` | `crawl mission` (also via `crawl circuit run`) |
|---|---|---|
| stuck cut (by either watcher) | only with `--operator-ok` | refuses |
| idle cut | yes | turns the plug on itself and waits up to 150 s for the boot |
| `crawl power off`, or an off this watcher did not order | yes | refuses |

Switching the plug on from its own button or app counts as your go-ahead too, and the watcher records it.

A bench client holding the servos (the dashboard or a bench tool pinging with servos armed) counts as running: the
person driving owns the body, and `stall_probe.py` and the palpation tools stall servos on purpose.

**Thresholds** come from measured currents: standing idle 0.2–0.5 A, walking mean 0.4–1.1 A, leg stalls 2.5–3.1 A.
The run guard trips at 3.1 A held 0.5 s. 1.5 A sits above any walking mean and well below a stall. 5 s is ten times
the run guard's window, so a transient is never a jam.

**Every cut, restore and attempt is an event**, with its reason and the current reading, in:

- `~/xaq_robot_runs/power/power.jsonl`;
- the running mission's `mission.jsonl` (`"ev": "power"`), or, with no mission running, the most recent mission's;
- benchd's own record on the Pi (`power_stuck`, `power_try`, `power_unstuck`, `power_cut`, `power_cut_result`).

## Files

- `crawl/plug.py`: the plug driver (`shelly2`, `shelly1`, `fake`), with the dead-man guard: a re-arm never turns an
  off plug on.
- `crawl/power.py`: the policy (`PowerManager`), the watcher, the latch, the mission gate, and `crawl power`.
- `crawl/mission.py`: the `power_event` verb (events into the session's record), and the gate before a session opens.
- `pi_host/include/ogma/hw/PowerWatch.hpp`: benchd's decision logic (pure, unit-tested).
- `pi_host/include/ogma/hw/HttpGet.hpp`: one plain-HTTP GET with a hard timeout.
- `pi_host/src/benchd.cpp`: the `--power-*` flags, the `power_watch` frame key (only when on), and the cut.
- Tests: `tools/tests/test_power.py` (33) and `tests/test_hw.cpp` (`PowerWatch.*`, `HttpGet.*`, 10).

## Deploy, step by step

### 1. The plug (Shelly; local only)

1. Set it up without an account. A new Shelly opens its own Wi-Fi access point; join it and browse to
   `http://192.168.33.1`. Enter the home Wi-Fi there. In the plug's settings, **leave the cloud disabled**.
2. Give it a fixed address: a DHCP reservation for its MAC in the router (10.0.0.1).
3. In its web page, set **power-on default = restore last** (Gen2: `initial_state: restore_last`). A cut plug then
   stays off through a mains blackout. Leave its own *auto-off* setting **disabled**: the dead-man uses
   `toggle_after` per request instead.
4. Read it from the laptop. This only reads, it switches nothing:
   ```bash
   curl -s "http://<plug-ip>/rpc/Switch.GetStatus?id=0"
   ```
   Gen2 answers with `output` and `apower`. A Gen1 plug answers on `/relay/0` instead: use `"kind": "shelly1"`.
5. **Test the switching and the dead-man on a lamp, not on the robot:**
   `curl "http://<plug-ip>/rpc/Switch.Set?id=0&on=true&toggle_after=15"` should turn the lamp off after 15 s. Repeat
   the call before the 15 s run out and check that it restarts the timer. The driver assumes it does (Shelly
   documents `toggle_after` per call), but it has not been checked on this plug.
6. Leave the plug's web login off on the LAN, or set one and put `"user"`/`"password"` in the config. Digest auth
   (Gen2) is coded but untested. benchd's request sends no auth, so **benchd's watchdog needs the login off**.

### 2. The laptop's config (outside the repo: it holds the LAN address)

`~/.config/xaq_crawl/power.json` (or `$CRAWL_POWER_CONFIG`). Start with only the stuck cut:

```json
{
  "enabled": true,
  "plug": {"kind": "shelly2", "host": "10.0.0.NN"},
  "stuck_a": 1.5, "stuck_s": 5.0, "settle_s": 2.0,
  "idle_cut_min": 0,
  "deadman_s": 0,
  "hung_stall_w": 0
}
```

Every key and its default is in `DEFAULTS` at the top of `crawl/power.py`, and an unknown key is an error. Add the
others one at a time, once the first is proven:

- `"idle_cut_min": 20`
- `"deadman_s": 600, "deadman_rearm_s": 60`
- `"hung_stall_w"`: the plug's watts with a leg stalled. It reads mains power, supply losses included, so read
  `plug_state.power_w` in `crawl power status` while the robot stands and while it walks, then set it well above
  walking.

Then:

```bash
cd ~/xaq-ai/pi_host/tools && ~/xaq-ai/.venv/bin/python -m crawl power status
```

and run the watcher in its own terminal for the whole bench session:

```bash
cd ~/xaq-ai/pi_host/tools && ~/xaq-ai/.venv/bin/python -m crawl power watch
```

With `deadman_s` set, **a watcher that dies uncleanly cuts the robot `deadman_s` later. That is the point.** A second
watcher refuses to start.

### 3. benchd's watchdog on the Pi

Build on the Pi as usual. With no `--power-cut-url` flag the new code does nothing: no frame key, no record line, no
change to any path. Add the flags through a systemd drop-in, so the checked-in unit stays as it is:

```bash
sudo systemctl edit ogma-benchd
```

Paste this. The blank `ExecStart=` clears the unit's own line; the second line is the unit's line plus the flags.
**Start dry:**

```ini
[Service]
ExecStart=
ExecStart=/home/xaqmusic/xaq-ai/pi_host/build/ogma_benchd --body measured --state-pub 5592 --cmd-port 5594 --ctl-port 5593 --servo-lag-alpha 0.2 --tof8-hz 10 --power-cut-url http://10.0.0.NN/rpc/Switch.Set?id=0&on=false --power-cut-dry 1
```

`sudo systemctl restart ogma-benchd`. Then check `pi_host/log/benchd.stdout` for the `POWER WATCHDOG ON (DRY ...)`
line and the stand pose's name. A dry watchdog runs the stand and the rescue for real and records `power_cut_dry`
instead of calling the plug. Once a dry trial has shown the sequence firing where it should, and only there, drop
`--power-cut-dry 1`.

| flag | default | |
|---|---|---|
| `--power-cut-url URL` | (absent: watchdog off) | the plug's off request, `http://` only |
| `--power-stuck-a A` | 1.5 | floor 0.3 |
| `--power-stuck-ms MS` | 5000 | floor 500 |
| `--power-settle-ms MS` | 2000 | after each move lands, before judging |
| `--power-stand-pose NAME` | `stand` | a pose in `poses.json`; missing = straight to rescue |
| `--power-cut-dry 0/1` | 0 | 1: everything but the plug |

The Pi needs passwordless `sudo` (it already has it for the ogma-host service) for the idle cut's `poweroff`, and the
laptop needs ssh to it in batch mode (as `crawl mission` already does).

## What is not verified

- **No real plug has been driven by this code.** The drivers are tested against recorded-shape replies, not a device.
- benchd's watchdog has only run in unit tests. The tick and telemetry wiring builds and the existing tests pass, but
  it has never run on the robot.
- The laptop can only recall the stand pose while a mission session is open (the stand path is benchd's loopback
  control socket, reached through `exp_session`). Otherwise it skips straight to the rescue pose. benchd's own
  watchdog can always do both.
- The brain save before a stuck cut waits for an ending run's own end save, up to 2 s. Between runs no brain is alive.
- After a cut the HAT comes up with its servo timers unprogrammed, so the servos are unpowered until a session opens
  (fold, then stand).
