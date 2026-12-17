# Rocket Landing

Catch a falling Super Heavy booster with the arms of the Starbase launch tower. Fly it yourself,
or watch an AI agent that taught itself to do it. Raw C++ and CUDA: it trains on
the GPU, thousands of boosters at once, and the 3D viewer uses Win32 and OpenGL 4.6 with no
third-party libraries.

**No NVIDIA GPU needed to play:** the game and the trained agent both run on the CPU. Only training
a new agent and running the tests need one.

[![The booster coming down to the tower](media/preview.webp)](media/showcase.mp4)

**Click it for the full film:** one minute, one catch by the agent on the realistic level.

## Quick start

### Do I need a GPU?

| | What it runs on |
|---|---|
| Playing the game | CPU |
| Watching the trained agent | CPU |
| Drawing the 3D picture | any graphics with OpenGL 4.6, including those built into recent Intel and AMD processors |
| Training a new agent, and the tests | NVIDIA GPU with CUDA |

A faster graphics card, NVIDIA or not, makes the picture smoother; it does not change the physics or
how well the agent flies. So far it has only been tested on an NVIDIA card. You also need 64-bit Windows
10 or 11.

### Get it and play

**1. Get it, either way:**

**Just download it.** Nothing to install or build:

1. Get `RocketLanding-windows.zip` from the [latest release](../../releases/latest) and extract all of it.
2. Double-click `play.bat` to fly it yourself, or `watch_agent.bat` to watch the agent.

Windows may warn that the publisher is unknown, because the program is not signed: "More info",
then "Run anyway".

**Or clone the repo and build it.** Install Git, Visual Studio 2022 (with "Desktop development with
C++") and CMake 3.24+, then run in PowerShell:

```
git clone https://github.com/Ericstiefel/Booster_Landing.git
cd Booster_Landing
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

With an NVIDIA GPU and CUDA 12.x this also builds the training program and the tests; without
them, just the game and the viewer. The commands below work from this folder, and from the
extracted download too.

**2. Play it yourself**

```
./play.bat                      starts on easy
./play.bat --level hard         or normal, or realistic
```

Steer with the arrow keys until the white dot on the map is on the green one, then hold `S` to come
down between the arms. `R` tries again. [All the controls](#controls) are below.

**3. Or watch the agent do it**

```
./watch_agent.bat                      normal level
./watch_agent.bat --level realistic    the full descent from 15-18 km up
```

`N` shows the next attempt, `L` changes the level, `T` swaps the agent for the hand-written
autopilot, `1`-`8` change the camera and dragging the mouse looks around. [All the keys](#watching).

## Results

How often the booster is caught, and what each level asks for:

| | Easy | Normal | Hard | Realistic |
|---|---|---|---|---|
| **Trained agent catches** | **100 %** | **100 %** | **98.3 %** | **99.9 %** |
| Hand-written autopilot catches | 100 % | 99.9 % | 96.2 % | 93.5 % |
| Start | the same every time | the same every time | random | random |
| Height | 1 km | 2.5 km | 2.5-5 km | 15-18 km |
| Distance to the side | 125 m | 340 m | up to 1 km on any side, even overhead | 1.5-4 km on any side |
| Falling at | 200 m/s | 370 m/s | 370-430 m/s | 1045-1117 m/s, engines off |
| Wind | 0-10 mph | 0-30 mph | 0-30 mph | 0-30 mph |
| Engine failures | none | none | each engine has a 3-5 % chance of shutting off mid-burn | same as hard |
| Way in | any | any | any | from the open Gulf side, or it loses points |
| Agent's average flight | 12 s | 17 s | 22 s | 36 s |
| Agent's average propellant use, of 75 t | 31 t | 47 t | 46 t | 44 t |

The agent flew 4096 new random attempts of each level, the autopilot 1000. A catch counts
only if both pins land on the rails and the booster stays level, slow and upright there for
half a second. To measure the agent again (needs an NVIDIA GPU):

```
./build/Release/train.exe --test policies/agent.policy
```

**Why hard is harder for the agent than realistic:** it starts lower, so there is less time to line
up. From 5 km or less, the agent often comes in low from the side or from behind, past the
arms, and nearly all its misses hit them. In 12,000 hard attempts it missed 0.4 % when it stayed
on the open side for the last 300 m, and 2.8 % when it did not. Realistic leaves about 20 s of
gliding to line up first, and its rule keeps the agent on the open side: it stayed there in
all 12,000 attempts. Engine failures and wind make little difference on either level.

## Controls

When you fly it yourself, with `./play.bat` or `G` in the viewer:

| Key | Does |
|---|---|
| Arrows | Fly that way, as seen on screen. Let go to stop |
| `S` | Less power: come down faster, and land once lined up |
| `W` | More power: brake, or climb back up |
| `H` | Full manual: `W` / `S` move the power lever (three engines on the left half of the bar, all 13 on the right) and `Space` lights or cuts the engines. All the way down shuts them off; `W` relights |
| Drag, wheel | Look around, zoom. `C` faces the tower again, `1`-`8` are the other cameras |
| `R` / `N` / `L` / `P` | Try again / new weather / level / pause |
| `[` `]` | Slow motion |
| `F1` `F2` `F3` | Full telemetry, screenshot, save a video |

The green beam rises from the catch point, with a ring every 100 m. The number in the middle of
the screen is the height above the arms.

It brakes by itself and waits above the arms. On the map, the white dot is where the booster
stops if you let go now: put it on the green one, let go, and hold `S` once it says it is lined
up. Within about 11 m it locks on and centres itself, and the arrows do nothing until you climb
away with `W`.

The keys go through a flight computer (`src/sim/player.h`) that works the 13 throttles, gimbal
and fins, the same one the reference pilot uses. The physics is the same. A person gets some
allowances: 100 t of propellant instead of 75, three minutes, arms that wait until the booster
is lined up, and a higher start on easy.

## Watching

| Key | Does |
|---|---|
| `N` / `P` | Next or previous attempt (there are 12) |
| `L` | Change level |
| `T` | Trained agent or hand-written autopilot, on the same attempts |
| `G` | Fly it yourself |
| `R`, `Space` | Restart, pause |
| `Left` / `Right`, `[` `]` | Scrub, change speed |
| `1`-`8` | Camera: tower, chase, onboard, catch, free, auto, ground, orbit |
| Drag, wheel | Look around, zoom. Free camera: `WASD` `QE` to move, `Shift` for speed |
| `F2`, `F3` | Save a screenshot, or a log and video, in `captures/` |
| `Esc` | Quit |

Videos and images without a window. Leave out `--agent` for the autopilot:

```
./build/Release/viewer.exe --agent --level realistic --attempt 12 --film out.mp4    a short film, like the showcase
./build/Release/viewer.exe --agent --attempt 1 --video out.mp4                     the whole attempt with full telemetry
./build/Release/viewer.exe --agent --attempt 1 --time 13 --shot out.png            one image
./build/Release/viewer.exe --agent --attempt 1 --save-log out.rlog                 its state log
./build/Release/viewer.exe --replay out.rlog --cam onboard --video b.mp4           a saved log from another camera
```

Add `--level easy|normal|hard|realistic`, `--seed N`, `--wind MPH`, `--engine-fail P`, `--spawn x,y,z`, `--spawn-vel x,y,z`
or `--no-control` to change the attempts, or `--scenario N` for the scripted flights
that test the catch rules. Video needs ffmpeg (`winget install Gyan.FFmpeg`).

In code, `BatchSim::record({env, ...})` records chosen environments on the GPU and
`BatchSim::recording(slot)` fetches one.

## The trained agent

```
./train.bat                                                   carry on training policies/agent.policy
./build/Release/train.exe --minutes 30 --out my.policy        train a new one from nothing
./build/Release/train.exe --resume policies/agent.policy      carry on, with your own options
./watch_agent.bat --policy my.policy                          watch another agent
```

`Ctrl+C` stops and saves. Next to the agent, `.csv` has the progress and `.latest` the newest version;
the file itself is the one with the best average score so far.

It learns with PPO (`src/learn/ppo.cu`), 16384 boosters at once:

- **Networks:** two, with three layers of 256: one picks the actions, the other predicts the
  score still to come. Both see the 89 inputs below.
- **Engines:** an on/off choice and a throttle for each. Plain PPO noise on a single throttle
  would keep shutting engines off, and one that stops cannot relight for 3 s. The on/off
  choice starts out reluctant to switch.
- **Where attempts begin:** first in the last 2 seconds before a catch, then further back each
  time 70 % are caught, until most begin at the very start. The moments come from flights
  of the reference pilot. The agent is never shown what the pilot did, only where it was.
- **Levels:** half realistic, a quarter hard, the rest easy and normal.
- **Exploration:** fades once it flies whole attempts, so that it ends up steady.

## Level details

`set_level(config, LEVEL_HARD)` in `src/core/config.h` sets a level; change single values
afterwards to make your own. On hard, the booster is already heading for a point up to 200 m
from the arms. The failure chance is drawn once per attempt, so about 4 in 10 lose at
least one engine. A failing engine quits for good at a random moment of its burn, sometimes
before it has properly lit. The agent only finds out when it happens.

On realistic, the booster glides on its grid fins for about 25 s before the landing burn. If it
starts behind the tower it crosses over kilometres above it, then comes back in from the
Gulf side, where the arms open. Once it is less than 1 km above the arms, every second spent
behind or beside the tower costs up to a point. The open side starts 12 m behind the catch
point and widens 45 degrees each way (`ApproachConfig`).

## Flight model

Rigid body, 100 steps per second. The normal level starts 2.5 km up, 370 m east of the tower, falling at
370 m/s; with no control it lands about 150 m from the tower.

The start and the reference pilot follow webcast telemetry of real flights: 13 engines
light near 347 m/s, brake at over 50 m/s^2 to 60 m/s, then three engines slow it steadily
while it slides in between the arms, about 24 s from ignition to catch. Sources: DLR's
[Starship analysis](https://elib.dlr.de/214509/1/s12567-025-00625-8.pdf) and the Flight 5
and 7 timelines.

- **Engines:** the inner 13 of the 33 Raptors, each throttled on its own: 40-100 %,
  start-up and throttle lag, thrust and efficiency that depend on air pressure. Uneven
  throttles turn the booster, as does a shared 15 degree gimbal with a rate limit. Any
  engine can be made to fail. An engine that is shut down stops completely and needs 3 s
  before it can light again, so it cannot be pulsed below 40 %. The outer 20 cannot restart in flight, as on the real
  booster, so they are drawn but never light.
- **Mass:** propellant burns off, moving the centre of mass and changing the inertia.
- **Air:** US Standard Atmosphere; dropped from 110 km, the booster peaks at 1200 m/s and passes
  2 km at 354 m/s, against 1200-1240 and about 347 in telemetry; drag against Mach, lift when tilted, damping when
  rotating, drag lost behind the landing burn.
- **Grid fins:** four, each moving on its own, and they can stall. They sit in two pairs, 60
  degrees apart with a catch pin between them, as measured off photos, so they push 1.7 times
  harder toward and away from the tower than across.
- **Wind:** each attempt draws 0-30 mph from any direction, stronger with height, with a
  separate wind aloft and Dryden gusts.
- **Sizes:** arm reach, catch point and 131 m rail height are measured off photos of the
  Flight 5 catch, using the 9 m wide booster as the ruler.
- **Tower:** pins rest on the rails with friction and break above 3 m/s; arm pads push the
  tank to the middle; exhaust heats the steel, which fails at 550 C.

A catch needs both pins to have landed on the rails and to stay level, slow and upright
there for 0.5 s.

## For a learning agent

`src/sim/agent.h` defines what it sees and what it is paid for. With `SimConfig::autopilot = 0`,
`BatchSim::advance()` makes one decision in every environment (20 a second, set by
`action_repeat`), then restarts finished attempts with new weather. Observations, rewards and
end flags stay on the GPU.

- **Actions (20), each in [-1, 1]:** 13 throttles (0 or less is off), gimbal x, y and roll,
  four fins.
- **Observations (89):** position and velocity at the pins, attitude, spin, engines and which
  ones can light, gimbal, fins, propellant, sustained wind, arms, catch timer, time left, steel
  temperatures. Gusts are hidden. Twenty-five more are worked out from these to make the goal easier
  to see: height, distance and direction to the catch point, closing speed, time to the arms,
  where it will miss, braking needed against braking available, thrust to weight, lean, and how it is placed for
  coming in from the open side.
- **Reward:** the change in a score, so an episode's rewards add up to its final score.
  - Goes up for getting near the catch point. A catch adds 10 to 12; any other ending takes
    5, or 6 if it hits or burns the tower, arms or mount.
  - Goes down for good for being low down outside the open side, on the realistic level.
  - Goes down for being too fast to stop, and for moving, leaning or bad roll once close.
  - Goes down for good, with nothing paid back, for heating the arms or tower, using
    propellant (steeply past 60 t), starting engines (more for relighting one), going over
    the g, side load or spin limits, and twitching the controls.

  Weights are in `RewardConfig`; the viewer lists every term as the attempt plays. The tests
  check that each penalty bites, that a catch beats every failure, and that a near miss
  beats never lighting the engines.

To fly single steps instead, set `SimConfig::autopilot = 0` and fill
`BatchSim::actions()` on the GPU, or call `set_actions()`.

Not modelled: propellant slosh, bending of the booster, plume deflection by wind, aerodynamic
heating of the booster, damage from high g or aerodynamic load.

## Tests

These need an NVIDIA GPU, and run from this folder.

```
./build/Release/test_physics.exe
./build/Release/test_catch.exe
./build/Release/test_agent.exe
./build/Release/test_player.exe
./build/Release/test_learn.exe
./build/Release/test_recording.exe
./build/Release/test_fly.exe
```

## Layout

| Path | Contents |
|---|---|
| `src/core/config.h` | World dimensions and catch rules, each marked as sourced or assumed |
| `src/sim/catch.h` | Arm control, collisions, catch detection (shared by CPU and GPU) |
| `src/sim/atmosphere.h` | Air, sustained wind, gusts, random numbers |
| `src/sim/dynamics.h` | Engines, grid fins, drag, mass, contact with the arms, integration |
| `src/sim/heat.h` | Exhaust heating of the tower and arms |
| `src/sim/pilot.h` | Hand-written reference pilot, flying through the agent's actions |
| `src/sim/player.h` | Hand controls: turns arrows and a power lever into the agent's actions |
| `src/sim/env.h` | Reset and step for one environment |
| `src/sim/agent.h` | Observations, reward and restarts for learning |
| `src/learn/policy.*` | The agent's network, its file, and flying with it |
| `src/learn/ppo.*` | PPO on the GPU: playing, the gradient, the updates |
| `src/learn/train.cpp` | The training program |
| `src/sim/scenarios.h` | Scripted flights that test the catch rules, no physics |
| `src/sim/sim.cu` | Batched simulation on the GPU, for training |
| `src/sim/fly.*` | A few attempts at once on the processor, for the viewer |
| `src/sim/recording.*` | Recorded attempts: log files and interpolated playback |
| `src/render/` | Renderer, shaders, image loading, procedural models and the steel heat map |
| `src/app/` | Viewer, the playable game, cameras, telemetry overlay and video export |
| `packaging/` | The readme inside the download; `cmake --build build --config Release --target package` makes the zip |
| `assets/` | Ground photos, sky and surface textures, read by the viewer at run time |

Frame: x east (Gulf), y north, z up, origin at the base of the tower. SI units.

## Picture sources

- **Ground:** aerial photos of the real launch site at three scales, from the USGS National Map
  (NAIP, public domain). They are older than some of what stands there today, and land on the
  Mexican side, which they do not cover, is filled in with a mirror image.
- **Sky and close-up textures:** [Poly Haven](https://polyhaven.com) (CC0): Kloofendal 48d
  Partly Cloudy, Sandy Gravel 02, Sparse Grass, Concrete Floor Worn 001. The sky photo also
  lights the scene and reflects in the steel.

Flame, steam and sea are computed and tuned by eye; they do not affect the simulation.

## Roadmap

1. **Map, arms and catch detection** (done)
2. **Video recording of attempts** (done)
3. **Booster spawning: fixed, random, higher and far-off starts, in four levels** (done)
4. **Action space: engines and grid fins** (done)
5. **Dynamics, weather and exhaust heating** (done)
6. **Observations, reward and automatic restarts** (done)
7. **Training on the GPU, in C++ and CUDA** (done)
