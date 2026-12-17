# Rocket Landing

Catch a falling Super Heavy booster with the arms of the Starbase launch tower. Fly it yourself,
or watch an AI agent that taught itself to do it. You can also [launch the whole rocket](#launching-the-whole-rocket),
put satellites into orbit and catch both the booster and the ship. Raw C++ and CUDA: it trains on
the GPU, thousands of boosters at once, and the 3D viewer uses Win32 and OpenGL 4.6 with no
third-party libraries.

**No NVIDIA GPU needed to play:** the game and the trained agent both run on the CPU. Only training
a new agent and running the tests need one.

[![Liftoff, staging, and both halves of the rocket caught by their towers](media/preview.webp)](media/showcase.mp4)

**Click it for the full film:** one mission in under two minutes. Liftoff, stage separation, the booster's catch, the
Starlinks, and the ship caught on the tower next to it. The trained agents land both. The panels show every engine as it lights.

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

**1. Download it.** Nothing to build or install: the finished game is in the repo. In a terminal
(PowerShell), with [Git](https://git-scm.com/downloads):

```
git clone https://github.com/Ericstiefel/Rocket_Env.git
cd Rocket_Env
./play.bat
```

That opens the game. Without Git: press the green **Code** button at the top of this page, then
**Download ZIP**, extract all of it, and double-click `play.bat`.

Windows may warn that the publisher is unknown, because the program is not signed: "More info",
then "Run anyway". To change the code, [build it yourself](#building-it-yourself).

**2. Play it yourself**

```
./play.bat                      starts on easy
./play.bat --level hard         or normal, or realistic
```

Two rounds: catch the booster, then the ship. Steer with the arrow keys until the white dot on the map
is on the green one, then hold `S` to come down between the arms. Press `G` at any moment to hand over to
the trained agent, and again to take it back. If you crash, it blows up, and you try again.
[How it works, and all the controls](#the-game), are below.

**3. Or watch the agent do it**

```
./watch_agent.bat                      normal level
./watch_agent.bat --level realistic    the full descent from 15-18 km up
```

`N` shows the next attempt, `L` changes the level, `T` swaps the agent for the hand-written
autopilot, `1`-`8` change the camera and dragging the mouse looks around. [All the keys](#watching).

**4. Or launch the whole rocket**

```
./launch.bat                           launch, booster catch, satellites, ship catch
./launch.bat --level realistic         with engine failures
```

### Building it yourself

Only needed to change the code or train. Install Visual Studio 2022 (with "Desktop development with C++")
and CMake 3.24+, then in the same folder:

```
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

With an NVIDIA GPU and CUDA 12.x this also builds the training program and the tests; without
them, just the game and the viewer. From then on `./play.bat` and the others start your own build
instead of the `viewer.exe` that came with the repo.

## Results

How often the booster is caught, and what each level asks for:

| | Easy | Normal | Hard | Realistic |
|---|---|---|---|---|
| **Trained agent catches** | **100 %** | **100 %** | **99.1 %** | **99.9 %** |
| ... taking over from a person mid-flight | 99.5 % | 94.7 % | 93.9 % | 93.8 % |
| Hand-written autopilot catches | 100 % | 99.9 % | 96.2 % | 93.5 % |
| Start | the same every time | the same every time | random | random |
| Height | 1 km | 2.5 km | 2.5-5 km | 15-18 km |
| Distance to the side | 125 m | 340 m | up to 1 km on any side, even overhead | 1.5-4 km on any side |
| Falling at | 200 m/s | 370 m/s | 370-430 m/s | 1045-1117 m/s, engines off |
| Wind | 0-10 mph | 0-30 mph | 0-30 mph | 0-30 mph |
| Engine failures | none | none | each engine has a 3-5 % chance of shutting off mid-burn | same as hard |
| Way in | any | any | any | from the open Gulf side, or it loses points |
| Agent's average flight | 12 s | 17 s | 22 s | 36 s |
| Agent's average propellant use, of 75 t | 31 t | 46 t | 46 t | 45 t |

The agent flew 4096 new random attempts of each level, the autopilot 1000. A catch counts
only if both pins land on the rails and the booster stays level, slow and upright there for
half a second. To measure the agent again (needs an NVIDIA GPU):

```
./build/Release/train.exe --test policies/agent.policy
```

**Why hard is harder for the agent than realistic:** it starts lower, so there is less time to line
up. From 5 km or less, the agent often comes in low from the side or from behind, past the
arms, and nearly all its misses hit them. An earlier version of the agent
showed why: in 12,000 hard attempts it missed 0.4 % when it stayed on the open side for the last
300 m, and 2.8 % when it did not. Realistic leaves about 20 s of
gliding to line up first, and its rule keeps the agent on the open side: it stayed there in
all 12,000 attempts. Engine failures and wind make little difference on either level.

## The game

`./play.bat` opens on a menu: play both rounds, only the booster, only the ship, or watch the agent. `Left` and
`Right` change the level there.

1. **The booster.** It brakes by itself. You steer it over the arms and bring it down between them.
2. **The ship.** It falls on its belly, where `Left` and `Right` slide it along its length. Near the
   ground it flips upright by itself, or when you press `Space`, and from then on it flies like the booster.

| Key | Does |
|---|---|
| Arrows | Fly that way, as seen on screen. Let go to stop |
| `S` | Less power: come down faster, and land once lined up |
| `W` | More power: brake, or climb back up |
| `Space` | The ship: flip upright now |
| `G` | Hand over to the trained agent, or take over from it, at any moment |
| `H` | Full manual: `W` / `S` move the power lever and `Space` lights or cuts the engines. You do the braking and the flip yourself |
| `Enter` | Go on: next round, or try again after a crash |
| `R` / `N` / `P` | Try again / new weather / pause |
| Drag, wheel | Look around, zoom. `C` straightens the view, the number keys are other cameras |
| `[` `]` | Slow motion, faster |
| `M` | Sound |
| `F1` `F2` `F3` | Full telemetry, screenshot, save a video (booster only) |
| `Esc` | Menu |

The green beam rises from the catch point, with a ring every 100 m. The big number is the height above the arms.
On the map, the white dot is where it stops if you let go now: put it on the green one, let go, and hold
`S` once it says it is lined up. Within about 11 m it locks on and centres itself, and the arrows do nothing
until you climb away with `W`. If it sinks past the arms, it climbs back up for another go.

**Points:** 1000 for a catch, up to 300 for a soft touchdown and 300 for the propellant you saved. Harder levels
multiply that by 1.5, 2 and 2.5, and full manual by 1.25. Only the share you flew yourself counts, and
every crash before the catch costs 250. Your best scores are kept in `best_scores.txt`.

The keys go through a flight computer (`src/sim/player.h`, `src/sim/ship_player.h`) that works the engines, gimbal,
fins and flaps. The physics is the same as the agents'. A person gets some allowances: 100 t of propellant
in the booster instead of 75 and 40 t in the ship instead of 30, no clock to beat, arms that wait until the
booster is lined up, and a higher start on easy.

## Watching

| Key | Does |
|---|---|
| `N` / `P` | Next or previous attempt (there are 12) |
| `L` | Change level |
| `T` | Trained agent or hand-written autopilot, on the same attempts |
| `G` | Open the game, to fly yourself |
| `R`, `Space` | Restart, pause |
| `Left` / `Right`, `[` `]` | Scrub, change speed |
| `1`-`8` | Camera: tower, chase, onboard, catch, free, auto, ground, orbit |
| Drag, wheel | Look around, zoom. Free camera: `WASD` `QE` to move, `Shift` for speed |
| `F2`, `F3` | Save a screenshot, or a log and video, in `captures/` |
| `Esc` | Quit |

Videos and images without a window. Leave out `--agent` for the autopilot:

```
./build/Release/viewer.exe --agent --level realistic --attempt 12 --film out.mp4    a short film of one landing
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

## Launching the whole rocket

`./launch.bat` flies a whole mission: the ship goes up on the booster, 123 m and 5300 t together, the two
part, the booster flies back and is caught by the trained agent, and the ship goes on to orbit and hands
out eight Starlink satellites through a slot in its side. Then it comes home and a second trained agent lands it in
the arms of the next pad's tower.

By itself the camera follows the booster from the parting to the catch, then the ship. The drifting in space
is faded out and other quiet stretches run faster, so 22 and a half hours of flight take under 10 minutes. `V`
switches between ship and booster at any time, `Tab` skips to the next event. Wherever time is skipped, a title says
where you are now and how much later it is.

**Whatever crashes blows up**, here and in the landing game. Press `X` to see it: the engines of whichever
you are watching die on the way down. Press `X` again to mend them.

| Who flies | | |
|---|---|---|
| Both, joined | the booster's computer | hand-written guidance, `src/sim/ascent.h` |
| Booster, from the parting down to 16.5 km | return guidance | hand-written, `src/sim/mission.cpp` |
| **Booster, from 16.5 km to the arms** | **the trained agent** | `policies/agent.policy`, trained on landings alone |
| Ship, up to orbit | the ship's computer | hand-written, `src/sim/mission.cpp` |
| Ship, from 60 km down to 10 km | the ship's guidance | hand-written, `src/sim/home.cpp` |
| **Ship, from 10 km to the arms** | **a second trained agent** | `policies/ship.policy`, [trained for it](#the-ships-agent) |

| | Simulated, launch 1 | Real flights |
|---|---|---|
| Liftoff | T+2 s | T+2 s |
| Highest air pressure | T+1:04, 25 kPa | T+1:02 |
| Main engines off | T+2:33 | T+2:32 to 2:37 |
| Ship's engines start, the two part | T+2:35, 2:36 | hot staging at T+2:38 to 2:40 |
| Height and speed then | 70 km, 1500 m/s | 71-74 km, 1520-1590 m/s (Flights 5 and 7) |
| Boostback burn ends | T+3:44 | T+3:38 to 3:41 |
| Staging ring thrown off | T+3:46 | T+3:40 to 3:43 |
| Booster's highest point | 111 km | 110 km |
| Booster caught | T+7:02 | T+6:54 to 6:55 |
| Ship's engines off | T+8:56 | T+8:57 |
| Satellites out | T+18:38 to 25:03 | T+18:27 to 25:32 |
| Orbit | 150 x 272 km | 262 x 275 km on Flight 14 |
| Ship's speed 1 km up | about 100 m/s | 98 m/s on Flight 5 |
| Ship's landing burn | about 16 s | 12 s on Flight 15 |
| Ship caught | T+22:32:28, set to match | T+22:32:28 on Flight 15 |

Real figures: [Flight 5](https://en.wikipedia.org/wiki/Starship_flight_test_5),
[7](https://en.wikipedia.org/wiki/Starship_flight_test_7), [10](https://en.wikipedia.org/wiki/Starship_flight_test_10),
[11](https://en.wikipedia.org/wiki/Starship_flight_test_11), [14](https://en.wikipedia.org/wiki/Starship_flight_14),
[15](https://en.wikipedia.org/wiki/Starship_flight_15), the first to catch a ship,
[the ship's speed on Flight 5](https://thespacebucket.com/what-exactly-happened-on-starships-fifth-launch-attempt/), and
[a DLR study](https://elib.dlr.de/214509/1/s12567-025-00625-8.pdf) of Flights 5 and 7. The guidance was tuned
to match these, so they show that the model can fly the real profile, not that it predicts it.

Of 1000 new missions on each level, this many were caught. Hard and realistic are the same here, as the booster
always arrives from its own flight:

| | easy | normal | hard, realistic (engines fail) |
|---|---|---|---|
| Booster | 1000 | 1000 | 986 |
| Ship | 1000 | 999 | 990 |
| Both | 1000 | 999 | 976 |

- **Engines:** all 33. The inner 13 steer; the outer 20 are fixed. They light in groups while the
  clamps hold, and the clamps only let go if enough of them are running. Otherwise it shuts down on the pad.
- **On the way up:** straight up past the tower, then a slow lean out over the Gulf. It throttles
  down for the highest air pressure, and again to stay under 2.3 g as the tanks empty. The grid fins stay
  out but do not steer: the engines do.
- **Parting:** all but three of the booster's engines stop, with 325 t left to fly home. The ship lights all six
  while still attached, its exhaust leaves through the vented ring, and it pulls away. The booster
  turns over, lights the next ten and burns back toward the tower.
- **The way back:** it throws off the ring, coasts over the top on cold-gas thrusters, and steers with its fins
  once there is air. Water cools the tower after launch, or the arms would still be hot at the catch.
- **The ship:** flies in three dimensions round a turning Earth. The three wide engines stop first, then the
  three in the middle. In orbit a door folds in, and a dispenser pushes satellites out one at a time while the
  stack moves down to the slot.
- **The ship's way home:** the picture comes back 60 km up, at 3600 m/s. The ship falls broadside and steers by
  folding its four flaps. Down to 10 km its guidance predicts where it will come down and corrects for that. Close above
  the arms it flips upright on its centre engines, lines up above Pad 1's tower and comes down
  until the fittings under its forward flaps rest on the rails.
- **Breaking up:** too much air pressure from the side breaks the rocket.
- **Drawn:** heat shield tiles as on [the ship that Flight 15 brought back](https://www.space.com/space-exploration/launches-spacecraft/relive-starships-historic-flight-15-with-our-best-photos-from-launch-and-mechazilla-tower-catch):
  half of the hull, all round the tip of the nose, and bare steel on the rest, tinted by the heat afterwards; flaps, the ring, frost on
  the cold tanks, each engine's own jet, exhaust that spreads out as the air thins, the glowing air
  of re-entry, explosions, and the real Earth below.

Sizes and masses are in `src/core/config.h`, marked [R] where sourced and [A] where assumed. Assumed, among
others: the ship's empty mass, the propellant kept for the way home, the load limits, the size of the
slot and of the satellites, and how far the ship's catch fittings stick out: about 30 cm in reality, over a
metre here, to reach this tower's rails.

**The site** is laid out from the outlines in [OpenStreetMap](https://www.openstreetmap.org/copyright): the
two towers stand 349 m apart, both turned 33 degrees south of east, with Pad 2's mount 31 m south of its tower.
The rocket lifts off from Pad 2 and the booster comes back there, as planned for Flight 15. The ship goes to
Pad 1, which is the game's own choice: on Flight 15 it came back to Pad 2 as well, a day later, and Pad 1 was
still being rebuilt.

The keys are the same as for [watching](#watching), without `L`, `T` and `G`, plus `V`, `Tab` and `X`. `N` and `P`
step through 12 launches with different weather. Camera `4` looks at the pad, the catch or the cargo slot.

```
./build/Release/viewer.exe --launch --video out.mp4                                  the whole mission
./build/Release/viewer.exe --launch --seed 376 --attempt 10 --film out.mp4           its best moments: the film above
./build/Release/viewer.exe --launch --time 1120 --cam catch --follow ship --shot out.png    one image, 1120 s after T-0
./build/Release/viewer.exe --launch --crash booster --video out.mp4                  a crash: booster or ship
./build/Release/viewer.exe --launch --ship-policy my.policy                          another agent for the ship
```

Not modelled: propellant slosh, bending, damage from the heat of re-entry, and the ship's burn out of orbit.
The booster's flight and the ship's last 400 km are over a flat Earth that does not turn. The ship comes
straight in from the west; on Flight 15 it swung round over the Gulf. Explosions are only
drawn: the towers survive them. The satellites leave at the same gentle push and do not unfold.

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

## The ship's agent

The same network and trainer, built for the other vehicle (`src/sim/craft.h`), with its own file,
`policies/ship.policy`. It takes over 10 km up in the belly flop and moves four flaps, three engines and the gas
thrusters all the way into the arms.

```
./train_ship.bat                                              carry on training policies/ship.policy
./build/Release/train_ship.exe --minutes 45 --out my.policy   train a new one, as this one was
./build/Release/train_ship.exe --test policies/ship.policy    measure it
```

Against the hand-written guidance, on the same 1000 flights it had never seen on each level:

| | Trained agent | Guidance |
|---|---|---|
| Caught on easy | **100 %** | 97.3 % |
| Caught on normal | **99.7 %** | 90.6 % |
| Caught on hard | **99.3 %** | 89.0 % |
| Propellant from 10 km down, of 30 t | 11 t | 21 t |
| Touchdown | 0.1 m/s | 1.6 m/s |

Half of its later training began wherever a clumsy person had left the ship, so that it can take over in the
middle of the game. From such moments it catches 98.9 % on easy, 98.2 % on normal and 96.5 % on hard.
Before that training it was 39 to 45 %.

A first version learned to skip the belly flop and dive tail first at 240 m/s, which is quicker. No ship could
fly home that way, so falling any way but belly first above 1 km now costs points.

It usually flips on one or two engines, where the real ship lights three.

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
./build/Release/test_launch.exe
./build/Release/test_mission.exe policies/agent.policy
./build/Release/test_home.exe
./build/Release/test_ship.exe policies/ship.policy
./build/Release/test_ship_player.exe
./build/Release/test_play.exe policies/agent.policy policies/ship.policy
```

`test_play` is the game without its picture: both agents take over from a person, and hand back again, at
random moments on every level.

## Layout

| Path | Contents |
|---|---|
| `src/core/config.h` | World dimensions and catch rules, each marked as sourced or assumed |
| `src/sim/catch.h` | Arm control, collisions, catch detection (shared by CPU and GPU) |
| `src/sim/atmosphere.h` | Air, sustained wind, gusts, random numbers |
| `src/sim/dynamics.h` | Engines, grid fins, drag, mass, contact with the arms, integration |
| `src/sim/heat.h` | Exhaust heating of the tower and arms |
| `src/sim/pilot.h` | Hand-written reference pilot, flying through the agent's actions |
| `src/sim/player.h`, `ship_player.*` | Hand controls of the booster and the ship: turn arrows and a power lever into engines, fins and flaps |
| `src/sim/play.*` | One attempt of the game, flown by a person, an agent or both in turn, and its points |
| `src/sim/env.h` | Reset and step for one environment |
| `src/sim/agent.h` | Observations, reward and restarts for learning |
| `src/learn/policy.*` | The agent's network, its file, and flying with it |
| `src/learn/ppo.*` | PPO on the GPU: playing, the gradient, the updates |
| `src/learn/train.cpp` | The training program |
| `src/sim/scenarios.h` | Scripted flights that test the catch rules, no physics |
| `src/sim/sim.cu` | Batched simulation on the GPU, for training |
| `src/sim/fly.*` | A few attempts at once on the processor, for the viewer |
| `src/sim/stack.h` | Booster and ship as one rocket: mass, 33 engines, air, clamps, breaking up |
| `src/sim/ascent.h` | Guidance for the way up |
| `src/sim/launch.*` | The way up, flown and recorded for the viewer |
| `src/sim/mission.*` | The whole mission: parting, the booster's return, the ship's orbit and satellites, and what to cut |
| `src/sim/descent.h` | The ship on its way down: air, flaps, engines, Pad 1's arms, and what its agent sees |
| `src/sim/home.*` | The ship's way home: its guidance, and handing over to the agent |
| `src/sim/craft.h` | Which vehicle the training is built for: the booster or the ship |
| `src/sim/recording.*` | Recorded attempts: log files and interpolated playback |
| `src/render/` | Renderer, shaders, image loading, procedural models and the steel heat map |
| `src/app/` | Viewer, the playable game and its sound, cameras, telemetry overlay and video export |
| `packaging/` | The readme inside the download; `cmake --build build --config Release --target package` makes the zip |
| `viewer.exe` | The finished game and viewer, so that it runs without building |
| `assets/` | Ground photos, sky and surface textures, read by the viewer at run time |

Frame: x east (Gulf), y north, z up, origin at the base of the tower. SI units.

## Picture sources

- **Ground:** aerial photos of the real launch site at three scales, from the USGS National Map
  (NAIP, public domain). They are older than some of what stands there today, and land on the
  Mexican side, which they do not cover, is filled in with a mirror image.
- **The rest of the Earth:** satellite pictures at three scales from
  [NASA GIBS](https://www.earthdata.nasa.gov/gibs): Blue Marble, Landsat WELD and, for the clouds, VIIRS on
  13 October 2025. The sea close to the site is painted in.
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
8. **The ship, stacked on the booster and launched as one rocket** (done)
9. **Separating in flight, and the booster flying back to its catch** (done)
10. **A second agent, trained for the ship** (done)
11. **A mission: putting Starlink satellites into orbit** (done)
12. **Catching the ship on the other pad's tower** (done)
13. **A game of two rounds, booster and ship, with the agents to take over** (done)
