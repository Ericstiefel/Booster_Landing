ROCKET LANDING
Catch a falling Super Heavy booster, and then the ship, with the arms of the launch towers.

Extract the whole zip first, then double-click:

  play.bat          the game: catch the booster, then the ship
  watch_agent.bat   watch the trained AI agent fly
  launch.bat        a whole mission: launch, booster catch, satellites, ship catch
                    (press X to crash what you are watching)

To start on another level, run from a terminal in this folder:

  ./play.bat --level hard            easy, normal, hard or realistic
  ./watch_agent.bat --level realistic

Windows may warn about an unknown publisher, because the program is not signed:
"More info", then "Run anyway".

HOW TO FLY
  Arrow keys        fly that way, as seen on screen; let go to stop
  S                 less power: come down faster, and land once lined up
  W                 more power: brake, or climb back up
  Space             the ship: flip upright now (it also does so by itself)
  G                 hand over to the trained agent, or take over from it
  H                 full manual, for 25 % more points
  R  N  P  M        try again, new weather, pause, sound
  Drag, wheel       look around, zoom; C straightens the view
  F1  F2  F3        telemetry, screenshot, save a video of the booster (needs ffmpeg)
  Esc               menu

Steer until the white dot on the map is on the green one, let go, then hold S to come
down between the arms. The ship falls on its belly first: Left and Right slide it along.

NEEDS
Windows 10 or 11, 64-bit, and graphics with OpenGL 4.6: an up-to-date driver for NVIDIA,
AMD or recent Intel graphics. No NVIDIA card is needed.

PICTURES
Ground: USGS National Map (NAIP, public domain).
The rest of the Earth: NASA GIBS (Blue Marble, Landsat WELD, VIIRS).
Sky and close-up textures: Poly Haven, polyhaven.com (CC0).
