# Week 3: Six drones, one formation

[한국어](README.md)

Six drones make a formation. The chips run the controller you built in week 2 unchanged; all of today's code is on the ground station (your laptop).
By the end of class six scattered drones form a hexagon by listening only to their neighbours.

From today the real-world conditions are on: ceiling-camera noise 5 mm · delay 20 ms · 1% missed frames, 2% radio packet loss, and the downwash under the propellers.

## Starting the class

```bash
dsp          # go to the repo and load the environment
git pull     # fetch today's session
code .
```

Open `week03/lesson_en.ipynb` in VS Code (the English notebook; `lesson.ipynb` is the same notebook in Korean). Check that the kernel in the top right is `ICARUS DSP (py3.12)`.
If VS Code asks for a kernel, pick `ICARUS DSP (py3.12)` from the `Jupyter Kernel…` list.
Run the first cell with `Shift+Enter`; when the "Simulator ready (6 drones)" line appears, you are set.

## How the class works

- Same as weeks 1 and 2. Type along in the `✍️` cells and see the picture right away with `Shift+Enter`. Blanks are `___`.
- You write only the core: two lines for the hexagon, one for leader-follower, two for consensus, three blanks for the connectivity check. Each is checked right away with a picture, a flight video or a check table.
- For cells that print a table, guess the answer before you run it, and move on when it is green.
- After the connectivity check (stage 4) come the consensus flight (stage 5), the limit on k (stage 6) and the mission (stage 7); in the last stage, live flight (stage 8), you change k, the comm graph and the formation of six flying drones yourself.

| Stage | What you type | What you see |
|---|---|---|
| 0 Setup | nothing | six drones ready, numpy warm-up (six drones in one array) |
| 1 ① Offset formation | two lines for the hexagon (the line is filled in as an example) | your formation drawn; moved → 0, swapped → 92 cm |
| 2 ② Leader-follower | the target, one line | video of the followers tracking the leader, formation error |
| 3 ③ Consensus | one consensus step (two lines) | pins and arrows; six pins gathering along each comm graph |
| 4 ④ Connectivity | BFS, three blanks | six graphs checked |
| 5 Consensus flight | nothing | scattered → hexagon; ring, star and split compared |
| 6 The limit on k | nothing (watch together) | a plot that blows up when k is too big |
| 7 Mission | nothing | six green cells |
| 8 Live flight | nothing | change k, the graph and the formation while flying / PlotJuggler |

Mission criteria: ring graph from scattered to hexagon with formation error over the last 3 s < 10 cm, the star graph also < 10 cm, the split graph > 20 cm (it must not gather),
leader-follower final < 10 cm and max while moving < 20 cm. It also checks that radio drops and camera misses really happened.

## Folder

```
week03/
├─ lesson_en.ipynb class notebook in English (with blanks). The only file you open
├─ lesson.ipynb    the same notebook in Korean
├─ background.py   background code: six drones, the centralised ground station, flights and plots. No need to open it
└─ README.md       Korean version of this file (this one is README.en.md)
```
