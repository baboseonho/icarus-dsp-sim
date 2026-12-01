# Week 4: Six nodes, one formation

[한국어](README.md)

The consensus that one ground station computed in week 3 is split into one ROS 2 node per drone, six in all.
By the end of class every drone runs an agent node you filled in, and the six form a hexagon by listening only to their neighbours' positions.

## Starting the class

This week uses ROS 2. Always open VS Code from a terminal where you typed `dsp`, so the notebook inherits the ROS 2 environment.

```bash
dsp          # go to the repo and load the environment (including ROS 2)
git pull     # fetch today's session
code .
```

Open `week04/lesson_en.ipynb` in VS Code (the English notebook; `lesson.ipynb` is the same notebook in Korean). Check that the kernel in the top right is `ICARUS DSP (py3.12)`.
Run the first cell with `Shift+Enter`; when the "ROS 2 ready" line appears, you are set.
If it says "ROS 2 is not loaded", close every VS Code window and reopen it in the order above.

## How the class works

- Same as weeks 1–3. Type along in the `✍️` cells and see the picture right away with `Shift+Enter`. Blanks are `___`.
- You write only the core: one line for the neighbour list, one for the callback, two for the timer. The skeleton (`AgentBase`) already creates the node, the subscriptions and the timer.
- The notebook starts the simulator-side nodes (`sim_bridge`, `mocap`, `link`) separately; your six agents and the commander run inside the notebook. A flight cell takes about 30 s.
- In the last stage, live flight (stage 7), you change k and the formation of six flying nodes, cut cf3's camera and stop the agent_cf3 node.

| Stage | What you type | What you see |
|---|---|---|
| 0 Setup | nothing | ROS 2 warm-up: a talking node and a listening node (timer, callback) |
| 1 ① Neighbour list | one line | adjacency matrix and subscription arrows; neighbours per graph |
| 2 ② Callback | one line | check that (position, time received) is stored |
| 3 ③ Timer | the stale check, the small consensus problem | one pin step drawn; red ring when news goes quiet |
| 4 Take off | nothing | flight with your six nodes; picture of nodes and topics |
| 5 Experiment | nothing | who stops when cf3's position is cut |
| 6 Mission | nothing | a green table |
| 7 Live flight | nothing | change k, the formation, camera cut, node crash and centre pinning while flying / PlotJuggler |

Mission criteria: formation error over the last 5 s of the hold < 10 cm, `/cf1/pose` ≥ 60 Hz, `/cf1/setpoint` 45–55 Hz, and the flight reaches landing (DONE).

## From a terminal (optional)

While a flight cell runs, in another `dsp` terminal:

```bash
ros2 node list                    # 10 nodes
ros2 node info /agent_cf1         # subscribes to /cf1/pose /cf2/pose /cf6/pose /swarm/formation
ros2 topic hz /cf1/setpoint       # about 50 Hz
ros2 param set /agent_cf1 k 0.1   # change k on one node only
```

## Folder

```
week04/
├─ lesson_en.ipynb class notebook in English (with blanks). The only file you open
├─ lesson.ipynb    the same notebook in Korean
├─ background.py   background code: starts the simulator, runs your six agents, pictures and live plots. No need to open it
└─ README.md       Korean version of this file (this one is README.en.md)
```
