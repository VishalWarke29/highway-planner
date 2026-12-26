# Highway Trajectory Planner and Controller Simulator

![tests](https://github.com/VishalWarke29/highway-planner/actions/workflows/tests.yml/badge.svg)

A small self-driving stack for highway driving, in C++: it decides when to change lanes, plans a smooth path into the new lane, and steers and controls speed to follow it. It is tested on a thousand random traffic scenes.

Status: built and run on 2026-12-25. The numbers below are measured.

Stack: C++17 (standard library only)

## How it works

- Decide: a state machine (keep lane, change left, change right). When the car ahead is slow, it checks the gaps ahead and behind in each side lane and picks the faster safe lane.
- Plan: a quintic polynomial moves the car sideways into the new lane in 4 seconds with zero sideways speed and acceleration at both ends.
- Speed: follow the car ahead at a gap that grows with speed; brake hard if the gap gets very short.
- Control: PID on sideways error plus a heading term for steering, PID for speed, on a kinematic bicycle model at 20 steps per second.
- Test: 1,000 scenes, each 60 seconds on a 3-lane road with 42 other cars at random positions and speeds. A scene fails if the car touches another car or leaves the road.

## Run it

1. Clone this repo and open the folder.
2. Run ./run.sh (needs g++). It builds and runs the 15 checks, then the 1,000 scenes.
3. Read out/results.json. ./run.sh 5000 runs more scenes.

## Measured results (From ./run.sh on a 2-core machine, g++ -O2.)

| What | Result |
|---|---|
| Scenes | 1,000, each 60 simulated seconds |
| Without a collision | 999 of 1,000 (99.9%) |
| Control steps | 1,200,000 at 20 per second |
| Time per planning and control step | about 3 microseconds |
| Lane changes | 1,115 |
| Mean speed | 20.95 m/s (speed cap 31 m/s) |
| Worst lane-keeping error | 5.9 cm |
| Unit checks | 15 passed |

## Files

- `src/planner.hpp`: Quintic path, PID, bicycle model, state machine, simulator
- `src/main.cpp`: Runs the scenes and prints the results
- `tests/test.cpp`: 15 checks
- `run.sh`: Builds and runs everything

## Limits

 This build uses only the C++ standard library; do not list Eigen for it.
- One scene in 1,000 ends in a collision. Say 999 of 1,000, not 'collision-free'.
- Other cars keep a gap to the car in front of them, including the planner's car. Traffic that never brakes would be harder.
- The road is straight and the car model is kinematic (no tyre slip). There are no sensors; positions are given.

## Reproduce

Every number above comes from running `./run.sh`. The output of that run is in `out/`.

## License

MIT
