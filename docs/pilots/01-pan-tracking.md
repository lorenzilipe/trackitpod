# Pilot 1: Pan tracking

This pilot proves that the pod can pan a mounted phone to keep a moving person centred in the shot. It uses the hardware we already have.

The pilot has three purposes:

- Give friends and investors a working prototype to see.
- Find out, with measured facts, which hardware to replace next.
- Get tracking that is good enough to record usable clips.

This spec states requirements only: what must work and how we check it. Design choices go in the [subsystem specs](../specs/README.md). Test results go in [experiment records](../experiments/README.md).

## Demo

1. The pod stands on a tripod on open ground. A phone is mounted on it in landscape orientation, set by hand to its 2x–3x lens.
2. The tilt is set by hand once, so the subject is at the correct height in the frame.
3. The subject straps the tag to the upper arm and starts the phone recording with its normal camera app.
4. The subject walks, jogs, and runs at 50 m, 100 m, and 200 m from the pod. The pod pans to keep the subject in the centre of the shot.
5. If the pod loses the tag, it continues to pan in the last known direction, slows to a stop, and holds. When the tag comes back, the pod follows the subject again by itself.
6. The result is a set of recordings, a scored record of each run, and a short demo clip from the best runs.

## Scope

### In scope

- Bring the existing rig back into operation and write down its actual wiring.
- Pan tracking with the current hardware: XIAO ESP32-C3, NEO-6M class GPS, HC-12 radio, and 28BYJ-48 stepper motors.
- Behaviour when the tag is lost and when it comes back.
- Land tests with the runs in [Test runs](#test-runs).
- A scoring method that measures where the subject is in each recording.
- An experiment record of the results and a short demo clip.

### Out of scope

- Tilt control. The tilt is set by hand.
- Zoom control. The zoom is set by hand.
- The phone app. The phone records with its normal camera app.
- Surf sessions and waterproofing. Surf footage needs tilt and zoom, so a later pilot covers it.
- Setup time and battery life. This pilot does not set requirements for them.
- New hardware. This pilot finds what to replace. A later pilot replaces it.

### Test runs

The pilot tests on land only. A walk stands in for a surfer paddling. A run stands in for a surfer riding a wave.

| Motion | Approximate speed | Distances from the pod |
| ------ | ----------------- | ---------------------- |
| Walk | 1.5 m/s | 50 m, 100 m, 200 m |
| Jog | 2–3 m/s | 50 m, 100 m, 200 m |
| Run | 3–5 m/s | 50 m, 100 m, 200 m |
| Quick changes of direction and speed: sharp turns, stop and start | 0–5 m/s | 50 m, 100 m |

Each run is long enough to give at least 60 scored samples (see [Scoring](#scoring)).

## Acceptance criteria

### Definitions

- **Centre third:** the middle third of the width of the landscape frame. The size in degrees depends on the phone and lens. It is about ±6° at 2x (about 38° field of view) and about ±4° at 3x (about 25° field of view). The experiment record states the measured field of view.
- **Sample:** one frame taken from the recording every second.
- **Band:** each sample goes into one of three bands.
  - **Centre:** the subject is in the centre third.
  - **Outer:** the subject is in the frame but outside the centre third. A sample farther from the centre is worse.
  - **Out:** the subject is not in the frame.
- **Moving time:** the samples from when the base has a fresh fix from the tag. Samples from when the tag is lost are counted separately.
- **Tag lost:** the base has no fresh fix from the tag. The firmware's stale-packet threshold sets the limit (2 s at present).

### Tracking

1. For each run at 100 m and 200 m, at least 80% of the moving-time samples are in the Centre band.
2. For each run at 50 m, the record gives the band percentages. Normal GPS error is close to the size of the centre third at 50 m, so 50 m runs are measured but do not have to pass criterion 1.
3. The pod tracks reliably out to 200 m. This means criterion 1 passes at 200 m, and the tag is lost for less than 10% of the run time.

### Loss and recovery

4. When the tag is lost, the pod continues to pan in the last known direction for no more than about 3 s. During that time it slows to a stop, then it holds its position.
5. When fresh fixes come back, the pod follows the subject again within 2 s, with no action from the user.

### Scoring

6. A script sorts each sample into a band. A model that detects people in images, run on a development computer after the test, is acceptable. A quick review tool where a person sorts the samples is also acceptable.
7. Someone checks the script against a hand-sorted set of samples before its results are used. The record gives the agreement rate.

### Deliverables

8. The actual wiring of the base and the tag is recorded in the repository.
9. Each test run has an experiment record (see [Evidence](#evidence)).
10. A short demo clip from the best runs is available.

## Evidence

Record each test day in `docs/experiments/`, using the [experiment outline](../experiments/README.md). Record facts only. Do not put opinions, recommendations, or design decisions in experiment records.

For each test day, record:

- Phone model, lens and zoom, measured horizontal field of view, and the location and conditions.
- Firmware commit for the base and the tag.
- For each run: motion, distance, duration, and the percentage of samples in each band.
- Each time the tag was lost: when, for how long, and how the pod behaved.
- The distance at which radio packets stopped, if that happened.
- Base serial logs and links to the recordings.
- The scoring method and its agreement rate with the hand-sorted samples.

Links:

- Experiment records: none yet.
- Demo clip: none yet.
