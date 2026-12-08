# TrackIt Pod product

This document describes the end product from the surfer's point of view: what they do, what they see, and what they get. It does not describe how the product works inside. Hardware, radio, positioning, tracking, and camera-control design belong in the [subsystem specs](specs/README.md).

## Why it exists

Surfers want video of their own waves, but most surfers have nobody on the beach to film them. Self-tracking cameras exist today, but they are expensive and do not always keep the surfer in the shot.

TrackIt Pod is a self-tracking tripod head. The surfer wears a small tag. The pod follows the tag and films the surfer with the surfer's own phone or camera.

## Goals

- **Cheap.** The pod costs much less than current self-tracking camera systems.
- **Reliable.** The surfer is in the shot for almost every ride. A session never ends with an empty or useless recording.
- **Long range.** The pod covers a normal surf break from the beach. Its range is at least equal to the best current self-tracking camera systems.
- **Use your own camera.** The pod works with the surfer's phone (iPhone or Android), a DSLR, or another camera they already own.
- **Hands-off.** One surfer can set it up, paddle out, and surf with nobody on the beach.

## Non-goals

These are not part of the first product. Later versions can add them.

- Cutting the session into separate clips for each wave.
- Controls on the tag, such as "mark this wave" or start and stop.
- One pod filming several surfers. Each pod follows one tag. A group uses one pod for each surfer. One pod that films a whole group is a later goal.
- Protecting the camera from theft while it is on the beach.
- Cloud storage or sharing of footage.

## User experience

A surfer arrives at the beach with the pod, a tripod, the tag, and their phone or camera. They set up the pod in a few minutes and put on the tag. Then they paddle out. They surf for the full session and do not think about the camera. When they come back, the full session is on their phone or camera, and the camera kept them in the shot the whole time.

The surfer does nothing to the pod while in the water. Filming is fully automatic.

## Setup

1. The surfer puts the tripod on the beach with a view of the break. They attach the pod and mount their phone or camera on it.
2. The surfer turns on the pod and the tag and opens the TrackIt Pod app.
3. The pod gets ready to track. The surfer stays near the pod and helps with this step when the pod asks.
4. The app clearly shows when the pod is ready and is following the tag. It also shows battery charge for the pod and the tag. The surfer does not paddle out until the app shows that the pod is ready.
5. The surfer starts recording from the app, puts on the tag, and paddles out.

Setup must be:

- **Fast:** a few minutes at most.
- **Easy:** a first-time user can do it from the app's instructions alone.
- **Accurate:** after setup, the camera points at the surfer without any manual correction.

The tag is waterproof and comfortable. It does not get in the way of paddling, riding, duck diving, or wiping out.

## Filming

- The pod turns the camera to follow the surfer for the whole session, from paddling out to riding back in.
- The pod controls the camera's zoom. The surfer stays at about the same size in the frame, near or far.
- The pod records continuously from start to end. Recording does not stop when the pod loses the surfer.
- The batteries in the pod and the tag last a long session, about three hours.
- The surfer does nothing while in the water.

## Recovery

The pod can lose the surfer. This happens when the surfer wipes out, rides inside a barrel, duck dives, or goes out of range.

- The pod keeps recording.
- The pod tries to keep the surfer in the shot while it has lost them. For example, it can widen the shot, follow the surfer's last known direction, or both. Testing will show which behavior gives the best footage.
- When the pod finds the surfer again, it goes back to normal tracking by itself, quickly and smoothly. The surfer does nothing.

## Reviewing footage

1. The surfer comes back to the beach and stops recording in the app.
2. The full session recording is saved where the camera normally saves it: the phone's camera roll or the DSLR's memory card.
3. The surfer watches, edits, and shares it with the tools they already use.

## Beyond surfing

Surfing is the hardest case for a tracking camera. The subject is far away, often underwater, and moves fast. A pod that works for surfing should also work for other sports, such as kitesurfing, skiing, cycling, and field sports. The product will stay focused on surfing until surfing works well.
