# BeamPilot — Project Vision

**A self-driving system and real-time perception visualisation for BeamNG.tech**

---

## What Is This Project?

BeamPilot is a mod and companion application for BeamNG.tech that gives the player's vehicle the ability to drive itself to any destination on the map — completely autonomously — while behaving like a real, law-abiding driver. At the same time, a live visualisation window shows the world as the car "sees" it: lanes, other vehicles, traffic signals, the planned route, and surrounding obstacles, rendered in a 3D perspective style directly inspired by Tesla's Full Self-Driving interface.

The project has two equally important halves: **autonomous driving** and **situational awareness visualisation**. Neither half is complete without the other.

The system runs as a **standalone companion tool** alongside BeamNG.tech — a dedicated application with its own window, controls, and live display. The only interaction that happens inside BeamNG.tech itself is selecting the destination on the in-game map. Everything else — engaging the system, monitoring its state, adjusting settings, and watching the visualisation — happens in the BeamPilot application.

---

## The Driving Experience

The player opens the in-game map inside BeamNG.tech, taps a destination anywhere on the road network, then switches to the BeamPilot application and presses the engage button. From that moment on the car takes over completely.

It drives smoothly in the correct lane, adjusts its speed to match the road's speed limit, slows down and stops at red traffic lights, comes to a full stop at stop signs before proceeding, and navigates around other vehicles in traffic — all without the player touching the controls. When the destination is reached the system hands control back and the application shows an arrived state.

The behaviour should feel deliberate and confident, not jerky or robotic. The car should look like it knows what it is doing.

### What the driving system handles

- Following a route from current position to a player-selected destination
- Staying in the correct lane for the road type (single lane, multi-lane, one-way streets, highways)
- Obeying speed limits and adjusting speed smoothly for bends and junctions
- Stopping at red traffic lights and proceeding on green
- Performing full stops at stop signs
- Maintaining a safe following distance behind vehicles ahead
- Navigating intersections within the traffic flow
- LiDAR-assisted obstacle detection and avoidance for objects that fall outside the camera field of view or appear suddenly at close range

---

## The BeamPilot Companion Application

BeamPilot runs as a separate windowed application next to BeamNG.tech. It connects directly to BeamNG.tech via BeamNGpy and provides everything the player needs to operate and monitor the system — no in-game UI required beyond the native destination pin.

### Controls panel

A clean sidebar gives the player full control over the system:

- **Engage / Disengage** — the primary button that starts and stops autonomous driving
- **Following distance** — a slider for comfortable, normal, or close gap behaviour
- **Speed limit mode** — whether the car drives at, slightly below, or slightly above the posted limit
- **System status indicator** — shows the current state in large, readable text: **DRIVING**, **STOPPING**, **WAITING**, **ARRIVED**, **DISENGAGED**
- **Next manoeuvre** — shows the upcoming action (e.g. "Turn right in 180 m")
- **Distance to destination** — live countdown

### Emergency override

The player can disengage at any time from the BeamPilot application. Physically grabbing the wheel (steering input) or pressing the brake in BeamNG.tech also triggers an immediate disengage, identical to how a real autopilot system hands back control.

---

## The Visualisation

The centrepiece of BeamPilot is a live 3D visualisation that shows the car's understanding of its surroundings in real time — modelled closely on Tesla's FSD display. This is not a flat top-down map. It is a **2.5D / 3D perspective scene**: the camera sits at a low angle slightly behind and above the ego vehicle, tilted forward so that nearby objects appear large and detailed while the road ahead recedes naturally into the distance.

The world in the visualisation is a stylised real-time render — clean, dark, and minimal — not a photorealistic reproduction of the game scene.

### The 3D scene

- **The ego vehicle** sits in the lower centre of the view, rendered as a solid 3D car model. It does not move on screen — the world moves around it
- **Lane lines** extend ahead and behind the car in 3D perspective, matching the actual lane count and curvature of the current road. On a straight four-lane highway they fan out into the distance; on a tight city bend they curve accordingly
- **The planned route** is highlighted as a filled lane overlay in blue — showing exactly which lane the car is currently targeting and where it intends to go at the next junction
- **Other vehicles** appear as 3D bounding boxes, sized proportionally and animated smoothly as they move. A velocity arrow floats above each one showing its speed and direction
- **Traffic lights** rise from the road at their real map positions, with their live state shown in colour — red, amber, or green
- **Stop signs** appear at the correct positions along the route
- **LiDAR point cloud** is rendered as a subtle scatter of coloured dots around the car, showing the raw obstacle data the system is using for close-range detection. Points that correspond to detected obstacles are highlighted in a warning colour
- **The detection envelope** — a soft ring around the ego vehicle indicating the active sensor coverage radius

The camera perspective tilts slightly during lane changes and turns to give a natural sense of the manoeuvre being performed, similar to how Tesla FSD tilts the viewpoint during a lane change.

### The camera strip

Above the 3D scene sits a horizontal strip of six live camera thumbnails, one per camera, showing a real feed from each direction around the vehicle:

| Position | Coverage |
|---|---|
| Front wide | Straight ahead, wide angle |
| Front left | Forward-left corner |
| Front right | Forward-right corner |
| Rear wide | Straight behind |
| Rear left | Rearward-left corner |
| Rear right | Rearward-right corner |

Together these six views provide complete 360° visual coverage. The thumbnail most relevant to the current situation is subtly highlighted — front wide during normal driving, rear wide when something is closing from behind, side cameras during a lane change.

### The status bar

A slim strip at the bottom of the visualisation shows:

- Current speed and active speed limit
- Active system state
- Distance remaining to destination
- Next manoeuvre

---

## The Sensor Suite

BeamPilot makes use of the full sensor suite available in BeamNG.tech:

**Six cameras** — mounted at front-wide, front-left pillar, front-right pillar, rear-wide, rear-left pillar, and rear-right pillar positions. These provide the visual input for lane detection, traffic light recognition, and general scene understanding. Their feeds appear live in the camera strip.

**LiDAR** — a rotating LiDAR sensor mounted on the vehicle provides a 360° point cloud of the surrounding environment at close to medium range. This is particularly valuable for detecting obstacles that appear suddenly (a braking vehicle, a stationary object in the lane, road debris), for situations where camera visibility is reduced, and for measuring precise distances to nearby objects for smooth braking and following distance control. The raw point cloud is rendered in the 3D visualisation.

**GPS and IMU** — used for precise positioning of the vehicle within the road network, keeping the route calculation accurate throughout the journey.

---

## The Five Pillars

BeamPilot can be thought of as five distinct pieces that work together:

### 1. Route Planning
Knowing where to go. Given a start position and a player-selected destination, the system calculates the best path through the road network, accounting for one-way streets, lane counts, road types, and drivability.

### 2. Traffic Rule Compliance
Knowing when to stop, slow, and go. The system monitors traffic signals, stop signs, and vehicle behaviour along the route and enforces correct driving behaviour at each one.

### 3. Surround Perception
Knowing what is around the car. Six cameras provide complete 360° visual coverage for lane detection and object recognition. The LiDAR sensor adds a precise, close-range obstacle layer that is independent of lighting conditions and visual clutter.

### 4. BEV / 3D Visualisation
Showing the player what the car knows. All information from route, rules, cameras, and LiDAR is combined into a single live 3D display that makes the system's understanding of the world immediately legible.

### 5. Companion Application
Giving the player control. The standalone BeamPilot application ties everything together — live connection to BeamNG.tech, the engage/disengage controls, all settings, and the full visualisation in one dedicated window.

---

## How the Player Uses It

1. Launch BeamNG.tech and load a map with a road network
2. Spawn a road car and drive to a convenient starting position
3. Open the in-game map and click a destination
4. Switch to the BeamPilot application — it is already connected and shows the route
5. Press **Engage**
6. Watch the car drive and the visualisation update live
7. Press **Disengage** (or grab the wheel) at any time to take back control

---

## What "Done" Looks Like

The project is considered complete when a player can:

1. Load West Coast USA (or Italy) in BeamNG.tech
2. Spawn a standard road car
3. Select any reachable destination on the in-game map
4. Engage BeamPilot from the companion application and watch the car drive there — stopping at lights, following lanes, avoiding obstacles — without touching the controls
5. Watch the full 3D visualisation with 6 camera feeds and live LiDAR point cloud throughout the journey

A short demonstration video of this end-to-end experience, published publicly, is the project's primary deliverable.

---

## Secondary Deliverable — Open Source Release

All code produced during the project will be published as an open-source repository. The intent is for other BeamNG modders and computer vision hobbyists to learn from it, build on top of it, or adapt it for their own projects. The repository will include clear documentation of what each component does and how to get the system running.

---

## Project Timeline (4 months)

| Month | Focus |
|---|---|
| 1 | BeamNGpy connection, 6-camera + LiDAR setup, companion app framework, 3D visualisation scene |
| 2 | Lane geometry rendering in 3D perspective, route planning integration, camera strip feeds |
| 3 | Traffic light and stop sign compliance, LiDAR obstacle avoidance, dynamic object tracking in visualisation |
| 4 | Polish, full integration testing, demo video, open-source release |

---

*BeamNG.tech license granted May 2026 — non-commercial personal research project.*
