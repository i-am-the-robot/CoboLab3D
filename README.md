# CoboLab 3D — User Guide

CoboLab 3D is a browser-based tool for building a robot arm out of modular parts, simulating it in 3D, analyzing its kinematics, and exporting it as a ROS 2 package or streaming its joint values to a real robot. Everything runs client-side using Three.js for 3D rendering; no installation is required.

---

## 1. Interface Overview

The screen is divided into four main areas (desktop layout):

| Area | Location | Purpose |
|---|---|---|
| **Header** | Top bar | Logo, Samples menu, Files menu, DOF readout, Build/Simulate mode toggle, profile button |
| **Toolbar** | Left sidebar | Base position, parts palette, assembly chain, property panel, Done/New/Clear buttons |
| **Viewport** | Center | 3D canvas showing the robot, coordinate axis indicator, legend, DH-frame toggle |
| **Right Panel (Simulation)** | Right sidebar | Only visible in Simulate mode — Control / FK Info / IK-Pick / Analysis tabs |

On screens **768px wide or narrower**, the toolbar and right panel are replaced by a bottom tab bar (**Parts / Chain / Control / FK / Analysis**) and a scrollable panel above it, so the 3D view, the panel, and the nav bar are always visible together.

### Coordinate convention
The app uses a **robotics convention** of **X = forward, Y = lateral, Z = up**, which is different from Three.js's native Y-up axes. This mapping is applied consistently across the Base Position fields, the FK readout, the DH table, and the ROS 2/URDF export. A small on-screen coordinate axis indicator (top-center of the viewport) shows the live orientation.

---

## 2. Modes

A mode toggle in the header switches between:

- **⚙ BUILD** — assemble/edit the robot's part chain. The right simulation panel is hidden; the viewport shows an orange "BUILD MODE" tag.
- **▶ SIMULATE** — move joints, read forward kinematics, use IK/Pick-and-Place, and run analysis. The viewport shows a green "SIMULATE MODE" tag (or purple "IK MODE" when the IK target-click tool is active). Entering this mode resets all joint values to 0 and the gripper to fully open.

The **Done — Simulate** button in the toolbar (disabled until at least 2 parts exist) switches to Simulate mode.

---

## 3. Building a Robot (Build Mode)

### 3.1 Parts Palette
Located in the left toolbar, "Parts — click or drag." Each part can be **clicked** (appends to the end of the chain) or **dragged** onto the chain list or the viewport. Available parts:

| Part | Description | DOF |
|---|---|---|
| **Revolute Joint** | Rotates about an axis | 1 |
| **Prismatic Joint** | Translates along an axis | 1 |
| **Link** | Rigid segment connecting joints | 0 |
| **2-Finger Gripper** | Parallel-jaw end effector | 0 |
| **3-Finger Gripper** | Tri-jaw end effector | 0 |

Only **one gripper** (2- or 3-finger) can be present in an assembly at a time — adding a second gripper part is a no-op.

### 3.2 The Assembly Chain
The "Assembly Chain" panel lists every part in order from base to tip. For each part you can:
- **Click** an item to select it (opens the Property Panel below the chain).
- **Click the ×** on an item to delete it.
- **Click the dashed `+` connector** between two items to insert a new part at that position (the next palette click/drag inserts there instead of appending).

### 3.3 Base Position
Three number fields (X/Y/Z, in meters, 0.05 m steps) set where the robot's base sits in the world. Labeled **X = forward, Y = lateral, Z = up**.

### 3.4 Property Panel
Selecting a part in the chain shows its editable properties:

- **All parts** — a **Name** field.
- **Revolute / Prismatic Joint**:
  - **Base Axis** — Z·Up, Y·Lat, or X·Fwd (the joint's default rotation/slide axis).
  - **Pitch/Yaw/Roll** — custom rotation offsets (in degrees) layered on top of the base axis, for arbitrary joint orientations.
  - **Min Limit / Max Limit** — joint travel range, in degrees (revolute) or meters (prismatic).
- **Link**:
  - **Axis** — Z·Up, X·Fwd, or Y·Lat (display labels are permuted from the internal Three.js axis names).
  - **Flip Side** — Normal or Flipped, points the link to the opposite direction along its axis.
  - **Pitch/Yaw/Roll** — custom rotation offsets for any-angle placement.
  - **Length** (0.05–1.2 m) and **Radius** (0.01–0.1 m).
- **Gripper (2F/3F)**:
  - **Finger L** — finger length, 0.04–0.3 m.

### 3.5 Undo
An **↩ Undo** button (also `Ctrl+Z` / `Cmd+Z`) in the toolbar reverts the last change to the part chain (up to 40 steps of history).

### 3.6 New / Clear
- **＋ New** — starts a fresh workspace.
- **✕ Clear** — clears all parts after a confirmation prompt.

### 3.7 Degrees of Freedom (DOF)
A **DOF** counter is shown in the header, next to the toolbar, and in the simulation panel. It counts **1 DOF per revolute or prismatic joint**; links and grippers contribute 0. The app explicitly does *not* use the raw Grübler formula (`M = λ(n−j−1) + Σfᵢ`) with one rigid body per part, because links in a serial chain aren't independent bodies — doing so would overcount. Instead it sums joint DOFs directly, which the code notes is mathematically equivalent to Grübler's formula when bodies are counted correctly (one per joint, plus the base).

---

## 4. Simulate Mode

Switching to Simulate mode reveals the right-hand **Simulation** panel with four tabs: **Control**, **FK Info**, **IK / Pick**, **Analysis**.

### 4.1 Control tab
- **↺ Reset** — sets all joints to 0.
- **⚡ Random** — randomizes all joint values within their limits.
- One **joint card** per joint, each showing:
  - A colored slider (with **−** / **+** nudge buttons) to drive the joint.
  - The current value (degrees for revolute, cm for prismatic).
  - A **✎** button that expands an inline editor to change the joint's **Min/Max limits** on the fly (changes apply immediately and are auto-saved).
  - If a **Link** immediately follows the joint, its length is also editable inline from the same card.
- If a gripper is present, a **Gripper** slider (0 = Closed, 1 = Open) appears below the joint cards, labeled Open/Mid/Closed.
- **Floor limits**: for sideways-oriented revolute joints, the app automatically clamps the achievable swing so the arm can't drive the next link through the floor, in addition to your configured Min/Max limits.

### 4.2 FK Info tab
Live **forward kinematics** readout of the end effector:
- **Position** — X (Forward), Y (Lateral), Z (Up), in meters.
- **Orientation (ZYX)** — Roll (about X), Pitch (about Y), Yaw (about Z), in degrees, extracted from the robotics-convention homogeneous transform matrix (not Three.js's native Euler angles).
- **Reach** — straight-line distance from the base to the end effector.
- A **⚠ near gimbal lock** warning appears when `|pitch| > 85°`.

### 4.3 IK / Pick tab
This tab is **gated**: if the robot has no gripper, it shows a message asking you to add one in Build Mode. Once a gripper is present, it offers:

- **🎯 Enable IK Target Click** (toggles **IK Mode**) — when active, clicking the ground grid in the viewport places a red target marker; the arm's inverse-kinematics solver drives the joints toward that target.
- **📦 Spawn Cube** — drops a physics-enabled cube into the scene that can be clicked/selected.
- **🦾 Execute Pick & Place** — runs an automated 5-step sequence:
  1. Open gripper
  2. Move to the selected cube (solves IK to the cube's position)
  3. Close gripper (grabs the cube; it becomes a physics child of the end effector)
  4. Move to the IK target marker (drop point)
  5. Open gripper (releases the cube back into the scene/physics)
  A status line reports progress at each step.
- **📋 View Calculation Steps** — opens a modal listing every logged iteration of the IK solve: the joint values at that iteration, the solve error, and the resulting end-effector homogeneous transform matrix (4×4), in robotics convention.

Requirements before running Pick & Place: a cube must be spawned and selected (click it), and an IK target must be placed by clicking the ground grid; otherwise the app alerts you.

The IK solver is a **CCD + DLS** (Cyclic Coordinate Descent with Damped Least Squares) approach, per the in-app labeling on the calculation-steps modal.

### 4.4 Analysis tab
Three tools, each opening a modal:

- **📐 DH Parameters** — computes and displays the **Denavit–Hartenberg table** for the current assembly (Link, Type, aᵢ link length, αᵢ link twist, dᵢ link offset, θᵢ joint angle), using a rigorous vector-based extraction from each joint's actual world axis — correct for arbitrary joint orientations, not just the six cardinal directions. Live values (current joint angle/extension) are shown alongside the symbolic/fixed values. A footer shows the current end-effector position, reach, and ZYX orientation.
- **🧩 Kinematics Equations** — a tabbed modal with:
  - **DH Matrices** — the numerical per-joint transformation matrices.
  - **Overall HTM** — the full homogeneous transform matrix from base to end effector (permuted into the app's robotics X-fwd/Y-lat/Z-up convention).
  - **Jacobian** — the 3×n positional Jacobian Jₚ, plus a **Yoshikawa manipulability index**.
  - **Geom. FK** — the forward-kinematics geometric equations.
- **🌐 Generate Workspace** — samples up to 12,000 random joint configurations (the sample count scales with DOF) via Monte Carlo, plots the reachable end-effector positions, and estimates the reachable **volume** using a voxel-grid method.

### 4.5 DH Frame Visualization
A **🎯 DH Frames** button floats over the bottom-right of the viewport in both Build and Simulate modes. Toggling it draws live coordinate frames at each joint's DH origin, updating every frame as the arm moves:
- **Blue arrow** — Z axis (the joint's own rotation/translation axis)
- **Red arrow** — X axis (common normal to the next joint's axis)
- **Green arrow** — Y axis (completes the right-handed frame)
- A white dot marks each frame's origin.

### 4.6 Viewport controls
- **Drag** — orbit the camera.
- **Scroll** — zoom.
- A legend in the bottom-left maps colors to part types (Revolute = blue circle, Prismatic = orange square, Link = purple, Gripper = green circle).

---

## 5. Sample Models

The header's **Samples ▾** menu (desktop) or the Parts page's "Sample Models" grid (mobile) can load four preset arms:

| Model | Description |
|---|---|
| **SCARA** | Two parallel revolute joints + vertical plunge + wrist roll |
| **Cartesian** | Three orthogonal linear (prismatic) stages |
| **Cylindrical** | Rotating waist + vertical lift + radial extension |
| **Stanford** | Classic 6-DOF textbook arm |

Loading a sample replaces the current assembly; if you have unsaved work, the app asks for confirmation and auto-saves your current design first.

---

## 6. Saving, Exporting, and Importing

The header's **Files ▾** menu (desktop) / the mobile Parts page's "Export / Import" section provides:

- **💾 Save to browser** — saves the current design to local browser storage. Saved designs appear in a **Saved Designs** list (in the Files menu and on the mobile Analysis page), each showing a name/metadata and a delete button; clicking a saved item loads it.
- **⬇ Export .cbl3d** — downloads the current design as a `.cbl3d` file (JSON) to disk.
- **⬆ Import .cbl3d** — loads a design from a `.cbl3d` file, or a legacy `.rbs` file, via a file picker.
- **🤖 Export ROS 2 Package** — prompts for a robot name, then generates and downloads a **`.zip`** containing a ready-to-build ROS 2 package:
  - `package.xml`
  - `CMakeLists.txt`
  - `README.md`
  - `urdf/<robot_name>.urdf`
  - `launch/display.launch.py`
  The URDF is generated by walking the same live Three.js scene graph the app builds internally (each joint pivot's actual world transform at the home pose), converting parent→child relative transforms into URDF `<origin xyz rpy>` entries, with the same axis-permutation convention used throughout the app. If the zip library (JSZip, loaded from a CDN) fails to load, the app falls back to downloading a plain `.urdf` file instead.

The app requires at least one joint before a ROS 2 export is allowed, and at least one part to export anything at all.

---

## 7. Digital Twin Bridge (Data Transport)

A **Digital Twin Bridge** panel (toggled via a floating button, badge shows **CONNECTED**/**DISCONNECTED**) streams live joint values from the simulator to a real robot (or receives feedback back), over four possible transports. It has five tabs:

### 7.1 Connect tab
- **Protocol** — choose one of:
  - **WebSocket** (default)
  - **HTTP REST**
  - **Serial (Web)** — uses the Web Serial API (Chrome/Edge only), for USB-connected boards like Arduino/ESP32.
  - **MQTT-WS** — MQTT over a WebSocket connection to a broker.
  Each protocol reveals its own connection fields (e.g. WebSocket URL, HTTP endpoint, MQTT broker URL and topic).
- **Send mode**:
  - **🔴 Stream (live)** — sends a packet automatically every time a joint changes, throttled to a maximum of 20 Hz (50 ms).
  - **✋ Manual only** — packets are sent only when you explicitly press Send.
- **Log** — a running, timestamped event log (capped at 60 lines) of connection and send activity.

### 7.2 Mapping tab
A table listing every joint with editable:
- **Channel/key** — the JSON key name sent for that joint (e.g. `j1`, `servo0`).
- **Scale** — a multiplier applied to the simulator value before sending (e.g. `57.3` to convert radians to degrees).
- **Inv** — inverts the sign of the output value.
Buttons: **↺ Auto-defaults** (resets mapping to sensible defaults) and **▶ Send now** (sends immediately using the current mapping).

### 7.3 Payload tab
- Shows the **last outgoing payload** (raw JSON) that was sent.
- A **Custom fields** text area lets you add extra JSON (e.g. `{"speed":50,"mode":"position"}`) that gets merged into every outgoing packet. Must be valid JSON.
- **📡 Send to robot** — manually sends a packet immediately.

### 7.4 Receive tab
- Shows the most recent **incoming data from the robot**, with a live streaming indicator when data is arriving continuously.
- Shows the **raw last message** received.
- A **"Sync simulator joints FROM robot feedback"** checkbox: when enabled, incoming values from the real robot drive the 3D model's joints, closing the digital-twin loop (robot → simulator).

### 7.5 Guide tab
In-app reference notes covering:
- **How it works** — every joint move (or animation) serializes all joint values into a JSON packet sent over the chosen transport; your robot's firmware reads that packet and drives its motors.
- **WebSocket** — run a small Node.js WebSocket server (`npm i ws && node bridge-server.js`); example packet: `{"t":1720000000,"joints":{"j1":45.2,"j2":-12.0},"gripper":0.8}`.
- **HTTP REST** — the bridge `POST`s the packet to `/joints` on your server on every change (stream mode) or on demand (manual Send).
- **Web Serial (USB)** — requires Chrome/Edge; connect to a COM port, and the bridge writes newline-terminated JSON to it — suited to Arduino/ESP32 over USB.
- **MQTT over WebSocket** — point at a broker's WS port (e.g. `ws://192.168.1.5:9001`); the bridge publishes to topic `robot/joints`. Requires a broker with WebSocket support (e.g. Mosquitto with a `9001` listener).
- **Receive / feedback** — your robot can send encoder angles/status back; enabling "Sync joints" mirrors those onto the 3-D model.
- **Mapping & Scale** — revolute joints output radians by default; set Scale to `57.3` to send degrees instead, and set the Channel key to match your firmware's expected field names.

---

## 8. Onboarding / Profile

On first visit, a **Welcome to CoboLab 3D** modal optionally asks for **Name**, **Email**, and **Organization**, described in-app as helping "keep you updated about the tool." This is entirely optional — you can press **Skip**. Your info (if given) can be reopened and edited any time via the **👤** button in the header. Data is tied to a randomly generated per-device identifier stored in the browser, not to a login account.

---

## 9. Mobile Interface

On narrow screens (≤768px), the toolbar and right panel are replaced by:
- A **bottom tab bar** with five tabs: **PARTS, CHAIN, CONTROL, FK, ANALYSIS**.
- A **panel above the tab bar** (capped at ~62% of the available height so the 3D viewport is never fully crowded out) that shows the content for whichever tab is selected — parts palette + base position, the assembly chain + inline property editor, joint sliders, live FK readout, or the Analysis tools (DH Parameters, Kinematics Equations, Workspace, Save Design, Saved Designs, Sample Models, Export/Import).
- The 3D viewport occupies roughly the top half of the screen, above the panel.

---

## 10. Keyboard Shortcuts

| Shortcut | Action |
|---|---|
| `Ctrl+Z` / `Cmd+Z` | Undo last part-chain change |

---

## 11. Quick Reference: Typical Workflow

1. **Build**: drag/click parts (joints, links, a gripper) onto the Assembly Chain; set each part's orientation, limits, length, etc. in the Property Panel; position the base if needed.
2. Check the **DOF** counter in the header to confirm the arm has the degrees of freedom you expect.
3. Click **Done — Simulate** (or the **SIMULATE** header button).
4. In **Control**, move sliders or hit **Random** to pose the arm; watch **FK Info** for the resulting end-effector pose.
5. If a gripper is attached, switch to **IK / Pick**, spawn a cube, click it, click the grid to set a drop target, and **Execute Pick & Place**.
6. Use **Analysis** to inspect the **DH table**, **kinematics equations**, or generate a **reachable workspace** plot.
7. **Save** the design to the browser, **export** it as `.cbl3d`, or **export a ROS 2 package** to use the arm in real ROS 2 tooling.
8. Optionally open the **Digital Twin Bridge**, connect over WebSocket/HTTP/Serial/MQTT, and stream live joint values to a real robot — or receive feedback back into the simulator.
