# Shear: Robotic Haircut Simulator

A browser simulator for robotic haircutting. A clipper with a motorised guard, carried by either an overhead articulated arm or a ring gantry (5 or 6 DOF), cuts physically simulated strand hair to a target style. Everything around the cut is modelled too: coverage planning on the scalp, inverse kinematics and joint dynamics, force-regulated contact, head-motion tracking through a delayed sensor, and speed-and-separation safety.

It builds on the [Strand hair simulator](../strand-hair-simulator) (a sculpted head, about 840 simulated guide strands, and 40k rendered strands). It follows the CNC → mobile-robotics → learning framing of the IWMMA 2026 talk *Toward Intelligent Robotic Haircutting*.

It's a single HTML file using WebGL2, with no runtime dependencies. Open `index.html` to run it.

## Pipeline (the CNC analogy)

| CNC stage | Here |
|---|---|
| CAD: the part | Style spec: a target length field L\*(θ, φ) on the scalp (Buzz, Crew, Fade, Undercut) |
| CAM: toolpaths | Coverage planner: meridian, raster (boustrophedon) or contour strokes on the scalp manifold, with keep-out trimming and a guard speed profile |
| CNC: execution | Robot: resolved-rate inverse kinematics, then rate- and acceleration-limited joint servos, then the clipper |
| Fixturing | Replaced by online head-pose estimation with latency compensation |
| Metrology | Per-strand length error, coverage, over-cut count, tracking error, contact force and safety events |

## Models

**Hair.** Dynamic Follow-The-Leader strands (Müller et al. 2012), with shape matching, a voxel grid for hair–hair interaction and SDF collisions (see the parent project).

- **Stiffness after a cut:** a cantilevered hair deflects by δ/L = ρgA·L³ / (8EI), about 1000·L³ with L in metres, E ≈ 4 GPa and r ≈ 40 µm. Short hair therefore stands up while long hair droops. A cut strand gets a straight rest shape along its follicle (55° from the skin normal, leaning with the grain) and extra shape-matching stiffness 0.9 / (1 + 6000·L³).
- **Clippings:** the cut-off tail falls as small strands with gravity and linear drag (terminal speed about 0.5 m/s). They collide with the head and shoulders and come to rest.

**Clipper (lift-and-cut).** The guard teeth comb hair up along the tool axis, and the blade sits a distance g (the guard length) beyond the guard tip. A strand whose root lies under the 46 mm blade is cut when the blade line reaches it, to

  L = g + a_z + δ

- a_z is the depth of the root below the guard tip along the tool axis.
- δ is the scalp compression under the guard, since roots move with the tissue.

Because of this, the effects below come straight out of the geometry:

- **Scalp curvature under the blade:** the strands at the blade's ends are cut about 2 mm longer.
- **Tilt:** one side of the cut comes out longer than the other.
- **A floating guard:** the hair is cut long.
- **Lowering the guard while hovering over longer hair:** the hair is cut short. The controller only lets the guard shorten while cutting, or once the tool is at least 48 mm clear of the scalp.

The cut error is σ = (0.3 + 1.5·min(1, removal / 22 mm))·(1 + max(0, v − 60 mm/s) / 60) mm, and this noise is why a roughing pass (L\* + 8 mm) comes first. The comb catches hair with probability 0.55–1, highest when moving against the grain.

**Planner.**
- **Stroke spacing:** w·(1 − overlap).
- **Guard setting:** for each sample, the guard is the longest target under the whole blade, which enforces the no-over-cutting constraint L ≥ L\* − ε. Overlapping strokes trim the rest.
- **Speed:** limited so that the guard actuator (20 mm/s) can keep up with dL\*/ds.
- **Keep-out:** strokes are trimmed wherever the blade or body would come within d_stop + 14 mm of the eyes, ears or face. Strands that no stroke reaches are marked for manual detailing.
- **Transits:** at a 54 mm standoff, travelling round the head in (θ, φ) and staying above the hairline. Each transit goes round the side that keeps the base axis inside its working window, since q₁ ≈ φ − π/2.

**Robots** (generic revolute/prismatic chains):

| | Joints | 5-DOF variant |
|---|---|---|
| Overhead arm | Base yaw, shoulder, elbow, wrist pitch, wrist tilt, blade roll (0.34 m + 0.32 m links) | No wrist tilt |
| Ring gantry | Ring θ (continuous), vertical carriage, radial slide, pitch, tilt, blade roll | No tilt |

In both robots the first axis is vertical through the head, so a meridian stroke lies in one arm plane. That's why 5 DOF (3 translation, 2 rotation) is enough for clipper work.

**IK.** Weighted damped least squares:

  (JᵀWJ + λ²I)·q̇ = JᵀW·(ẋ_ff + K·e)

- For 5 DOF, orientation is weighted below position.
- A posture term makes the first axis follow the tool's azimuth.
- Joint rates are scaled uniformly into the velocity limits and then acceleration-limited.

**Contact.** The scalp force is F = K·δ + D·δ̇, with K = 0.8 N/mm. An admittance loop on the scalp normal regulates F to F_d. If F exceeds F_max, the robot makes a protective stop.

**Head motion and sensing.**
- **Client motion:** postural sway modelled as an Ornstein–Uhlenbeck process smoothed by a second-order filter at about 0.4 Hz, plus optional flinches.
- **Camera pose:** measured at 30 Hz with a configurable latency and noise of 0.5 mm / 0.2°.
- **Prediction:** a constant-velocity Kalman filter per pose coordinate predicts across the latency.
- **IMU fusion:** a head-worn gyro, with 0.3°/s noise and a wandering bias, is integrated from the camera timestamp to now to bridge the latency for rotation. Camera noise makes a velocity-only prediction nearly useless, and the gyro fixes that. At 8 mm sway and 200 ms latency, head-pose error at the crown falls from 3.2 mm (no compensation) to 2.1 mm, and to 1.3 mm at the default settings.
- **Flinch response:** when the innovation exceeds 4 mm or 3°, the robot retracts, waits, then re-approaches and redoes the last 15 mm.

**Safety.**
- **Speed and separation:** v = v_max·clip((d − d_stop)/(d_slow − d_stop), 0, 1), measured on the proximity distance from the clipper to the keep-out zones.
- **Latched protective stops:** triggered by d < d_stop, F > F_max, or a robot link touching the head or body. They need a manual Resume.

## Metrics

- **Length map:** a top view of the scalp where each dot is one simulated strand. Green means within ±2 mm, yellow long, blue uncut, red over-cut, and grey left for manual finishing.
- **Length figures:** coverage of the current pass, the share of strands within ±2 mm, length RMS over cut strands, over-cut count, and the ratio of visible to cut length.
- **Tracking:** tracking RMS and maximum (total and along the normal), and blade tilt error.
- **Contact and estimation:** contact force, head-estimate error and pose innovation.
- **Events:** flinch retracts and protective stops.

## Controls

- **Mouse:** drag to orbit, right-drag or shift-drag to move the client's head, ctrl-drag to turn it, scroll to zoom.
- **Robot, style, pattern and overlap:** locked during a run. Press **New client** to start over.

## Build and deploy

- **Source:** `index.html` is the readable source.
- **Build:** `npm run build` writes the served site to `dist/`, with the script minified and obfuscated.
- **Cloudflare Workers Builds:** set the build command to `npm run build` and the deploy command to `npx wrangler deploy` (configured in `wrangler.jsonc`).
