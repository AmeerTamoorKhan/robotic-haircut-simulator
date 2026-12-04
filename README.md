# Shear: Robotic Haircut Simulator

A browser simulator for closed-loop robotic haircutting. A clipper with a motorised guard, carried by either an overhead articulated arm or a ring gantry (5 or 6 DOF), cuts physically simulated strand hair to a target style. Everything around the cut is modelled too: coverage planning on the scalp, inverse kinematics and joint dynamics, force-regulated contact, head-motion tracking through a delayed sensor, and speed-and-separation safety.

It builds on the [Strand hair simulator](../strand-hair-simulator) (a sculpted head, about 840 simulated guide strands, and 40k rendered strands). It follows the CNC → mobile-robotics → learning framing of the IWMMA 2026 talk *Toward Intelligent Robotic Haircutting*.

It's a single HTML file using WebGL2, with no runtime dependencies. Open `index.html` to run it.

## How it works: see, compare, cut, repeat

Nothing about the haircut is hard-coded into the robot. It only knows the hair through its camera and the 3D model you choose:

1. **Pick a style.** The gallery shows 3D models of this same client with six finished haircuts, from very short to long: Buzz (12 mm), Skin fade (3 → 30 mm), Pixie, Mullet, Shag and Long layers (up to 90 mm). The client starts with 24 cm hair. Each model is made the way a stylist would make a reference: cut the simulated hair to the look and let it settle. The robot never sees how a model was made; it only scans the finished model.
2. **Scan.** A camera ring reconstructs the visible strands: the length of each strand (±2 % ± 0.6 mm) and its growth direction at the root (±6°). Long hair hides what lies beneath it, so dropouts grow with length, and missing strands are filled in from their scalp neighbours.
3. **Compare.** The per-strand error between scan and model is shown live as a 3D heat map on the hair: green matches, yellow to red is too long, blue is too short. The same map appears in the top view in the panel.
4. **Plan where it's too long, against the grain.** Strokes are streamlines traced *against* the measured growth direction, the way a barber pushes clippers. They follow the hair's flow around the parting and end where the flow splits. They're seeded only where the scan says the hair is still too long.
   - **Guard command:** for each strand, the model's length, plus 8 mm where the hair is still far too long (big removals cut noisily), minus a learned bias.
   - **Guard setting:** every strand under the 46 mm blade is cut to g + (its root's depth below the comb tip along the tool axis). Along each stroke the planner sets the guard g to the largest command over the comb's real footprint (blade width × teeth ahead), plus 2–2.5 mm for tracking and roll error. Because a strand keeps the lowest guard it sees in the teeth, this gives exactly its command whether the style gets longer or shorter along the stroke; only local extremes come out slightly long. That accounts for scalp curvature and for the tool tilt the robot can actually reach: a 5-DOF machine can't tilt sideways, and the planner knows it.
   - **Reach:** every sample is checked against the robot's reach and joint limits with the comb at its planned length.
   - **Floating comb near the ears and face:** where the comb tip may not touch the scalp, it floats up to 40 mm off it, at the smallest standoff that keeps the clipper at least d_stop + 14 mm from every keep-out zone. The hair rises through the teeth and is cut at guard + standoff, so long styles are finished right up to the ears. Only hair whose target is too short to float over (a fade's sideburns, for example) is left for manual finishing, and the finish message counts it.
   - **Against or with the grain:** when the teeth are pushed against the grain they lift the hair into the blade. Pushed with the grain they slide over it, catching about 3% of strands. The "Cut against the grain" toggle lets you watch the second case fail.
5. **Cut, then scan again.** After each pass the robot rescans and learns its cutting bias: how long cut strands really came out compared with the length its own kinematics predicted. Comparing against the prediction rather than the raw guard setting means effects already modelled, such as curvature under the blade, aren't mistaken for bias. Then it plans the next pass. Whether a strand still needs cutting is decided from the error averaged over its scalp neighbourhood: neighbours share their true error, so averaging 9 of them cuts the scan noise about threefold. The robot stops when no more than 3% of reachable strands are more than 2.5 mm too long, or when a pass reduces that count by less than 25% (what's left is scan noise, not hair). Strands it can't reach safely, even with the comb floating, are left for manual detailing.

## Safety and the client

- **Mishaps.** A press firmer than 5 N (a clipper guard normally rests at 1–3 N), the tool touching the ear, eye or face region, or the arm touching the client counts as a mishap. The client frowns, squints and flushes, says "Ouch!", and pulls away. The robot backs off and redoes the last 15 mm. A counter in the corner keeps score.
- **Whole-clipper contact model.** Contact isn't measured at one point. The comb tip bar, the comb's sides along its full length, the blade head and the body are all sampled against the head and shoulders. Only the comb tip may touch the scalp; the force is taken from its deepest point. Any other part of the clipper touching the client is a mishap and a protective stop. The panel shows the deepest scalp press and whether the body ever touched (in testing: at most 3.9 mm press, body never).
- **Approach-speed cap.** Within 30 mm of the client the tool may close the distance toward it at no more than 18 mm/s, however far the target jumps (a resume, a new stroke, a head-estimate correction). Sideways and outward corrections are not limited, so the tool can always get out of the way. The final 25 mm of every approach is flown at 12 mm/s.
- **Protective stops.** Speed-and-separation monitoring slows the robot near the keep-out zones. It latches a protective stop on a keep-out breach, on force above F_max (default 4 N, below the 5 N mishap level), on arm contact or on clipper-body contact. A stop never freezes against the client: the tool retreats 36 mm along its own axis from where it actually is, then holds clear while tracking the head. The stop needs a manual Resume.
- **Motion lookahead.** Before every servo step, the controller predicts the arm's pose 60 ms ahead. If any link or the clipper body would get within 10 mm of the client (and closer than now), it holds still, whatever the IK is chasing.
- **Never twice.** If a second mishap happens on the same stroke, the robot abandons that stroke and leaves the area for manual finishing instead of trying again.
- **Steady arm.** The head estimate is smoothed at about 5 Hz near the scalp and about 0.25 Hz when the tool is away, so the arm follows the client's sway only where it matters and never twitches with the 30 Hz camera updates. The panel shows the arm's vibration (tool motion above 3 Hz).

## Physics and control models

**Hair.** Dynamic Follow-The-Leader strands (Müller et al. 2012), with shape matching, a voxel grid for hair–hair interaction and SDF collisions (see the parent project).

- **Stiffness after a cut:** a cantilevered hair deflects by δ/L = ρgA·L³ / (8EI), about 1000·L³ with L in metres, E ≈ 4 GPa and r ≈ 40 µm. Short hair therefore stands up while long hair droops. A cut strand's rest shape blends a straight shaft out of the follicle (55° from the skin normal, leaning with the grain) with its current drape, weighted by w = 1 / (1 + 4·δ/L). It also gets extra shape-matching stiffness 0.9 / (1 + 6000·L³).
- **Clippings:** the cut-off tail falls as small strands with gravity and linear drag (terminal speed about 0.5 m/s). They collide with the head and shoulders and come to rest.

**Comb-and-cut head (lift-and-cut).** A clipper blade behind a motorised telescoping comb (1–100 mm, 25 mm/s). The comb teeth lift hair along the tool axis, and the blade sits a distance g (the comb length) beyond the comb tip. Hair is caught in the comb teeth ahead of the blade (7 mm deep) and is cut by the blade at the comb height. A strand whose root lies under the 46 mm blade ends at the lowest comb setting it sees while in the teeth:

  L = g + a_z + δ

- a_z is the depth of the root below the guard tip along the tool axis.
- δ is the scalp compression under the guard, since roots move with the tissue.

Because of this, the effects below come straight out of the geometry:

- **Scalp curvature under the blade:** the strands at the blade's ends are cut about 2 mm longer.
- **Tilt:** one side of the cut comes out longer than the other.
- **A floating guard:** the hair is cut long.
- **Lowering the guard while hovering over longer hair:** the hair is cut short. The controller only lets the guard shorten while cutting, or once the tool is at least 48 mm clear of the scalp.

The cut error is σ = (0.3 + 1.5·min(1, removal / 22 mm))·(1 + max(0, v − 60 mm/s) / 60) mm, which is why hair that is still far too long gets an extra 8 mm of guard first.

**Robots** (generic revolute/prismatic chains):

| | Joints | 5-DOF variant |
|---|---|---|
| Overhead arm | Base yaw, shoulder, elbow, wrist pitch, wrist tilt, blade roll (0.38 m + 0.37 m links) | No wrist tilt |
| Ring gantry | Ring θ (continuous, 0.35 m radius), vertical carriage and radial slide (190 mm/s), pitch, tilt, blade roll | No tilt |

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

**Speed and separation.**
- **Speed and separation:** v = v_max·clip((d − d_stop)/(d_slow − d_stop), 0, 1), measured on the proximity distance from the clipper to the keep-out zones.
- **Latched protective stops:** triggered by d < d_stop, F > F_max, a robot link touching the head or body, or any part of the clipper other than the comb tip touching the client. They need a manual Resume.

## Metrics

- **Heat map:** on the hair in 3D, and as a top view of the scalp in the panel where each dot is one strand. The colours show the robot's belief: its last scan, updated as the clipper passes. Arrows show the direction of each planned stroke.
- **What the robot sees:** passes so far, strands still too long, error against the model from the scan, and its learned cutting bias.
- **What is really there:** the true error, the share of strands within ±2.5 mm and the over-cut count, taken from the simulation's ground truth.
- **Robot:** tracking RMS (total and along the normal), arm vibration, blade tilt, contact force, guard length, keep-out distance and head-estimate error.
- **Events:** mishaps (shown in the corner badge), flinch retracts and protective stops.

## Controls

- **Mouse:** drag to orbit, right-drag or shift-drag to move the client's head (push it into the clipper to see a mishap), ctrl-drag to turn it, scroll to zoom.
- **Locked during a haircut:** the style, robot and overlap. **Cut again** rescans and continues, for example after you pick a shorter style. **New client** starts over with fresh hair.

## Build and deploy

- **Source:** `index.html` is the readable source.
- **Build:** `npm run build` writes the served site to `dist/`, with the script minified and obfuscated.
- **Cloudflare Workers Builds:** set the build command to `npm run build` and the deploy command to `npx wrangler deploy` (configured in `wrangler.jsonc`).
