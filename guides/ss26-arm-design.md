---
layout: handbook
lang: en
translation_key: ss26-arm-design
title: Arm design (SS 2026)
nav_title: "Arm design"
summary: How the five-axis arm was laid out, sized and built in the summer-semester course project. Boundary conditions, kinematic choice, link lengths, actuators, belt drives, printed structure, homing and the MATLAB verification.
section: Project
subgroup: archive
math: true
nav_order: 23
permalink: /guides/ss26-arm-design/
---

<ul class="chapter-map">
<li><strong>Source</strong>Course report, section 4.1 (pp. 7–25), and the mid-term presentation, Part A. <a href="../semester-one/">Read the illustrated report</a></li>
<li><strong>Scope</strong>The robot arm only. The tool changer, tool rack and lift column are in the full report.</li>
<li><strong>Design owner</strong>Peiyu Wang (arm structure, actuation, simulation)</li>
<li><strong>Today</strong>The same arm runs the work of WS 2026/27; see <a href="#then-and-now">section 10</a>.</li>
</ul>

The arm was designed for one product: a compact assistant mounted inside the draft intake of an E.G.O. induction stove, able to stir and flip on the cooktop and to fold away when it is not needed. Almost every decision below follows from three requirements that pull against each other: reach the whole cooktop, fold into a slot 80 mm wide, and be built from 3D-printed parts on a student budget.

## 1. Boundary conditions
{: #boundary}

| Side | Requirement | Geometry used |
| --- | --- | --- |
| Task (FR-1.1, 2.3) | stir and flip on the cooktop; hold tools and cookware above it | ∅280 mm pan, ∅220 mm pot, ∅240 mm plate |
| Reach (FR-3.4) | cover the whole cooktop from one central mount | 640 × 340 mm panel, four zones centred at (±240, ±88) mm |
| Packaging (FR-5.1, 5.5) | fold into the draft-intake slot when stowed | 80 × 300 mm slot |
{: .notation}

Packaging sets an upper bound on the link lengths, reach sets a lower bound, and together they leave a narrow band. Packaging is the most severe of the three.

<figure class="tfig narrow">
<img src="{{ '/assets/ss26/arm-stove-slot.jpg' | relative_url }}" alt="Top view of the stove with the 80 by 300 mm draft-intake slot, the 780 mm stove width and the distances to the mounting point.">
<figcaption><b>Figure 1.</b> Stove geometry and mounting point (report Fig. 2). The draft-intake slot defines the stowed envelope; the four heating zones define the working area.</figcaption>
</figure>

## 2. Kinematic configuration
{: #configuration}

**Serial all-revolute, not SCARA.** A SCARA arm would carry its vertical axis on a self-locking lead screw, so none of its first three joints would fight gravity. The price is that the whole overturning moment lands on one rotary support, which in a printed structure needs a large deep-groove plus thrust bearing pair at least, or a cross-roller bearing beyond the budget. A serial arm carries the load mainly as bending along the links, which suits printed parts better. The weak element of this project is the structure, not the actuation; that sentence recurs in every later decision.

**Five axes, not six.** Starting from a 6R arm, the wrist deviation (yaw) was removed:

1. *Function.* Stirring needs planar position, height, tool pitch and roll; flipping uses a roll flick plus a pitch scoop. Neither uses yaw, and with a vertical stirring tool yaw is degenerate.
2. *Packaging.* A sixth actuator adds a full module length at the distal end, exactly where the quick-change connector needs its axial reserve, and would break the stowing requirement for an unused degree of freedom.
3. *Budget.* One actuator fewer frees money for the other subsystems.

Choosing "6R minus one" keeps an upgrade path: replacing the last two axes by a three-axis wrist turns the arm into a general six-axis manipulator, which is the plan for WS 2026/27. What the missing axis costs in IK terms is worked out in [Inverse kinematics, section 2](../inverse-kinematics/#counting).

The joints are J1 base yaw, J2 shoulder pitch, J3 elbow pitch, J4 wrist pitch and J5 wrist roll; J2–J4 are parallel. The design model used standard DH parameters:

| i | Joint | $$d_i$$ (mm) | $$a_i$$ (mm) | $$\alpha_i$$ | Design limits |
| --- | --- | --- | --- | --- | --- |
| 1 | J1 base yaw | 0 | 0 | +90° | 0° … 330° |
| 2 | J2 shoulder pitch | 0 | 235 ($$L_2$$) | 0° | 30° … 165° |
| 3 | J3 elbow pitch | 0 | 170 ($$L_3$$) | 0° | −165° … 0° |
| 4 | J4 wrist pitch | 0 | 75 ($$L_t$$) | +90° | −170° … 170° |
| 5 | J5 wrist roll | 0 | 0 | 0° | −60° … 270° |
{: .notation}

The shoulder centre is 36 mm above the countertop and the wrist forward reach $$L_t$$ includes the tool interface. The URDF exported later from CAD uses different frames and zero pose (upper arm 0.240 m, forearm 0.180 m, link5 origin 0.035 m beyond J4, zero at the folded pose); the handbook's tutorials use the URDF values.

<figure class="tfig narrow">
<img src="{{ '/assets/ss26/arm-joint-frames.jpg' | relative_url }}" alt="Rendering of the arm with the five joint axes J1 to J5 marked in colour.">
<figcaption><b>Figure 2.</b> Joint frames and degrees of freedom (report Fig. 3).</figcaption>
</figure>

## 3. Link lengths from a chain of constraints
{: #links}

The lengths are not the result of an optimiser but of five constraints applied in turn:

1. **The stowed pose must be shorter than the slot.** "Upper arm laid back, forearm folded on it, wrist flat" must project to less than 300 mm, and J1's rotating volume adds at least 45 mm. This is the upper bound.
2. **The wrist and tool section eat into the forearm's margin,** so the forearm must be a little shorter than the upper arm.
3. **The stretched arm must reach the far corner of the cooktop.** This is the lower bound.
4. **Within the band, make the upper arm just long enough and the forearm as long as constraint 2 allows.** Any other split wastes space on one side.
5. **The lay-back angle of the stowed upper arm fixes its length;** a steeper angle needs a deeper slot.

This gave $$L_2 = 235$$ mm, $$L_3 = 170$$ mm and $$L_t = 75$$ mm, checked as follows:

- **Stowed** ($$\mathbf q = (0°, 165°, -150°, -25°, 0°)$$): horizontal span 238 mm, 283 mm including J1's volume, so 17 mm margin to the 300 mm slot; highest point 141 mm above the countertop.
- **Reach:** $$L_2 + L_3 + L_t = 480$$ mm. The cooktop half-diagonal is 362 mm (118 mm margin); the far rim of the pan at (240, 88) mm is 396 mm from the base (84 mm margin).

<figure class="tfig narrow">
<img src="{{ '/assets/ss26/arm-stowed-extended.jpg' | relative_url }}" alt="Drawing of the stowed arm with an overall length of 291.22 mm, height 219.5 mm and width 79.5 mm, next to its end view.">
<figcaption><b>Figure 3.</b> Stowed pose with the slot dimensions (report Fig. 4). The as-built stowed width is 79.5 mm.</figcaption>
</figure>

The model places the base at the cooktop centre; the real mount is offset towards the back. A sensitivity check over the offset $$\delta$$, using the horizontal reach at working height $$\sqrt{480^2 - (z-36)^2}$$, showed that the binding target is the far pan rim and that the conclusions hold up to $$\delta \approx 130$$ mm at the stirring height $$z = 160$$ mm:

| Offset δ (mm) | To corner | To pan rim | Margin at z = 160 | Margin at z = 0 |
| --- | --- | --- | --- | --- |
| 0 | 362 | 396 | +68 | +83 |
| 50 | 388 | 417 | +47 | +62 |
| 100 | 419 | 445 | +19 | +34 |
| 150 | 453 | 478 | −14 | +1 |
{: .notation}

The arm itself fits the slot. The stowing requirement FR-5.5 was nevertheless not met: the specified RealSense D405 (42 mm wide) was replaced by a D435 for budget reasons, and the D435 alone is wider than 80 mm.

## 4. Actuators
{: #actuators}

Because of the institute's cooperation with MAB Robotics, the choice was limited to MAB's catalogue, and within it to the planetary MA-p series:

| | MA-p-40-10 | MA-p-45-10 | MA-p-45-36 |
| --- | --- | --- | --- |
| Ratio | 10:1 | 10:1 | 36:1 |
| Mass | 0.17 kg | 0.25 kg | 0.34 kg |
| Size | ∅53 × 35.9 mm | ∅53 × 41.9 mm | ∅55 × 54.4 mm |
| Torque, rated / peak | 1.3 / 4.1 N·m | 2.5 / 7 N·m | 8 / 24 N·m |
| Max. output speed at 48 V | 700 rpm | 300 rpm | 80 rpm |
| Common | 12–48 V, backlash 0.3°, 14-bit absolute encoder on the motor side, MD drive with CAN-FD | | |
{: .notation}

<figure class="tfig">
<img src="{{ '/assets/ss26/arm-actuators.jpg' | relative_url }}" alt="Three MAB MA-p actuators side by side: the 45-36, the 45-10 and the 40-10.">
<figcaption><b>Figure 4.</b> The three candidate actuators: (a) MA-p-45-36, (b) MA-p-45-10, (c) MA-p-40-10 (report Fig. 6).</figcaption>
</figure>

J2 and J3 carry the arm against gravity continuously and got the 45-36. J4 has a milder duty (45-10), J5 rolls without a gravity load (40-10). Two decisions were then made conservatively: J3 kept the 45-36 although the inverse dynamics allowed a 45-10, because the lab supply might only give 24 V and published figures might be optimistic; J1 was raised to the 45-36 because, without a wrist yaw, all planar positioning depends on J1 and it accelerates often. Total actuator mass: $$3\times0.34 + 0.25 + 0.17 = 1.44$$ kg. A spare 45-10 was bought as a J5 upgrade path; it was later used to replace a faulty J4 unit.

**One encoder, on the motor side.** "Absolute" applies to one motor revolution. Behind a 36:1 gearbox the joint position is unambiguous over only 10° (36° for 10:1), so the joint position is lost at every power-down. This electrical fact became a mechanical requirement: a repeatable, gravity-defined homing pose (section 8). It also means repeatability is limited by the 0.3° backlash, about 490 times the joint-side encoder resolution on the 36:1 units, not by the encoder.

**A reverse constraint.** The motor body fills most of the 80 mm slot width, leaving about 20 mm per side. An asymmetric "motor on one side, link on the other" layout is impossible; the arm is mirror-symmetric, which allows a second bearing on the far side of each motor output.

## 5. Belt drives at J1 and J4
{: #belts}

**J1: a belt for a hollow cable path.** A direct-drive motor has no hollow shaft, so cables crossing J1 would have to be coiled around the joint. Offsetting the motor and driving the yaw axis by a belt opens a ∅16 mm channel through the pulley and lowers the stack height. The 1:1 ratio avoids any scaling between joint and motor angle.

**J4: a belt for low distal inertia.** The J4 motor sits at the proximal end of the forearm and drives the wrist through a belt, so less mass hangs far out and J2/J3 see less reflected inertia.

| | J1 | J4 |
| --- | --- | --- |
| Profile | HTD-5M, 9 mm | HTD-3M, 9 mm |
| Reason | higher power | lower power |
| Tensioning | printed toothed idler from inside (no room outside) | flat idler on the belt back |
| Centre distance | 95 mm, set by the two idlers | — |
{: .notation}

GT2 was rejected because its fine teeth skip under overload. With only a motor-side encoder, a skipped tooth would silently break the relation between joint and encoder; the drive was therefore sized to avoid slip rather than to save volume.

<figure class="tfig">
<img src="{{ '/assets/ss26/arm-j4-belt.jpg' | relative_url }}" alt="J4 belt drive: overall view, a section through the drive and a side view.">
<figcaption><b>Figure 5.</b> J4 belt drive: (a) arrangement, (b) section, (c) side view (report Fig. 7).</figcaption>
</figure>

<figure class="tfig">
<img src="{{ '/assets/ss26/arm-j1-belt.jpg' | relative_url }}" alt="J1 belt drive: a section with the offset motor and bearings, and a view from below with two pulleys, the idlers and the central cable channel.">
<figcaption><b>Figure 6.</b> J1 belt drive: (a) section, (b) view from below with the idlers and the hollow channel at the pulley centre (report Fig. 8).</figcaption>
</figure>

Unverified at the end of the course: whether belt elasticity lowers the control bandwidth enough to matter. J1's measured positioning error showed that the belt dominates its accuracy: about 2° with wrong tension, below 1° after re-tensioning (estimated from the tool position, not instrumented).

## 6. Printed structure
{: #structure}

**Bearings.** At full extension the whole arm's weight acts on J1 as an overturning moment. Instead of a slewing bearing, two standard bearings are separated axially:

| Location | Bearing | Carries |
| --- | --- | --- |
| J1 | 6808ZZ deep-groove, ∅40 × 52 × 7 | radial load, concentricity |
| J1 | AXK5070 needle thrust cage, ∅50 × 70 × 4, running directly on printed faces | axial load; with the 6808, the overturning moment |
| J2 / J3 output, far side | 6704 deep-groove, ∅20 × 27 × 4 | second support of the output shaft |
{: .notation}

**Metal only where printing cannot deliver.** The far-side bearing seats need bore accuracy and local stiffness that a printed part cannot give, so two CNC-machined 6061 flange shafts carry them, pressed in lightly and held by six M2 × 6 countersunk screws. Heat-set inserts take the screw loads in printed parts.

<figure class="tfig">
<img src="{{ '/assets/ss26/arm-metal-inserts.jpg' | relative_url }}" alt="A machined aluminium flange shaft held next to a printed link, and brass heat-set inserts in a printed part.">
<figcaption><b>Figure 7.</b> (a) CNC-machined 6061 flange shaft, (b) heat-set inserts in a printed part (report Fig. 5).</figcaption>
</figure>

**Splitting parts for printing.** Where accuracy-critical bores lie on perpendicular faces, one print orientation cannot serve both. Link 1 is split into a base plate and two side walls, each printed with its bores flat on the bed. The motor flange's hole pattern locates the three pieces, so the most accurate purchased part is the assembly datum and no dowel pins are needed.

<figure class="tfig">
<img src="{{ '/assets/ss26/arm-part-split.jpg' | relative_url }}" alt="Link 1 split in CAD, the pieces laid out for printing, and the reassembled part in a hand.">
<figcaption><b>Figure 8.</b> Splitting Link 1: (a) split in CAD, (b) build orientation, (c) reassembled part (report Fig. 9).</figcaption>
</figure>

**Bent links for folding clearance.** The kinematic lengths are axis-to-axis lines, but both links bend near the elbow. Straight bars would collide at J3 long before the −165° fold the stowed pose needs. The released space also holds the J3 motor and the J4 motor and pulley close to their axes.

<figure class="tfig narrow">
<img src="{{ '/assets/ss26/arm-link-geometry.jpg' | relative_url }}" alt="Side view of the arm with straight axis-to-axis lines and the bent outlines of upper arm and forearm.">
<figcaption><b>Figure 9.</b> Physical link outlines against the kinematic axis lines (report Fig. 10).</figcaption>
</figure>

**One TPU part, three functions.** A 5 mm TPU layer on the upper arm (1) cushions the forearm when it drops onto the upper arm at every power-down, which protects the zero reference from wear; (2) is the arm's only passive collision protection; (3) covers the cable groove and clamps the cables without ties. The harness runs from the ∅16 mm J1 channel into that groove and on to the distal joints, with no coiled segment anywhere.

<figure class="tfig">
<img src="{{ '/assets/ss26/arm-cable-tpu.jpg' | relative_url }}" alt="Cable route drawn through the arm with arrows, and the white TPU part being printed.">
<figcaption><b>Figure 10.</b> (a) Cable route through the arm, (b) printing the TPU layer (report Fig. 11).</figcaption>
</figure>

## 7. Materials and print settings
{: #materials}

At this scale the links rarely approach their failure load; what matters is stiffness under a long static load next to warm motors. PETG (better heat resistance) is used for the main structure and parts near motors; PLA (stiffer) where heat is no concern; TPU for the buffer layer. PC and ABS need an enclosed heated chamber, which the open-frame Bambu Lab A1 does not have.

Structural parts use 5 walls and 25 % infill: the shell carries bending, the infill supports the shell. Truss-like cut-outs were added, with an honest caveat: inside a low-infill print a CAD cavity removes little material and adds perimeter walls, so the saving is smaller than the volume suggests. Neither the walls/infill choice nor the cut-outs were tested against specimens, and the parts were not weighed.

<figure class="tfig narrow">
<img src="{{ '/assets/ss26/arm-materials.jpg' | relative_url }}" alt="Scatter plot of flexural modulus against heat deflection temperature for PC, PLA, PETG, ABS, PA11 and TPU.">
<figcaption><b>Figure 11.</b> Candidate filaments, stiffness against heat deflection temperature (report Fig. 12).</figcaption>
</figure>

<figure class="tfig">
<img src="{{ '/assets/ss26/arm-lightweight.jpg' | relative_url }}" alt="A link with truss-like cut-outs, and a slicer view showing five walls and sparse infill.">
<figcaption><b>Figure 12.</b> (a) Truss-like cut-outs, (b) five walls and 25 % infill in the slicer (report Fig. 13).</figcaption>
</figure>

## 8. A homing pose defined by gravity
{: #homing}

Since the joint position is lost at power-down (section 4), the arm must find a zero by itself. After power-down it falls into one pose: the forearm rests on the upper arm, the upper arm on the J1 motor cover, and a mating feature on that cover also locks J1's rotation. Lifting J2 slightly releases it.

| Joint | Zero defined by | Status |
| --- | --- | --- |
| J1 | upper arm seated in the cover's mating feature | stable |
| J2 | gravity, upper arm on the cover | stable |
| J3 | gravity, forearm on the upper arm | stable |
| J4 | end stop, designed too short | lifts under tool and camera mass; checked and supported by hand |
| J5 | nothing (axis unrelated to gravity) | turned back to zero before shutdown, by procedure |
{: .notation}

The software side is a single step: write the current pose as zero at start-up. The zero is therefore only as good as the mechanical settling, and software cannot detect a wrong one. In the course tests no position was lost and no belt slip was seen.

<figure class="tfig">
<img src="{{ '/assets/ss26/arm-homing.jpg' | relative_url }}" alt="Close-up of the mating feature on the J1 motor cover, and the arm in its folded homing pose.">
<figcaption><b>Figure 13.</b> (a) Mating feature on the motor cover, (b) the complete homing pose (report Fig. 14).</figcaption>
</figure>

## 9. Verification in MATLAB
{: #verification}

Two models in Peter Corke's Robotics Toolbox checked the design before manufacturing.

**Kinematics and workspace.** A 5-DoF `SerialLink` on the DH table, drawn together with the cooktop, pan, pot, plate, back wall and tool rack. A 50 mm stirring circle 160 mm above the pot was solved with position-only IK (mask `[1 1 1 0 0 0]`) without hitting limits or singularities. The workspace cloud used 15 000 random joint samples thinned by 18 mm voxels, because raw joint-space samples crowd the centre and make the edges look sparse.

<figure class="tfig">
<img src="{{ '/assets/ss26/arm-matlab-workspace.jpg' | relative_url }}" alt="MATLAB app with the arm model above the cooktop scene and joint sliders, and a blue point cloud of the workspace over the stove.">
<figcaption><b>Figure 14.</b> (a) Model and scene, (b) workspace after voxel equalisation (report Fig. 16).</figcaption>
</figure>

**Inverse dynamics.** Links were approximated by blocks, a cylinder, a rod and a disc (the 0.3 kg steak payload), with each motor lumped into the link it sits on. Total model mass 2.79 kg, a deliberately heavy estimate (equivalent density near solid ABS, while the parts are 25 % infill). A quintic-interpolated cycle home → plate pick → home → pan place → J5 flip 180° → flip back → home put the gravity peaks of J2/J3 and the J5 roll impulse on one trajectory. All joints stayed within the actuator torques.

<figure class="tfig">
<img src="{{ '/assets/ss26/arm-inverse-dynamics.jpg' | relative_url }}" alt="3D plot of the validation trajectory over the kitchen scene, and three stacked plots of joint positions, velocities and inverse-dynamics torques.">
<figcaption><b>Figure 15.</b> (a) Verification trajectory, (b) joint positions, velocities and torques (report Fig. 17).</figcaption>
</figure>

The stated simplifications matter for reading the result. Friction, rotor inertia and gear ratio were set to zero/unity, because no reliable values existed and the slow cycle is gravity-dominated. Speed was the real problem: the 0.1 s flip needs 562 rpm at J5, 80 % of the 48 V no-load limit and 161 % of the roughly 350 rpm available at the 24 V actually used. The flip had to be re-planned to about 0.3 s.

| Joint | Peak speed | Limit 48 V | Use | Limit 24 V | Use |
| --- | --- | --- | --- | --- | --- |
| J1 | 11.3 rpm | 80 rpm | 14 % | 40 rpm | 28 % |
| J2 | 6.4 rpm | 80 rpm | 8 % | 40 rpm | 16 % |
| J3 | 3.2 rpm | 80 rpm | 4 % | 40 rpm | 8 % |
| J4 | 0.5 rpm | 300 rpm | 0 % | 150 rpm | 0 % |
| J5 (flip) | 562 rpm | 700 rpm | 80 % | 350 rpm | 161 % |
{: .notation}

<figure class="tfig">
<img src="{{ '/assets/ss26/arm-assembly.jpg' | relative_url }}" alt="Printed black parts laid out on a table, the arm being assembled on a workbench with tools and screws, and the finished arm standing on its base.">
<figcaption><b>Figure 16.</b> From printed parts to the assembled arm (report Fig. 15).</figcaption>
</figure>

## 10. Then and now
{: #then-and-now}

The design was a reasoned configuration, not an optimum: no objective such as manipulability or stiffness was optimised, and the 84–118 mm reach margin is the headroom a future revision can trade for a smaller stowed envelope. What the course left open, and what has happened since:

| Open at the end of SS 2026 | Status in WS 2026/27 |
| --- | --- |
| Friction omitted from the inverse dynamics; stiction seen on the real joints | Identified by constant-speed sweeps: Coulomb friction J1 0.51, J2 0.91, J3 0.41, J4 0.08 N·m ([Gravity and friction compensation](../gravity-friction/#identification)) |
| Gravity handled by the drives' integral term | Model-based gravity feedforward in impedance mode; the URDF needed an extra 0.4 kg on the forearm ([report](../gravity-report/)) |
| Belt bandwidth cost unmeasured | still open |
| J4 end stop too short; J5 zero by procedure | still open; to be fixed in the six-axis revision |
| Stowing blocked by the D435 camera width | removal of the lift column and stowing from the stack decided (Nov 2026) |
| Five axes by design | six-axis rebuild planned; the IK consequences of five axes are in [Inverse kinematics](../inverse-kinematics/#counting) |
{: .notation}
