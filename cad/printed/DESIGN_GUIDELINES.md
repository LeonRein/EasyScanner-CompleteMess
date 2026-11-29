# Design guidelines for the printed scanner

The rules the printed rig is designed to. Units are mm. The printer is a
Bambu Lab X2D with a 0.4 mm nozzle (0.45 mm line width), printing PETG.

## 1. Form language

### One object

The rig reads as one continuous beam, from the fixed jaw to the laser head.
Features are cut out of the beam, not stacked on top of it.

- **Section:** a rounded rectangle, 36 wide and 21 high.
- **Edges:** top edges R2.5, vertical plan corners R6 or more. Every edge
  that touches the print bed gets a 0.6 × 45° chamfer and never a fillet.
  The chamfer also hides elephant foot.
- **Top surface:** one plane, from the jaw to the head.
- **Plan view:** the beam narrows toward the head through tangent arcs, with
  no steps.
- **Laser head:** in side view the beam ends in a full round, coaxial with
  the laser's tilt axis. So the end itself shows where the pivot is.
- **Bed:** the plate under the phone joins the beam and the end block with
  inner fillets.

### Radii

Use one radius family:

| Radius | Used for |
|---|---|
| R1 | details |
| R2.5 | the main body edges |
| R6 and more | plan corners |

Two faces that meet are flush, or offset by at least 1 mm. An offset of
0.2–0.8 mm looks like a mistake.

### Electronics bay

The bay is a pocket inside the beam, not a box placed on it. Its lid is the
top skin of the beam:

- The lid lies flush with the top surface.
- It is a drop-in part with 0.2 mm of clearance per side.
- A 0.6 mm chamfer on the body side turns the parting line into a
  deliberate shadow gap.
- The parting line runs on the flat top, at least 1.8 mm inboard of the
  edge.
- It is held by a hook tongue at one end and snaps at the other. Both are
  inside, so nothing shows from outside.
- The lid prints outer face down.

### Openings

The USB-C port is a stadium-shaped slot in a flat side face, with a 0.5 mm
chamfer.

### Knobs

All knobs belong to one family:

- **Size:** diameter about 2.2 × the screw's diameter, height 11–13.
- **Grip:** 7–8 concave scallops of R4–5, not gear teeth.
- **Edges:** R1.5 or a 1 mm chamfer on top, 0.6 chamfer on the bed side.

### Colour

- The body is one matte colour.
- Knobs and the lid can take an accent colour.
- Optional TPU 95A pads, 1.5–2 thick, can go on the jaw faces.

## 2. Design for FDM

### Orientation

Every part has one print orientation that needs no support. A part that
flexes bends within the layer plane, never in peel across the layers.

### Overhangs

- Overhangs are 45° at most.
- Bridges are 15 mm at most.
- Horizontal holes of Ø5 and up get a teardrop or a flat roof.

### Walls

- **Multiples of 0.45:** 1.35 minimum, 1.8 for structure, 2.7 for bosses and
  jaws.
- **Floors and lids:** 1.2–1.6.

### Clearances per side

| Fit | Clearance |
|---|---|
| Press | 0.05–0.1 |
| Snug (boards, laser) | 0.15 |
| Sliding | 0.25–0.3 |
| Rotating | 0.2 |
| Print-in-place | 0.4 |

### Threads

ISO fine threads bind when printed. The flank height is about the size of
the printing errors.

- **Pitch:** 3 mm or more.
- **Clearance:** 0.8 mm diametral. The nut thread is 0.8 larger than the
  screw thread at the same pitch.
- **Printing:** axis vertical, at a 0.12–0.16 layer height.
- **Ends:** a lead-in chamfer on both ends.

### Snaps and flexures (PETG)

- **Strain:** at most 2 % for repeated use, 4 % for one-time assembly.
- **Cantilever:** tip deflection y = ε·L² / (1.5·t). Keep L/t ≥ 6 and give
  the root a fillet.

A clamp that has to close needs three things:

- a through slit,
- a thin hinge or a compliant member,
- a load path that does not run through a closed rigid frame.

A fork made of two slabs with a solid bridge between them cannot close.

## 3. Checks before every export

**Do**

- Edges from the radius family. Bed edges get a 0.6 × 45° chamfer.
- Walls are multiples of 0.45.
- Every fit has the clearance from the table.
- Every flexing element is checked against the strain formula.
- No overhang over 45° and no bridge over 15 mm in the print orientation.
- Threads have a pitch of 3 or more, 0.8 mm of clearance and lead-ins.
- The lid is flush, and no fastener is visible from outside.
- Parts that are printed separately can actually be assembled.

**Don't**

- Union boxes and leave the seams visible.
- Use a fillet as a bed edge.
- Put a parting line on a curved surface.
- Clamp with a rigid frame.
- Make a snap hook shorter than 6 × its thickness.
