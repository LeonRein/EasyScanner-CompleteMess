# Fully printed scanner (draft, rev. 4)

A redesign of the scanner hardware with no aluminium profile and no metal
screws. Every part is printed; only the phone, the line laser, an
ESP32-S3-Zero and a MOSFET switch are bought.

It is modelled in SolidCraft 0.50 (`easy_scanner_printed.sc`, parametric),
following [DESIGN_GUIDELINES.md](DESIGN_GUIDELINES.md).

| File | Contents |
|---|---|
| `easy_scanner_printed.step` | Only the six printed parts. Import it into the slicer and split it into objects. |
| `easy_scanner_assembly.step` | The whole assembly, with stand-ins for the phone, the laser and the boards |
| `export/*.stl` | The printed parts one by one |

Both STEPs and the STLs are in assembly orientation.

**Status: draft, not printed yet.** Rev. 4c: one knob locks both the tilt and the laser; holder and knob updated after the first test print (bore +0.2, slit 1.0, holder 2.8 wider).

![The assembly](assembly_iso.png)

![Arm, electronics bay and laser head](arm_detail.png)

## Frame

Millimetres, Z up. The phone lies screen up with its cameras looking down
(−Z), and its back sits on the bed at z = 0. X runs across the phone toward
the laser. The inner face of the fixed jaw is x = 0.

## Parameters

| Name | Default | What it sets |
|---|---|---|
| `pw` | 78 mm | Phone width including the case. It positions the moving jaw and the clamp screw; 66–88 mm work. |
| `ld` | 9 mm | Laser module diameter (Laserfuchs line lasers, Ø9 × 20 mm, 3–12 V). The bore is `ld` + 0.3; the knob closes it onto the laser. |
| `mod_l` | 34 mm | MOSFET module length, along the arm (X) |
| `mod_w` | 17 mm | MOSFET module width, across the arm (Y) |

## Parts

| Body | Role | Print orientation |
|---|---|---|
| Base | One beam, 36 wide and 21 high. It carries the bed (6 thick) with a 6.6 mm slot for the moving jaw, the end block with the clamp nut, the fixed jaw with its lip, the electronics bay, and at the end a round cheek on the −Y side with the M10.8×3 nut for the laser knob. | Bottom down |
| MovingJaw | Jaw fin with lip. A 6 mm stem runs in the bed slot, and a 14 mm T-foot under the bed holds it down (0.3 mm clearance on each side, 0.29 mm below the bed). | Outer (−X) face down |
| ClampScrew | M12×3 screw, 38 mm, a Ø16 × 3 mm collar and a scalloped Ø28 grip. It pushes the moving jaw; the collar stops it on the end block. | Grip down |
| LaserHolder | Turns about the tilt axis next to the cheek and completes the beam's round end. The laser sits 12 mm in front of the axis. It is 27.3 mm wide: with the 0.3 mm gap to the cheek and the 1.0 mm slit closed, its +Y face lies flush with the beam's side. A 1.0 mm slit runs from the laser bore through the pivot; only the ring wall beyond the laser joins the two halves. | Bottom down, laser bore vertical |
| TiltKnob | M10×3 screw, a Ø16 × 3 mm collar and a scalloped Ø24 grip. It runs through the holder into the cheek; the collar presses on the holder, so the grip never touches a part. | Grip down |
| Lid | The beam's top skin over the bay, flush with the top surface | Top face down |

## How it works

### Clamp

- **Reproducible position.** The moving jaw always pushes the phone against
  the fixed jaw, so the camera's distance to the laser plane stays the same
  each time the phone goes in. The chamfer under each lip pushes the case's
  rounded edge down onto the bed.
- **Assembly.** Back the clamp screw off. Drop the jaw's T-foot through the
  22 × 14.6 mm pocket near the fixed jaw, then slide the jaw outward. The
  screw cannot push it back to the pocket.

### Threads

- **Profile and pitch.** Every thread has a 60° profile and a 3 mm pitch.
- **Clearance.** The nut is 0.8 mm larger in diameter than the screw: M12.8×3
  in the end block for the M12×3 clamp screw, and M10.8×3 in the cheek for
  the M10×3 knob. That gives 0.4 mm of radial clearance and 0.2 mm on the
  flanks. The previous M12×1.75 bound after a few turns.
- **Printing.** Print the screws standing, at a 0.12–0.16 mm layer height.

### Laser tilt and lock: one knob

- **What turns.** The holder turns about the tilt axis (Y), beside the round
  cheek at the end of the beam. The laser sits upright in the holder, 12 mm
  in front of the axis. The tilt is free from −15° to 35° without touching
  the beam (checked with rotated copies).
- **The knob locks both.** The knob screw runs through the holder (0.4 mm
  clearance) into the cheek's thread. Tightening it squeezes the holder
  between the knob and the cheek:
  - The holder's face pressing on the cheek locks the tilt by friction.
  - The squeeze closes the 1.0 mm slit. The ring wall beyond the laser is
    the hinge, so the two halves close onto the laser and clamp it against
    turning. At the bore the slit closes by up to about 0.3 mm, against 0.3 mm of
    clearance in the model (printed holes come out smaller).
- **Why it can work now.** Unlike rev. 3 there is no second rigid wall:
  the cheek is on one side only and the knob on the other. The hinge bends
  to about 1.4 % strain.
- **Printing.** The holder prints upright. The laser bore is vertical, the
  slit is a vertical plane, and the horizontal pivot hole has a 45° roof.

### Electronics bay

The bay is a pocket inside the beam, 67 × 28.8 × 19 mm. Nothing is glued or
screwed.

**ESP32-S3-Zero.** Measured at 24.1 × 18 × 1.65 mm, with the USB-C socket
standing 1.9 mm past the board.
- It lies across the beam, with its USB-C end against the −Y wall.
- It rests only on two 8 mm ledges, one under each short end, between the
  corner pins. Wires soldered into the edge castellations hang down freely:
  there are 4.2 mm under the board.
- The socket sits in a 3.8 mm stadium slot. A 7 mm recess around the slot
  lets the plug's overmold reach the socket. The slot also locates the
  board.
- A stop holds the far end. Two ribs on the lid press on the USB socket and
  on the board's far edge. Check that the edge rib does not land on a
  component.

**MOSFET module.** About 34 × 17 mm; the size is not confirmed yet.
- It lies along the arm, on two ledges under its long edges. Two side stops
  locate it.
- Its screw terminals sit at the short ends and face the open bay. There are
  5 mm of free space in front of the terminals on the ESP side and 7 mm on
  the laser side.
- Two ribs on the lid press on the middle of its long edges.

The lid's hold-down ribs are thick columns (5–6 mm) that end in a short, thin tip (2–2.5 mm) only where they touch a board.

**Wiring and power.**
- The laser wires run from the bay through a notch in its +X wall into the
  head's top window.
- Power and data come in over the ESP's USB-C, from phone OTG or a power
  bank. The 3–12 V lasers run from 5 V.

**Lid.**
- It drops in flush, with 0.2 mm of clearance and a 0.6 mm shadow gap.
- A tongue at the jaw end slides under an undercut.
- Two snap fingers at the laser end catch grooves inside the bay walls
  (1.6 × 9 mm, 0.4 mm hook, about 1.2 % strain).
- To open it, put a fingernail in the notch at the laser end.

## Open points

- The modelled threads of each screw and nut pair are not phase-aligned, so
  the assembly shows them overlapping. That is a display matter only.
- Confirm the MOSFET module's size and the position of its parts, then
  adjust `mod_l`, `mod_w` and the lid ribs.
- The STLs are in assembly orientation. Lay each part as the table says.
- Top edges are 1.5 mm chamfers rather than fillets. Fillets along the
  profile's tangent chain failed in this SolidCraft version, and the chamfers
  are used consistently instead.

## Rev. 4d: root fillets (after the second test print)

No sharp inside corners at load-bearing roots:

| Part | Change |
|---|---|
| Lid | R1.2 fillets where the hold-down columns meet the lid, R0.8 where the thin tips leave the columns, R1 at the roots of the snap fingers and the tongue. Tip and column faces are flush or at least 1 mm apart. |
| ClampScrew, TiltKnob | R0.8 fillet at the shaft–collar shoulder and R0.9–1 at the collar–grip shoulder. The knob's thread now stops 13 mm from the tip, so the shoulder is a plain shaft. |
| LaserHolder | 1 mm recess (Ø12.6) at the pivot entry, so the knob's shoulder fillet seats freely. |

Known weak spots that need a new Base, so they wait for its next revision:

- The inside corner where the cheek leaves the beam (x = 72) is sharp. A fillet there needs the holder moved 1–2 mm outward.
- The nut entry in the end block has no lead-in chamfer. The clamp screw's shoulder fillet only matters at the end stop.
- The T-foot and stem of the moving jaw run with 0.3 mm clearance in the bed slot. Root fillets there would need a wider slot.

## Rev. 4e: laser clamp with a flexure hinge (after the third test print)

The rev. 4c holder did not grip the laser. Its hinge was the 2.9 mm ring
wall right behind the laser bore, which was stiff and too close to the bore,
and trying to close it broke the knob screw.

- **Longer holder and slit:** the holder now reaches x = 112, and the 1.0 mm
  slit runs past the laser bore to a Ø3 relief hole at x = 108.
- **Hinge:** a 2.5 mm flexure beyond the relief hole. It is 27 mm from the
  pivot and 15 mm from the bore, so the bore closes by up to about 0.55 mm.
  The hinge strain stays under 1 %.
- **Bore:** `ld` + 0.1 (9.1 mm; 9.2 sat loose in the test print). It needs only about 0.35 mm of slit
  closure at the pivot to clamp.
- **Tilt:** free from −35° to 35° (checked).
- **Printing the knob screw:** use 100 % infill and at least 4 walls. The
  thread root is the weakest section.
- **Knob screw shoulder:** the rev. 4c screw broke at the transition from
  the collar to the thread, where the thread ran into the shoulder. The
  thread now covers only the first 12 mm from the tip, fading out over
  2.5 pitches. A plain Ø10 shank (about 2.5× the thread-root section) meets
  the collar through an R1.5 fillet. The holder's pivot entry is recessed
  (Ø14 × 1.7) so the fillet seats freely.

## Rev. 4f: edge breaks everywhere you touch or print

- **Knobs:** both grips are now a smooth lobed outline (8 lobes on the
  clamp screw, 7 on the laser knob, R1.8/R1.6 rounded). Both ends of each grip are chamfered (1.2 mm outer, 1 mm inner), and a
  fillet joins the grip to the collar. No sharp edge is left on a grip.
- **Clamp screw:** the thread now covers 33 mm from the tip and fades out,
  so the collar sits on a plain shank with an R0.8 fillet. That is the same
  fix as on the laser knob.
- **Laser holder:**
  - 1 mm chamfers on the top edges and 0.6 mm on the print-bed edges (for
    elephant foot).
  - 0.5 mm lead-in chamfers on the laser bore.
- **Base (for its next print):** 0.7 mm chamfers on the edges that the head
  cut left sharp, and 0.5 mm on the bed slot.

Rule: edges on the print bed get chamfers, never fillets (no steep overhangs), and visible outer edges are chamfered too for a uniform look. Fillets are used only at inside corners where they make no overhang.

## Rev. 4g: conical seat for the laser knob

- **Seat in the holder:** the pivot entry is now a 90° countersink, from
  Ø10.8 to Ø16.4 over 2.8 mm. The knob's collar ends in a matching 90°
  cone, from Ø16 to Ø10, and an R1 fillet joins the cone to the shank.
- **Centring:** a 0.7 mm relief at the countersink rim keeps the collar's
  flat face off the holder, so only the cone bears. It centres the screw in
  the holder.
- **Printing:** both cones are 45°, so they print without support in the
  usual orientations.
- **Laser bore:** `ld` + 0.1 (9.1 mm).
- **Lid hold-downs for the MOSFET module (fix):** rev. 4d had widened the tips 1.9 mm inward, and they hit the module's blue parts. The tips now press only on the outer 1 mm of the board's long edges (|y| 7.5–8.6). A 2.5 mm web above the side stops and the column carry the load. The space between the hold-downs is 15 mm wide over their full height.
- **Hold-down layout:** each hold-down is a solid column that reaches down to
  just above the components, with only a short contact foot left thin:
  - MOSFET module: 0.8 mm foot.
  - ESP rear edge: 1.45 mm foot.
  - ESP front: the column itself bears on the USB socket.
