# Three-Speed Racer

*Written by Diyun Zheng, one of the four team members.*

I led the design and CAD for our four-person team's 3D-printed RC car in ME 371 Mechanical Design II at UIUC, fall 2026. I designed the gearbox and most of the car, and helped print and assemble it. Daniel Cai designed the decorative shell. A single servo shifts among three forward gears and mechanical reverse.

At the final demonstration on November 19, 2026, the car met all seven course goals. Materials outside the supplied kit cost $27.44 against a $35 budget.

<p>
<img src="media/photo-front.jpg" width="49%" alt="The finished car seen from the front left, with its red impact cap on the roof">
<img src="media/racer-cad.png" width="49%" alt="Fusion model of the car from the same side">
</p>

The car as built, and the Fusion model it was printed from.

## Competition goals

The course supplies a kit: one TT gearmotor, one SG90 servo, an Arduino UNO with an L298N motor driver, an IR remote, two wheels, and six AA cells. Each team designs the rest of the car around a customer of its choice and enters it in seven events worth 100 points. Our team designed the car for a racing enthusiast. The table lists the target for each event.

| Event | Points | Test | Goal |
|---|---|---|---|
| Speed | 20 | Average speed over 8 m from rest | 1.25 m/s |
| Strength | 20 | Carry a payload 80 cm up a 15° ramp within 60 s | 1 kg |
| Agility | 20 | Drive forward and back across two lines 1 m apart for 60 s | 3 round trips |
| Weight | 10 | Mass without batteries, payload or decoration | 650 g |
| Durability | 10 | A mass dropped 0.25 m onto the car, which must still drive | 3 kg |
| Economics | 10 | Cost of everything that is not in the kit | $35 |
| Quality | 10 | Build quality, theme and the customer's own need | Three reliable gears from one servo |

At the final demo on 19 November 2026 the car met the customer's goal in all seven events.

Three rules shaped the design:

- The motor must turn the same way in every event, so reverse has to be mechanical.
- Kit parts cannot be modified, and the car must start every event in the same gear.
- Impact protection cannot be a foam block. Printed TPU is limited to 50 cm³ in total and to a cushion 10 mm thick.

## Driving tests before the final demo

<p>
<img src="media/ramp-climb.gif" width="34%" alt="The car climbing a wooden ramp with a black test weight standing on its roof">
<img src="media/floor-run.gif" width="24%" alt="The car running across a concrete shop floor">
</p>

Two tests from late October, before the final demo and before the final side plates and the impact cap were fitted. On the left, the car climbs the course ramp with the 1 kg weight on its roof. On the right, it runs across the shop floor.

## Design

### Gearbox: constant mesh, three speeds and reverse

Every gear pair stays in mesh, and a dog clutch picks which driven gear turns the axle. The motor has a shaft stub on each side, and each stub carries a printed two-gear cluster. The four driven gears spin freely on the hex rear axle, so the axle is the output shaft and power crosses a single mesh in every forward gear. Nothing in the torque path relies on a set screw or glue.

| Gear | Teeth | Ratio |
|---|---|---|
| 1st | 13 : 52 | 4.00 |
| 2nd | 29 : 36 | 1.24 |
| 3rd | 47 : 18 | 0.38 |
| Reverse | 17 : 41 through a 17-tooth idler | 2.41 |

The gears are module 1 with a 20° pressure angle. Each forward pair has a tooth sum of 65, so all three share one center distance of 32.6 mm. The 13-tooth pinion is profile-shifted to avoid undercut.

<p>
<img src="media/photo-underside.jpg" width="36%" alt="Underside of the finished car showing the motor, both gear clusters, the driven gears on the rear axle and the two white shift forks">
<img src="media/gearbox-internal.jpg" width="62%" alt="Gearbox in CAD with the left side plate removed: motor, input clusters, driven gears and cam disc">
</p>

The photo shows the finished car from below. The motor sits in the middle with a gear cluster on each side, the driven gears and the two white shift forks are on the rear axle, and the servo stands behind it under the black cam disc.

Two sliding sleeves sit on hex carriers between the driven gears: one between 1st and 3rd, one between 2nd and reverse. Each sleeve face has three 40° dogs that drop into pockets in the gear web, with 3 mm of engagement after a 4 mm stroke.

<img src="media/dog-clutch.png" width="55%" alt="Hex axle with four driven gears and two dog-clutch sleeves">

### Shifting: one servo and one cam disc

The servo turns a flat cam disc with two slots. A pin on each shift fork rides in one slot, and the forks slide on 3 mm rails. The detents for reverse, 1st, 2nd and 3rd are 50° apart. Between two detents the leaving sleeve is fully out before the arriving sleeve starts to enter, so two gears can never lock at once.

<img src="media/shifting.gif" width="62%" alt="Fusion animation of the cam disc moving the two shift forks through reverse, first, second and third">

<p>
<img src="media/cam-and-forks.png" width="45%" alt="Cam disc on the servo horn with the two shift forks below it">
<img src="media/shift-cam-sketch.jpg" width="40%" alt="Fusion sketch of the two cam slots with their construction circles and rays">
</p>

Each slot centerline follows a trapezoidal-velocity law. Writing out the slot geometry by hand exposed two defects in the first version: the centerline curved more tightly than the slot's half-width, which puts cusps in the walls, and the two slot ends were only 0.46 mm apart. The revised law gives a maximum pressure angle of 36.7°, a minimum radius of curvature of 2.60 mm, and a 2.75 mm wall between the slot ends. The full derivation is in the [shift cam workbook](analysis/shift_cam/shift-cam-workbook.html) (download it and open it in a browser).

### Chassis

Two 3 mm printed side plates carry everything. The floor, the decks, the motor plate, and the servo bridge key into them with tabs and slots, so the screws only hold the plates closed. Each plate has a foot just ahead of the rear axle that sits a few millimeters above the ground. In the drop test, the tires compress until the feet touch, and the plates take the load instead of the axle.

<p>
<img src="media/layout-annotated.png" width="49%" alt="Annotated CAD layout of the car with one side plate removed">
<img src="media/exploded-view.png" width="49%" alt="Exploded view with a numbered part list">
</p>

These two views show the design as presented in September, before the impact structure replaced the flat roof pad.

### Impact structure

A 3 kg mass falling 0.25 m in the actual drop test arrives with 7.4 J. A spring-in-series model of the first design, a solid TPU pad on a ribbed deck, predicted an impact factor near 190 and a safety factor of 0.36 in the deck under a 1 kg drop. The pad was far stiffer than the deck under it, so it absorbed almost nothing. We replaced the solid pad with a ribbed pad and redesigned the side plates to carry the impact load.

- **Side plates.** The window layout came from a 2-D topology optimization of the plate under the drop load, and each revision was then checked with 3-D finite-element analysis.
- **Strike cap and TPU pad.** The weight lands on a PLA cap 80 mm across. Under it, a TPU pad 78 mm across and 9.5 mm thick crushes on S-shaped ribs that are open to the sides. The pad sits in a PLA holder screwed to the top deck.
- **Front wheels.** The two front wheels are printed in TPU and run on ball bearings.

<p>
<img src="media/side-plate-topology.png" width="56%" alt="Topology optimization result for the side plate next to the window layout that was built from it">
<img src="media/side-plate-fea.jpg" width="42%" alt="Von Mises stress in the side plate under the drop load">
</p>
<p>
<img src="media/impact-pad.png" width="40%" alt="Underside of the TPU impact pad showing the S-shaped ribs">
<img src="media/photo-front-right.jpg" width="45%" alt="Strike cap in its orange holder on the top deck of the finished car">
</p>

The three TPU parts add up to 13.2 cm³ of the 50 cm³ allowed.

## Analysis

| Folder | What it answers |
|---|---|
| [`analysis/drivetrain`](analysis/drivetrain) | Which ratios to cut, and what speed, ramp margin and tooth stress to expect. `calc.py` integrates the 8 m run with the motor's torque-speed line and reports ramp pull, agility cycle time and Lewis bending stress for each pair. `perf.py` searches the 2nd and 3rd gear tooth counts. Both run with plain Python 3. |
| [`analysis/shift_cam`](analysis/shift_cam) | The cam law, pressure angle and curvature, written up as a workbook with drawing sheets. |
| [`analysis/impact/hand_calc`](analysis/impact/hand_calc) | The spring-in-series impact model of the first design. |
| [`analysis/impact/topology`](analysis/impact/topology) | SIMP topology optimization of the side-plate windows, and a printed-mass estimate calibrated against a slicer. |
| [`analysis/impact/fea`](analysis/impact/fea) | A linear-elastic FEA pipeline that needs no commercial solver: STEP from Fusion, meshed by gmsh, solved in scikit-fem with quadratic tetrahedra. Results were cross-checked against Fusion's Static Stress study. |
| [`analysis/impact/tpu_pad`](analysis/impact/tpu_pad) | A large-deflection beam model of one pad rib and a drop simulation of the cap, pad, holder, and car on its tires. This is a screening model and is not calibrated against a test. |

The drivetrain model says the speed run is limited by motor power, not by gearing. It predicts 1.1 to 1.3 m/s over 8 m, depending on the voltage that reaches the motor and on rolling drag, against the 1.25 m/s goal. On the ramp with 1 kg, first gear needs 4.7 N of the 8.2 N available at stall.

## CAD by script

The Fusion 360 model was built and revised through Fusion's Python API. Every part is its own document, and the assembly contains only inserted parts and relationships: 83 inserted occurrences and 49 joints, with motion links that turn the gears at their real ratios. Dragging the cam disc in Fusion pushes the pins, forks and sleeves through a contact set.

| File | Role |
|---|---|
| [`fusion/g17lib.py`](fusion/g17lib.py) | Sketch, extrude, and transform helpers in millimeters and car coordinates |
| [`fusion/g17build.py`](fusion/g17build.py) | Staged builders for every part, the assembly layout, joints and motion links, and the cam slot generator |
| [`fusion/g17optF.py`](fusion/g17optF.py), [`fusion/g17styleG.py`](fusion/g17styleG.py) | Later passes: print clearances and deck ribs, then side-plate styling and buildability fixes |
| [`fusion/t1build.py`](fusion/t1build.py) | Builders for the impact parts and the reinforced side plates |
| [`fusion/G17Shift`](fusion/G17Shift) | A Fusion add-in that puts the model in a chosen gear and turns the motor |
| [`fusion/camrig.py`](fusion/camrig.py) | A scratch rig for trying cam slot variants against Fusion's contact solver |

Cloud file ids have been replaced with `YOUR_FILE_ID`, so the builders that open existing documents need the ids of your own copies.

## Build

The chassis is PLA printed with 3 walls and 25 % grid infill, and the gears are PLA as well. The pad and the front wheels are Bambu TPU for AMS. The rear axle was designed as a turned 6061 hex bar, and the car as built runs a printed PLA axle of the same hex section on two F686ZZ flanged bearings. The rear wheels and tires were bought separately.

| | Value | Goal |
|---|---|---|
| Printed parts | 26 part numbers in PLA, 3 parts in TPU | |
| Cost of non-kit material | $27.44 | $35 |
| Mass with six AA cells, before the impact structure was fitted | 617 g measured | |
| Envelope with the impact cap | 203 × 160 × 111 mm | |

The full list with masses and sources is in [`docs/bill-of-materials.csv`](docs/bill-of-materials.csv).

<p>
<img src="media/photo-rear-left.jpg" width="49%" alt="Finished car from the rear left, with the battery connector hanging from the wiring port and the IR receiver on the back">
<img src="media/photo-rear-right.jpg" width="49%" alt="Finished car from the rear right, with the cam disc and servo horn visible through the deck opening">
</p>
<p>
<img src="media/racer-side.png" width="40%" alt="Left side view of the car">
<img src="media/racer-rear.png" width="30%" alt="Rear three-quarter view of the car">
<img src="media/racer-top.png" width="22%" alt="Top view of the car">
</p>

<img src="media/assembly-drawing.png" width="80%" alt="Assembly drawing of the September design with overall dimensions">

## Theme

For the quality event the car wears a Bullet Bill shell in place of the impact cap, with an LED strip that glows through the gap at the tail and under the body. Decoration is excluded from the weight and cost events. Daniel Cai modeled the shell.

<p>
<img src="media/photo-theme.jpg" width="56%" alt="The finished car inside its black Bullet Bill shell, glowing purple at the tail and underneath">
<img src="media/bullet-bill-theme.png" width="40%" alt="Fusion model of the shell with two 3D arms">
</p>

The Fusion model also has 3D arms, drawn to the proportions of a community model on MakerWorld.

## Files

| Folder | Contents |
|---|---|
| `analysis/` | Drivetrain, shift cam and impact calculations |
| `fusion/` | Fusion 360 API scripts and the assembly layout |
| `cad/step/` | STEP files for the printed parts in the current assembly. Kit parts and bought hardware are not included. |
| `drawings/` | Assembly drawing and rear axle drawing |
| `docs/` | Bill of materials |
| `media/` | Renders and animations used above |

## Credits

Group 17, ME 371 Mechanical Design II (Robot Heptathlon), fall 2026: Arthur Zhou, Daniel Cai, Diyun Zheng, and Max Tomasella. Course staff supplied the kit and its CAD models, which are not included here. Printing and hardware through the Jackson Innovation Studio at UIUC and the team's own printers.
