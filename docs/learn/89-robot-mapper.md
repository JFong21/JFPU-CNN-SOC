# 89. A robot that maps a building: 2D laser SLAM in hardware

`slam/` turns the Nexys A7 into the brain of a mapping robot. A PC plays the robot: it drives
through a simulated office floor with a spinning laser range finder (a **lidar**: 360 distances a
turn, ten turns a second) and wheel encoders that slowly go wrong. Each lidar turn goes over
Ethernet to the board with the wheels' idea of where the robot is. The board works out where the
robot *really* is by fitting the new scan onto the map it has drawn so far, adds the scan to the
map, sends the pose back, and draws the map, the robot and both paths live on a VGA screen. This is
**SLAM**, simultaneous localisation and mapping, the thing a robot vacuum does when it learns your
flat. There is no CPU: one state machine, one DSP rotation unit and a wide map memory do it in
3.8 ms a scan.

What you'll meet:

- why wheel **odometry** alone gets lost, and by how much
- an **occupancy grid**: a map as a picture of probabilities, stored as **log-odds** so an update is
  an addition
- poses in **fixed point**, and rotating a point with one table lookup that already knows the cell
  size
- **correlative scan matching**: try every nearby pose, score how well the scan lands on walls,
  keep the best, and why the score grid needs a blur
- a map memory that reads **19 cells in one clock** at any position, and a ring of sums that never
  needs a multiplexer
- **Bresenham's line** walker, and a formal proof that it draws digital lines for every pair of
  cells
- checking a robot algorithm against the simulator's **ground truth**

![the VGA screen after 1,300 scans: green the board's path, orange the odometry's](img/89-screen.png)

## 89.1 Odometry drifts

A wheeled robot knows how far each wheel turned. Average the two and you get how far it went;
take the difference and you get how much it turned. Add that up scan after scan and you have a
pose: x, y and a heading. That's dead reckoning, and it's how `model/sl_world.py`'s robot reports
itself: its right wheel is 0.3 % bigger than the software thinks, and each wheel slips by a random
2 % or so. Those sound tiny. But a heading error turns every later metre into a sideways error, so
after the 3.5-minute tour the odometry puts the robot 1 m from where it is, and at its worst 9.6 m
off: in another room (the orange path in the picture).

The lidar doesn't drift: a wall 2.31 m away reads 2.31 m (give or take 1 cm, and 2 % of beams
return nothing). The trick is to use the walls the robot has already seen as landmarks.

## 89.2 The map: an occupancy grid in log-odds

The map is a 512 x 512 grid of 5 cm cells (25.6 m square). Each cell holds a belief: is there
something here? Storing a probability p directly makes updates awkward (Bayes' rule multiplies).
Store instead the **log-odds** L = log(p / (1 - p)): 0 means "don't know", positive "probably a
wall", negative "probably free". Bayes' rule becomes addition: every time a beam ends in a cell
(a hit), L += locc; every time a beam passes through a cell, L -= lfree. Clamp L to ±lmax so the
map can still change its mind (a door that opens). Here L is a signed byte, locc = 24,
lfree = 3, lmax = 100: a wall needs a few hits to be certain; free space needs dozens of passes,
which it gets, since every beam crosses many free cells but ends in one.

That imbalance is a problem when things move. A person walking past leaves a hit in every cell
they stand in, and each of those hits needs eight passes to undo; with a few people in the aisles
the map fills with their trails, and the scan matcher matches those. So a hit on a cell the map
already believes free (L < 0) adds only ldyn = 2 instead of locc: something is there now that
wasn't before, which is most likely someone walking by. Someone who stays put (a pallet put down)
still gets in, just slowly: a few seconds of hits instead of one. A cell nobody has seen (L = 0) or
a wall (L > 0) takes the full locc, so the map still builds as fast in new places (89.12).

On the screen a cell's grey is 7 - L/16 (in 16 levels): mid grey unknown, white free, black wall.

## 89.3 Numbers: cells with fractions, turns in 16 bits

A pose is x and y in cells with 8 fraction bits (Q9.8: 0 .. 131071, so 1/256 of 5 cm, 0.2 mm)
and a heading in 1/65536 of a turn (16 bits, so it wraps by itself: 65535 + 1 = 0 is a full turn).

Turning a beam into a map point needs a rotation: a range r at angle a lands at (x + r cos a,
y + r sin a), with r in mm and x in 1/256 cells. One table does the unit change too:
COS[i] = round(cos(2πi / 4096) x 2^22 / 50). It is cos already divided by the cell size (50 mm)
and scaled so mm x COS >> 14 comes out in 1/256 cells. Sin is the same table a quarter turn back
(i - 1024). So the whole thing, `rot(bx, by, u, v, a) = (bx + rnd(u C - v S), by + rnd(u S + v C))`,
is two multiplies and adds per axis, which `sl_rot.sv` does in a 4-stage pipeline, one point a
clock. It's used three ways: moving the pose by the odometry's step (u, v = the step in mm), finding
where a beam ends (u = r, v = 0), and the same for the dead-reckoning pose.

## 89.4 Predict, then match

For every scan:

1. **Predict**: the odometry's change since the last scan (Δx, Δy in its own frame, Δθ) is
   turned into the map's frame by the difference between the board's heading and the odometry's
   heading, and added to the last pose. If the odometry were perfect, this would be the answer.
2. **Match**: look around the prediction. For each candidate heading (the prediction ± k steps of
   0.35°, 21 headings by default) and each shift of up to ±8 cells (±40 cm) in x and y, drop the
   scan's beam ends onto the map and add up the map's values under them (only walls count:
   max(L, 0)). The candidate with the biggest score is where the scan fits the map best.
3. **Update** the map with the scan at the new pose (89.7).

A penalty per cell and per heading step of distance from the prediction pulls towards the
odometry, which matters in a long corridor, where sliding along it changes nothing the lidar can
see: then the wheels are the only information, and the penalty uses it. The penalty has to be
weighed against the scores, which are sums over the beams, so it grows with them: a cell of shift
costs lxy = 128 per 16 beams used, a heading step lth = 2 per 16 beams (pxy = lxy (used + 16) / 16;
the + 16 keeps a scan with no beams on the prediction). With 450 beams that's about 3,700 a cell
against sums of about 400,000: a handful of beams landing clearly better pays for a cell, the
noise of a flat score doesn't. The first version had a fixed 4 a cell, which decided only exact
ties; why that wasn't enough in a warehouse is 89.12.

This is **correlative scan matching** (Edwin Olson's name for it): brute force over a window
instead of a gradient search that can get stuck. It's a poor fit for a CPU (21 x 17 x 17 x 360 =
2.2 million lookups a scan), and a good one for hardware, where the lookups can go 19 at a time.

## 89.5 Why the score needs a blur

The first version scored exactly as above, and the robot stopped in the first corridor: the board
kept the robot still while it drove on. The map is young, its walls a cell thick; with a slightly
wrong heading, far beams land one cell beside a wall and score nothing, so every candidate scores
about the same, and the penalty keeps the prediction, which is wrong in the same direction next
time. The fix: blur the score grid by [1 2 1] x [1 2 1]. That's the same as matching against a map
blurred by that kernel: a beam one cell off a wall still scores half. The search computes a
19 x 19 grid of raw sums (one cell more on each side) and blurs it down to 17 x 17. Position error
on the tour went from 3.3 m to 5.5 cm rms.

## 89.6 Nineteen cells a clock

A candidate heading's scores need, for every beam, the 19 x 19 map cells around its end: 19 rows
of 19 cells. If the map memory gives a whole row segment a clock, that's 19 clocks a beam.

The map is 256 KB, in block RAM as two banks: even-numbered 32-cell words in one, odd in the other
(4096 words of 256 bits each). Any 19 cells in a row touch at most two neighbouring words, one even
and one odd, so both banks read in the same clock and a shifter cuts out the 19 cells.

The sums live in `sl_acc.sv`: a 19 x 19 grid of 17-bit accumulators arranged as a **ring** of 19
rows. Each clock adds 19 cells to row 0 and then turns the ring by one row, so after a beam's 19
reads every row has had its cells, and the ring is back where it started. Nothing ever picks a row
by number, so there are no 19-way multiplexers. At the end of a heading the ring turns 19 more
times to read the rows out, blurring three rows at a time, subtracting the penalties, and a tree of
comparators finds the best of the row; the best of all headings wins (ties to the first, exactly as
the model orders them).

Beam ends come from the rotation pipeline into a small FIFO ahead of the reader, so the rotation of
the next beams overlaps the reads of this one. A scan: 21 headings x 360 beams x 19 clocks, about
140,000 clocks of matching (fewer beams are used than 360: no return, too close, near the map's edge).

## 89.7 Drawing the scan into the map: Bresenham

Each beam updates the cells it passed through: lfree off every cell from the robot to the end, locc
onto the end if it hit something. Which cells does a line from (x0, y0) to (x1, y1) pass through?
Bresenham's algorithm answers with additions only: keep an error term err = dx - dy; each step,
move in x if 2 err > -dy, in y if 2 err < dx (both for a diagonal step), updating err. It gives
max(|dx|, |dy|) + 1 cells, every step a king's move, every cell within half a cell of the true line.

`sl_line.sv` walks one cell a step; each cell is a read-modify-write of the map (2 clocks). A
scan in the office updates about 27,000 cells, about 54,000 clocks.

The same walker joins wall hits up. When a beam ends in a wall hit and the beam before it did too,
and the two end cells are at most gap = 20 cells (1 m) apart, it walks a second line from the last
end to this one and adds locc to the cells in between. Along a wall seen at a shallow angle, the
beams land far apart (89.12), and this draws the wall as a line instead of a row of dots. A real
gap between two objects is usually further than a metre from one beam to the next, so it stays
open; a person 40 cm wide in front of a wall a metre away can be joined to it, which is one more
reason people count for little (89.2).

Those three promises are what `formal/sl_line` checks, for every start and end cell of the map
and any pattern of step requests, with k-induction (guide 15), so for lines of any length. The
harness keeps a tally P (+dy for each step along x, -dx for each step along y: that is i dy - j dx,
where i and j are the steps taken along each axis) and proves that every step is a king's move
towards the end and that |2P| ≤ D, within half a cell, even with Bresenham's exact tie-breaking
(a cell exactly halfway goes along x). The key invariant, which makes the step-by-step proof close,
is that Bresenham's err is just dx - dy - P.

The one promise the proof can't reach is the count: that the walk stops after exactly D steps, on
the end. That needs P = i dy - j dx as a real product (after dx steps along x, the y steps must add
up to exactly dy), and solvers are bad at multiplication: k-induction with the two products ran
for more than half an hour with three different solvers and no answer. So the proof assumes the
count, and `make -C slam line` checks it the other way: it simulates every line shape the map can
hold, all dx and dy from 0 to 511 in all four directions, 1,048,576 lines, in two minutes, and each
has exactly D + 1 cells and stops on its end. Between them, every line is covered. `formal/mutate.py`
has four wrong walkers (a bad error update, a bad start value, y stepping backwards, the tie broken
the other way) that the proof catches.

## 89.8 What the screen shows

The map view is 480 x 480 pixels, one pixel a cell, centred on the robot and stopping at the map's
edges. On top: three 1-bit layers of 512 x 512, the lidar hits of the last scan in red (cleared
next scan from a list of the dots), the board's path in green and the odometry's in orange (each a
Bresenham line from the last pose to this one, drawn by the same walker). The robot is a blue
square. On the right: the numbers (scans, position in mm, heading in degrees, score, the last
correction, clocks, dropped scans, the mode), rendered from the same 8 x 8 font as the chess
computer (guide 70).

## 89.9 Ethernet

`sl_udp.sv` sits on the repository's own UDP/IP stack (`netstack/`, see its README) on UDP port 28960. A scan datagram is 24 bytes of header
(sequence number, odometry pose, beam count, first angle and angle step) and 2 bytes a beam. The
board keeps two range buffers, so the PC can send the next scan while the board works on this one;
a third is dropped and counted. The reply is the pose, the dead-reckoning pose, the score, the
correction and the clocks it took. The PC can also change the configuration (turn matching or
mapping off: mapping with the odometry alone shows how bad that is; matching without mapping
localises on a fixed map), reset, read the whole map back two rows a datagram, and read 16
counters.

## 89.10 Checks

| check | what it shows |
|---|---|
| `make -C slam model` (11 tests) | the cos table and `rot` against floating point, the line walker against the definition of a digital line, the prediction against float, the matcher finding a known shift and turn, an empty map keeping the odometry's pose, 400 tour scans within 12 cm and 1.5° of the truth, 250 warehouse scans with five people within 15 cm (and more than 50 cm off without joining wall hits), datagrams, the screen text, the generated tables |
| `make -C slam test` (6) | the core against the model bit for bit: every reply, then the whole map, the three overlay layers and a VGA frame; the tour's start, a reset to a new start pose mid-tour, all four modes and other settings, odd scans (1 beam, no returns, 720 beams, ranges past the map, the robot pushed off the map's corner, odometry jumps that saturate), settings changed between scans without a reset; the warehouse with five people walking and the extremes of gap, ldyn and the penalties |
| `make -C slam board` (3) | the whole board top with a PC on its RMII pins: 25 scans with two in flight, the map read back over UDP, the counters, a VGA frame off the pins == the model's picture; config and reset, 8 kinds of bad datagram changing nothing, scans sent back to back and dropped, the rest still exact; 300 random broken datagrams counted exactly as the README says |
| `make -C formal sl_line`, `make -C slam line` | the line walker, 89.7: each step proven, every line shape simulated |
| `make -C slam eval` | whole tours of the office against the simulator's truth (89.11) |
| `make -C slam eval-wh` | whole tours of the warehouse, nobody about, three and five people (89.12) |

The model is the specification: the RTL must produce exactly its integers, and the model's
accuracy is measured against `sl_world.py`, written separately in floating point, so a model bug
shows up as a bad map, not as a matching RTL.

Bugs found on the way: the stuck corridor (89.5); the line walker compared a signed error with an
unsigned -dy, which sent some lines the wrong way; and the heading loop counted with
`kk <= kk + 1'sd1`, a 1-bit signed one, which is -1, so the first scan searched heading -10 over and
over (Verilog sizes literals literally: `5'sd1`).

## 89.11 What it reaches

Whole tours of the office (2,137 scans), the bit-exact model, so exactly the board's numbers. The
first version's numbers are in brackets; the warehouse changes (89.12) are in both:

| drive | position error, rms / max | heading max | odometry alone, rms / max | map walls right / found |
|---|---|---|---|---|
| seed 1 | 5.6 cm / 10.9 cm (5.5 / 9.2) | 1.1° (1.2) | 4.5 m / 9.6 m | 73 % / 85 % (82 / 91) |
| seed 2 | 3.7 cm / 6.5 cm (6.1 / 10.1) | 0.7° (3.1) | 3.8 m / 8.4 m | 85 % / 97 % (83 / 94) |
| seed 3 | 5.2 cm / 8.0 cm (8.2 / 14.2) | 0.9° (2.4) | 4.2 m / 9.1 m | 76 % / 92 % (65 / 84) |
| odometry 3x worse | 6.5 cm / 10.7 cm (6.2 / 9.9) | 2.4° (3.4) | 12.1 m / 24.4 m | 68 % / 80 % (83 / 95) |

"Walls right" is how many of the map's wall cells lie within a cell of a real wall, "found" how
many of the real walls the robot could see have a wall cell within a cell. With matching off, only
12 % of the wall cells are near a real wall:

![seed 1 and the harder drive: SLAM maps (left of each pair) and odometry-only maps](img/89-maps.png)

The position is as good as before or better on three drives and 0.3 cm rms worse on the fourth.
The map got less tidy on two drives: joining wall hits (89.7) also draws short chords across
corners and door jambs, and thickens some walls by a cell. Joining with less weight (6 instead of
24) brings the office maps back to 83-87 % right, but then one warehouse drive in two with people
walking gets lost, so the board keeps the full weight.

On the chip (Vivado 2023.2, 50 MHz): 9,687 LUTs, 8,446 flip-flops, 93.5 of 135 block RAM tiles (the
map takes 64, the three overlay layers 24) and 14 DSPs; worst setup slack +0.80 ns, hold +0.011 ns.
The worst path is the blur, penalty and 17-way compare of a score row in `sl_acc` (22 logic levels,
68 % of it routing); a pipeline stage there is the next step if the clock goes up.

What it doesn't do: close loops. When the robot comes back to a place it mapped long ago, a full
SLAM system would notice and correct the whole path; this one only matches against the map, which
works here because the map is good enough that the error never grows big. On a much bigger
building it would. The map is 25.6 m square around the start pose: a building that doesn't fit
needs a start pose near its edge (config `sx`, `sy`); past the map's edge the pose sticks there,
with nothing in the reply to say so.

## 89.12 In a warehouse

An independent review of the first version drove a warehouse through it (22 x 16 m, four rows of
12 m shelves, 540 beams out to 10 m, odometry whose turns come out wrong) and found two limits: in
three drives of five the pose crept about a metre backwards along an aisle, and with people walking
in the aisles it was lost within 8-12 s. `model/sl_warehouse.py` is a warehouse like that, written
again for this (the review's was a scratch script), with people who walk loops around the shelves
at 1.0-1.4 m/s and step aside to pass the robot. On it, the first version did worse than the review
saw: lost (more than 0.5 m off) within about a second in all ten drives, with or without people,
0.9-5.4 m rms over the tour. It starts in the middle of an aisle, where the far walls are out of
the lidar's reach.

**Why it creeps.** The review's guess was that older, more certain walls pull the match back. Part
of it, but watching the score grid along the aisle showed something bigger. In an aisle 2.5 m wide
most beams hit the side walls at a shallow angle, and there a lidar's beams land far apart: at 6 m
ahead the wall is 1.25 m to the side, and one degree of beam spacing moves the hit 34 cm along the
wall (at 10 m, 93 cm). So the map's side walls are rows of dots with unknown cells between them,
and the blur only reaches one cell. The next scan, 5 cm further on, puts its beams between the
dots; the candidate that puts them back on the dots is the one 5 cm behind, where the robot was
last time. The match takes it, maps the scan there, and the same thing happens again: the robot
stands still on the map while it drives on. Score differences along the aisle were a few thousand
out of 400,000, far more than the penalty of 4 a cell, which is why a bigger fixed penalty or a cap
on the cell score didn't fix it.

**The fixes**, all small in hardware:

1. Join neighbouring wall hits (89.7): the side walls become lines, and sliding along them scores
   the same, as it should. This is the one that matters; without it the board is lost in the first
   aisle whatever the penalty.
2. A penalty that grows with the beams used (89.4): once the walls are lines, the aisle really is
   flat along its length, and the odometry, which over one scan is good to a millimetre or two,
   decides. With the old fixed 4 a cell the noise in a flat score still moved it.
3. People count for little (89.2): hits on cells the map has as free add ldyn instead of locc.

Whole tours (`make -C slam eval-wh`, 3,000 scans, five minutes of driving):

| people walking | drives lost (> 0.5 m off) | position rms | position max | heading max | odometry alone, rms |
|---|---|---|---|---|---|
| none | 0 of 5 (first version: 5 of 5, within 1.1 s) | 6.4-12.2 cm (first: 1.6-4.5 m) | 13-33 cm | 0.9-1.3° | 6.0-7.0 m |
| three | 0 of 5 | 8.1-13.6 cm | 14-24 cm | 1.1-1.7° | 6.2-7.4 m |
| five | 0 of 5 (first version: 5 of 5, within 1.1 s) | 4.3-12.4 cm (first: 0.9-5.4 m) | 7-22 cm | 0.7-1.5° | 6.4-7.4 m |

Per drive in [slam/model/results_warehouse.md](../../slam/model/results_warehouse.md). The settings
were chosen on these worlds, so take them as tuned, not blind: the penalty was 128 a cell per 16
beams after 32 lost drives and 64 came close (50 cm), and lth 0 drifted in heading until lost in every drive.

**What's left.** The margins aren't wide. Joining wall hits with less weight, or a penalty of 32, loses some
of these drives again; the office map is less tidy than before (89.11). The people in the
simulation step aside when they pass the robot; in an earlier version of it one walked straight
through the robot, filling every beam at 20 cm, and the board was lost (a real person next to the
lidar blocks most of the view the same way; nothing here handles that). Someone who stands still
for a few seconds becomes a wall, as a pallet should. The review then ran this version in its own warehouse
(shelves 0.6 m deep, aisles 3.4 m wide, a building wider than the map so the start sits near its
edge, people who walk up and down the aisles at 0.8 m/s and don't step aside). With nobody about,
all seven drives stayed within 44 cm (12-19 cm rms), the creep gone. With people, three drives of
five were fine (25-29 cm at worst); in the other two the board was lost after 40 s and 79 s, both
the same way: someone walking just ahead of the robot down its aisle, the same way at about its speed. Their
back keeps stepping into cells they stood in a moment ago, which the map already has as a wall
(L > 0), so the ldyn gate doesn't apply; the match follows them and the robot slides back on the
map, about a cell a scan. Nothing here handles someone walking with the robot. And all
of it is simulation: no real lidar, warehouse or board yet.

![the warehouse, seed 1: nobody about (left) and five people walking (right); green the board's path, orange the odometry's](img/89-warehouse.png)

## 89.13 Try it

- Run `python3 slam/host/sl_host.py demo --model` and look at `slam_map.png`, then turn the
  blur off in `sl_model.py` (`BLUR = [0, 1, 0]`) and run it again.
- Make the odometry worse (`sl_world.py`'s `ODO_SLIP`) until the board gets lost. Which breaks
  first: position or heading? Widen k or the shift window and try again; what does it cost in clocks?
- Send a scan with the robot somewhere else entirely (a "kidnapped robot"): the search window is
  ±40 cm, so what happens? How would you search the whole map?
- Add loop closure: keep a few old scans and their poses, and when the robot is near one, match
  against it with a bigger window.
