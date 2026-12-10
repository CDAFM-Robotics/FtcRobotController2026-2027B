# BIOBUZZ game strategy by partner capability (red alliance)

Written Dec 10 2026 for bot 1.5. Rules are from the Competition Manual through Team Update 10; check later
updates before an event. Items marked **CONFIRM** are not measured or not ruled on yet.

## 1. What the points say

| Achievement | AUTO | TELEOP |
|---|---|---|
| LEAVE (off the perimeter wall at the end of AUTO) | 3 | - |
| PARK (at least partly in the LOADING ZONE) | 5 | 5 |
| HIVE TIP | 20 | 20 |
| POLLEN or NECTAR left in the upward CELL at the end | - | 2 each |
| POLLEN or NECTAR in a FLOWER we own | - | 2 each |
| Bottom NECTAR in a FLOWER | - | 5 |
| POLLEN or NECTAR in our GARDEN | - | 1 each |

Ranking points (all events except the FIRST Championship):

- **SWARM**: 16 combined LEAVE + PARK points. One robot can earn 13 at most (3 + 5 + 5), so **the partner must
  add at least 3**. This is the one ranking point a weak partner can lose for us.
- **POLLINATOR 1**: 4 TIPS in the match. **POLLINATOR 2**: 7 TIPS.
- Win 3, tie 1.

What follows from that:

1. A TIP is worth 20 in either period, and TIPS are also two ranking points. TIPS come first, all match.
2. Each TIP lets the alliance enter one NECTAR; all remaining NECTAR may be entered in the last 60 s. NECTAR may
   only go into a FLOWER in the last 60 s (G410). The top-most NECTAR owns the FLOWER.
3. Launching at a HIVE while it is tipping can stop the TIP from counting. Two robots shooting the same HIVE
   must not overlap.
4. A robot may control 4 SCORING ELEMENTS at most (G407).

## 2. What we can run today

| Program | Start | What it does | Ends |
|---|---|---|---|
| Red Garden with Hive | Garden side, one tile from the corner | Preload volley, look at the HIVE. Not tipped: Garden corner pickup and volley, red wall flower, far volley, far flower, park-and-shoot. Tipped: skips the Garden corner | Top corner of the LOADING ZONE (x 6-24, y 109-127) |
| Red Garden | Same | Same route without the HIVE look; shoots at the far flower | Bottom half of the zone (y 94) |
| Red Garden Push | Same | Preload volley, then drives up the red wall column and shoves the partner into the zone | Against the partner, below the zone |
| Red Flower | Far wall, third column | Waits (15 s, set with dpad in INIT), preload volley, far flower pickup and volley | Top half of the zone |

Timing of "Red Garden with Hive" (fresh battery, 28.5 s total): first volley done at about 3.5 s, on the far
side from about 20 s, last volley from the park spot at about 27 s. **CONFIRM** the corner volley time from a log.

Where it drives: the Garden corner, the red wall flower (y 48), then up the field at x 23-41, the far shoot
spot (24, 122), the far flower (48, 125), the top corner of the zone. It stays out of the 18 in square below
the zone (x 0-18, y 76.3-94.3), which is kept for a partner that cannot move.

Blue: there is no "Blue Garden with Hive" yet, and the blue programs have not been tuned like the red ones.

## 3. Ask every partner before the match

1. Where do you start, where do you drive, where do you end?
2. Which CELL do you shoot, how many balls, and at what seconds?
3. Do you take the Garden POLLEN or a FLOWER? Which one?
4. Can you add a start delay? Can you choose which half of the zone you park in?
5. How often does your auto actually work? (Plan on what they have shown, not what they hope.)

## 4. The plan for each kind of partner

### Case A: the partner cannot move

| | Plan |
|---|---|
| AUTO | We run **Red Garden with Hive**. The partner is placed touching the red wall in the square just below the LOADING ZONE, able to roll toward it. Their four preloads sit with them. |
| TELEOP | Early, push the partner until it is just over the zone tape (1-2 in is enough; do not fill the zone, the human player enters NECTAR there). Then cycle for TIPS alone. |
| End | We park in the top half. |
| SWARM | Us 13 + partner's TELEOP PARK 5 = 18. |

- **CONFIRM with the head referee** that a pushed robot earns PARK ("a ROBOT must move so that it is at least
  partially in the LOADING ZONE").
- If the referee says no, SWARM is not reachable; run the full auto anyway and play for TIPS and the win.
- Fallback if the TELEOP push looks risky: **Red Garden Push** in AUTO (partner gets 3 + 5 and keeps the park
  for TELEOP), at the cost of our Garden and flower cycles.
- Their motors must not be braking. Ask them to leave the robot off, or not to start an OpMode.

### Case B: the partner can only leave or park

| | Plan |
|---|---|
| AUTO | We run **Red Garden with Hive**. The partner starts on the red wall next to the zone, drives into the **bottom half** in the first seconds and stays. |
| TELEOP | They stay out of our shooting lanes: collect POLLEN to our GARDEN, or carry NECTAR to FLOWERS in the last 60 s. We cycle for TIPS. |
| End | Partner back in the bottom half by 10 s left; we take the top half. |
| SWARM | Leave only: 13 + 3 = **16, no margin** - one missed park of ours loses it. Park in AUTO and TELEOP: 13 + 13 = 26. |

- If they can only leave, ask them to end AUTO partly in the zone anyway; it is the same short drive.
- If they must start on the Garden side, they have to be gone before our Garden corner pickup (we are there
  from about 4 s).

### Case C: the partner can shoot its preload, leave and park

| | Plan |
|---|---|
| AUTO | We run **Red Garden with Hive**. The partner starts on the far side, shoots its preload, and is parked in the bottom half **by 15 s**, before we arrive at about 20 s. |
| Shooting order | We shoot at 0-3.5 s. Ask them to shoot **after 5 s**, so their four balls land after our volley has finished moving the HIVE, and to hold if the HIVE is moving. |
| TELEOP | Two shooters on one HIVE: one robot shoots while the other collects, then swap. Never both at once. |
| SWARM | 26. |

- Their balls add to ours in the same CELL, so their volley can complete a TIP that ours started, or start a
  new count. Our program only looks at the HIVE once, after our first volley, and does not see theirs.
  **CONFIRM** whether that changes our branch choice once the corner look is back.

### Case D: the partner guarantees one volley into the CELL (one reliable TIP or most of one)

| | Plan |
|---|---|
| AUTO | As Case C, but agree the order exactly. Recommended: **we shoot first (0-3.5 s), they shoot at 6 s or later**, then they park in the bottom half by 15 s. |
| Why this order | Our first four balls alone do not always tip the HIVE. Their volley on top of ours makes the first TIP near certain, and it lands while we are in the Garden corner, not while we are shooting. |
| Our later volleys | Corner, far side and park spot, all into whichever CELL is up. They must have stopped shooting before each one. |
| TELEOP | Alternate volleys as in Case C; count TIPS aloud toward 4 and 7. |

### Case E: the partner can make two TIPS on its own

Give the stronger auto the side it needs and take the other.

| Their auto works on | We run | Field split |
|---|---|---|
| The Garden side | **Red Flower**: wait (set the delay so our preload lands between their volleys), shoot, far flower, park top half | They keep everything below y 90; we keep the far wall and the far flower |
| The far side | A Garden-side-only routine: **not written yet** (see section 6). Until then, **Red Garden with Hive** only if they are parked by 15 s; otherwise **Red Flower** is not possible either and we should ask them to delay | We keep the Garden corner and the red wall flower |

- Park halves must be agreed: both of our far-side programs end in the top half.
- With two strong autos the limit is the HIVE, not the robots: agree shooting windows by the clock.
- TELEOP: both cycle, one shooting at a time; aim for 7 TIPS.

## 5. Rules that apply in every case

- **One shooter at a time** on the HIVE, and nobody shoots while it is moving.
- **Zone halves**: we end in the top half with "Red Garden with Hive" and "Red Flower", the bottom half with
  "Red Garden". The partner takes the other half.
- **Our lane** up the field is x 23-41 between y 60 and y 105. A partner driving there between 12 s and 20 s
  will be hit.
- **Fresh battery every match.** At 12.0 V resting the far-side volley failed (Dec 9, 23:36 run).
- **The preload volley gate stays at 1.0 s**; shorter left the fourth ball behind.
- **Last 60 s**: NECTAR into FLOWERS, then park. A park is 5 points and part of SWARM; do not trade it for one
  more volley.

## 6. Missing pieces

| Gap | Needed for |
|---|---|
| Referee ruling on a pushed robot's PARK | Case A |
| How many balls tip the HIVE, and how long a TIP takes | Shooting order in Cases C-E |
| A HIVE look that catches a slow first-volley TIP | All cases |
| Garden-side-only routine (preload, Garden corner, red wall flower, shoot, park bottom half) | Case E, far-side partner |
| Start delay and park-half choice in INIT for "Red Garden with Hive" | Cases C-E |
| "Blue Garden with Hive" and tuned blue paths | Any blue match |
| What bot 1.5 can do with NECTAR in TELEOP (launch it? place it in a FLOWER?) | The TELEOP rows above |
