# finley — design notes

Why the thing is built the way it is. Most of what follows is reasoning that
isn't recoverable from the code: options that were considered and rejected,
invariants that look arbitrary until you know what broke without them, and
numbers that were measured rather than guessed.

`README.md` covers what the pieces are and how to run them. This covers why.

## What this is

A game about swarm robotics, simulating an OHT (overhead hoist transport)
system — the ceiling-mounted robots that move FOUPs between tools in a
semiconductor fab. Little boxes on rails carrying little boxes.

The intended fun is **tuning dispatch parameters and watching emergent
behaviour**, not building a fab simulator. Planned UI is a cute isometric
rendering on one side, dispatch controls on the other, with speed controls to
run faster than real time. A graphical map editor is a later maybe.

**Why OHT and not self-driving cars** (this was considered and rejected):
self-driving pulls you into continuous space — steering, acceleration,
collision geometry, perception noise — and the coordination problem gets buried
under control problems. OHT gives a discrete graph and discrete decisions, so
every choice is legible and you can see *why* the system jammed. No overtaking
means congestion is genuinely emergent. Throughput is a natural score and
gridlock a natural failure mode.

## Domain background

Real fab OHT is **centralized and hierarchical**, not swarm-like: MES decides a
lot needs moving, MCS turns that into transport jobs and usually computes the
route, the vehicle handles only local reflexes (headway sensing, speed control,
hoist sequence, SEMI E84 handshake at load ports). Junctions use
permission/blocking zones like railway block signaling, not peer-to-peer
negotiation.

Two structural facts matter more than the control architecture for simulation
realism: rails are **unidirectional** (no head-on deadlock, the map is a
directed graph) and vehicles **cannot overtake** (a vehicle doing a 15–20s
hoist cycle blocks everything behind it, so congestion propagates backward like
traffic waves).

Decentralized approaches exist in the literature — contract-net auctions,
pheromone-style congestion avoidance — if you later want the game to lean
harder into emergence.

## Design decisions and why

**Rust core, compiled to WASM for the UI.** Same core runs headless at full
speed for batch policy sweeps and in the browser for the game. Zero
dependencies (hand-rolled JSON parser) to keep the WASM bundle small.

**Policies are data, not code.** This was the central design tension: the user
wanted the widest possible configuration space (sliders felt limiting) but
didn't want simulation internals leaking to the player. Resolved by copying how
fabs actually work — a **weighted scoring function over named criteria**. Fab
IEs tune weights over terms like distance to pickup, lot priority, time waiting,
slack to due date, downstream starvation risk, route congestion.

The richness lives in the *basis*, not in a menu of presets. "Nearest vehicle
first" is not something the player selects — it's what you get when distance
weight is high and everything else is zero. Every term names something a fab
person would recognize; nothing about the movement resolver or tick counters is
exposed. If arbitrary policy code is wanted later, embed Rhai.

Three separate scoring functions, because they produce different pathologies:
job→vehicle assignment, route cost, idle-vehicle repositioning. Plus
**conditional profiles** — trigger conditions that swap the active weight set
(`backlog_above`, `queue_depth_above`, `starvation_above`) — which is how fabs
get policy structure without a scripting language.

**Three config documents, not one:** map (grid + track + machine placement),
scenario (vehicles, arrival rate, recipes, seed), policy (weights). Splitting
them is what lets you run one map against many scenarios and one scenario
against many policies.

**Track as a bitmask, 0–15.** Each cell holds the OR of its *allowed exit
directions* (N=1 E=2 S=4 W=8); 0 means no track. The user's first sketch was
0/1/2/4/8 — one direction per cell — which can't express a junction. The
directed graph is implicit; no edges stored anywhere.

**One cell = one vehicle length.** Load-bearing invariant. If grid resolution
is raised later for smoother animation or finer machine footprints, either
vehicles must claim k cells or they silently get shorter and headway stops being
physical.

**Fixed integer tick, seeded RNG, deterministic.** Comparing policies is
meaningless unless two runs see an identical job stream. Also gives replay and
headless batch runs.

**Headless core with no rendering imports.** `World::snapshot()` returns
struct-of-arrays. For the WASM layer: **do not serialise the snapshot per
frame** — expose pointers into the flat `Vec`s and read linear memory from JS as
typed arrays, or you eat most of the reason for choosing Rust.

**Recipes name machine *kinds*, not specific tools**, so the dispatcher chooses
between identical tools — that's where load balancing lives. Reentrant flows
(lots revisiting litho five or six times in reality) are just repeated kinds,
which concentrates traffic and creates natural hotspots.

**One movement primitive covers driving, curving, and hoisting.** A vehicle has
`ready_in` ticks before it may act again; entering a cell charges by manoeuvre
(straight 1, curve 3 — real OHTs slow substantially through curves, which is the
cheap knob that makes layout geometry matter), and a hoist is the same mechanism
with a much bigger number. A hoisting vehicle is just an ordinary blocked cell
for 20 ticks.

## The movement resolver

Naive per-vehicle iteration breaks trains: six vehicles nose-to-tail all wanting
to advance would each see the cell ahead occupied and stall, so the train creeps
one vehicle per tick and produces phantom congestion. The whole tick resolves as
a unit instead:

1. Each ready vehicle proposes a target cell (or nothing).
2. Contested cells go to one winner by priority rule; losers stall.
3. Iteratively move anyone whose target is now free, until quiescent.
4. Whatever remains forms a wait-graph. Find cycles.

**Deadlock taxonomy — this distinction matters and has tests asserting it:**
- A fully packed cycle where every member wants the next cell is a legal
  **rotation**, moved atomically. Not a deadlock.
- A chain terminating in a hoisting vehicle is a **transient stall**. Not a
  deadlock either — it clears when the hoist finishes.
- Movement deadlock proper appears as a cycle whose members aren't all
  proposing.
- **Resource deadlock** (lots waiting on ports that will never free) is a
  separate problem with its own detector, and it turned out to be real rather
  than theoretical — see "The deadlock that actually happened" below.

Current merge priority rule: loaded vehicles and long-blocked vehicles win
contested cells. Swapping this for pure FIFO changes fab behaviour a lot and is
worth exposing as a tunable.

## Implementation notes

The core has no dependencies, deliberately: the same crate compiles to wasm for
the UI and every byte of dependency shows in the bundle, which is also why the
JSON parser is hand-rolled.

Routing searches over `(cell, heading)` states rather than plain cells, because
curve cost depends on arrival direction. Dispatch builds one distance field per
idle vehicle rather than one Dijkstra per candidate pair; the other way round
costs thousands of searches per tick.

## The web UI

Top-down, not the isometric this document originally specified. Isometric is
the eventual game's look; what was needed first was a view that makes emergent
congestion legible, and a flat heat overlay does that better than a diagonal
projection. It draws from the same snapshot data, so isometric can layer on
later without touching the core.

The page ticks the real simulation rather than replaying a recording, because
the loop the game is about — change a weight, watch the fab respond — does not
exist otherwise.

The boundary is deliberately thin. `crates/ohtsim-wasm` is a raw C ABI rather
than wasm-bindgen, so the core stays dependency-free and there is no JS
toolchain to keep current. Two rules hold it together:

- **Nothing is serialised per frame.** `World::snapshot_into` refills flat
  `Vec`s in place and the shim hands JS pointers into them. Serialising every
  tick would eat most of the reason for choosing Rust.
- **Static map geometry never crosses the boundary.** JS already fetched the
  map JSON to construct the world, so it reads track bits, machine rectangles
  and port cells from that. One source of truth.

On the JS side: re-derive every typed-array view from `memory.buffer` each
frame, because growing wasm memory detaches the old ones, and treat every
pointer as valid only until the next tick.

Both targets must agree. The sim is deterministic, so if wasm and native
diverge, something in the port is target-dependent and the UI is showing a
different fab from the one the runner reports on — `web/verify.mjs` guards
that. Checked in a real browser: paused and stepped to exactly tick 2000, the page
and the runner both give 24 lots created, 8 completed, 45.2% utilisation, 3.34
mean backlog.

Machine footprints are drawn *under* the track. That is not an overlap bug:
rails are ceiling-mounted, so they legitimately run over tools, and the sim
ignores machine `w`/`h` entirely — they are presentational only.

### How the design was validated before any of it compiled

A Python prototype of the resolver came first, with tests for the train,
merge, rotation, and false-deadlock cases; those tests were then ported into
`src/movement.rs`. A full Python implementation of the same model ran the demo
map end to end, and `scripts/gen_demo.py` (then `gen_map2.py`) generated and
validated the demo map. The Python simulator and its per-tick trace tool have
since been retired — see *Validating changes* below.

### Two bugs the reference implementation caught

**Parking was on the main loop.** One idle vehicle parks, the loop is severed,
the fab gridlocks — zero lots completed in 6000 ticks. Fixed with parking
**spurs** (short branches that leave the loop and rejoin it). Two rules fall
out: routing must never path *through* a spur (`Router::set_avoid`), and a
vehicle must only target parking that is currently free — otherwise it queues
for an occupied spur while sitting on the main line, which is the blockage spurs
exist to prevent.

The second rule was only half-implemented: it checked which spurs were occupied
*now* but not which ones another vehicle was already driving to, so two vehicles
still committed to the same empty spur. See the porting bugs below.

**Arrival rate wasn't set against the bottleneck.** litho at 2 tools × 2
chambers / 120 ticks, visited twice per lot, caps the fab near 16.7 lots per
1000 ticks. The scenario released 45, so every policy looked identically
terrible. Baseline is now 12.

### Three bugs found porting to Rust

Once it compiled, `default` reproduced the Python reference exactly — 77 lots,
p95 3191, 31.9% utilisation, 6.52 backlog, 45 stuck recoveries.
`starvation_biased` did
not: 11 lots against the reference's 79, with arrivals themselves choked off
because the source had backed up. `src/bin/trace.rs` dumps per-tick state so
the two implementations can be diffed line by line; that located all three.

- **Vehicle placement strided** through the parking pool as
  `pool[(i * 7 + 1) % len]` instead of walking it in order. Parking is listed
  as spur pairs, so map order is meaningful.
- **The hungriest tool was picked with `max_by`**, which returns the *last*
  maximum. Early in a run every tool is equally starved, so that tie-break
  alone decided where the whole fleet went to wait.
- **Prepositioning collapsed its target set to a single spur.** This was the
  real one. Straight-line distance to a tool is a crude proxy on a directed
  track graph and ties are common on a symmetric map, so a coin flip decided
  where the fleet waited — flipping it moved throughput from 11 lots to 72.
  Worse, committing to one cell meant every idle vehicle chose the *same*
  empty spur; the losers arrived to find it taken and re-decided from where
  they stood, which is the main line. An idle vehicle sat on the loop for 43%
  of the run, worst at the sink and cmp2 port cells.

The fix: exclude spurs another vehicle is already driving to, keep every spur
tied for nearest and let the router choose among them by real route cost, and
fall back to any free spur when the starvation-biased target is unreachable.
Keeping the line clear outranks the starvation preference.

### Where that leaves the numbers

Over 20 000 ticks, after the fix:

| | default | starvation_biased |
|---|---|---|
| lots created | 177 | 170 |
| arrivals deferred | 23 | 30 |
| completed | 164 | 156 |
| p95 cycle | 2210 | 2249 |
| fleet on a job | 94% | 96% |
| mean backlog | 2.89 | 3.35 |
| deadlocks | 0 | 0 |
| resource deadlocks | 0 | 0 |
| stuck recoveries | 0 | 0 |

**This invalidates the design claim the old table supported.** The previous
numbers showed near-identical throughput with very different tails, and the
conclusion drawn was "that tradeoff is the game." That tradeoff was partly an
artifact of the prepositioning bug. Once it was fixed, one policy came out
ahead on throughput, tail latency and backlog together. Which one has since
flipped — when this section was first written it was `starvation_biased`; now
it is `default`, as above, and over 200 000 ticks too — but either way the two
shipped policies demonstrate no tradeoff. One is simply better.

Both are transport-limited: the fleet spends 94–96% of its time on a job, and
the arrivals the scenario offers beyond that are deferred at the WIP cap rather
than released. `starvation_biased` keeps its vehicles slightly busier and gets
less out of them.

Making the tradeoff visible again is now the most interesting open question,
and it is a game-design question rather than a bug: it probably means tuning
the shipped weight sets so each wins on a different axis.

## Known rough edges

- ~~Stuck-vehicle recovery fires 45 times per 20k ticks.~~ Now zero under both
  policies. The stalls this flagged for investigation turned out to be vehicles
  halting on the main line with no spur free — see below.
- ~~An idle vehicle can end up stopped on the main line when every spur is
  taken.~~ Such a vehicle circulates instead: it loiters around the loop one hop
  at a time and parks the moment a spur frees. Rails are one-way and nothing
  overtakes, so a halted vehicle is a wall — that accounted for 9,413
  vehicle-ticks of blocking per 20k under `default`, and 136 afterwards. The
  remainder is the single tick between finishing a job and deciding where next.

- ~~Utilisation counted circulating as busy.~~ It counted every vehicle that
  was not parked, so circulating, driving to a spur, prepositioning, and even
  sitting on a spur waiting out the dwell timer all read as work: the default
  policy's figure rose from 32% to 49% here without any more transport being
  done, and on the fab it read 67.5% for a fleet that was on a job 50.0% of the
  time. It now counts only vehicles on a job, from assignment until the lot is
  down (`Vehicle::has_job`), and driving with no job is reported beside it as
  repositioning. That is also the figure that matches dispatch's own count of
  assignable vehicles — on the fab, 14.6 of 30 free means about half on a job,
  which the old 71% could not be squared with. Utilisation figures in the
  historical sections — porting, the spur bug — predate the change and used the
  old count.
- ~~No resource-deadlock detector.~~ There is one now, and it found a real
  deadlock — see below.
- ~~No buffers or stockers.~~ Built, measured, and removed: at the shipped cap
  they were neutral on throughput (2372 lots with, 2385 without), so they were
  paying two transport moves where one would do. What they bought was tolerance
  for a badly-set cap, which is not worth the model complexity while the cap is
  the thing being tuned.
- Dispatch's delivery-cost term seeds its search with an arbitrary legal heading
  out of the pickup, so it can be off by one curve. Immaterial for ranking.
- Resource deadlock is detected but never recovered from. Deliberate for now —
  a wedged fab is a legible failure state and the cap is the control that avoids
  it — but it does mean a bad cap produces a run that goes quiet rather than one
  that visibly degrades.

## The deadlock that actually happened

Recipes are reentrant — litho, etch, cmp, litho — and every place a lot can rest
is finite: input ports, chambers, output ports, buffer slots. Admit enough lots
to fill them all and the tools end up holding finished lots for each other in a
cycle:

```
litho1/litho2  hold finished lots needing etch,  out-ports full
etch1/etch2    hold finished lots needing cmp,   out-ports full
cmp1/cmp2      hold finished lots needing litho, out-ports full
```

Nothing in transit, vehicles idle, jobs pending that can never be assigned. It
is permanent: the fab completes 647 lots and then nothing, ever. The metrics
look merely disappointing rather than broken, which is why it went unnoticed.

**The fix is release control, not storage.** Buffers were tried first and were
the wrong answer — they moved the failure from tick 12,000 to tick 90,000 and
made it look fixed at any horizon short of that. Storage is finite too; filling
it just takes longer.

Capping work in progress is what actually prevents it, and it is what real fabs
do. The scenario now carries `wip_cap`: a lot that would arrive while the fab is
at its cap is not released, and waits outside the line.

### The operating curve

Sweeping the cap on the *demo* map over 300 000 ticks, default policy:

| cap | completed | throughput | p95 cycle | mean WIP | deadlock |
|---|---|---|---|---|---|
| none | 647 | 2.16 | 5008 | 28.6 | **terminal** |
| 8 | 1865 | 6.22 | 1481 | 7.2 | none |
| 12 | 2290 | 7.63 | 1856 | 10.6 | none |
| **16** | **2372** | **7.91** | 2636 | 14.2 | none |
| 20 | 2329 | 7.76 | 3471 | 17.8 | none |
| 24 | 2210 | 7.37 | 4488 | 22.0 | none |
| 28 | 1096 | 3.65 | 5279 | 26.2 | **terminal** |

This is the classic characteristic curve. Throughput peaks around 16 and then
falls while cycle time keeps climbing — past the peak, extra WIP buys queueing
and nothing else. The demo scenario ships at 16, which is also roughly what
Little's law predicts from the bottleneck, and which leaves a wide margin below
the ~28 where the fab dies.

Capped at 16 the fab runs clean for **1 000 000 ticks** under both policies. The
earlier claim that buffers fixed it rested on a 50 000-tick run, which was
simply too short to see the failure — worth remembering before declaring this
one fixed either. The fab map has the same curve with a sharper edge; see
"The cap is a cliff" above.

### What buffers are actually for

Not this. At the shipped cap the fab completes the same number of lots with them
and without (2372 against 2385 — marginally *better* without, since a buffered
lot costs two transport moves where one would do).

What they buy is tolerance. They widen the range of caps that stay safe: at a
cap of 24 the fab runs with buffers and dies without. So they turn a
badly-set cap into degraded throughput rather than a dead fab, which is worth
having, and there is a test asserting exactly that and nothing more.

### A note on load ports

Real 300mm tools do **not** have separate input and output ports. They have two
to four SEMI E15.1 load ports, and those are bidirectional: a FOUP docks at one,
the EFEM robot moves wafers into the tool and returns them to the same FOUP on
the same port, and the carrier sits there for the whole visit.

Worth knowing, and worth not confusing with the deadlock. Bidirectional load
ports would not have fixed it either — the cycle would form on load ports
instead of output ports. The in/out split is kept for now because it is legible:
a lot visibly moves from an in-bay to an out-bay, and backpressure is obvious on
the map.

## Fleet size and the spur bug

Half the fleet was dead for most of this project's life. Vehicles that parked on
the inner cell of a two-cell spur could not route out of it — routing refuses to
path *through* a spur, and taken literally that forbids leaving one too — so
they were unreachable in every distance field, never scored by dispatch, and
never moved. The `default` policy's 49% utilisation was four working vehicles
out of eight.

With all of them live the map turned out to be over-fleeted. Throughput peaks
around five to seven vehicles and collapses at eight: 65% of vehicle time
blocked, an 83-cell loop saturated by 20-tick hoists with no overtaking. Between
six and seven it is also chaotic, swinging between 165 and 1780 lots depending
on the WIP cap. The scenario ships **five**, which is stable and beats the old
eight-with-four-dead.

Two lessons worth keeping. A fab with half a fleet still completes lots, so
nothing failed loudly — there is now a test asserting every vehicle carries a
job. And fleet size and WIP cap interact: they are two knobs on the same curve,
and neither can be tuned alone.

## The fab map

The demo map was a nine-tool loop, and the section below on the weights explains
why that was fatal to the premise: dispatch almost never had two candidates to
choose between, so the configuration space was inert. `maps/fab.json` exists to
fix that, and it is generated rather than drawn — `scripts/gen_fab.py`.

**Layout.** 31x17, a one-way Manhattan grid: a clockwise perimeter with interior
aisles alternating direction, 247 track cells, 39 junctions. Twenty tools sit in
a 4x5 arrangement of blocks, each block carrying one tool body, four load ports
on the aisle above it, and a one-cell parking spur. Every tool gets **four**
ports — two in, two out — because two was not enough: with one in-port and one
out-port per tool the fab spent most of its time with dispatch unable to find a
free destination, which is both slow to simulate and boring to watch.

The generator places bodies against their own ports, and a body may overlap a
spur but a port may not. `validate.rs` runs on the result: the first generated
map passed the generator's own connectivity check and was rejected by the Rust
validator for exit bits pointing off the edge of the grid, which is why there is
now a test asserting both shipped maps validate.

**The flow.** One recipe, 69 moves: deposition x16, clean x14, litho x13,
etch x8, cmp x7, furnace x5, implant x5, and one visit to test. That is the
specified 68 plus a clean between two back-to-back furnace steps, which batching
turned out to need (see "The batch furnace" below). It is reentrant by
construction — a lot returns to litho thirteen times — which is what makes the
fab a circular-dependency machine and the WIP cap load-bearing. The tool mix is
set against that: five litho tools at 108 ticks each, three deposition at 48,
two each of etch/cmp/implant/clean, two batch furnaces running boats of four for
288 ticks, and one test station.

**The time scale.** One tick is **five seconds**, recorded as `tick_seconds` in
the scenario. The core never reads it; it exists so the UI can put a duration
next to a tick count. Five seconds is about one vehicle move, so movement stays
legible at 1x, and process times are compressed roughly 5x from real ones —
which puts the process-to-transport ratio around 1.8:1 rather than a real fab's
~90:1. That compression is deliberate: at a realistic ratio the vehicles would
be idle almost always and there would be nothing to watch. What matters for the
premise is that the ratio is high enough for the fleet to have slack and low
enough that transport still binds.

**Where it lands.** 30 vehicles, cap 32, arrivals 4.0/1000. Litho is busy
68% of the time and the furnaces 92%, the fleet is on a job 51% of the time,
mean cycle time is about 12,450 ticks (17 hours), and throughput is 2.43 lots
per 1000 ticks — about 42 a day.

And, the point of the exercise, dispatch now has candidates to rank. Measured
inside `dispatch::plan` over 120,000 ticks, before batching:

| | demo loop | fab, cap 32 |
|---|---|---|
| mean assignable vehicles (all ticks) | 0.24 | **14.60** |
| ticks where dispatch plans at all | 6.7% | **24.6%** |
| ticks where it ranks more than one candidate | 4.2% | **15.7%** |
| mean candidates per planning call | 2.3 | **22.6** |

Ten times the candidates and four times the frequency. The cap trades those
against each other rather than simply raising them: a lower cap plans less often
but ranks *more* candidates each time, because fewer lots in the fab means more
free destination ports to choose between. Across caps 28 to 36 the share of
ticks with a real choice only moves from 14.4% to 16.8%, while mean candidates
per call moves from 32.1 down to 16.5.

### The cap is a cliff

Sweeping the cap over 1 000 000 ticks and twelve seeds, with the batch furnace:

| cap | throughput /1k | p95 cycle | fleet on a job | seeds that wedged |
|---|---|---|---|---|
| 28 | 2.21 | 12,670 | 44.8% | 0/12 |
| 30 | 2.32 | 12,903 | 47.9% | 0/12 |
| **32** | **2.43** | **13,143** | **50.9%** | **0/12** |
| 34 | 2.53 | 13,417 | 53.8% | 0/12 |
| 36 | 2.62 | 13,717 | 56.4% | 0/12 |
| 40 | 2.65 | 14,437 | 59.6% | 5/48 |

(The 40 row is 200 000 ticks and 48 seeds, as is a check that 32 and 36 stay
clean on all 48. Throughput is averaged over the seeds that survived; a wedged
run completes nothing after it dies, so including it would mix two different
questions.)

Nothing degrades on the approach — throughput rises monotonically right up to
the edge, and three of the five seeds that die at 40 die by tick 17,000,
during the fill transient, and stay wedged; the other two last until 75,000 and
132,000. Before batching the edge
was lower: 36 wedged two seeds in twelve, one of them at tick 13,294. Either
way it is why a cap tuned on one seed is a cap tuned on one coin flip: at 36
the old fab looked clean on the shipped seed for a million ticks, and it was the
*sweep's* noise figure that gave it away — a seed-to-seed spread of ±1.34 on a
mean of 1.79 is not noise, it is one run in three having died.

Two consequences. `wip_cap` ships below the edge with margin rather than at the
throughput maximum. And `tests/integration.rs` runs six seeds through the fill
transient, because that is the window where the failure lives and it is cheap to
cover.

The margin belongs to the shipped fleet and the shipped policy, not to the cap.
With 14 vehicles the default wedges one seed in twelve at 36, and three
dispatch settings wedge it at 32 — see "At 14 vehicles the weights matter".

### Making dispatch affordable

The fab map ran at 13.8k ticks/second, and profiling said 88% of the tick was
inside `dispatch::plan`. It was building one full-map distance field per idle
vehicle plus one per pending pickup — around fourteen Dijkstras a planning tick,
to read a few dozen numbers out of them.

Three changes, in order of what they bought:

1. **Search backwards from the pickup, not forwards from each vehicle.** The
   per-vehicle term dispatch needs is "what does it cost this vehicle to reach
   that pickup", and a WIP-capped fab runs at roughly two pending jobs and a
   dozen free vehicles. One reversed search per pickup answers it for all of
   them. The field is indexed by `(cell, heading)` state rather than collapsed
   per cell, because a vehicle has a definite heading and a per-cell minimum
   would hand it the cost of a turn it cannot make.
2. **Do not expand states nothing can arrive in.** A reversed search relaxes
   into every `(cell, heading)` pair, but on one-way track most of those are
   states no cell steps into — sinks in the reversed graph. Recording their cost
   without putting them on the heap cut the search's state space about fourfold
   and was the single biggest win.
3. **Ask for delivery costs one target at a time.** The forward field from a
   pickup was only ever read at the free in-ports of the tools that run the next
   step — a handful of cells. A search that stops when it reaches its target is
   an order of magnitude cheaper than one that fills the map.

**13.8k to 50.7k ticks/second**, with the same lots completed and the same p95.
The router also caches `Grid::step` and its inverse as flat tables at
construction, so the searches no longer pay two divisions per edge; the grid is
fixed for the life of a `Router`, which an editor will have to respect by
building a new one.

A fourth change was tried and **removed**: memoising "this exact situation
already produced an empty plan, so do not replan". It was worth 30x before the
three above, and nothing at all after them — 0.2% of planning ticks skipped, no
measurable difference either way. Worse, it did not help the case it was written
for. A wedged fab does not stop assigning: dispatch keeps sending vehicles to
collect lots whose destination fills before they arrive, so the plan is
non-empty every tick and the memo never applies. That is worth knowing about the
deadlock independently of the optimisation — it is a livelock, not a stall,
which is why the fab still looks busy on the map after it has died.

A correctness note, since a reversed Dijkstra is easy to get subtly wrong: it
was cross-checked against the forward field over 7200 `(start, heading, target)`
triples with non-uniform congestion, and agreed to 3.2e-7 relative — float
rounding, since the two sum the same path in opposite orders. That rounding does
flip the occasional scoring tie, so metrics move in the last digit.

## Do the weights actually do anything?

The design premise is that the interesting behaviour lives in the *basis* of
weighted criteria rather than in a menu of presets. `cargo run --release --bin
sweep` tests that: it moves one knob at a time from the shipped default over
200 000 ticks and four seeds, and prints the seed-to-seed spread so an effect
can be read against the noise it has to beat.

At the shipped operating point (five vehicles, cap 16) the answer is mostly no.
Throughput swing across each knob's whole range, against a seed-to-seed spread
of **±0.03**:

| knob | swing | |
|---|---|---|
| `idle.mode` | 8.33 | `StayPut` collapses the fab to 0.27/1k |
| `dispatch.travel_to_pickup` | 4.26 | all of it between 0 and 1; ≥1 is flat |
| `dispatch.dest_congestion` | 1.68 | monotonic, and lower is better than the default |
| `dispatch.lot_wait` | 0.65 | raising it hurts |
| `dispatch.dest_queue` | 0.44 | |
| `dispatch.dest_starvation` | 0.27 | |
| `dispatch.steps_remaining` | 0.09 | |
| `dispatch.lot_priority` | 0.07 | |
| `route.congestion` | 0.06 | |
| `route.curve` | 0.05 | |
| `congestion_decay` | 0.04 | at the noise floor |
| `idle.dwell_before_move` | 0.00 | bit-identical runs |

Two of the three that move anything are "do not set this stupidly" rather than
tuning: `StayPut` parks vehicles on the main line, and `travel_to_pickup = 0`
means ignoring how far away the vehicle is. Above those cliffs everything is
flat. Tuning the best settings together gains 1.4% over the shipped default, and
they do not compose — `travel_to_pickup` and `dest_congestion` are substitutes,
not additive.

### Why: dispatch has nothing to choose between

At five vehicles the fab is transport-saturated, on a job 95.1% of the time,
and the mean number of vehicles available to assign is **0.24**. Both more than one
idle vehicle and more than one pending job — an actual choice — happens on
**2.3% of ticks**. A weighted scoring function over criteria cannot express
anything when there is one candidate.

At six vehicles that rises to 22.7% of ticks, ten times the choice. But six is
also where the fab turns chaotic: the seed-to-seed spread goes from ±0.03 to
**±2.69**, as large as the effects themselves, so the bigger swings there are
the job stream rather than the policy.

So the configuration space is inert on the demo map, and the game premise does
not hold there. The fix was not a policy change: the loop is too small for a
fleet with slack in it, so there is never a decision worth making.

**That is what `maps/fab.json` is for.** On it, at 30 vehicles and the shipped
cap, the mean number of assignable vehicles is **14.60** and dispatch ranks a
mean of **22.6 candidates** whenever it plans — ten times the demo map, with
litho around 71% busy and about half the fleet on a job. See the table above. The numbers that
made the premise fail are the ones the new map was designed against, and there
is a test asserting them so a scenario edit cannot quietly undo it.

### And the weights still do not earn their keep

They do not. Swept on the fab map over 400 000 ticks and three seeds, at three
fleet sizes, the answer is the same as on the demo map — and this time it is not
because dispatch had nothing to choose between.

Sweeping the fab needs care first. Mean cycle time is around 12 000 ticks, so a
cheap sweep is mostly fill transient; and the first attempt reported a
seed-to-seed spread of ±1.34 on a mean of 1.79, which was not noise at all but
one seed of three hitting the WIP cliff. Past the transient and below the cliff
the noise floor is **±0.01**, which makes small effects readable for the first
time. Read the deadlock column before the throughput column.

Throughput swing across each knob's whole range, at four fleet sizes:

| knob | 18 veh | 22 veh | 30 veh | 30 + boats | 14 + boats | |
|---|---|---|---|---|---|---|
| `idle.mode` | 0.81 | 2.43 | 2.52 | 2.39 | 0.01 | `StayPut`; completes *nothing* at 22 and 30 |
| `dispatch.travel_to_pickup` | 0.84 | 0.96 | 1.05 | 1.33 | 1.16 | all of it at 0, which also wedges seeds |
| `dispatch.dest_congestion` | 0.12 | 0.81 | 0.12 | 0.12 | 1.13 | one wedged seed at 22; at 14, 4 and 16 wedge two of four |
| `dispatch.steps_remaining` | 0.08 | 0.04 | 0.86 | 0.03 | 1.74 | −4 wedged a seed at 30 before boats, and all four at 14 |
| `route.curve` | 0.05 | 0.07 | 0.08 | 0.08 | 0.05 | monotonic; lower is better |
| `route.congestion` | 0.05 | 0.05 | 0.07 | 0.06 | 0.03 | monotonic; *higher* is better |
| `dispatch.dest_queue` | 0.06 | 0.05 | 0.04 | 0.04 | 0.15 | only 64 hurts |
| `dispatch.lot_wait` | 0.04 | 0.01 | 0.01 | 0.02 | 0.19 | |
| `dispatch.dest_starvation` | 0.03 | 0.01 | 0.02 | 0.02 | 0.06 | |
| `dispatch.lot_priority` | 0.02 | 0.01 | 0.01 | 0.01 | 0.02 | |
| `congestion_decay` | 0.00 | 0.01 | 0.01 | 0.00 | 0.01 | |
| `idle.dwell_before_move` | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | see below |
| `batch.max_wait` | | | | 0.10 | 0.08 | all of it a loss; see "The batch furnace" |

Every large number is a collapse or a deadlock, not a tuning gain. Strip those
out and, from 18 vehicles up, the whole configuration space is worth **5%**:
`dest_congestion = 0` costs 5% at every one of those fleet sizes,
`dest_queue = 64` and `route.curve = 8` cost 2-3% each, and nothing else clears
twice the noise. The 14-vehicle column is different, and has its own section
below.

The last column is the same sweep after the batch furnace landed — 400 000
ticks, four seeds, the 69-move recipe, baseline 2.39 — run to see whether
batching gave the weights anything to say. It did not. The ranking is the same
and so is the 5%. `steps_remaining` lost its wedged seed and shows its real
effect, which is small and one-sided: favouring lots early in the flow (−1,
−4) costs about 1%, favouring nearly-finished ones does nothing. `dest_queue`,
the knob batching was supposed to wake up, moved exactly as little as before.

### Is it the regime?

The obvious suspicion was the operating regime — at 30 vehicles the WIP cap sets
the rate, so dispatch order cannot argue with it. `src/bin/fleet.rs` finds where
transport binds instead, and sweeping at 18 vehicles changes nothing: the
ranges there are if anything *smaller*. So the flatness is not the map.

Whether it is the regime took a second look. 18 was chosen when utilisation
counted any moving vehicle as busy, which read 97.6% there. Counted as time on
a job, it is 88%, and the fleet only saturates nearer 14 (97%, and 98% at 10).
At 14 the weights do finally move the fab — see the next section — but only
downward.

### At 14 vehicles the weights matter, as ways to lose

The same sweep with the fleet cut to 14 — 400 000 ticks, four seeds, batching
on. Baseline 2.05 lots per 1000 ticks with the fleet on a job 97.6% of the
time, and a seed-to-seed spread under ±0.005, the tightest of any sweep here.

**Three knobs can now deadlock the fab at the shipped cap.**
`steps_remaining = −4` wedges all four seeds, `travel_to_pickup = 0` three, and
`dest_congestion` at 4 and at 16 two each. In all eight wedges inspected, no
vehicle is holding a lot, and the two dumped in full show the circular wait
from "The deadlock that actually happened", between deposition and CMP:
deposition's out-ports full of CMP-bound lots, CMP's full of deposition-bound
ones, every in-port taken. Three of the eight die in the fill transient,
between ticks 15,000 and 18,000; the rest last until 35,000 to 158,000. The
default policy itself is clean at 14 vehicles and cap 32 on twelve seeds, but
wedges one seed in twelve at 36, so 32 is one step from the edge here. With
transport this tight, a finished lot waits longer on its out-port for a
vehicle, the ports run fuller, and a dispatch order that neglects part of the
flow tips it over — at −4 the dump shows lots bound for test, finished and
stuck inside deposition tools behind out-ports full of CMP traffic. In the
30-vehicle sweep with boats, `steps_remaining = −4` and `dest_congestion` at 4
and 16 never wedged. So near the cliff, the weights are a deadlock-safety decision, not just a
throughput one, and the cap that is safe depends on the policy as well as the
fleet.

**Without the wedges, the weights are worth about twice as much — all of it
downside.** `steps_remaining = 4` costs 10%, `lot_wait = 4` 9%,
`dest_queue = 64` and `dest_congestion = 0` 7% each, `dest_congestion = 2` and
`steps_remaining = ±1` about 4%, `batch.max_wait = 960` 4%. The best any setting
does is +1% (`travel_to_pickup = 2`, `dest_congestion = 0.5`). The default sits
within 1% of the best value of every knob. `idle.mode = StayPut`, a collapse at
22 and 30, costs 0.5% here: a fleet on a job 97.6% of the time is almost never
idle, so the idle policy rarely gets a say.

**And throughput cannot be traded against cycle time.** In every row of this
sweep and the 30-vehicle one that did not wedge — 120 of them — throughput
times mean cycle time comes out between 29.6 and 30.2 lots. That is Little's
law with the WIP cap binding: average WIP is pinned near the cap, so a policy
that raises throughput lowers mean cycle time by the same factor, and the two
are one number. The tradeoff the shipped presets are supposed to show cannot
be between them. It has to be on another axis — the tail against the mean, hot
lots against the rest, or yield once queue-time windows exist.

### Why: the transport problem is nearly convex

The structural reason is that every lot needs the same moves on a symmetric
grid, so dispatch cannot change how much transport work exists — only how much
*empty* travel is spent getting to it. `travel_to_pickup` is precisely the term
that controls empty travel, which is why it is the one term that matters, and
why it matters as a cliff: ignore distance and throughput drops 40%; respect it
at all and, from 18 vehicles up, everything from 0.5 upward is identical. There
is nothing left for a second criterion to express. With the fleet saturated at
14, the other criteria can lose — by reordering work so that part of the flow
waits — but not one of them finds anything to gain.

What would give the other criteria something to say is **heterogeneity** — a
reason to prefer one lot or one destination over another:

- a **batch furnace** makes `dest_queue` mean something, because a fuller batch
  is genuinely better and waiting for one is a real trade — or so this said
  before it was built; on this fab it is neither (see "The batch furnace");
- an **implant changeover penalty** makes destination choice mean something,
  because two tools of the same kind stop being interchangeable;
- a **clean queue-time window** makes `lot_wait` and `lot_priority` mean
  something, because a lot near expiry *must* move or be scrapped;
- **rework** makes `steps_remaining` mean something, because remaining work
  stops being knowable from the step index.

So the four mechanics in the open questions below are not flavour. They are what
makes the configuration space non-degenerate, and they should be judged on that
rather than on realism.

One measurement gap to fix alongside them: the sweep reports throughput, p95 and
mean cycle, and `lot_priority` cannot show up in any of those. Prioritising the
5% hot lots does not change how many lots finish — it changes *which* finish
first. A knob about hot lots needs a hot-lot cycle-time metric before its sweep
row means anything, and its 0.01 range here should be read as "not measured"
rather than "does nothing".

`idle.dwell_before_move` deserves a note: it is not dead code, it is dead under
`NearestPark`. A parked vehicle's own spur is always among its targets, so it
never decides to move and the dwell timer never gates anything, which is why its
runs come out identical. (Vehicle utilisation used to move with it, 67.7% at 0
to 75.0% at 100, because a vehicle sitting out its dwell on a spur counted as
busy; it no longer does.) Under `Preposition` the timer is live — on the demo
map, 8.54 down to 8.48 across the range.

## The batch furnace

The first of the four mechanics. A machine with `"batch": true` in the map is
a batch tool and its `capacity` is the size of its boat; both fab furnaces are,
with boats of four and 288-tick runs. The lots in a boat go into the tube
together, run together and come out together, and the tube takes no new boat
until the last lot of the old one is on an out-port. Lots move off the load
ports into the tool whenever the next boat has room, including while the tube
is running — the internal FOUP stocker every production furnace has. A boat
launches once the tube is empty and the boat is either full or its oldest lot
has waited `batch.max_wait` ticks. That last is policy, not map: how long to
wait for company is a scheduling decision, not a property of the furnace.

### The first version wedged at a WIP of 20

As first written, lots could only enter an empty tube. Over 200 000 ticks and
twelve seeds that wedged the fab at every cap tried — two seeds of twelve at a
cap of 20, nine at the shipped 32, which before batching had run a million ticks
clean on all twelve.

The wedged state was the same every time. The recipe had a furnace step
straight after a furnace step, so a finished boat's lots wanted *a* furnace
again. Each furnace had a finished lot inside that could not leave, because both
its out-ports held lots waiting for a furnace; and each furnace's in-ports held
lots that could not enter a closed tube. A boat of four with two out-ports
always leaves two lots inside until the first two are collected, so a closed
tube holds its in-ports hostage to two transport moves — and here, those moves
needed a furnace in-port.

Two changes, measured over a million ticks and twelve seeds at 30 vehicles:

1. **Take lots in during a run.** With the stocker nothing wedged at caps 30 to
   34, but one seed in twelve still wedged at 28, at tick 9,000. Same shape, one
   size larger: both stockers full, both tubes holding a finished lot behind
   out-ports full of furnace-bound lots.
2. **A clean between the two furnace steps.** A step that feeds itself can fill
   itself: lots leaving a furnace for a furnace compete for the very places
   that have to empty before they can leave. Pre-furnace cleans are standard practice
   anyway, and the queue-time window still to come is a clean-to-furnace rule
   that the second of those steps had no clean for. With it, nothing wedges at
   caps 28 to 36 — the table in "The cap is a cliff" — so the edge moved *up*
   from where it was before batching.

Reproducing the wedge took a dump of every tool's ports, stocker and tube at
the moment the detector fired, with the next step each lot wanted. The cycle is
readable straight off it, which is worth keeping in mind for the map editor: a
deadlock report that names the tools and what their lots are waiting for would
let a player see the same thing.

### What batching costs

At the shipped cap over a million ticks and twelve seeds, throughput goes from
2.56 to 2.43 lots per 1000 ticks and mean cycle time from 11,717 to 12,452.
About a sixth of that is the extra clean move (2.45 before it was added, with
the stocker); the rest is lots waiting for a tube. The furnaces are busy 92%
of the time running boats a mean of 1.98 lots full.

### The timer is a cost, not a trade

Sweeping `batch.max_wait` at the shipped cap, 200 000 ticks and twelve seeds,
against a noise floor of ±0.01:

| max_wait | throughput /1k | mean cycle | mean boat | furnace busy |
|---|---|---|---|---|
| 0 | 2.33 | 12,432 | 1.93 | 94.1% |
| **60** | **2.32** | **12,449** | **1.98** | **91.5%** |
| 120 | 2.32 | 12,473 | 2.06 | 88.1% |
| 240 | 2.29 | 12,637 | 2.35 | 77.6% |
| 480 | 2.25 | 12,913 | 3.32 | 57.9% |
| 960 | 2.23 | 13,008 | 3.90 | 50.8% |

Waiting does what it is meant to — at 960 boats are twice as full and the
furnaces work half as hard — and every tick of it is a loss. Launching at once
is best, and 60 to 120 are within noise of it. Two things take the trade away.
A lot that arrives while the tube is running joins the next boat whatever the
timer says, so under load boats fill themselves and the timer only ever governs
a *free* tube, which has nothing better to do than run. And with two furnaces, a
lot that just misses one boat usually finds the other tube. Furnace time is not
what limits this fab — the WIP cap is — so saving it buys nothing, while the
lots waiting for company are pure cycle time. For the timer to pay, the
furnaces would have to be the binding constraint *and* arrivals sparse enough
that boats do not fill on their own; this fab is neither.

The default is 60 rather than 0 so a boat waiting for company is something you
can watch happen. It costs nothing measurable.

A dispatch weight went with it at first: `batch_fill`, preferring the furnace
whose next boat was fuller, as the counterweight to `dest_queue` reading a
part-full boat as a queue. Swept from 0 to 32 at waits of 60 and 240 it moved
throughput by less than 0.01 everywhere, and it was removed — with two
furnaces, dispatch almost never has two loading boats to choose between.

That is also why batching did nothing for the rest of the weights (the last
column of the sweep table above). `dest_queue` still counts a filling boat as
queue, so it steers lots *away* from the furnace with the fuller boat, which is
the opposite of what batching wants, and even that does not register: a boat
fills from arrivals while the tube runs, and the other furnace is rarely
loading at the same moment. The mechanic is real on the map and visible in the
UI; it just is not a decision dispatch gets to make.

## Open questions

1. ~~Run the sensitivity sweep on the fab map.~~ Done, and the answer is that
   the weights still do not matter — see above. The premise now depends on the
   mechanics in (3), which are what give the criteria anything to express.
2. **Add a hot-lot cycle-time metric**, so `lot_priority` and `lot_wait` are
   measured by something they can actually move. Throughput cannot see them.
   Then **retune the shipped policies so they show a tradeoff**: on the demo map
   `default` beats `starvation_biased` on throughput, tail and backlog at once,
   so the two presets illustrate no choice at all. Not a tradeoff between
   throughput and mean cycle time, though: with the WIP cap binding, Little's
   law makes those one number (see "At 14 vehicles the weights matter").
3. **The four fab mechanics in the spec**, each meant to turn a scheduling
   question into a real one:
   - ~~batch furnace — hold N lots, run when full or when a timer expires, so
     waiting for a fuller batch trades cycle time against tool time.~~ Built;
     on this fab the timer turned out to be a cost rather than a trade, and
     the dispatch weights are as flat with it as without — see "The batch
     furnace";
   - implant changeover — a setup penalty when the recipe species changes, so
     grouping like-with-like has value;
   - clean queue-time windows — a lot that misses its window after clean is
     **scrapped**, tracked as a yield metric, which makes clean-to-furnace
     sequencing a hard constraint rather than a preference;
   - litho rework — a probabilistic failure sends the lot back through clean
     and around litho again, which is reentrancy with a stochastic edge.
4. ~~Buffers and stockers, and a resource-deadlock detector.~~ Detector done;
   the WIP cap is the actual fix and buffers were removed once measurement
   showed they only delayed the failure.
5. Bidirectional load ports, to match real tools (see above). A model change,
   not a fix — the deadlock is already handled.
6. Policy editing in the UI. The weights *are* the game; exposing them as live
   sliders is the obvious next step, and needs the policy struct crossing the
   FFI boundary rather than only the config JSON. `oht_set_policy` is already
   there for it.
7. An isometric renderer, over the same snapshot data the top-down one uses.
8. A map editor. `validate.rs` exists so that it can surface `Problem::cell` as
   a highlight rather than letting people draw fabs that strand vehicles, and
   `oht_validate_map` checks a document without building a world from it.
   Note that `Router` caches the grid's adjacency at construction, so an edit
   must build a new one.

## Validating changes

The Python reference simulator was the behavioural ground truth while the port
was young, and a per-tick trace binary on the Rust side was how the three
porting bugs above were found. Both were retired once the Rust model moved past
what the Python one could express — the fab map, the WIP cap, batch tools — and
by then the two disagreed from the third tick of the demo map. They are in the
git history (last present in commit `f464785`) if a line-by-line diff is ever
wanted again.

What guards behaviour now:

- `cargo test` — the resolver's unit tests and the whole-tick-loop
  properties in `tests/integration.rs`: runs are deterministic, the shipped
  policies don't gridlock, no vehicle stops on the main line, no two vehicles
  claim one spur, the whole fleet gets used, the fab's WIP cap survives its
  fill transient, boats never exceed capacity, and the shipped maps validate.
- `node web/verify.mjs`, after `./web/build.sh` — runs the wasm build and
  checks it lands on exactly the same numbers as the native one, so the page
  is showing the simulator and not a near relative of it.
- `cargo run --release --bin headless` — the landing numbers quoted in the
  README. A change that is meant to be behaviour-neutral should leave them
  identical, not merely close: the model is deterministic for a given seed.
