# PCB Routing Workbench

Domain language for printed circuit board geometry, routing, and design rule checking in this repository.

## Language

### Board Geometry

**Board Outline**:
The axis-aligned bounding rectangle that defines the board's coordinate frame and routing grid bounds.
_Avoid_: Board Substrate, outer polygon

**Board Substrate**:
The physical PCB area lying inside the outer board boundary and outside all interior cutouts.
_Avoid_: Board Outline, bounding box

**Copper Graphic**:
A fixed, netless copper primitive (such as a stroked line, arc, or filled polygon) placed on a copper layer that acts as a foreign copper obstacle for **Edge-to-Edge Clearance**, **Hole-to-Copper Clearance**, and **Anti-Pads**, distinct from a **Keepout** or **Filled Copper Zone**.
_Avoid_: Copper keepout, silkscreen graphic, graphic obstacle

### Geometric Distances

**Centerline Distance**:
The Euclidean separation between the zero-width reference axes or centers of two board features, before accounting for copper width or diameter.
_Avoid_: Copper clearance, trace gap

**Edge-to-Edge Clearance**:
The shortest open-air separation between the outer copper edges of two features, obtained by subtracting each feature's copper radius or half-width from their **Centerline Distance** (or from a pad edge to a trace centerline).
_Avoid_: Center distance, spacing

**Hole-to-Copper Clearance**:
The shortest separation between the drilled edge of a **Through-Hole Pad (THT)**, **Non-Plated Through-Hole (NPTH)**, or via barrel and the outer copper edge of any different-net (or netless) feature on a layer spanned by the drill.
_Avoid_: Drill clearance, barrel spacing

**Hole-to-Hole Clearance**:
The shortest edge-to-edge separation between two drilled barrels — same-net or different-net — whose vertical **Via Spans** or through-hole spans share at least one copper layer.
_Avoid_: Drill spacing, barrel clearance

**Signed Board Margin**:
The signed distance from a copper feature to the nearest board edge (outer `Edge.Cuts` outline or interior cutout): positive when strictly inside the **Board Substrate**, zero when touching or crossing an edge, and negative when outside the outline or inside a cutout.
_Avoid_: Edge clearance, outline distance

**Filled-Region Distance**:
The Euclidean distance from a feature to a closed polygonal region treated as a solid area, equal to zero whenever the feature lies inside or on the region's perimeter.
_Avoid_: Polygon distance (when ambiguous with perimeter-only measurement)

**Boundary Distance**:
The Euclidean distance from a feature to the perimeter edges of a closed polygon, which remains strictly positive even when the feature lies inside the polygon's interior.
_Avoid_: Edge margin, filled distance

### Pads, Vias, and Connectivity

**Through-Hole Pad (THT)**:
A plated pad with a drilled barrel that pierces the entire board stackup regardless of which copper layers carry its annular ring; on unflashed copper layers, foreign copper must still maintain **Edge-to-Edge Clearance** from the barrel.
_Avoid_: PTH pad, thru-hole

**Surface-Mount Pad (SMD)**:
An undrilled copper pad present only on its specified copper layers, where placing a via inside the pad copper is governed by via-in-pad design rules.
_Avoid_: SMT pad

**Exposed Thermal Pad**:
A large **Surface-Mount Pad (SMD)** beneath a component package (such as a QFN or DFN center pad) intended for heat dissipation and ground/power return, where interior vias are normal and distinct from **Thermal Relief**.
_Avoid_: Thermal pad, thermal relief, heatsink relief

**Non-Plated Through-Hole (NPTH)**:
An unplated mechanical drill hole represented as an unconnected all-layer pad whose drill diameter equals its outer diameter.
_Avoid_: Mounting hole via, plated hole

**Via Span**:
The inclusive range of copper layers connected by a via's plated barrel; two vias overlap vertically whenever their **Via Spans** share at least one copper layer.
_Avoid_: Via depth, layer range

**Through-Via**:
A plated via whose **Via Span** connects the board's outermost top and bottom copper layers across the full stackup.
_Avoid_: Full via, THT via

**Blind/Buried Via**:
A plated via whose **Via Span** connects an outer layer to an inner layer (blind) or strictly between inner layers (buried) without piercing the full stackup.
_Avoid_: Partial via, inner via

**Microvia**:
A small-diameter plated laser-drilled via whose **Via Span** connects two adjacent copper layers and is governed by dedicated microvia **DRC Floors**.
_Avoid_: uVia, HDI via, mini via

**Drill Overlap**:
A physical mechanical collision between two drilled barrels (same-net or different-net) with intersecting vertical spans — such as a via and a **Through-Hole Pad (THT)** or **Non-Plated Through-Hole (NPTH)**, or two vias with overlapping **Via Spans** — whose **Centerline Distance** is smaller than the sum of their drill radii (negative **Hole-to-Hole Clearance**).
_Avoid_: Hole clearance violation, hole-to-hole clearance violation, via-in-THT-pad

**Electrical Contact**:
Copper-to-copper touch or overlap between two same-net board features on at least one shared copper layer — or between a solid-flooded same-net **Filled Copper Zone** and an unflashed **Through-Hole Pad (THT)** plated barrel — joining them into a single electrically connected component.
_Avoid_: Short (reserved for different-net copper contact)

### Copper Zones

**Layer Role**:
The declared stackup purpose of a copper layer — `Signal`, `Power`, `Mixed`, or `Jumper` — indicating whether it is intended for general routing or reserved by default for pours and planes.
_Avoid_: Layer type, routing class

**Power Layer**:
A copper layer with a `Power` **Layer Role**, reserved by default for a **Copper Plane** or split power-rail pours rather than general signal routing.
_Avoid_: Plane layer, inner layer

**Copper Plane**:
A continuous, single-net **Filled Copper Zone** spanning a board area on a **Power Layer**, uninterrupted by general signal tracks.
_Avoid_: Ground plane, solid layer

**Split Plane**:
A **Power Layer** partitioned among multiple power-rail **Zone Outlines** (with any overlapping regions resolved by zone priority) rather than dedicated to a single net.
_Avoid_: Power plane, multi-rail layer

**Reference Plane**:
The nearest adjacent copper layer carrying poured **Filled Copper Zones** (excluding **Teardrops**) that provides the high-frequency return-current path beneath a signal track, whether it is a single-net **Copper Plane** or a **Split Plane**.
_Avoid_: Return layer, ground layer (when power pours also serve as return paths)

**Copper Sliver**:
An acute, outward-pointing convex wedge of unioned copper on a single layer sharp enough to cause etching undercut, acid traps, or copper peeling during fabrication.
_Avoid_: Acute track junction, acid trap, narrow neck

**Zone Outline**:
The unfilled target boundary and clearance specification on a board declaring where copper may be poured for a net on a copper layer.
_Avoid_: Filled zone, copper pour, copper island

**Filled Copper Zone**:
The actual solid copper polygons present on a single copper layer for a net (such as poured planes or **Teardrops**), forming **Electrical Contact** with same-net features and subject to clearance, **Keepout**, and board-edge rules.
_Avoid_: Zone outline, pour region

**Thermal Relief**:
A spoke-and-gap connection joining a same-net pad to a surrounding **Filled Copper Zone** through narrow copper bridges that limit heat dissipation during soldering, distinct from an **Exposed Thermal Pad**.
_Avoid_: Thermal pad, wagon wheel, spoked connection

**Anti-Pad**:
The copper-free clearance void cut out of a **Filled Copper Zone** around a different-net pad, **Through-Via**, or **Non-Plated Through-Hole (NPTH)** barrel.
_Avoid_: Clearance hole, pad void, knockout

**Dead Copper**:
An isolated polygon of a poured **Filled Copper Zone** (excluding **Teardrops**) whose multi-layer connected component has no electrical path to any same-net pad.
_Avoid_: Orphan copper, floating island, isolated pour

**Stitching Via**:
A **Through-Via** placed to form **Electrical Contact** between same-net **Filled Copper Zones** on different copper layers, either to connect isolated islands or to provide low-impedance return paths.
_Avoid_: Ground via, plane via, tie via

**Via Fence**:
A perimeter ring of **Stitching Vias** placed at regular spacing along the board edge (and optionally interior cutouts) to tie multi-layer pours together for edge shielding.
_Avoid_: Guard ring, edge stitching, picket fence

**Return-Path Via**:
A **Stitching Via** placed adjacent to a signal **Through-Via** whose connected tracks change layers, providing a short inter-layer path for reference-plane return current.
_Avoid_: Reference via, shadow via, companion ground via

**Plane Fanout**:
A short outer-layer escape stub and **Through-Via** (or direct via-in-pad when permitted) connecting an outer-layer **Surface-Mount Pad (SMD)** to a same-net inner **Copper Plane** or **Filled Copper Zone** prior to general signal routing.
_Avoid_: Stitching via (reserved for pad-free inter-layer zone ties), drop trace

**Teardrop**:
A tapered **Filled Copper Zone** bridging a pad or via barrel into an adjoining copper track; unlike copper pours, it is governed by track-level **Keepout** restrictions rather than copper-pour **Keepout** restrictions.
_Avoid_: Pour island, fillet pad

**Keyhole Seam**:
A zero-width pair of coincident opposing edges linking an outer polygon ring to an interior void so a perforated copper island can be represented as a single closed vertex ring; it lies inside solid copper and must not be treated as an exterior copper edge.
_Avoid_: Cutout edge, slit, self-intersection

### Design Rules and Keepouts

**Keepout**:
A bounded region on specified copper layers that independently disallows routing of tracks (including **Teardrops**), vias, and/or poured **Filled Copper Zones**.
_Avoid_: Rule area, keepout zone, obstacle

**DRC Floor**:
The hard manufacturing minimum enforced during design rule checking for a board dimension or clearance (such as minimum trace width, minimum via diameter/drill/annular ring, or minimum **Edge-to-Edge Clearance**).
_Avoid_: Preferred width, routing default

**Routing Target**:
The preferred copper dimension (trace width, via diameter, or via drill) that a router aims to emit by default for a board or net, constrained to be at least the corresponding **DRC Floor**.
_Avoid_: Hard minimum, DRC minimum

**Neckdown**:
A localized reduction in a trace's width below its net's **Routing Target** — bounded below by its **DRC Floor** — used on a short pad-entry or **Plane Fanout** escape stub when full target width cannot clear nearby copper, **Keepouts**, or board edges.
_Avoid_: Trace thinning, tapered trace, corridor narrowing

### Differential Pairs and Length Matching

**Differential Pair**:
A coupled pair of complementary electrical nets (positive and negative legs) routed in parallel with controlled trace width, **Coupled Gap**, and **Intra-Pair Skew**.
_Avoid_: Diff pair, net pair, paired signal

**Coupled Gap**:
The **Edge-to-Edge Clearance** between the parallel copper tracks of a **Differential Pair**'s positive and negative legs.
_Avoid_: Pair spacing, intra-pair clearance, trace gap

**Uncoupled Length**:
The portion of a **Differential Pair**'s longer leg that does not run parallel to its complement within the allowed **Coupled Gap** bounds, typically occurring at pad breakouts, gather regions, or obstacle splits.
_Avoid_: Breakout length, skew gap, uncoupled stub

**Effective Net Length**:
The total electrical propagation length of a net's routed copper, summing track and arc centerline lengths (with in-pad and in-via chord clipping), optional **Via Transition Height**, and pad die length.
_Avoid_: Wirelength (reserved for raw 2D track length), trace length

**Via Transition Height**:
The vertical stackup distance traversed by a signal through a via barrel between its first and last connected copper layers (counting full outer copper thickness and half inner copper thickness), added to **Effective Net Length** when height-inclusive length calculation is enabled.
_Avoid_: Via drill length, board thickness, via depth

**Matched Via Pair**:
A symmetric pair of layer-transition vias for a **Differential Pair**'s positive and negative legs, placed perpendicular to the coupled run with equal flare and taper geometry so layer changes introduce zero **Intra-Pair Skew**.
_Avoid_: Diff-pair vias, twin vias, companion vias

**Intra-Pair Skew**:
The difference in **Effective Net Length** between the positive and negative legs of a single **Differential Pair**.
_Avoid_: Phase mismatch, pair delta, length skew (when ambiguous with **Group Skew**)

**Length-Match Group**:
A set of two or more nets constrained to share a bounded **Effective Net Length** spread relative to the longest net in the group.
_Avoid_: Match group, skew group, bus group

**Group Skew**:
The difference in **Effective Net Length** between a net in a **Length-Match Group** and the longest net in that group.
_Avoid_: Bus skew, net skew, skew (when unqualified between **Intra-Pair Skew** and **Group Skew**)

**Meander**:
A deliberate serpentine copper detour inserted along a net or **Differential Pair** to add **Effective Net Length** and satisfy **Length-Match Group** or **Intra-Pair Skew** constraints.
_Avoid_: Trombone, serpentine, squiggle, tuning pattern
