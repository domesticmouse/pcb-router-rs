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

### Geometric Distances

**Centerline Distance**:
The Euclidean separation between the zero-width reference axes or centers of two board features, before accounting for copper width or diameter.
_Avoid_: Copper clearance, trace gap

**Edge-to-Edge Clearance**:
The shortest open-air separation between the outer copper edges of two features, obtained by subtracting each feature's copper radius or half-width from their **Centerline Distance** (or from a pad edge to a trace centerline).
_Avoid_: Center distance, spacing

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
A plated pad with a drilled barrel that pierces the entire board stackup regardless of which copper layers carry its annular ring.
_Avoid_: PTH pad, thru-hole

**Surface-Mount Pad (SMD)**:
An undrilled copper pad present only on its specified copper layers, where placing a via inside the pad copper is governed by via-in-pad design rules.
_Avoid_: SMT pad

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

**Drill Overlap**:
A mechanical collision between two drilled barrels with intersecting vertical spans — either a via and a **Through-Hole Pad (THT)** across the full stackup, or two same-net vias with overlapping **Via Spans** — whose **Centerline Distance** is smaller than the sum of their drill radii.
_Avoid_: Hole clearance violation, via-in-THT-pad

**Electrical Contact**:
Copper-to-copper touch or overlap between two same-net board features on at least one shared copper layer, joining them into a single electrically connected component.
_Avoid_: Short (reserved for different-net copper contact)

### Copper Zones

**Zone Outline**:
The unfilled target boundary and clearance specification on a board declaring where copper may be poured for a net on a copper layer.
_Avoid_: Filled zone, copper pour, copper island

**Filled Copper Zone**:
The actual solid copper polygons present on a single copper layer for a net (such as poured planes or **Teardrops**), forming **Electrical Contact** with same-net features and subject to clearance, **Keepout**, and board-edge rules.
_Avoid_: Zone outline, pour region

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
