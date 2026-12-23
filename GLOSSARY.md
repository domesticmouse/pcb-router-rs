# PCB Routing Workbench

Domain language for printed circuit board geometry, routing, and design rule checking in this repository.

## Language

### Geometric Distances

**Centerline Distance**:
The Euclidean separation between the zero-width reference axes or centers of two board features, before accounting for copper width or diameter.
_Avoid_: Copper clearance, trace gap

**Edge-to-Edge Clearance**:
The shortest open-air separation between the outer copper edges of two features, obtained by subtracting each feature's copper radius or half-width from their **Centerline Distance** (or from a pad edge to a trace centerline).
_Avoid_: Center distance, spacing

**Signed Board Margin**:
The signed distance from a copper feature to the nearest board edge (outer `Edge.Cuts` outline or interior cutout): positive when strictly inside the board substrate, zero when touching or crossing an edge, and negative when outside the outline or inside a cutout.
_Avoid_: Edge clearance, outline distance

**Filled-Region Distance**:
The Euclidean distance from a feature to a closed polygonal region treated as a solid area, equal to zero whenever the feature lies inside or on the region's perimeter.
_Avoid_: Polygon distance (when ambiguous with perimeter-only measurement)

**Boundary Distance**:
The Euclidean distance from a feature to the perimeter edges of a closed polygon, which remains strictly positive even when the feature lies inside the polygon's interior.
_Avoid_: Edge margin, filled distance
