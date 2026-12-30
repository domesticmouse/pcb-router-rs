//! Disjoint-set union (`UnionFind`) and minimum spanning tree (`Prim`) graph primitives.

/// Disjoint-set union (union-find) over `0..n` with iterative path halving.
#[derive(Clone, Debug)]
pub struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    /// Create a disjoint-set forest with `n` singleton elements `0..n`.
    pub fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }

    /// Number of elements tracked by this disjoint-set forest.
    #[inline]
    pub fn len(&self) -> usize {
        self.parent.len()
    }

    /// Returns `true` when the disjoint-set forest contains no elements.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.parent.is_empty()
    }

    /// Find the canonical root of `x`, applying iterative path halving.
    #[inline]
    pub fn find(&mut self, mut x: usize) -> usize {
        for _ in 0..self.parent.len() {
            let p = self.parent[x];
            if p == x {
                return x;
            }
            let grand = self.parent[p];
            self.parent[x] = grand;
            x = grand;
        }
        x
    }

    /// Merge the sets containing `a` and `b`.
    ///
    /// Returns `Some((kept_root, absorbed_root))` when `a` and `b` belonged to
    /// distinct sets (setting `parent[absorbed_root] = kept_root` so `kept_root`
    /// remains the representative), or `None` when they were already connected.
    #[inline]
    pub fn union(&mut self, a: usize, b: usize) -> Option<(usize, usize)> {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            return None;
        }
        self.parent[rb] = ra;
        Some((ra, rb))
    }

    /// Returns `true` if `a` and `b` belong to the same set.
    #[inline]
    pub fn connected(&mut self, a: usize, b: usize) -> bool {
        self.find(a) == self.find(b)
    }
}

/// Compute a minimum spanning tree over `0..n` starting from `start` using `O(n²)`
/// Prim's algorithm with deterministic tie-breaking.
///
/// Returns `n.saturating_sub(1)` directed edges `(tree_node, added_node)` in Prim
/// visitation order, where `tree_node` is already in the MST and `added_node` is the
/// newly attached vertex.
///
/// Tie-breaking uses [`f64::total_cmp`] on edge weight, breaking equal weights by
/// smallest target index `added_node` (and smallest `tree_node` when multiple tree
/// vertices achieve the same minimum distance to a candidate vertex).
///
/// # Panics
///
/// Panics if `n > 0` and `start >= n`.
pub fn prim_mst_edges<F>(n: usize, start: usize, mut weight: F) -> Vec<(usize, usize)>
where
    F: FnMut(usize, usize) -> f64,
{
    if n == 0 {
        return Vec::new();
    }
    assert!(start < n, "start index {start} out of bounds for {n} nodes");
    if n == 1 {
        return Vec::new();
    }

    let mut in_tree = vec![false; n];
    let mut min_dist = vec![f64::INFINITY; n];
    let mut min_parent = vec![start; n];
    in_tree[start] = true;

    for j in 0..n {
        if j != start {
            min_dist[j] = weight(start, j);
            min_parent[j] = start;
        }
    }

    let mut edges = Vec::with_capacity(n - 1);
    for _ in 1..n {
        let mut best: Option<(usize, f64)> = None;
        for j in 0..n {
            if in_tree[j] {
                continue;
            }
            let d = min_dist[j];
            let better =
                best.is_none_or(|(bj, bd)| d.total_cmp(&bd).then_with(|| j.cmp(&bj)).is_lt());
            if better {
                best = Some((j, d));
            }
        }
        let Some((best_j, _)) = best else {
            break;
        };
        in_tree[best_j] = true;
        edges.push((min_parent[best_j], best_j));

        for j in 0..n {
            if in_tree[j] {
                continue;
            }
            let d = weight(best_j, j);
            let better = d
                .total_cmp(&min_dist[j])
                .then_with(|| best_j.cmp(&min_parent[j]))
                .is_lt();
            if better {
                min_dist[j] = d;
                min_parent[j] = best_j;
            }
        }
    }

    edges
}

/// Return the deterministic `O(n²)` Prim MST vertex visitation order over `0..n`
/// starting from `start`.
///
/// Equivalent to `[start]` followed by the `added_node` endpoints of
/// [`prim_mst_edges`]. Returns an empty `Vec` when `n == 0`.
///
/// # Panics
///
/// Panics if `n > 0` and `start >= n`.
pub fn prim_mst_order<F>(n: usize, start: usize, weight: F) -> Vec<usize>
where
    F: FnMut(usize, usize) -> f64,
{
    if n == 0 {
        return Vec::new();
    }
    assert!(start < n, "start index {start} out of bounds for {n} nodes");
    let edges = prim_mst_edges(n, start, weight);
    let mut order = Vec::with_capacity(n);
    order.push(start);
    order.extend(edges.into_iter().map(|(_, v)| v));
    order
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn union_find_merges_tracks_roots_and_halves_paths() {
        let mut uf = UnionFind::new(6);
        assert_eq!(uf.len(), 6);
        assert!(!uf.is_empty());
        assert!(UnionFind::new(0).is_empty());

        for i in 0..6 {
            assert_eq!(uf.find(i), i);
        }

        // First union returns (kept_root, absorbed_root) with kept_root surviving.
        assert_eq!(uf.union(0, 1), Some((0, 1)));
        assert_eq!(uf.union(0, 1), None);
        assert!(uf.connected(0, 1));
        assert!(!uf.connected(0, 2));

        // Build a chain 5 -> 4 -> 3 -> 2 -> 0 and merge auxiliary state cleanly.
        let mut live = [false, false, false, false, false, true];
        for (a, b) in [(4, 5), (3, 4), (2, 3), (0, 2)] {
            if let Some((kept, absorbed)) = uf.union(a, b) {
                live[kept] |= live[absorbed];
            }
        }
        let root = uf.find(5);
        assert_eq!(root, 0);
        assert!(live[root]);
        for i in 0..6 {
            assert_eq!(uf.find(i), root);
        }
    }

    #[test]
    fn prim_mst_handles_empty_singleton_and_weighted_graphs() {
        assert_eq!(prim_mst_edges(0, 0, |_, _| 0.0), Vec::new());
        assert_eq!(prim_mst_order(0, 0, |_, _| 0.0), Vec::new());
        assert_eq!(prim_mst_edges(1, 0, |_, _| 0.0), Vec::new());
        assert_eq!(prim_mst_order(1, 0, |_, _| 0.0), vec![0]);

        // 4 points on a 2D line/rectangle: (0,0), (10,0), (2,0), (2,1)
        let pts = [(0.0_f64, 0.0), (10.0, 0.0), (2.0, 0.0), (2.0, 1.0)];
        let mut calls = 0usize;
        let edges = prim_mst_edges(pts.len(), 0, |u, v| {
            calls += 1;
            (pts[u].0 - pts[v].0).hypot(pts[u].1 - pts[v].1)
        });
        // O(n²) Prim invokes weight exactly n*(n-1)/2 times.
        assert_eq!(calls, pts.len() * (pts.len() - 1) / 2);
        // Expected MST from 0: 0->2 (2.0), 2->3 (1.0), 2->1 (8.0) [since dist(2,1)=8 < dist(3,1)=sqrt(65)]
        assert_eq!(edges, vec![(0, 2), (2, 3), (2, 1)]);

        let order = prim_mst_order(pts.len(), 0, |u, v| {
            (pts[u].0 - pts[v].0).hypot(pts[u].1 - pts[v].1)
        });
        assert_eq!(order, vec![0, 2, 3, 1]);
    }

    #[test]
    fn prim_mst_breaks_ties_and_handles_infinite_weights_deterministically() {
        // Complete graph with identical weights: smallest unvisited target index wins,
        // and smallest tree parent index wins on equal distance.
        let edges = prim_mst_edges(4, 2, |_, _| 5.0);
        assert_eq!(edges, vec![(2, 0), (0, 1), (0, 3)]);
        let order = prim_mst_order(4, 2, |_, _| 5.0);
        assert_eq!(order, vec![2, 0, 1, 3]);

        // Disconnected graph (all infinite weights) still visits every node once deterministically.
        let inf_edges = prim_mst_edges(4, 1, |_, _| f64::INFINITY);
        assert_eq!(inf_edges, vec![(1, 0), (0, 2), (0, 3)]);
        let inf_order = prim_mst_order(4, 1, |_, _| f64::INFINITY);
        assert_eq!(inf_order, vec![1, 0, 2, 3]);
    }
}
