//! Criterion microbenchmarks for `pcb-core::spatial` (`AabbTree` and `IndexedPolygon`).

use std::f64::consts::TAU;
use std::hint::black_box;
use std::ops::ControlFlow;

use criterion::{BatchSize, Criterion, criterion_group, criterion_main};
use pcb_core::spatial::{AabbEntry, AabbTree, IndexedPolygon};
use pcb_core::{Point, Polygon, Rect};

fn make_grid_entries(cols: usize, rows: usize) -> Vec<AabbEntry> {
    let mut entries = Vec::with_capacity(cols * rows);
    let mut idx = 0u32;
    for row in 0..rows {
        for col in 0..cols {
            let x = col as f64 * 2.0;
            let y = row as f64 * 2.0;
            entries.push(AabbEntry {
                bbox: Rect::from_mm(x, y, x + 1.0, y + 1.0),
                index: idx,
            });
            idx += 1;
        }
    }
    entries
}

fn make_query_windows(cols: usize, rows: usize) -> Vec<Rect> {
    let mut queries = Vec::new();
    for row in (0..rows).step_by(4) {
        for col in (0..cols).step_by(2) {
            let qx = col as f64 * 2.0 + 0.25;
            let qy = row as f64 * 2.0 + 0.25;
            queries.push(Rect::from_mm(qx, qy, qx + 1.5, qy + 1.5));
        }
    }
    queries
}

fn make_circle_polygon(center: Point, radius_mm: f64, vertex_count: usize) -> Polygon {
    let r_nm = radius_mm * 1_000_000.0;
    let verts = (0..vertex_count)
        .map(|i| {
            let theta = TAU * (i as f64) / (vertex_count as f64);
            Point::nm(
                center.x.0 + (r_nm * theta.cos()).round() as i64,
                center.y.0 + (r_nm * theta.sin()).round() as i64,
            )
        })
        .collect();
    Polygon::new(verts)
}

fn bench_aabb_tree(c: &mut Criterion) {
    const COLS: usize = 50;
    const ROWS: usize = 40;
    let entries = make_grid_entries(COLS, ROWS);
    let tree = AabbTree::build(entries.clone());
    let queries = make_query_windows(COLS, ROWS);

    let mut group = c.benchmark_group("aabb_tree");

    group.bench_function("build_2000", |b| {
        b.iter_batched(
            || entries.clone(),
            |batch| black_box(AabbTree::build(black_box(batch))),
            BatchSize::SmallInput,
        );
    });

    group.bench_function("query_2000_x250", |b| {
        b.iter(|| {
            let mut hits = 0usize;
            for &rect in &queries {
                tree.query(black_box(rect), |idx| {
                    black_box(idx);
                    hits += 1;
                });
            }
            black_box(hits)
        });
    });

    group.finish();
}

fn bench_indexed_polygon(c: &mut Criterion) {
    let poly = make_circle_polygon(Point::mm(50.0, 50.0), 40.0, 1_024);
    let indexed = IndexedPolygon::new(&poly);

    let mut query_points = Vec::with_capacity(64);
    for iy in 0..8 {
        for ix in 0..8 {
            query_points.push(Point::mm(10.0 + ix as f64 * 11.5, 10.0 + iy as f64 * 11.5));
        }
    }

    let edge_windows: Vec<Rect> = (0..64)
        .map(|i| {
            let theta = TAU * (i as f64) / 64.0;
            let cx = 50.0 + 40.0 * theta.cos();
            let cy = 50.0 + 40.0 * theta.sin();
            Rect::from_mm(cx - 1.0, cy - 1.0, cx + 1.0, cy + 1.0)
        })
        .collect();

    let mut group = c.benchmark_group("indexed_polygon");

    group.bench_function("build_1024", |b| {
        b.iter(|| black_box(IndexedPolygon::new(black_box(&poly))));
    });

    group.bench_function("contains_point_1024_x64", |b| {
        b.iter(|| {
            let mut inside_count = 0usize;
            for &pt in &query_points {
                if indexed.contains_point(black_box(pt)) {
                    inside_count += 1;
                }
            }
            black_box(inside_count)
        });
    });

    group.bench_function("query_edges_1024_x64", |b| {
        b.iter(|| {
            let mut edges_seen = 0usize;
            for &rect in &edge_windows {
                let _ = indexed.query_edges_while(black_box(rect), |seg| {
                    black_box(seg);
                    edges_seen += 1;
                    ControlFlow::Continue(())
                });
            }
            black_box(edges_seen)
        });
    });

    group.finish();
}

criterion_group!(benches, bench_aabb_tree, bench_indexed_polygon);
criterion_main!(benches);
