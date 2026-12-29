//! Benchmark du cœur Rust — charge de travail STRICTEMENT identique à
//! `bench/bench_cpp.cpp` (même LCG entier 32 bits, mêmes opérations flottantes
//! exactes en f32), pour une comparaison de vitesse et de mémoire juste avec le
//! C++ original (MSVC `/O2`).
//!
//! Les arbres produits par la charge A sont identiques au bit près au C++ :
//! `A_cells`/`A_nodes`, `E_cells`/`E_nodes` et les bits de `G1`/`G2` doivent être
//! égaux des deux côtés (vérification intégrée au benchmark).
//!
//! Mesures : médiane de 3 passages ; mémoire pic via `GetProcessMemoryInfo`
//! (windows-sys `Win32_System_ProcessStatus`), même mesure que le bench C++ (psapi).
//!
//! Usage : `cargo run --release --bin bench`

use octree_rust::octree::{ArbreOctree, Point, MAX_PROF};
use octree_rust::recherche;
use octree_rust::view;
use std::time::Instant;

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1000.0
}

fn median3(v: [f64; 3]) -> f64 {
    let mut v = v;
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[1]
}

/// Arbre A : 1 000 000 de points (700 000 sur les 6 faces du cube [-1,1]^3,
/// 300 000 uniformes dans [-0,5,0,5[^3), racine 4^3 centré en 0, profondeur 10.
/// Même LCG et mêmes opérations flottantes qu'en C++ -> arbre identique au bit près.
fn build_tree_a_bench() -> ArbreOctree {
    let mut t = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, 10);
    let mut s: u32 = 12345;
    for _ in 0..700_000 {
        s = s.wrapping_mul(1664525).wrapping_add(1013904223);
        let face = s % 6;
        s = s.wrapping_mul(1664525).wrapping_add(1013904223);
        let u = (s >> 8) as f32 * (1.0f32 / 16777216.0f32);
        s = s.wrapping_mul(1664525).wrapping_add(1013904223);
        let v = (s >> 8) as f32 * (1.0f32 / 16777216.0f32);
        let (x, y, z) = match face {
            0 => (2.0 * u - 1.0, 2.0 * v - 1.0, 1.0),
            1 => (2.0 * u - 1.0, 2.0 * v - 1.0, -1.0),
            2 => (2.0 * u - 1.0, 1.0, 2.0 * v - 1.0),
            3 => (2.0 * u - 1.0, -1.0, 2.0 * v - 1.0),
            4 => (1.0, 2.0 * u - 1.0, 2.0 * v - 1.0),
            _ => (-1.0, 2.0 * u - 1.0, 2.0 * v - 1.0),
        };
        t.nouveau_noeud(Point::new(x, y, z));
    }
    for _ in 0..300_000 {
        s = s.wrapping_mul(1664525).wrapping_add(1013904223);
        let x = (s >> 8) as f32 * (1.0f32 / 16777216.0f32) - 0.5;
        s = s.wrapping_mul(1664525).wrapping_add(1013904223);
        let y = (s >> 8) as f32 * (1.0f32 / 16777216.0f32) - 0.5;
        s = s.wrapping_mul(1664525).wrapping_add(1013904223);
        let z = (s >> 8) as f32 * (1.0f32 / 16777216.0f32) - 0.5;
        t.nouveau_noeud(Point::new(x, y, z));
    }
    t
}

fn main() {
    // ---- Charge A : insertion de 1 000 000 de points, profondeur 10 (médiane de 3) ----
    let mut ta = [0.0; 3];
    let mut t: Option<ArbreOctree> = None;
    for pass in 0..3 {
        let t0 = Instant::now();
        let tree = build_tree_a_bench();
        ta[pass] = ms(t0);
        t = Some(tree); // l'arbre du passage précédent est droppé ici
    }
    let t = t.expect("arbre A");
    let (cells, nodes) = view::stats(&t.arbre);
    println!(
        "A_insert_ms={:.1} A_cells={} A_nodes={}",
        median3(ta),
        cells,
        nodes
    );

    // ---- Charge C : géométrie build_geometry profondeur 8 sur l'arbre A ----
    let color = [0.95f32, 0.35, 0.30];
    let mut tc = [0.0; 3];
    let mut g = view::Geometry::default();
    for pass in 0..3 {
        let t0 = Instant::now();
        let gtmp = view::build_geometry(&t, 8, color);
        tc[pass] = ms(t0);
        if pass == 2 {
            g = gtmp;
        }
    }
    println!(
        "C_geo_ms={:.1} C_solid={} C_grey={}",
        median3(tc),
        g.solid.len(),
        g.grey.len()
    );

    // ---- Charge E : sauvegarde .oct + rechargement de l'arbre A (médiane de 3) ----
    // La 1re lecture d'un fichier qu'on vient d'écrire paie un penalty Windows ;
    // la médiane de 3 passages retient les lectures « à chaud » (cas réel).
    let like = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, MAX_PROF as i32);
    let path = std::env::temp_dir().join("bench_a_rust.oct");
    let mut ts = [0.0; 3];
    let mut tl = [0.0; 3];
    let (mut ecells, mut enodes) = (0usize, 0usize);
    for pass in 0..3 {
        let t0 = Instant::now();
        view::save(&t, &path);
        ts[pass] = ms(t0);
        let t1 = Instant::now();
        let t2 = view::load(&path, &like);
        tl[pass] = ms(t1);
        if pass == 2 {
            if let Some(t2) = &t2 {
                let (c, n) = view::stats(&t2.arbre);
                ecells = c;
                enodes = n;
            }
        }
    }
    println!(
        "E_save_ms={:.1} E_load_ms={:.1} E_cells={} E_nodes={}",
        median3(ts),
        median3(tl),
        ecells,
        enodes
    );

    // ---- Charge F : export STL de la géométrie A ----
    let stl_path = std::env::temp_dir().join("bench_a_rust.stl");
    let layers: Vec<&view::Geometry> = vec![&g];
    let mut tf = [0.0; 3];
    let mut nb_tri = 0usize;
    for pass in 0..3 {
        let t0 = Instant::now();
        let nb = view::write_stl(&stl_path, &layers);
        tf[pass] = ms(t0);
        if pass == 2 {
            nb_tri = nb.unwrap_or(0);
        }
    }
    println!("F_stl_ms={:.1} F_triangles={}", median3(tf), nb_tri);

    // ---- Charge G1 : plus_grand_cube_noir sur l'arbre A (grille niveau min(10, 8) = 8) ----
    let mut tg1 = [0.0; 3];
    let mut g1 = (0, Point::default(), 0.0f32); // (ok, centre, côté)
    for pass in 0..3 {
        let t0 = Instant::now();
        let r = recherche::plus_grand_cube_noir(&t);
        tg1[pass] = ms(t0);
        if pass == 2 {
            g1 = match r {
                Some((c, cote)) => (1, c, cote),
                None => (0, Point::default(), 0.0),
            };
        }
    }
    println!(
        "G1_cube_ms={:.1} G1_ok={} G1_centre={:08x},{:08x},{:08x} G1_cote={:08x}",
        median3(tg1),
        g1.0,
        g1.1.x.to_bits(),
        g1.1.y.to_bits(),
        g1.1.z.to_bits(),
        g1.2.to_bits()
    );

    // ---- Charge G2 : plus_grand_cube_noir sur un arbre « boîte » [-1,1]^3 pleine ----
    // (construction de l'arbre hors mesure ; seule la recherche est chronométrée)
    let mut tg2 = [0.0; 3];
    let mut g2 = (0, Point::default(), 0.0f32);
    for pass in 0..3 {
        let mut tb = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, 6);
        tb.ajouter_boite(Point::new(-1.0, -1.0, -1.0), Point::new(1.0, 1.0, 1.0));
        let t0 = Instant::now();
        let r = recherche::plus_grand_cube_noir(&tb);
        tg2[pass] = ms(t0);
        if pass == 2 {
            g2 = match r {
                Some((c, cote)) => (1, c, cote),
                None => (0, Point::default(), 0.0),
            };
        }
    }
    println!(
        "G2_cube_ms={:.1} G2_ok={} G2_centre={:08x},{:08x},{:08x} G2_cote={:08x}",
        median3(tg2),
        g2.0,
        g2.1.x.to_bits(),
        g2.1.y.to_bits(),
        g2.1.z.to_bits(),
        g2.2.to_bits()
    );

    // ---- Charge B : démo make_demo(1.0) — RNG propre à chaque implémentation ----
    // (mt19937 + distributions MSVC côté C++, StdRng côté Rust : les arbres diffèrent,
    // différence documentée ; le coût du RNG est inclus dans la mesure).
    let mut tbd = [0.0; 3];
    let (mut bcells, mut bnodes) = (0usize, 0usize);
    for pass in 0..3 {
        let t0 = Instant::now();
        let td = view::make_demo(1.0);
        tbd[pass] = ms(t0);
        if pass == 2 {
            let (c, n) = view::stats(&td.arbre);
            bcells = c;
            bnodes = n;
        }
    }
    println!(
        "B_demo_ms={:.1} B_cells={} B_nodes={}",
        median3(tbd),
        bcells,
        bnodes
    );

    // Mémoire du processus : même mesure que le bench C++ (GetProcessMemoryInfo).
    print_memory();
    println!("done");
}

/// Mémoire du processus (pic de working set, working set courant, pic de commit),
/// via GetProcessMemoryInfo — même mesure que le bench C++ (psapi).
#[cfg(windows)]
fn print_memory() {
    use windows_sys::Win32::System::ProcessStatus::{GetProcessMemoryInfo, PROCESS_MEMORY_COUNTERS};
    use windows_sys::Win32::System::Threading::GetCurrentProcess;
    unsafe {
        let mut pmc: PROCESS_MEMORY_COUNTERS = std::mem::zeroed();
        pmc.cb = std::mem::size_of::<PROCESS_MEMORY_COUNTERS>() as u32;
        let ok = GetProcessMemoryInfo(GetCurrentProcess(), &mut pmc, pmc.cb);
        if ok != 0 {
            println!(
                "mem_peak_workingset_mb={:.1} mem_workingset_mb={:.1} mem_peak_commit_mb={:.1}",
                pmc.PeakWorkingSetSize as f64 / 1048576.0,
                pmc.WorkingSetSize as f64 / 1048576.0,
                pmc.PeakPagefileUsage as f64 / 1048576.0
            );
        }
    }
}

#[cfg(not(windows))]
fn print_memory() {}
