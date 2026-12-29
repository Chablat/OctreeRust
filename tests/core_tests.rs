//! Tests de validation croisée du port Rust contre le C++ d'origine.
//!
//! Les fichiers de `tests/reference/` ont été générés par le harnais C++
//! `bench/harness_cpp.cpp` compilé avec MSVC `/O2` à partir des sources originales
//! (`robot_octree.cpp` + `OctreeView.h` + `recherche_octree.cpp`) — voir
//! `bench/build_harness_cpp.bat` qui compile et régénère tout.
//!
//! **Choix des coordonnées dyadiques** : les arbres de test n'utilisent que des
//! coordonnées multiples de puissances de 2 (grilles de pas 0.25 / 0.0625, LCG entier
//! dont les coordonnées sont `(s>>8) * 2^-24 * 4 - 2`). Ces valeurs sont exactes en
//! `f32` et toutes les opérations faites dessus (additions, multiplications par des
//! puissances de 2, comparaisons) tombent juste des deux côtés : les deux
//! implémentations prennent les **mêmes décisions** d'insertion et doivent produire
//! des résultats **identiques au bit près** (NBG octet par octet, STL octet par octet,
//! SVG texte identique, volumes et résultats de recherche comparés via les bits des
//! flottants). C'est la même approche que QuadtreeRust.
//!
//! **Opérations non comparables au bit près** (validées par propriétés dans
//! `divergences_documentees_et_proprietes`, raisons documentées) :
//! - `test_nouveau_point` sur un arbre contenant des codes demi-cubes : le `switch`
//!   C++ n'a aucun `case` pour ces valeurs → **boucle infinie**. Le harnais ne l'appelle
//!   jamais sur un arbre à codes (garde `has_code` identique des deux côtés) ;
//! - `addition` / `soustraction` sur des arbres à codes : `union_arbre` /
//!   `difference_arbre` C++ déréférencent `change_fils()` sur des feuilles
//!   (`enfants == NULL`) → **crash**. Comparées uniquement sur arbres sans codes ;
//! - `recherche_niveau_grille` sur un arbre vide : le C++ retourne `min(profondeur, 8)`
//!   (un arbre alloué a toujours une racine), Rust retourne -1 (doc `recherche.rs`) ;
//! - `octree_profondeur_fichier` sur un octet NUL : le C++ l'accepte (effet de bord de
//!   `strchr` qui trouve le terminateur de chaîne), Rust le rejette (doc `octree.rs`) —
//!   référence isolée dans `ref_profondeur_nul.txt` ;
//! - opérations booléennes à dimensions différentes : le C++ calcule quand même après
//!   un message d'erreur, Rust renvoie `None` (doc `octree.rs`) ;
//! - `plus_grand_carre_xy_noir` avec une bande plus fine qu'un voxel au bord supérieur
//!   (`k0 == nz`) : lecture hors du vecteur `vox` en C++ (comportement indéfini) — les
//!   paramètres de test gardent `delta_z >=` taille d'une cellule des deux côtés.
//!
//! À noter : l'**intersection** sur arbres à codes EST comparable (inter_arbre C++ est
//! sûre avec les codes et le port Rust reproduit les mêmes branches) — voir le mode
//! `plus` du harnais et le test `simplifie_plus_codes_reference_cpp`.

use octree_rust::octree::{
    is_code, octree_profondeur_fichier, ArbreOctree, Noeud, Point, GRIS, MAX, MAX_PROF,
};
use octree_rust::recherche;
use octree_rust::view;
use octree_rust::view::SvgCam;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

fn ref_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/reference")
}

fn read_ref(name: &str) -> String {
    let p = ref_dir().join(name);
    std::fs::read_to_string(&p)
        .unwrap_or_else(|e| panic!("lecture de {:?} impossible : {}", p, e))
        .replace("\r\n", "\n")
}

/// Chemin temporaire unique (les tests tournent en parallèle).
fn tmp_path(tag: &str) -> PathBuf {
    static COUNTER: AtomicUsize = AtomicUsize::new(0);
    let n = COUNTER.fetch_add(1, Ordering::SeqCst);
    std::env::temp_dir().join(format!(
        "octree_rust_test_{}_{}_{}.tmp",
        std::process::id(),
        tag,
        n
    ))
}

// ---------------------------------------------------------------------------
// Arbres de test (strictement identiques au harnais C++ bench/harness_cpp.cpp)
// ---------------------------------------------------------------------------

fn tree_a() -> ArbreOctree {
    let mut t = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, 6);
    build_tree_a(&mut t);
    t
}

fn tree_b() -> ArbreOctree {
    let mut t = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, 6);
    build_tree_b(&mut t);
    t
}

/// Arbre A : sphère pleine r < 1 (grille 32^3 des centres de cellules de niveau 6 dans
/// [-1,1]^3) + cube plein [1.25,1.75]^3 (8^3 centres) + 3 points isolés.
/// Toutes les coordonnées sont dyadiques (multiples de 2^-5) : exactes en f32.
fn build_tree_a(t: &mut ArbreOctree) {
    for i in 0..32 {
        for j in 0..32 {
            for k in 0..32 {
                let x = -0.96875f32 + (i as f32) * 0.0625;
                let y = -0.96875f32 + (j as f32) * 0.0625;
                let z = -0.96875f32 + (k as f32) * 0.0625;
                if x * x + y * y + z * z < 1.0 {
                    t.nouveau_noeud(Point::new(x, y, z));
                }
            }
        }
    }
    for i in 0..8 {
        for j in 0..8 {
            for k in 0..8 {
                let x = 1.28125f32 + (i as f32) * 0.0625;
                let y = 1.28125f32 + (j as f32) * 0.0625;
                let z = 1.28125f32 + (k as f32) * 0.0625;
                t.nouveau_noeud(Point::new(x, y, z));
            }
        }
    }
    t.nouveau_noeud(Point::new(-1.5, 1.5, 0.25));
    t.nouveau_noeud(Point::new(0.125, -1.875, 0.0625));
    t.nouveau_noeud(Point::new(1.875, -1.5, -1.25));
}

/// Arbre B : boîte pleine [-1,0]x[0,1]x[0,1] (16^3 centres) + boîte pleine
/// [0.75,1.5]^3 (12^3 centres) + bande/cube via grille grossière 16^3 (pas 0.25)
/// + 4096 points dispersés par LCG entier (même suite qu'en C++).
fn build_tree_b(t: &mut ArbreOctree) {
    for i in 0..16 {
        for j in 0..16 {
            for k in 0..16 {
                let x = -0.96875f32 + (i as f32) * 0.0625;
                let y = 0.03125f32 + (j as f32) * 0.0625;
                let z = 0.03125f32 + (k as f32) * 0.0625;
                t.nouveau_noeud(Point::new(x, y, z));
            }
        }
    }
    for i in 0..12 {
        for j in 0..12 {
            for k in 0..12 {
                let x = 0.78125f32 + (i as f32) * 0.0625;
                let y = 0.78125f32 + (j as f32) * 0.0625;
                let z = 0.78125f32 + (k as f32) * 0.0625;
                t.nouveau_noeud(Point::new(x, y, z));
            }
        }
    }
    for i in 0..16 {
        for j in 0..16 {
            for k in 0..16 {
                let x = (i as f32) * 0.25 - 2.0;
                let y = (j as f32) * 0.25 - 2.0;
                let z = (k as f32) * 0.25 - 2.0;
                if (x > -0.5 && x < 0.5 && y > -0.5 && y < 0.5)
                    || (z > 1.0 && z < 1.5 && x > 1.0 && x < 1.5)
                {
                    t.nouveau_noeud(Point::new(x, y, z));
                }
            }
        }
    }
    // LCG entier 32 bits identique au C++ : s = s * 1664525 + 1013904223 (wrapping).
    // Coordonnée = (s >> 8) * 2^-24 * 4 - 2 : multiplications par des puissances de 2
    // (exactes en f32) puis soustraction exacte -> mêmes bits des deux côtés.
    let mut s: u32 = 12345;
    for _ in 0..4096 {
        let mut xyz = [0.0f32; 3];
        for k in 0..3 {
            s = s.wrapping_mul(1664525).wrapping_add(1013904223);
            xyz[k] = (s >> 8) as f32 * (1.0f32 / 16777216.0f32) * 4.0 - 2.0;
        }
        t.nouveau_noeud(Point::new(xyz[0], xyz[1], xyz[2]));
    }
}

// ---------------------------------------------------------------------------
// Rapport au même format que le harnais C++
// ---------------------------------------------------------------------------

/// Positions de coupe / section (dyadiques exactes) : dans l'arbre, aux bords, dehors.
const POS: [f32; 8] = [-2.5, -1.5, -0.5, 0.0, 0.03125, 0.5, 1.5, 2.5];

/// Un arbre contient-il des codes demi-cubes ? (même parcours que le harnais C++).
/// Sert à désactiver la grille de test sur ces arbres : `test_nouveau_point` C++
/// boucle à l'infini sur un code (switch sans case).
fn has_code(n: &Noeud) -> bool {
    if is_code(n.couleur) {
        return true;
    }
    if n.couleur == GRIS {
        for i in 0..MAX {
            if let Some(f) = n.child(i) {
                if has_code(f) {
                    return true;
                }
            }
        }
    }
    false
}

/// Grille de test de `test_nouveau_point` : 8^3 centres de cellules de niveau 3 +
/// points spéciaux (ties sur les plans médians, coins, hors racine). Uniquement sur
/// des arbres SANS codes demi-cubes (boucle infinie C++ sinon, voir en-tête).
fn dump_test_grid(tag: &str, t: &ArbreOctree, out: &mut String) {
    out.push_str(&format!("{} test:", tag));
    for i in 0..8 {
        for j in 0..8 {
            for k in 0..8 {
                let x = -2.0f32 + 0.5 * (i as f32) + 0.25;
                let y = -2.0f32 + 0.5 * (j as f32) + 0.25;
                let z = -2.0f32 + 0.5 * (k as f32) + 0.25;
                out.push_str(&format!(
                    " {}",
                    if t.test_nouveau_point(Point::new(x, y, z)) {
                        1
                    } else {
                        0
                    }
                ));
            }
        }
    }
    const SP: [[f32; 3]; 15] = [
        [0.0, 0.0, 0.0],
        [0.5, 0.5, 0.5],
        [-1.0, 1.0, 0.0],
        [2.0, 2.0, 2.0],
        [-2.0, -2.0, -2.0],
        [3.0, 3.0, 3.0],
        [-3.0, 0.0, 0.0],
        [0.03125, 0.03125, 0.03125],
        [-1.5, 1.5, 0.25],
        [0.125, -1.875, 0.0625],
        [1.875, -1.5, -1.25],
        [0.0, 0.0, 1.96875],
        [0.0, 0.0, -2.03125],
        [1.0, 1.0, 1.0],
        [-1.0, -1.0, -1.0],
    ];
    for p in SP {
        out.push_str(&format!(
            " {}",
            if t.test_nouveau_point(Point::new(p[0], p[1], p[2])) {
                1
            } else {
                0
            }
        ));
    }
    out.push('\n');
}

fn dump_stats(tag: &str, t: &ArbreOctree, out: &mut String, with_test: bool) {
    let (cells, nodes) = view::stats(&t.arbre);
    let depth = view::depth(&t.arbre, 0);
    out.push_str(&format!("{} cells={} nodes={} depth={}\n", tag, cells, nodes, depth));
    for d in 1..=8 {
        let g = view::build_geometry(t, d, [1.0, 1.0, 1.0]);
        out.push_str(&format!(
            "{} geo_d{} solid={} grey={}\n",
            tag,
            d,
            g.solid.len(),
            g.grey.len()
        ));
    }
    // Volume comparé au bit près (mêmes additions dans le même ordre des deux côtés).
    out.push_str(&format!("{} vol={:08x}\n", tag, t.calcul_volume().to_bits()));
    if with_test && !has_code(&t.arbre) {
        dump_test_grid(tag, t, out);
    }
}

/// NBG = contenu exact du fichier produit par `view::save` ("T3" + préordre), en ligne.
fn nbg_string(t: &ArbreOctree) -> String {
    let tmp = tmp_path("nbg");
    assert!(view::save(t, &tmp), "échec de view::save");
    let bytes = std::fs::read(&tmp).expect("lecture du NBG temporaire");
    let _ = std::fs::remove_file(&tmp);
    String::from_utf8(bytes).expect("NBG non ASCII")
}

fn dump_nbg(tag: &str, t: &ArbreOctree, out: &mut String) {
    out.push_str(&format!("{} nbg={}\n", tag, nbg_string(t)));
}

/// Résultats de recherche (centre + côté comparés au bit près). `with_niveau` = false
/// pour l'arbre vide (divergence documentée de `recherche_niveau_grille`).
fn dump_recherche(tag: &str, t: &ArbreOctree, out: &mut String, with_niveau: bool) {
    if with_niveau {
        out.push_str(&format!(
            "{} niveau_grille={}\n",
            tag,
            recherche::recherche_niveau_grille(t)
        ));
    }
    match recherche::plus_grand_cube_noir(t) {
        Some((c, cote)) => out.push_str(&format!(
            "{} cube ok=1 centre={:08x},{:08x},{:08x} cote={:08x}\n",
            tag,
            c.x.to_bits(),
            c.y.to_bits(),
            c.z.to_bits(),
            cote.to_bits()
        )),
        None => out.push_str(&format!(
            "{} cube ok=0 centre=00000000,00000000,00000000 cote=00000000\n",
            tag
        )),
    }
    // Cas 2 : bande z imposée. delta_z >= cellule (0.0625 au niveau 6) pour rester
    // dans les cas sûrs du C++ (pas de lecture hors bornes k0 == nz, voir en-tête).
    const CAS2: [[f32; 2]; 8] = [
        [-1.0, 0.25],
        [0.0, 0.0625],
        [0.5, 0.125],
        [1.0, 0.5],
        [0.0, -0.5],  // delta_z <= 0 : False des deux côtés
        [0.0, 0.0],   // delta_z = 0 : False
        [10.0, 0.5],  // bande hors de l'arbre : False
        [-10.0, 0.5], // bande hors de l'arbre : False
    ];
    for cs in CAS2 {
        match recherche::plus_grand_carre_xy_noir(t, cs[0], cs[1]) {
            Some((c, cote)) => out.push_str(&format!(
                "{} carre axez={:08x} dz={:08x} ok=1 centre={:08x},{:08x},{:08x} cote={:08x}\n",
                tag,
                cs[0].to_bits(),
                cs[1].to_bits(),
                c.x.to_bits(),
                c.y.to_bits(),
                c.z.to_bits(),
                cote.to_bits()
            )),
            None => out.push_str(&format!(
                "{} carre axez={:08x} dz={:08x} ok=0 centre=00000000,00000000,00000000 cote=00000000\n",
                tag,
                cs[0].to_bits(),
                cs[1].to_bits()
            )),
        }
    }
    // Cas 3 : position de bande automatique.
    const DZ3: [f32; 9] = [0.0625, 0.125, 0.25, 0.5, 1.0, 4.0, 8.0, -1.0, 0.0];
    for dz in DZ3 {
        match recherche::meilleur_carre_xy_noir(t, dz) {
            Some((c, cote)) => out.push_str(&format!(
                "{} meilleur dz={:08x} ok=1 centre={:08x},{:08x},{:08x} cote={:08x}\n",
                tag,
                dz.to_bits(),
                c.x.to_bits(),
                c.y.to_bits(),
                c.z.to_bits(),
                cote.to_bits()
            )),
            None => out.push_str(&format!(
                "{} meilleur dz={:08x} ok=0 centre=00000000,00000000,00000000 cote=00000000\n",
                tag,
                dz.to_bits()
            )),
        }
    }
}

/// Caméra SVG fixée en dur, IDENTIQUE au harnais C++ (`make_test_cam`) : projection
/// orthographique le long de z, mv = translation (0,0,-10), mvp = diag(0.25, 0.25, 0, 1).
/// Toutes les valeurs sont dyadiques exactes ; les seuls calculs non exacts (sqrt,
/// divisions IEEE) sont correctly rounded des deux côtés.
fn make_test_cam() -> SvgCam {
    SvgCam {
        mv: [
            1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, -10.0, 1.0,
        ],
        mvp: [
            0.25, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        ],
        eye: [0.0, 0.0, 10.0],
        dir: [1.0, 1.0, 1.0],
        width: 800,
        height: 600,
        ortho: true,
    }
}

// ---------------------------------------------------------------------------
// Comparaisons
// ---------------------------------------------------------------------------

fn assert_report_eq(name: &str, generated: &str) {
    let expected = read_ref(name);
    if generated != expected {
        // affiche la première ligne différente pour faciliter le debug
        let g: Vec<&str> = generated.lines().collect();
        let e: Vec<&str> = expected.lines().collect();
        for i in 0..g.len().max(e.len()) {
            let (gl, el) = (
                g.get(i).copied().unwrap_or("<absent>"),
                e.get(i).copied().unwrap_or("<absent>"),
            );
            if gl != el {
                panic!(
                    "{} : divergence ligne {} :\n  rust   : {}\n  reference: {}",
                    name,
                    i + 1,
                    if gl.len() > 120 { &gl[..120] } else { gl },
                    if el.len() > 120 { &el[..120] } else { el }
                );
            }
        }
        panic!(
            "{} : divergence (longueurs {} vs {})",
            name,
            generated.len(),
            expected.len()
        );
    }
}

/// Compare octet par octet un fichier produit par Rust avec une référence C++.
fn assert_bytes_eq_file(path: &Path, ref_name: &str) {
    let a = std::fs::read(path).unwrap_or_else(|e| panic!("lecture de {:?} : {}", path, e));
    let b = std::fs::read(ref_dir().join(ref_name))
        .unwrap_or_else(|e| panic!("lecture de la référence {} : {}", ref_name, e));
    if a != b {
        let mut i = 0;
        while i < a.len().min(b.len()) && a[i] == b[i] {
            i += 1;
        }
        panic!(
            "{} différent de {} : tailles {} vs {}, premier octet différent à l'offset {} ({:02x} vs {:02x})",
            path.display(),
            ref_name,
            a.len(),
            b.len(),
            i,
            a.get(i).copied().unwrap_or(0),
            b.get(i).copied().unwrap_or(0)
        );
    }
}

/// Compare le texte d'un fichier produit par Rust avec une référence C++.
fn assert_text_eq_file(path: &Path, ref_name: &str) {
    let a = std::fs::read_to_string(path)
        .unwrap_or_else(|e| panic!("lecture de {:?} : {}", path, e))
        .replace("\r\n", "\n");
    let b = read_ref(ref_name);
    if a != b {
        let ga: Vec<&str> = a.lines().collect();
        let gb: Vec<&str> = b.lines().collect();
        let mut diffs = 0;
        for i in 0..ga.len().max(gb.len()) {
            let (gl, el) = (
                ga.get(i).copied().unwrap_or("<absent>"),
                gb.get(i).copied().unwrap_or("<absent>"),
            );
            if gl != el {
                diffs += 1;
                if diffs <= 5 {
                    eprintln!(
                        "{} divergence ligne {} :\n  rust   : {}\n  reference: {}",
                        ref_name,
                        i + 1,
                        if gl.len() > 120 { &gl[..120] } else { gl },
                        if el.len() > 120 { &el[..120] } else { el }
                    );
                }
            }
        }
        panic!("{} : texte différent du C++ ({} lignes différentes)", ref_name, diffs);
    }
}

// ---------------------------------------------------------------------------
// Tests — miroir des modes du harnais C++
// ---------------------------------------------------------------------------

/// Mode `insert` : insertion, simplifie, complique (arbre A sans codes) + t1.oct.
#[test]
fn insertion_simplantation_complique_reference_cpp() {
    let mut t = tree_a();
    // t1.oct : octets identiques au fichier produit par ov::Save du C++
    let tmp = tmp_path("t1");
    assert!(view::save(&t, &tmp));
    assert_bytes_eq_file(&tmp, "t1.oct");
    let _ = std::fs::remove_file(&tmp);

    let mut out = String::new();
    dump_stats("t1", &t, &mut out, true);
    dump_nbg("t1", &t, &mut out);
    t.simplifie();
    dump_stats("t1s", &t, &mut out, true);
    dump_nbg("t1s", &t, &mut out);
    t.complique();
    dump_stats("t1c", &t, &mut out, true);
    dump_nbg("t1c", &t, &mut out);
    t.simplifie();
    dump_stats("t1cs", &t, &mut out, true);
    dump_nbg("t1cs", &t, &mut out);
    assert_report_eq("ref_insert.txt", &out);
}

/// Mode `plus` : simplifie_plus (codes demi-cubes), coupes/sections/intersections sur
/// arbre à codes, recherche ; t1plus.oct et t1plus.nbg (NBG sans en-tête "T3").
#[test]
fn simplifie_plus_codes_reference_cpp() {
    let mut t = tree_a();
    t.simplifie_plus();
    let mut out = String::new();
    out.push_str(&format!("plus nombre_cube={}\n", t.nombre_cube));
    dump_stats("plus", &t, &mut out, false); // pas de grille : codes (garde has_code de toute façon)
    dump_nbg("plus", &t, &mut out);

    // t1plus.oct : octets identiques ; t1plus.nbg = même contenu sans l'en-tête "T3"
    let tmp = tmp_path("t1plus");
    assert!(view::save(&t, &tmp));
    assert_bytes_eq_file(&tmp, "t1plus.oct");
    let bytes = std::fs::read(&tmp).expect("lecture t1plus rust");
    let _ = std::fs::remove_file(&tmp);
    let ref_nbg = std::fs::read(ref_dir().join("t1plus.nbg")).expect("lecture t1plus.nbg ref");
    assert_eq!(
        &bytes[2..],
        &ref_nbg[..],
        "t1plus.nbg (NBG sans en-tête) différent du C++"
    );

    out.push_str("-- coupes (arbre a codes) --\n");
    for axe in 0..3usize {
        for &pos in POS.iter() {
            let c = t.coupe(axe, pos);
            let tag = format!("plusc{}_{:08x}", axe, pos.to_bits());
            dump_stats(&tag, &c, &mut out, true);
            dump_nbg(&tag, &c, &mut out);
        }
    }
    out.push_str("-- sections (arbre a codes) --\n");
    for axe in 0..3usize {
        for sens in 0..2 {
            for &pos in POS.iter() {
                let s = t.section(axe, pos, sens);
                let tag = format!("pluss{}_{}_{:08x}", axe, sens, pos.to_bits());
                dump_stats(&tag, &s, &mut out, true);
                dump_nbg(&tag, &s, &mut out);
            }
        }
    }
    // Intersection sur arbres à codes : sûre en C++ (contrairement à union/soustraction)
    // et reproduite à l'identique par le port Rust -> comparable au bit près.
    out.push_str("-- intersections (arbres a codes) --\n");
    let i1 = t.intersection(&t).expect("intersection t t");
    dump_stats("plusinter", &i1, &mut out, true);
    dump_nbg("plusinter", &i1, &mut out);
    let a = tree_a();
    let i2 = a.intersection(&t).expect("intersection a t");
    dump_stats("ainter", &i2, &mut out, true);
    dump_nbg("ainter", &i2, &mut out);

    dump_recherche("plus", &t, &mut out, true);
    assert_report_eq("ref_plus.txt", &out);
}

/// Mode `ops` : union / intersection / soustraction des arbres A et B (sans codes).
#[test]
fn operations_booleennes_reference_cpp() {
    let a = tree_a();
    let b = tree_b();
    let mut out = String::new();
    dump_stats("a", &a, &mut out, true);
    dump_nbg("a", &a, &mut out);
    dump_stats("b", &b, &mut out, true);
    dump_nbg("b", &b, &mut out);
    out.push_str("-- union --\n");
    let u = a.addition(&b).expect("union");
    dump_stats("union", &u, &mut out, true);
    dump_nbg("union", &u, &mut out);
    out.push_str("-- inter --\n");
    let i = a.intersection(&b).expect("intersection");
    dump_stats("inter", &i, &mut out, true);
    dump_nbg("inter", &i, &mut out);
    out.push_str("-- diff --\n");
    let d = a.soustraction(&b).expect("soustraction");
    dump_stats("diff", &d, &mut out, true);
    dump_nbg("diff", &d, &mut out);
    assert_report_eq("ref_ops.txt", &out);
}

/// Mode `boites` : ajouter_boite / ajouter_segment (y compris hors racine et segment
/// réduit à un point).
#[test]
fn boites_segments_reference_cpp() {
    let mut out = String::new();
    let mut t = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, 6);
    dump_stats("vide", &t, &mut out, true);
    dump_nbg("vide", &t, &mut out);
    t.ajouter_boite(Point::new(-1.0, -1.0, -1.0), Point::new(1.0, 1.0, 1.0));
    dump_stats("boite1", &t, &mut out, true);
    dump_nbg("boite1", &t, &mut out);
    t.ajouter_boite(Point::new(0.5, 0.5, 0.5), Point::new(1.5, 1.5, 1.5));
    dump_stats("boite2", &t, &mut out, true);
    dump_nbg("boite2", &t, &mut out);
    t.ajouter_boite(Point::new(1.875, 1.875, 1.875), Point::new(3.0, 3.0, 3.0)); // déborde +
    dump_stats("boite3", &t, &mut out, true);
    dump_nbg("boite3", &t, &mut out);
    t.ajouter_boite(Point::new(-3.0, -3.0, -3.0), Point::new(-1.875, -1.875, -1.875)); // déborde -
    dump_stats("boite4", &t, &mut out, true);
    dump_nbg("boite4", &t, &mut out);

    let mut s = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, 6);
    s.ajouter_segment(Point::new(-1.5, 0.0, 0.0), Point::new(1.5, 0.0, 0.0));
    dump_stats("seg1", &s, &mut out, true);
    dump_nbg("seg1", &s, &mut out);
    s.ajouter_segment(Point::new(0.0, -1.5, 0.0), Point::new(0.0, 1.5, 0.0));
    s.ajouter_segment(Point::new(0.0, 0.0, -1.5), Point::new(0.0, 0.0, 1.5));
    s.ajouter_segment(Point::new(-1.5, -1.5, -1.5), Point::new(1.5, 1.5, 1.5));
    dump_stats("seg4", &s, &mut out, true);
    dump_nbg("seg4", &s, &mut out);
    s.ajouter_segment(Point::new(1.5, 1.5, -1.5), Point::new(-1.5, -1.5, 1.5));
    s.ajouter_segment(Point::new(-1.75, 0.25, 0.5), Point::new(1.75, -0.25, -0.5));
    s.ajouter_segment(Point::new(3.0, 3.0, 3.0), Point::new(-3.0, -3.0, -3.0)); // hors racine : clamp
    s.ajouter_segment(
        Point::new(0.03125, 0.03125, 0.03125),
        Point::new(0.03125, 0.03125, 0.03125),
    ); // segment réduit à un point
    dump_stats("seg8", &s, &mut out, true);
    dump_nbg("seg8", &s, &mut out);
    assert_report_eq("ref_boites.txt", &out);
}

/// Mode `coupes` : coupe / section de l'arbre A (sans codes), 3 axes x 8 positions.
#[test]
fn coupes_sections_reference_cpp() {
    let t = tree_a();
    let mut out = String::new();
    dump_stats("src", &t, &mut out, true);
    dump_nbg("src", &t, &mut out);
    out.push_str("-- coupes --\n");
    for axe in 0..3usize {
        for &pos in POS.iter() {
            let c = t.coupe(axe, pos);
            let tag = format!("c{}_{:08x}", axe, pos.to_bits());
            dump_stats(&tag, &c, &mut out, true);
            dump_nbg(&tag, &c, &mut out);
        }
    }
    out.push_str("-- sections --\n");
    for axe in 0..3usize {
        for sens in 0..2 {
            for &pos in POS.iter() {
                let s = t.section(axe, pos, sens);
                let tag = format!("s{}_{}_{:08x}", axe, sens, pos.to_bits());
                dump_stats(&tag, &s, &mut out, true);
                dump_nbg(&tag, &s, &mut out);
            }
        }
    }
    assert_report_eq("ref_coupes.txt", &out);
}

/// Mode `stl` : exports STL (octets identiques) et SVG (texte identique, caméra fixée
/// en dur identique des deux côtés), sur l'arbre A et sur l'arbre à codes.
#[test]
fn exports_stl_svg_reference_cpp() {
    let color = [0.95f32, 0.35, 0.30];
    let mut out = String::new();

    let t = tree_a();
    let g = view::build_geometry(&t, 8, color);
    out.push_str(&format!("test solid={} grey={}\n", g.solid.len(), g.grey.len()));
    let layers: Vec<&view::Geometry> = vec![&g];
    let tmp = tmp_path("stl");
    let nb = view::write_stl(&tmp, &layers);
    out.push_str(&format!(
        "stl ok={} triangles={}\n",
        if nb.is_some() { 1 } else { 0 },
        nb.unwrap_or(0)
    ));
    assert_bytes_eq_file(&tmp, "ref_test.stl");
    let _ = std::fs::remove_file(&tmp);

    let cam = make_test_cam();
    let svg1 = tmp_path("svg1");
    let ok1 = view::write_svg(&svg1, &layers, &cam, true, true, true, &[1.0], true);
    out.push_str(&format!("svg ok={}\n", if ok1 { 1 } else { 0 }));
    assert_text_eq_file(&svg1, "ref_test.svg");
    let _ = std::fs::remove_file(&svg1);

    let svg2 = tmp_path("svg2");
    let ok2 = view::write_svg(&svg2, &layers, &cam, true, true, true, &[0.5], true);
    out.push_str(&format!("svg_t ok={}\n", if ok2 { 1 } else { 0 }));
    assert_text_eq_file(&svg2, "ref_test_t.svg");
    let _ = std::fs::remove_file(&svg2);

    // Arbre à codes (simplifie_plus) : chemin « demi-cube » de build_rec.
    let mut tp = tree_a();
    tp.simplifie_plus();
    let gp = view::build_geometry(&tp, 8, color);
    out.push_str(&format!("plus solid={} grey={}\n", gp.solid.len(), gp.grey.len()));
    let layersp: Vec<&view::Geometry> = vec![&gp];
    let tmpp = tmp_path("stlp");
    let nbp = view::write_stl(&tmpp, &layersp);
    out.push_str(&format!(
        "stl_plus ok={} triangles={}\n",
        if nbp.is_some() { 1 } else { 0 },
        nbp.unwrap_or(0)
    ));
    assert_bytes_eq_file(&tmpp, "ref_plus.stl");
    let _ = std::fs::remove_file(&tmpp);

    let svg3 = tmp_path("svg3");
    let ok3 = view::write_svg(&svg3, &layersp, &cam, true, true, true, &[1.0], true);
    out.push_str(&format!("svg_plus ok={}\n", if ok3 { 1 } else { 0 }));
    assert_text_eq_file(&svg3, "ref_plus.svg");
    let _ = std::fs::remove_file(&svg3);

    assert_report_eq("ref_stl.txt", &out);
}

/// Mode `roundtrip` : Load(t1.oct) puis Save — rapport et octets de ref_roundtrip.oct.
#[test]
fn aller_retour_fichier_reference_cpp() {
    let like = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, MAX_PROF as i32);
    let t = view::load(&ref_dir().join("t1.oct"), &like).expect("chargement de t1.oct");
    let mut out = String::new();
    out.push_str("load=OK\n");
    dump_stats("loaded", &t, &mut out, true);
    dump_nbg("loaded", &t, &mut out);
    let tmp = tmp_path("roundtrip");
    assert!(view::save(&t, &tmp));
    out.push_str("resaved=ref_roundtrip.oct\n");
    assert_bytes_eq_file(&tmp, "ref_roundtrip.oct");
    let _ = std::fs::remove_file(&tmp);
    assert_report_eq("ref_roundtrip.txt", &out);
}

/// Mode `recherche` : plus_grand_cube_noir / plus_grand_carre_xy_noir /
/// meilleur_carre_xy_noir sur les arbres A, B, A+ (codes) et l'arbre vide.
#[test]
fn recherche_reference_cpp() {
    let a = tree_a();
    let b = tree_b();
    let mut ap = tree_a();
    ap.simplifie_plus();
    let vide = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, 6);
    let mut out = String::new();
    dump_recherche("a", &a, &mut out, true);
    dump_recherche("b", &b, &mut out, true);
    dump_recherche("ap", &ap, &mut out, true);
    // Arbre vide : pas de ligne niveau_grille (divergence documentée C++ min(prof,8)
    // vs Rust -1) ; les trois recherches renvoient False/None des deux côtés.
    dump_recherche("vide", &vide, &mut out, false);
    assert_report_eq("ref_recherche.txt", &out);
}

/// Mode `prof` : octree_profondeur_fichier sur les fichiers produits par le harnais.
fn prof_one(out: &mut String, logical: &str, path: &Path) {
    match octree_profondeur_fichier(path.to_str().expect("chemin UTF-8")) {
        Ok((ret, n, nn)) => {
            out.push_str(&format!("prof {} ret={} noeuds={} noirs={}\n", logical, ret, n, nn))
        }
        Err(e) => out.push_str(&format!("prof {} ret={}\n", logical, e)),
    }
}

#[test]
fn profondeur_fichier_reference_cpp() {
    let dir = ref_dir();
    let mut out = String::new();
    // Fichiers produits par les modes précédents du harnais (dans tests/reference).
    for logical in [
        "t1.oct",          // en-tête T3 : rejeté des deux côtés
        "t1plus.oct",      // idem
        "ref_roundtrip.oct", // idem
        "t1plus.nbg",      // NBG sans en-tête, avec codes : valide
        "t1.nbg",          // NBG sans en-tête de l'arbre A : valide
        "tronque.nbg",     // "GGB" : tronqué
        "invalide.nbg",    // "X" : caractère inconnu
        "vide.nbg",        // fichier vide
        "profond.nbg",     // 70 'G' : plus de 64 niveaux
        "racine_code.nbg", // "C" seul : accepté par le parcours (ret=0)
    ] {
        prof_one(&mut out, logical, &dir.join(logical));
    }
    prof_one(&mut out, "inexistant.nbg", &dir.join("inexistant.nbg")); // -1 des deux côtés
    assert_report_eq("ref_profondeur.txt", &out);
}

// ---------------------------------------------------------------------------
// Divergences documentées et propriétés (opérations non comparables au bit près)
// ---------------------------------------------------------------------------

#[test]
fn divergences_documentees_et_proprietes() {
    // 1) recherche_niveau_grille sur arbre vide : le C++ retourne min(profondeur, 8) = 6
    //    (un arbre alloué a toujours une racine, jamais NULL), Rust retourne -1
    //    (doc recherche.rs : on assimile à une racine BLANC sans fils). Les trois
    //    recherches renvoient None comme le FALSE du C++ (tag "vide" de ref_recherche.txt).
    let vide = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, 6);
    assert_eq!(recherche::recherche_niveau_grille(&vide), -1);
    assert!(recherche::plus_grand_cube_noir(&vide).is_none());
    assert!(recherche::plus_grand_carre_xy_noir(&vide, 0.0, 0.25).is_none());
    assert!(recherche::meilleur_carre_xy_noir(&vide, 0.25).is_none());

    // 2) Octet NUL dans octree_profondeur_fichier : le C++ l'accepte (effet de bord de
    //    strchr qui trouve le terminateur) — ref_profondeur_nul.txt dit
    //    « ret=1 noeuds=9 noirs=8 » ; Rust le rejette (doc octree.rs).
    let ref_nul = read_ref("ref_profondeur_nul.txt");
    assert!(
        ref_nul.contains("prof octet_nul.nbg ret=1 noeuds=9 noirs=8"),
        "reference C++ inattendue pour octet_nul.nbg : {:?}",
        ref_nul
    );
    let tmp = tmp_path("nul");
    std::fs::write(&tmp, b"G\0\0\0\0\0\0\0\0").unwrap();
    assert_eq!(
        octree_profondeur_fichier(tmp.to_str().unwrap()),
        Err(-2),
        "Rust doit rejeter l'octet NUL (divergence documentée)"
    );
    let _ = std::fs::remove_file(&tmp);

    // 3) Opérations booléennes à dimensions différentes : le C++ affiche l'erreur mais
    //    calcule quand même, Rust renvoie None (doc octree.rs).
    let a = tree_a();
    let c = ArbreOctree::new(0.0, 0.0, 0.0, 8.0, 8.0, 8.0, 6);
    assert!(a.addition(&c).is_none());
    assert!(a.intersection(&c).is_none());
    assert!(a.soustraction(&c).is_none());

    // 4) union / soustraction sur arbres À CODES : le C++ déréférence un pointeur nul
    //    (union_arbre / difference_arbre appellent change_fils sur des feuilles,
    //    enfants == NULL) → crash. Rust ne panique pas mais ignore la récursion
    //    (doc octree.rs) : le résultat n'est pas sémantiquement fiable des deux côtés,
    //    d'où l'absence de référence C++ — on vérifie seulement l'absence de panique.
    let mut ap = tree_a();
    ap.simplifie_plus();
    assert!(has_code(&ap.arbre), "l'arbre simplifie_plus doit contenir des codes");
    let b = tree_b();
    let _ = ap.addition(&b); // ne panique pas (C++ : crash)
    let _ = ap.soustraction(&b); // ne panique pas (C++ : crash)

    // 5) test_nouveau_point sur arbre à codes : le C++ boucle à l'infini (switch sans
    //    case pour les codes) ; Rust traite le nœud porteur comme NOIR (doc octree.rs).
    //    On vérifie l'absence de blocage et le déterminisme — la sémantique sur les
    //    frères du masque n'est pas garantie (ils sont BLANC dans l'arbre).
    let p = Point::new(0.03125, 0.03125, 0.03125);
    let r1 = ap.test_nouveau_point(p);
    let r2 = ap.test_nouveau_point(p);
    assert_eq!(r1, r2, "test_nouveau_point non déterministe sur arbre à codes");

    // 6) Chargements invalides refusés proprement (le Load C++ renvoie nullptr pareil :
    //    ReadNode échoue sur fichier tronqué, caractère invalide, profondeur excessive
    //    ou code à la racine).
    let like = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, MAX_PROF as i32);
    let tmp = tmp_path("bad");
    std::fs::write(&tmp, b"GGB").unwrap();
    assert!(view::load(&tmp, &like).is_none(), "fichier tronqué devrait être refusé");
    std::fs::write(&tmp, b"X").unwrap();
    assert!(view::load(&tmp, &like).is_none(), "caractère invalide devrait être refusé");
    std::fs::write(&tmp, "G".repeat(MAX_PROF + 1)).unwrap();
    assert!(view::load(&tmp, &like).is_none(), "profondeur excessive devrait être refusée");
    std::fs::write(&tmp, b"C").unwrap();
    assert!(view::load(&tmp, &like).is_none(), "code à la racine devrait être refusé");
    let _ = std::fs::remove_file(&tmp);

    // 7) Aller-retour save -> load -> save idempotent sur l'arbre A (load applique
    //    simplifie, sans effet sur un arbre déjà fusionné à l'insertion).
    let t = tree_a();
    let f1 = tmp_path("rt1");
    assert!(view::save(&t, &f1));
    let like = ArbreOctree::new(0.0, 0.0, 0.0, 4.0, 4.0, 4.0, MAX_PROF as i32);
    let t2 = view::load(&f1, &like).expect("rechargement de l'arbre A");
    let f2 = tmp_path("rt2");
    assert!(view::save(&t2, &f2));
    assert_eq!(
        std::fs::read(&f1).unwrap(),
        std::fs::read(&f2).unwrap(),
        "save -> load -> save non idempotent"
    );
    let _ = std::fs::remove_file(&f1);
    let _ = std::fs::remove_file(&f2);

    // 8) Propriétés algébriques sur arbres sans codes (complément des comparaisons au
    //    bit près) : union commutative, intersection commutative et idempotente,
    //    a - a vide, inclusion de l'intersection dans les deux opérandes.
    let a = tree_a();
    let b = tree_b();
    let ab = a.addition(&b).expect("union a b");
    let ba = b.addition(&a).expect("union b a");
    assert_eq!(nbg_string(&ab), nbg_string(&ba), "union non commutative");
    let i1 = a.intersection(&b).expect("inter a b");
    let i2 = b.intersection(&a).expect("inter b a");
    assert_eq!(nbg_string(&i1), nbg_string(&i2), "intersection non commutative");
    let aa = a.intersection(&a).expect("inter a a");
    assert_eq!(nbg_string(&aa), nbg_string(&a), "a inter a != a");
    let dd = a.soustraction(&a).expect("a - a");
    let (cells, _) = view::stats(&dd.arbre);
    assert_eq!(cells, 0, "a - a devrait être vide");
    // inclusion : tout point NOIR de l'intersection est NOIR dans a et dans b
    for i in 0..8 {
        for j in 0..8 {
            for k in 0..8 {
                let p = Point::new(
                    -2.0f32 + 0.5 * (i as f32) + 0.25,
                    -2.0f32 + 0.5 * (j as f32) + 0.25,
                    -2.0f32 + 0.5 * (k as f32) + 0.25,
                );
                if i1.test_nouveau_point(p) {
                    assert!(a.test_nouveau_point(p), "inter non incluse dans a : {:?}", p);
                    assert!(b.test_nouveau_point(p), "inter non incluse dans b : {:?}", p);
                }
            }
        }
    }
}
