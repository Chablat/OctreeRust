//! Port Rust de `OctreeView.h` (namespace `ov`) : passerelle entre `ArbreOctree` et
//! l'affichage / les exports.
//!
//! Contenu porté :
//! - les helpers de codes « demi-cubes » [`code_char`] / [`char_code`] (`ov::CodeChar` /
//!   `ov::CharCode`), en réutilisant [`is_code`](crate::octree::is_code) du cœur ;
//! - les types [`Vtx`], [`Box`], [`Geometry`], [`Mesh`] (sommets, pavés, maillage indexé) ;
//! - [`new_tree`] (`ov::NewTree`), [`depth`] (`ov::Depth`), [`stats`] (`ov::Stats`) ;
//! - la géométrie : [`child_centre`] (`ov::ChildCentre`), `CellRGB`, `BuildRec` /
//!   [`build_geometry`] (`ov::BuildGeometry`), [`K_BOX_TRI`] / [`K_BOX_EDGE`] et
//!   [`append_boxes`] (`ov::AppendBoxes`) ;
//! - le format fichier « NBG » : [`save`] (`ov::Save` + `ov::WriteNode`) et [`load`]
//!   (`ov::Load` + `ov::ReadNode`), précédé de l'en-tête « T3 » ;
//! - l'import de points : [`PointCloud`], [`scan_points`] (`ov::ScanPoints`),
//!   [`suggest_depth`] (`ov::SuggestDepth`), [`import_points`] / [`import_points_path`]
//!   (`ov::ImportPoints`) ;
//! - la démo [`make_demo`] (`ov::MakeDemo`) ;
//! - les exports : [`write_svg`] (`ov::WriteSVG`) et [`write_stl`] (`ov::WriteSTL`).
//!   Les sorties NBG, SVG et STL sont identiques octet par octet au C++ (mêmes formats
//!   `fprintf`, mêmes floats little-endian).
//!
//! Volontairement omis / adaptés :
//! - `SvgCam` n'est pas redéfini ici : [`crate::render::SvgCam`] a les mêmes champs que le
//!   C++ (`mv`, `mvp`, `eye`, `dir`, `width`/`height`, `ortho`) et une méthode `project`
//!   identique à la lambda `project` de `WriteSVG` ; il est réutilisé et ré-exporté ;
//! - les helpers C++ `AddBox`, `IsSpace`, `Hex8`, `frameRGB`, `StlTriangle`, `StlBox` sont
//!   portés en fonctions privées (`hex8` est public comme dans QuadtreeRust) ;
//! - l'alias `ov::Tree` (`unique_ptr<arbre_octree>`) disparaît : les fonctions renvoient
//!   `ArbreOctree` par valeur (ou `Option<ArbreOctree>`).
//!
//! Différences assumées par rapport au C++ :
//! - la démo utilise `StdRng` (ChaCha) seed 42 au lieu de `std::mt19937` seed 42 +
//!   distributions MSVC : la suite de points diffère de l'original mais les formes
//!   produites sont équivalentes (même différence assumée que QuadtreeRust) ;
//! - [`scan_points`] utilise `split_whitespace` + `parse` au lieu de `sscanf("%f %f %f")`
//!   (différence uniquement sur des lignes mal formées) et ne tronque pas les lignes de
//!   plus de 511 caractères (le C++ utilise `fgets` avec un buffer de 512) ;
//! - [`new_tree`] garde le clamp de profondeur [1, MAX_PROF - 1] du viewer C++ (qui le
//!   limite à cause du tableau `lien[]` de `nouveau_noeud`) alors que le cœur Rust n'en a
//!   plus besoin — fidélité au comportement du viewer (ex. [`load`] passe MAX_PROF, ramené
//!   à MAX_PROF - 1) ;
//! - [`load`] passe `dimension` en paramètre séparé à `read_node` (copie du tableau,
//!   `Point` étant `Copy`) plutôt que `&mut ArbreOctree` : adaptation naturelle aux règles
//!   d'emprunt Rust, sans changement de comportement ;
//! - la lecture se fait via un petit lecteur avec remise d'un octet (`ungetc`) au lieu de
//!   `FILE*` ; les fils absents sont traités comme le C++ (`WriteNode(nullptr)` écrit 'B',
//!   `ReadNode` sur un fils absent échoue).

use std::cmp::Ordering;
use std::fs::File;
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::Path;

use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rand_distr::{Distribution, Normal};

use crate::octree::{
    fils_noeud, is_code, ArbreOctree, Noeud, Point, BLANC, CODE_C, CODE_D, CODE_E, CODE_F,
    CODE_H, CODE_I, GRIS, MAX, MAX_PROF, NOIR,
};
pub use crate::render::SvgCam;

// ---------------------------------------------------------------- Codes demi-cubes

/// `ov::CodeChar` : caractère du code demi-cube ('C', 'D', 'E', 'F', 'H', 'I') ;
/// 'N' pour toute autre valeur (comme le C++).
pub fn code_char(c: i32) -> char {
    match c {
        CODE_C => 'C',
        CODE_D => 'D',
        CODE_E => 'E',
        CODE_F => 'F',
        CODE_H => 'H',
        CODE_I => 'I',
        _ => 'N',
    }
}

/// `ov::CharCode` : code demi-cube associé à un caractère, 0 si inconnu.
pub fn char_code(ch: u8) -> i32 {
    match ch {
        b'C' => CODE_C,
        b'D' => CODE_D,
        b'E' => CODE_E,
        b'F' => CODE_F,
        b'H' => CODE_H,
        b'I' => CODE_I,
        _ => 0,
    }
}

// ---------------------------------------------------------------- Types

/// Sommet : position + couleur (6 floats, 24 octets), identique au `ov::Vtx` C++.
#[derive(Clone, Copy, Debug, Default)]
pub struct Vtx {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub r: f32,
    pub g: f32,
    pub b: f32,
}

/// Un pavé aligné sur les axes + sa couleur (`ov::Box`).
/// NOTE : ce type s'appelle `Box` comme en C++ ; il masque `std::boxed::Box` dans ce module
/// (qui n'en a pas besoin).
#[derive(Clone, Copy, Debug, Default)]
pub struct Box {
    pub x0: f32,
    pub y0: f32,
    pub z0: f32,
    pub x1: f32,
    pub y1: f32,
    pub z1: f32,
    pub r: f32,
    pub g: f32,
    pub b: f32,
}

/// Géométrie d'un octree (`ov::Geometry`) : cellules pleines, noeuds gris (structure de
/// l'arbre) et couleur de base de l'octree.
#[derive(Clone, Debug)]
pub struct Geometry {
    /// Cellules pleines (et cellules grises coupées à la profondeur d'affichage).
    pub solid: Vec<Box>,
    /// Noeuds gris = structure de l'arbre (arêtes seulement).
    pub grey: Vec<Box>,
    /// Couleur de base de l'octree.
    pub color: [f32; 3],
}

impl Default for Geometry {
    /// Comme le C++ : couleur de base (1, 1, 1).
    fn default() -> Self {
        Self {
            solid: Vec::new(),
            grey: Vec::new(),
            color: [1.0, 1.0, 1.0],
        }
    }
}

/// Maillage indexé : 8 sommets par pavé, 36 indices de triangles, 24 indices d'arêtes
/// (`ov::Mesh`).
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub v: Vec<Vtx>,
    pub tri: Vec<u32>,
    pub edge: Vec<u32>,
}

// ---------------------------------------------------------------- Arbre

/// `ov::NewTree` : nouvel arbre de centre (cx, cy, cz), de dimensions (sx, sy, sz) et de
/// profondeur `depth`. La profondeur est bornée à [1, MAX_PROF - 1] comme dans le viewer
/// C++ (qui la limite à cause du tableau `lien[]` utilisé par `nouveau_noeud`) ; le cœur
/// Rust n'a plus de `lien[]` et accepterait MAX_PROF, mais on garde le clamp pour rester
/// fidèle au comportement du viewer (ex. [`load`] passe MAX_PROF, ramené à MAX_PROF - 1).
pub fn new_tree(cx: f32, cy: f32, cz: f32, sx: f32, sy: f32, sz: f32, depth: i32) -> ArbreOctree {
    let depth = depth.clamp(1, MAX_PROF as i32 - 1);
    ArbreOctree::new(cx, cy, cz, sx, sy, sz, depth)
}

// ---------------------------------------------------------------- Parcours simples

/// `ov::Depth` : profondeur maximale des noeuds GRIS (la racine est au niveau `lvl`).
/// Un fils absent compte comme `lvl + 1` (`Depth(nullptr, lvl + 1)` en C++).
pub fn depth(n: &Noeud, lvl: i32) -> i32 {
    if n.couleur != GRIS {
        return lvl;
    }
    let mut m = lvl;
    for i in 0..MAX {
        m = m.max(match n.child(i) {
            Some(f) => depth(f, lvl + 1),
            None => lvl + 1,
        });
    }
    m
}

/// `ov::Stats` : renvoie (cellules, noeuds) — les cellules comptent les feuilles NOIRES et
/// les codes demi-cubes, les noeuds comptent tout. Un fils absent n'est pas compté (comme
/// `Stats(nullptr)` en C++ qui retourne immédiatement).
pub fn stats(n: &Noeud) -> (usize, usize) {
    fn rec(n: Option<&Noeud>, cells: &mut usize, nodes: &mut usize) {
        let Some(n) = n else { return };
        *nodes += 1;
        if n.couleur == NOIR || is_code(n.couleur) {
            *cells += 1;
        }
        if n.couleur == GRIS {
            for i in 0..MAX {
                rec(n.child(i), cells, nodes);
            }
        }
    }
    let (mut cells, mut nodes) = (0, 0);
    rec(Some(n), &mut cells, &mut nodes);
    (cells, nodes)
}

// ---------------------------------------------------------------- Géométrie

/// `ov::ChildCentre` : centre du fils `i` de la cellule de centre (cx, cy, cz) et de taille
/// complète (w, h, d). Même convention que `fils_noeud` / `Noeud::fils_index` :
/// x : bit 0 (0 = -x, 1 = +x) ; y : bit 1 (0 = +y, 1 = -y) ; z : bit 2 (0 = +z, 1 = -z).
/// Recalculé à partir de l'INDEX, pas lu dans `noeud.centre` (comme le C++).
pub fn child_centre(i: usize, cx: f32, cy: f32, cz: f32, w: f32, h: f32, d: f32) -> (f32, f32, f32) {
    // ATTENTION à la priorité des opérations : en C++ c'est cx + (signe * w * 0.25) où le
    // signe est le résultat du ternaire — d'où les parenthèses autour du `if` en Rust.
    let ox = cx + (if i & 1 != 0 { 1.0 } else { -1.0 }) * w * 0.25;
    let oy = cy + (if i & 2 != 0 { -1.0 } else { 1.0 }) * h * 0.25;
    let oz = cz + (if i & 4 != 0 { -1.0 } else { 1.0 }) * d * 0.25;
    (ox, oy, oz)
}

/// Contexte de construction de la géométrie (`ov::BuildCtx`).
struct BuildCtx {
    x0: f32,
    y0: f32,
    z0: f32,
    sx: f32,
    sy: f32,
    sz: f32,
    max_d: i32,
    color: [f32; 3],
}

/// `ov::CellRGB` : couleur d'une cellule = couleur de l'octree, légèrement dégradée selon
/// la position (u + v + w), multipliée par `mul`.
fn cell_rgb(c: &BuildCtx, cx: f32, cy: f32, cz: f32, mul: f32) -> [f32; 3] {
    let u = ((cx - c.x0) / c.sx).clamp(0.0, 1.0);
    let v = ((cy - c.y0) / c.sy).clamp(0.0, 1.0);
    let w = ((cz - c.z0) / c.sz).clamp(0.0, 1.0);
    let k = (0.65 + 0.35 * (u + v + w) / 3.0) * mul;
    [c.color[0] * k, c.color[1] * k, c.color[2] * k]
}

/// `ov::BuildRec` : parcours récursif de construction de la géométrie. Les positions sont
/// recalculées à partir de l'INDEX des fils ([`child_centre`]) et non lues dans
/// `noeud.centre`. `w`, `h`, `d` = taille complète de la cellule courante.
#[allow(clippy::too_many_arguments)]
fn build_rec(
    n: Option<&Noeud>,
    cx: f32,
    cy: f32,
    cz: f32,
    w: f32,
    h: f32,
    d: f32,
    lvl: i32,
    c: &BuildCtx,
    geo: &mut Geometry,
) {
    let Some(n) = n else { return };
    if n.couleur == BLANC {
        return;
    }
    let x0 = cx - w * 0.5;
    let x1 = cx + w * 0.5;
    let y0 = cy - h * 0.5;
    let y1 = cy + h * 0.5;
    let z0 = cz - d * 0.5;
    let z1 = cz + d * 0.5;

    if n.couleur != GRIS {
        // NOIR (ou code demi-cube porté par le noeud courant, comme le C++) : cellule pleine.
        let rgb = cell_rgb(c, cx, cy, cz, 1.0);
        geo.solid.push(Box {
            x0,
            y0,
            z0,
            x1,
            y1,
            z1,
            r: rgb[0],
            g: rgb[1],
            b: rgb[2],
        });
        return;
    }
    if lvl >= c.max_d {
        // Coupe à la profondeur d'affichage : cellule partielle, assombrie.
        let rgb = cell_rgb(c, cx, cy, cz, 0.45);
        geo.solid.push(Box {
            x0,
            y0,
            z0,
            x1,
            y1,
            z1,
            r: rgb[0],
            g: rgb[1],
            b: rgb[2],
        });
        return;
    }
    geo.grey.push(Box {
        x0,
        y0,
        z0,
        x1,
        y1,
        z1,
        r: 1.0,
        g: 1.0,
        b: 1.0,
    });
    for i in 0..MAX {
        let Some(ch) = n.child(i) else { continue };
        if ch.couleur == BLANC {
            continue;
        }
        if is_code(ch.couleur) {
            // Demi-cube : union des fils du masque, dans la cellule courante.
            let mut mn = [1e30f32; 3];
            let mut mx = [-1e30f32; 3];
            for j in 0..MAX {
                if (ch.couleur >> j) & 1 == 0 {
                    continue;
                }
                let (jx, jy, jz) = child_centre(j, cx, cy, cz, w, h, d);
                mn[0] = mn[0].min(jx - w * 0.25);
                mx[0] = mx[0].max(jx + w * 0.25);
                mn[1] = mn[1].min(jy - h * 0.25);
                mx[1] = mx[1].max(jy + h * 0.25);
                mn[2] = mn[2].min(jz - d * 0.25);
                mx[2] = mx[2].max(jz + d * 0.25);
            }
            let rgb = cell_rgb(
                c,
                (mn[0] + mx[0]) * 0.5,
                (mn[1] + mx[1]) * 0.5,
                (mn[2] + mx[2]) * 0.5,
                1.0,
            );
            geo.solid.push(Box {
                x0: mn[0],
                y0: mn[1],
                z0: mn[2],
                x1: mx[0],
                y1: mx[1],
                z1: mx[2],
                r: rgb[0],
                g: rgb[1],
                b: rgb[2],
            });
            continue;
        }
        let (ox, oy, oz) = child_centre(i, cx, cy, cz, w, h, d);
        build_rec(Some(ch), ox, oy, oz, w * 0.5, h * 0.5, d * 0.5, lvl + 1, c, geo);
    }
}

/// `ov::BuildGeometry` : construit la géométrie de l'arbre. `max_depth` = niveau le plus
/// fin affiché (racine = 0) ; `color` = couleur RGB (0..1) de l'octree.
pub fn build_geometry(t: &ArbreOctree, max_depth: i32, color: [f32; 3]) -> Geometry {
    let mut geo = Geometry {
        solid: Vec::new(),
        grey: Vec::new(),
        color,
    };
    let sx = t.dimension[0].x;
    let sy = t.dimension[0].y;
    let sz = t.dimension[0].z;
    let c = BuildCtx {
        x0: t.centre.x - sx * 0.5,
        y0: t.centre.y - sy * 0.5,
        z0: t.centre.z - sz * 0.5,
        sx,
        sy,
        sz,
        max_d: max_depth,
        color,
    };
    build_rec(
        Some(&t.arbre),
        t.centre.x,
        t.centre.y,
        t.centre.z,
        sx,
        sy,
        sz,
        0,
        &c,
        &mut geo,
    );
    geo
}

// ---------------------------------------------------------------- Maillage GPU

/// `ov::kBoxTri` : les 12 triangles (36 indices) d'un pavé, sens anti-horaire vu de
/// l'extérieur. Sommet i : x = (i&1) ? x1 : x0, y = (i&2) ? y1 : y0, z = (i&4) ? z1 : z0.
pub const K_BOX_TRI: [u32; 36] = [
    0, 3, 1, 0, 2, 3, // bas   (z0)
    4, 5, 7, 4, 7, 6, // haut  (z1)
    0, 1, 5, 0, 5, 4, // y0
    2, 7, 3, 2, 6, 7, // y1
    0, 6, 2, 0, 4, 6, // x0
    1, 3, 7, 1, 7, 5, // x1
];

/// `ov::kBoxEdge` : les 12 arêtes (24 indices) d'un pavé.
pub const K_BOX_EDGE: [u32; 24] = [
    0, 1, 2, 3, 4, 5, 6, 7, // selon x
    0, 2, 1, 3, 4, 6, 5, 7, // selon y
    0, 4, 1, 5, 2, 6, 3, 7, // selon z
];

/// `ov::AppendBoxes` : ajoute les pavés au maillage — 8 sommets par pavé (sommet i :
/// x = (i&1) ? x1 : x0, y = (i&2) ? y1 : y0, z = (i&4) ? z1 : z0, couleur du pavé),
/// puis les indices de triangles (si `with_triangles`) et d'arêtes, relativisés à la base.
pub fn append_boxes(boxes: &[Box], with_triangles: bool, m: &mut Mesh) {
    m.v.reserve(boxes.len() * 8);
    if with_triangles {
        m.tri.reserve(boxes.len() * 36);
    }
    m.edge.reserve(boxes.len() * 24);
    for b in boxes {
        let base = m.v.len() as u32;
        for i in 0..8 {
            m.v.push(Vtx {
                x: if i & 1 != 0 { b.x1 } else { b.x0 },
                y: if i & 2 != 0 { b.y1 } else { b.y0 },
                z: if i & 4 != 0 { b.z1 } else { b.z0 },
                r: b.r,
                g: b.g,
                b: b.b,
            });
        }
        if with_triangles {
            for k in 0..36 {
                m.tri.push(base + K_BOX_TRI[k]);
            }
        }
        for k in 0..24 {
            m.edge.push(base + K_BOX_EDGE[k]);
        }
    }
}

// ---------------------------------------------------------------- Fichier « NBG »

/// `ov::WriteNode` : préordre N (noir) | B (blanc) | G suivi des 8 fils | C D E F H I
/// (demi-cubes de `simplifie_plus`). Un fils absent écrit 'B' (`WriteNode(nullptr)` en C++).
fn write_node(f: &mut impl Write, n: &Noeud) -> std::io::Result<()> {
    if n.couleur == NOIR {
        return f.write_all(b"N");
    }
    if is_code(n.couleur) {
        return f.write_all(&[code_char(n.couleur) as u8]);
    }
    if n.couleur == GRIS {
        f.write_all(b"G")?;
        for i in 0..MAX {
            match n.child(i) {
                Some(ch) => write_node(f, ch)?,
                None => f.write_all(b"B")?,
            }
        }
        return Ok(());
    }
    f.write_all(b"B")
}

/// `ov::Save` : écrit « T3 » puis l'arbre en préordre, en binaire, en écrasant le fichier
/// existant (contrairement à `ecrit_fichier()` qui écrit dans TOTO.OCT). Renvoie false en
/// cas d'erreur d'écriture. Sortie identique octet par octet au C++.
pub fn save(t: &ArbreOctree, path: &Path) -> bool {
    let Ok(f) = File::create(path) else {
        return false;
    };
    let mut w = BufWriter::new(f);
    w.write_all(b"T3")
        .and_then(|_| write_node(&mut w, &t.arbre))
        .and_then(|_| w.flush())
        .is_ok()
}

/// `ov::IsSpace`.
fn is_space(c: u8) -> bool {
    c == b' ' || c == b'\n' || c == b'\r' || c == b'\t'
}

/// Lit un octet ; None = fin de fichier (EOF du C++).
fn read_byte(f: &mut impl Read) -> Option<u8> {
    let mut b = [0u8; 1];
    match f.read(&mut b) {
        Ok(1) => Some(b[0]),
        _ => None,
    }
}

/// Lecteur d'octets avec remise d'un octet (`ungetc` du C++ ; un seul niveau de remise
/// suffit ici, comme dans `ov::Load`).
struct ByteReader<R: Read> {
    inner: R,
    remis: Option<u8>,
}

impl<R: Read> ByteReader<R> {
    fn new(inner: R) -> Self {
        Self { inner, remis: None }
    }

    /// `fgetc` : prochain octet, None = EOF.
    fn getc(&mut self) -> Option<u8> {
        if let Some(c) = self.remis.take() {
            return Some(c);
        }
        read_byte(&mut self.inner)
    }

    /// `ungetc` : remet un octet, relu au prochain `getc` / `read`.
    fn ungetc(&mut self, c: u8) {
        self.remis = Some(c);
    }
}

impl<R: Read> Read for ByteReader<R> {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        if let Some(c) = self.remis.take() {
            buf[0] = c;
            return Ok(1);
        }
        self.inner.read(buf)
    }
}

/// `ov::ReadNode` : lecture contrôlée (profondeur <= MAX_PROF, caractères valides) — un
/// fichier invalide ne peut pas faire sortir de `dimension[]` ni planter. `dim` est passé
/// en paramètre séparé plutôt que `&mut ArbreOctree` (règles d'emprunt Rust) ; `lvl` =
/// niveau du noeud (0 = racine). Renvoie false si le fichier est invalide.
fn read_node(f: &mut impl Read, dim: &[Point; MAX_PROF + 1], n: &mut Noeud, lvl: usize) -> bool {
    // Saute les espaces.
    let c = loop {
        match read_byte(f) {
            Some(c) if is_space(c) => continue,
            other => break other,
        }
    };
    let Some(c) = c else { return false }; // EOF : CharCode(EOF) == 0 -> false en C++
    match c {
        b'N' => {
            n.couleur = NOIR;
            true
        }
        b'B' => {
            n.couleur = BLANC;
            true
        }
        b'G' => {
            if lvl >= MAX_PROF {
                return false;
            }
            n.couleur = GRIS;
            fils_noeud(dim, n);
            for i in 0..MAX {
                let ok = match n.child_mut(i) {
                    Some(ch) => read_node(f, dim, ch, lvl + 1),
                    None => false, // fils absent : échec, comme le C++
                };
                if !ok {
                    return false;
                }
            }
            true
        }
        _ => {
            let code = char_code(c);
            if code != 0 {
                // Demi-cube : n'a de sens que comme fils d'un noeud gris.
                if lvl == 0 {
                    return false;
                }
                n.couleur = code;
                true
            } else {
                false
            }
        }
    }
}

/// `ov::Load`. Le fichier ne stocke pas la taille de la racine : on reprend celle de
/// l'arbre `like`. Renvoie None si le fichier est invalide (ou impossible à ouvrir).
pub fn load(path: &Path, like: &ArbreOctree) -> Option<ArbreOctree> {
    let f = File::open(path).ok()?;
    let mut r = ByteReader::new(BufReader::new(f));
    let mut t = new_tree(
        like.centre.x,
        like.centre.y,
        like.centre.z,
        like.dimension[0].x,
        like.dimension[0].y,
        like.dimension[0].z,
        MAX_PROF as i32,
    );
    // En-tête « T3 » (comme `arbre_octree::ecrit_fichier`) : si le premier caractère non
    // espace est 'T', on saute 'T' puis les chiffres.
    let mut c = loop {
        match r.getc() {
            Some(c) if is_space(c) => continue,
            other => break other,
        }
    };
    if c == Some(b'T') {
        c = loop {
            match r.getc() {
                Some(c) if c.is_ascii_digit() => continue,
                other => break other,
            }
        };
    }
    if let Some(c) = c {
        r.ungetc(c); // remet le caractère lu s'il ne s'agit pas de EOF
    }
    // Copie du tableau (Point est Copy) : évite le conflit d'emprunt avec &mut t.arbre.
    let dim = t.dimension;
    let mut ok = read_node(&mut r, &dim, &mut t.arbre, 0);
    if ok {
        // Rien d'autre après l'arbre (espaces acceptés).
        ok = loop {
            match r.getc() {
                Some(c) if is_space(c) => continue,
                other => break other.is_none(),
            }
        };
    }
    if !ok {
        return None;
    }
    t.simplifie(); // regroupe les 8 fils noirs
    t.profondeur = depth(&t.arbre, 0).max(1) as usize;
    Some(t)
}

// ---------------------------------------------------------------- Import de points

/// Nuage de points (`ov::PointCloud`) : points aplatis x, y, z + cube englobant.
/// Lignes « x y z [...] » (si seuls x et y sont présents, z = 0). Racine = cube englobant.
#[derive(Clone, Debug)]
pub struct PointCloud {
    /// Points aplatis x, y, z.
    pub p: Vec<f32>,
    pub mn: [f32; 3],
    pub mx: [f32; 3],
    /// Centre du cube englobant.
    pub centre: [f32; 3],
    /// Côté du cube englobant.
    pub side: f32,
}

impl PointCloud {
    /// Nombre de points.
    pub fn count(&self) -> usize {
        self.p.len() / 3
    }
}

/// `ov::ScanPoints` : lit le fichier de points sans construire l'arbre (sert à proposer une
/// profondeur avant l'import). Ignore les lignes mal formées ou non finies ; `side` =
/// plus grande étendue * 1.002 (1.0 si nulle, pour que les cellules restent des cubes) ;
/// `centre` = milieu de la boîte englobante. Renvoie None si aucun point n'a été lu.
///
/// Différence assumée : `split_whitespace` + `parse` au lieu de `sscanf("%f %f %f")`
/// (différence uniquement sur des lignes mal formées) ; les lignes ne sont pas tronquées à
/// 511 caractères (le C++ utilise `fgets` avec un buffer de 512).
pub fn scan_points(path: &Path) -> Option<PointCloud> {
    let data = std::fs::read(path).ok()?;
    let content = String::from_utf8_lossy(&data);
    let mut p: Vec<f32> = Vec::new();
    for line in content.lines() {
        let mut it = line.split_whitespace();
        let x = it.next().and_then(|s| s.parse::<f32>().ok());
        let y = it.next().and_then(|s| s.parse::<f32>().ok());
        let z = it.next().and_then(|s| s.parse::<f32>().ok()).unwrap_or(0.0);
        if let (Some(x), Some(y)) = (x, y) {
            if x.is_finite() && y.is_finite() && z.is_finite() {
                p.push(x);
                p.push(y);
                p.push(z);
            }
        }
    }
    if p.is_empty() {
        return None;
    }
    let mut mn = [p[0], p[1], p[2]];
    let mut mx = [p[0], p[1], p[2]];
    for i in (0..p.len()).step_by(3) {
        for k in 0..3 {
            mn[k] = mn[k].min(p[i + k]);
            mx[k] = mx[k].max(p[i + k]);
        }
    }
    let side = (mx[0] - mn[0]).max(mx[1] - mn[1]).max(mx[2] - mn[2]) * 1.002;
    let side = if side > 0.0 { side } else { 1.0 };
    let mut centre = [0.0f32; 3];
    for k in 0..3 {
        centre[k] = (mn[k] + mx[k]) * 0.5;
    }
    Some(PointCloud {
        p,
        mn,
        mx,
        centre,
        side,
    })
}

/// `ov::SuggestDepth` : profondeur suggérée pour un nuage — la cellule élémentaire
/// (side / 2^p) vaut environ la distance moyenne estimée entre points,
/// cbrt(volume de la boîte englobante / nombre de points), afin que la taille du nuage et
/// le nombre de points soient pris en compte. Bornée à [1, MAX_PROF - 1] (voir
/// [`new_tree`]).
pub fn suggest_depth(pc: &PointCloud) -> i32 {
    let n = pc.count();
    if n == 0 {
        return 7;
    }
    let dx = (pc.mx[0] - pc.mn[0]) as f64;
    let dy = (pc.mx[1] - pc.mn[1]) as f64;
    let dz = (pc.mx[2] - pc.mn[2]) as f64;
    let mut vol = dx * dy * dz;
    if !(vol > 0.0) {
        // Nuage plat : cube englobant.
        vol = pc.side as f64 * pc.side as f64 * pc.side as f64;
    }
    let dmoy = (vol / n as f64).cbrt();
    let p = if dmoy > 0.0 {
        (pc.side as f64 / dmoy).log2()
    } else {
        7.0
    };
    // lround C++ = arrondi au plus proche, moitiés éloignées de zéro, comme f64::round.
    (p.round() as i32).clamp(1, MAX_PROF as i32 - 1)
}

/// `ov::ImportPoints` : construit l'octree d'un nuage déjà lu — racine = cube englobant,
/// chaque point marque sa cellule NOIRE. None si le nuage est vide.
pub fn import_points(pc: &PointCloud, depth: i32) -> Option<ArbreOctree> {
    if pc.p.is_empty() {
        return None;
    }
    let mut t = new_tree(
        pc.centre[0],
        pc.centre[1],
        pc.centre[2],
        pc.side,
        pc.side,
        pc.side,
        depth,
    );
    for i in (0..pc.p.len()).step_by(3) {
        t.nouveau_noeud(Point::new(pc.p[i], pc.p[i + 1], pc.p[i + 2]));
    }
    Some(t)
}

/// `ov::ImportPoints(path, depth)` : lit le fichier de points puis construit l'arbre.
/// None si le fichier est illisible ou ne contient aucun point.
pub fn import_points_path(path: &Path, depth: i32) -> Option<ArbreOctree> {
    let pc = scan_points(path)?;
    import_points(&pc, depth)
}

// ---------------------------------------------------------------- Démo

/// `ov::kDemoDepth` : profondeur de l'arbre de démonstration.
pub const K_DEMO_DEPTH: i32 = 7;

/// `ov::MakeDemo` : tore (coque) + boule pleine dans son trou + petit cube plein. Les zones
/// pleines se regroupent en grosses cellules, les surfaces restent au niveau le plus fin :
/// on voit l'intérêt de l'octree. `k` = échelle des formes (1 = taille d'origine).
///
/// NOTE : le C++ utilise `std::mt19937` (seed 42) + distributions MSVC ; ici `StdRng`
/// (ChaCha) seed 42 + `rand` / `rand_distr` — la suite de points diffère de l'original mais
/// les formes produites sont équivalentes (même différence assumée que QuadtreeRust).
pub fn make_demo(k: f32) -> ArbreOctree {
    let mut t = new_tree(0.0, 0.0, 0.0, 3.0, 3.0, 3.0, K_DEMO_DEPTH);
    let mut rng = StdRng::seed_from_u64(42);
    let normal = Normal::new(0.0, 0.02 * k).expect("écart-type positif");
    let r_grand = 1.0 * k; // Rm : grand rayon du tore
    let r_petit = 0.35 * k; // rm : petit rayon du tore
    for _ in 0..700_000 {
        // Coque du tore.
        let th: f32 = rng.gen_range(0.0..6.2831853);
        let ph: f32 = rng.gen_range(0.0..6.2831853);
        let r: f32 = r_petit + normal.sample(&mut rng);
        let rho = r_grand + r * ph.cos();
        t.nouveau_noeud(Point::new(rho * th.cos(), rho * th.sin(), r * ph.sin()));
    }
    for _ in 0..80_000 {
        // Boule pleine au centre (dans le trou) : rejet hors de la sphère unité
        // (do/while du C++ : on tire x, y, z tant que x² + y² + z² > 1).
        let (x, y, z) = loop {
            let x = rng.gen_range(-1.0f32..1.0f32);
            let y = rng.gen_range(-1.0f32..1.0f32);
            let z = rng.gen_range(-1.0f32..1.0f32);
            if x * x + y * y + z * z <= 1.0 {
                break (x, y, z);
            }
        };
        t.nouveau_noeud(Point::new(0.4 * k * x, 0.4 * k * y, 0.4 * k * z));
    }
    for _ in 0..12_000 {
        // Petit cube plein.
        let s1: f32 = rng.gen_range(-0.15f32..0.15f32);
        let s2: f32 = rng.gen_range(-0.15f32..0.15f32);
        let s3: f32 = rng.gen_range(-0.15f32..0.15f32);
        t.nouveau_noeud(Point::new((1.1 + s1) * k, (0.9 + s2) * k, (0.4 + s3) * k));
    }
    t
}

// ---------------------------------------------------------------- Export vectoriel (SVG)

/// `ov::Hex8` : composante couleur 0..1 -> entier 0..255 (arrondi au plus proche).
pub fn hex8(v: f32) -> i32 {
    (v.clamp(0.0, 1.0) * 255.0 + 0.5) as i32
}

/// Lambda `frameRGB` de `ov::WriteSVG` : couleur des arêtes = couleur de l'octree éclaircie,
/// multipliée par `k`.
fn frame_rgb(g: &Geometry, k: f32) -> [f32; 3] {
    let mut out = [0.0f32; 3];
    for i in 0..3 {
        out[i] = (g.color[i] + (1.0 - g.color[i]) * 0.55) * k;
    }
    out
}

/// Projette les 8 sommets d'un pavé (même ordre que [`append_boxes`]) avec la lambda
/// `project` de `WriteSVG` ([`SvgCam::project`]). None si l'un des sommets est derrière la
/// caméra (cw <= 1e-6) — le pavé est alors ignoré, comme le C++.
fn project_box(cam: &SvgCam, b: &Box) -> Option<([f32; 8], [f32; 8])> {
    let mut sx = [0.0f32; 8];
    let mut sy = [0.0f32; 8];
    for i in 0..8 {
        let x = if i & 1 != 0 { b.x1 } else { b.x0 };
        let y = if i & 2 != 0 { b.y1 } else { b.y0 };
        let z = if i & 4 != 0 { b.z1 } else { b.z0 };
        let (px, py) = cam.project(x, y, z)?;
        sx[i] = px;
        sy[i] = py;
    }
    Some((sx, sy))
}

/// `ov::WriteSVG` : projection de la vue 3D courante — chaque pavé visible est dessiné face
/// par face (algorithme du peintre : pavés triés du plus loin au plus proche selon leur
/// centre, tri stable ; ombrage identique au shader de l'écran). `opacity[i]` = opacité des
/// faces de la couche i (1 = opaque ; slice vide = tout opaque). Renvoie false en cas
/// d'erreur d'écriture. Sortie texte identique au C++ (mêmes formats `fprintf`).
///
/// La caméra [`SvgCam`] est celle de [`crate::render`] (mêmes champs que le C++ : `mv`,
/// `mvp`, `eye`, `dir`, `width`/`height`, `ortho`).
#[allow(clippy::too_many_arguments)]
pub fn write_svg(
    path: &Path,
    layers: &[&Geometry],
    cam: &SvgCam,
    quads: bool,
    frames: bool,
    grey: bool,
    opacity: &[f32],
    background: bool,
) -> bool {
    let Ok(f) = File::create(path) else {
        return false;
    };
    let mut w = BufWriter::new(f);
    let mut ok = true;
    macro_rules! wln {
        ($($arg:tt)*) => {
            if ok {
                ok = write!(w, $($arg)*).is_ok();
            }
        };
    }

    wln!("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    wln!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{}\" height=\"{}\" viewBox=\"0 0 {} {}\">\n",
        cam.width,
        cam.height,
        cam.width,
        cam.height
    );
    if background {
        wln!(
            "  <rect id=\"fond\" width=\"{}\" height=\"{}\" fill=\"#14171f\"/>\n",
            cam.width,
            cam.height
        );
    }

    // Structure (noeuds gris) : arêtes seules, dessinées sous les faces.
    if grey {
        for (li, &g) in layers.iter().enumerate() {
            if g.grey.is_empty() {
                continue;
            }
            let c = frame_rgb(g, 0.6);
            wln!(
                "  <g id=\"structure-{}\" fill=\"none\" stroke=\"#{:02x}{:02x}{:02x}\" stroke-width=\"0.5\"><path d=\"",
                li + 1,
                hex8(c[0]),
                hex8(c[1]),
                hex8(c[2])
            );
            for b in &g.grey {
                let Some((sx, sy)) = project_box(cam, b) else {
                    continue;
                };
                for e in 0..12 {
                    let a = K_BOX_EDGE[2 * e] as usize;
                    let d = K_BOX_EDGE[2 * e + 1] as usize;
                    wln!("M{:.1} {:.1}L{:.1} {:.1}", sx[a], sy[a], sx[d], sy[d]);
                }
            }
            wln!("\"/></g>\n");
        }
    }

    if quads || frames {
        struct Item<'a> {
            b: &'a Box,
            layer: usize,
            depth: f32,
        }
        let mut items: Vec<Item> = Vec::new();
        for (li, &g) in layers.iter().enumerate() {
            for b in &g.solid {
                let cx = (b.x0 + b.x1) * 0.5;
                let cy = (b.y0 + b.y1) * 0.5;
                let cz = (b.z0 + b.z1) * 0.5;
                let z = cx * cam.mv[2] + cy * cam.mv[6] + cz * cam.mv[10] + cam.mv[14];
                items.push(Item {
                    b,
                    layer: li,
                    depth: z,
                });
            }
        }
        // Tri stable par profondeur décroissante (du plus loin au plus proche).
        items.sort_by(|a, b| b.depth.partial_cmp(&a.depth).unwrap_or(Ordering::Equal));

        // Sommets (bit0 = x, bit1 = y, bit2 = z) des 6 faces : -x +x -y +y -z +z.
        const FACE: [[usize; 4]; 6] = [
            [0, 2, 6, 4],
            [1, 3, 7, 5],
            [0, 1, 5, 4],
            [2, 3, 7, 6],
            [0, 1, 3, 2],
            [4, 5, 7, 6],
        ];
        const LX: f32 = -0.35;
        const LY: f32 = 0.5;
        const LZ: f32 = -1.0;
        let ln = (LX * LX + LY * LY + LZ * LZ).sqrt();

        wln!("  <g id=\"cubes\" stroke-linejoin=\"round\">\n");
        for it in &items {
            let b = it.b;
            let Some((sx, sy)) = project_box(cam, b) else {
                continue;
            };
            let fr = frame_rgb(layers[it.layer], 1.0);
            let op = if it.layer < opacity.len() {
                opacity[it.layer].clamp(0.0, 1.0)
            } else {
                1.0
            };
            let transparent = op < 1.0;
            for fc in 0..6 {
                let axis = fc / 2;
                let plus = (fc & 1) != 0;
                let lo = match axis {
                    0 => b.x0,
                    1 => b.y0,
                    _ => b.z0,
                };
                let hi = match axis {
                    0 => b.x1,
                    1 => b.y1,
                    _ => b.z1,
                };
                let visible = if cam.ortho {
                    if plus {
                        cam.dir[axis] > 1e-4
                    } else {
                        cam.dir[axis] < -1e-4
                    }
                } else if plus {
                    cam.eye[axis] > hi
                } else {
                    cam.eye[axis] < lo
                };
                if !transparent && !visible {
                    continue; // face cachée
                }
                // Normale dans le repère de la vue -> éclairement (deux faces).
                let s = if plus { 1.0 } else { -1.0 };
                let nx = s * cam.mv[axis * 4];
                let ny = s * cam.mv[axis * 4 + 1];
                let nz = s * cam.mv[axis * 4 + 2];
                let nl = (nx * nx + ny * ny + nz * nz).sqrt();
                let lit = 0.30 + 0.70 * ((nx * LX + ny * LY + nz * LZ) / (nl * ln + 1e-20)).abs();
                let fill = [hex8(b.r * lit), hex8(b.g * lit), hex8(b.b * lit)];
                wln!("    <polygon points=\"");
                for k in 0..4 {
                    let idx = FACE[fc][k];
                    wln!(
                        "{}{:.1},{:.1}",
                        if k != 0 { " " } else { "" },
                        sx[idx],
                        sy[idx]
                    );
                }
                if quads && transparent {
                    wln!(
                        "\" fill=\"#{:02x}{:02x}{:02x}\" fill-opacity=\"{:.2}\"",
                        fill[0], fill[1], fill[2], op
                    );
                } else if quads {
                    wln!("\" fill=\"#{:02x}{:02x}{:02x}\"", fill[0], fill[1], fill[2]);
                } else {
                    wln!("\" fill=\"none\"");
                }
                if frames {
                    wln!(
                        " stroke=\"#{:02x}{:02x}{:02x}\" stroke-width=\"0.5\"/>\n",
                        hex8(fr[0]),
                        hex8(fr[1]),
                        hex8(fr[2])
                    );
                } else {
                    wln!(
                        " stroke=\"#{:02x}{:02x}{:02x}\" stroke-width=\"0.4\"/>\n",
                        fill[0], fill[1], fill[2]
                    );
                }
            }
        }
        wln!("  </g>\n");
    }
    wln!("</svg>\n");
    if ok {
        ok = w.flush().is_ok();
    }
    ok
}

// ---------------------------------------------------------------- Export 3D (STL binaire)

/// `ov::StlTriangle` : écrit un triangle STL binaire — normale (u = b - a, v = c - a,
/// n = u × v normalisé si len > 0) + 3 sommets, 12 floats little-endian + uint16 attr = 0.
fn stl_triangle(w: &mut impl Write, a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> std::io::Result<()> {
    let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let mut n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if len > 0.0 {
        n[0] /= len;
        n[1] /= len;
        n[2] /= len;
    }
    let rec: [f32; 12] = [
        n[0], n[1], n[2], a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2],
    ];
    for f in rec {
        w.write_all(&f.to_le_bytes())?;
    }
    w.write_all(&0u16.to_le_bytes())
}

/// `ov::StlBox` : les 12 triangles d'un pavé via [`K_BOX_TRI`], sens anti-horaire vu de
/// l'extérieur (normales sortantes, règle de la main droite).
fn stl_box(w: &mut impl Write, b: &Box) -> std::io::Result<()> {
    let mut c = [[0.0f32; 3]; 8];
    for (i, ci) in c.iter_mut().enumerate() {
        ci[0] = if i & 1 != 0 { b.x1 } else { b.x0 };
        ci[1] = if i & 2 != 0 { b.y1 } else { b.y0 };
        ci[2] = if i & 4 != 0 { b.z1 } else { b.z0 };
    }
    for t in 0..12 {
        stl_triangle(
            w,
            c[K_BOX_TRI[3 * t] as usize],
            c[K_BOX_TRI[3 * t + 1] as usize],
            c[K_BOX_TRI[3 * t + 2] as usize],
        )?;
    }
    Ok(())
}

/// `ov::WriteSTL` : chaque cellule pleine devient un pavé aux dimensions réelles de la
/// cellule (unités du monde). Renvoie le nombre de triangles (`Some(total)`), ou None si
/// l'export est impossible (aucune cellule, plus de 0xFFFFFFFF triangles, erreur
/// d'écriture). Sortie binaire identique octet par octet au C++.
pub fn write_stl(path: &Path, layers: &[&Geometry]) -> Option<usize> {
    let mut cells: u64 = 0;
    for g in layers {
        cells += g.solid.len() as u64;
    }
    let total = cells * 12;
    if cells == 0 || total > 0xFFFF_FFFF {
        return None;
    }
    let f = File::create(path).ok()?;
    let mut w = BufWriter::new(f);
    // En-tête de 80 octets : snprintf dans un buffer de 80 initialisé à zéro, donc au plus
    // 79 caractères suivis d'un NUL, le reste à zéro.
    let mut header = [0u8; 80];
    let h = format!("Octree STL - {} cellules", cells);
    let n = h.len().min(79);
    header[..n].copy_from_slice(&h.as_bytes()[..n]);
    w.write_all(&header).ok()?;
    w.write_all(&(total as u32).to_le_bytes()).ok()?;
    for g in layers {
        for b in &g.solid {
            stl_box(&mut w, b).ok()?;
        }
    }
    w.flush().ok()?;
    Some(total as usize)
}
