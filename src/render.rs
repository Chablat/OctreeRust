//! Projection monde -> écran et rendu logiciel — port de `DrawScene`, du shader `kShader`
//! et d'`ExportImage` / `EncodeImage` (main_octree.cpp), plus la caméra d'export SVG
//! (`ov::SvgCam` et la lambda `project` de `WriteSVG`, OctreeView.h).
//!
//! Porté :
//! - la chaîne de matrices de `DrawScene` : `wvp = pre * post * view * proj` et
//!   `wv = pre * post * view` (cf. [`crate::math3d`], [`make_cam`](crate::math3d::make_cam)) ;
//! - l'éclairage du pixel shader : normale plate de la face dans l'espace VUE (produit
//!   vectoriel des dérivées écran de la position vue — ici le produit vectoriel des arêtes
//!   du triangle, qui lui est parallèle ; le shader prend `abs(dot(n, L))`, donc le signe de
//!   la normale n'importe pas), lumière directionnelle `L = normalize(-0.35, 0.5, -1.0)`,
//!   `l = 0.30 + 0.70 * |dot(n, L)|` (1.0 si la normale est dégénérée), couleur finale =
//!   couleur sommet interpolée * l ;
//! - les arêtes en couleur unie sans éclairage (mode > 0.5 du shader, alpha 1), avec leur
//!   biais de profondeur (`kFrameBias` = 0.0015, `kGreyBias` = 0.0010) qui les garde devant
//!   les faces ;
//! - l'ordre des couches de `DrawScene` : opaques d'abord (ordre de la liste), puis
//!   transparents du plus loin au plus proche (z vue du centre de la racine, tri stable) ;
//! - l'opacité par couche (`TranspAlpha`) ;
//! - la couleur de fond (0.08, 0.09, 0.12) et l'export d'image : résolution fenêtre x1/x2/x4
//!   bornée à 8192, formats PNG / JPEG / BMP (crate `image`, à la place de WIC) ;
//! - [`SvgCam`] : mêmes matrices que l'écran, projection identique à [`project`].
//!
//! Différences assumées avec le C++ (rendu Direct3D avec z-buffer) :
//! - **algorithme du peintre** : les primitives sont triées du plus loin au plus proche
//!   (profondeur moyenne en z vue) puis dessinées avec mélange alpha, au lieu du z-buffer.
//!   Le tri par profondeur moyenne est correct pour des cellules de tailles voisines (même
//!   approximation que l'export SVG de l'original) ; des artefacts peuvent apparaître entre
//!   primitives qui se croisent.
//! - **transparence** : le C++ fait une pre-passe qui écrit la profondeur de la surface la
//!   plus proche (sans couleur), puis ne mélange la couleur que sur cette surface
//!   (LESS_EQUAL sans écriture) — sans cela les faces internes s'empileraient et l'octree
//!   deviendrait vite opaque. En logiciel on approxime par le tri du peintre + alpha :
//!   toutes les faces sont mélangées, un octree transparent peut donc paraître plus opaque
//!   que dans l'original.
//! - le biais de profondeur des arêtes (zbias du vertex shader, en coords NDC) est approximé
//!   par un recul constant en z vue — exact au centre de l'écran, là où le C++ le calcule —
//!   et utilisé pour le tri.
//! - les primitives dont un sommet passe derrière la caméra (w <= 1e-6, comme la lambda
//!   `project` de `WriteSVG`) sont ignorées ; le GPU clippe au plan proche dans l'original.
//! - les lignes Direct3D font 1 pixel de large ; ici `line_width` est en pixels, à fixer par
//!   l'appelant (1.0 / pixels_per_point pour 1 pixel device sous egui).

use std::cmp::Ordering;
use std::path::Path;

use crate::math3d::{make_cam, Camera, Mat4};

/// Couleur de fond de `DrawScene` (clear color) : (0.08, 0.09, 0.12, 1.0) = #14171f.
pub const CLEAR_COLOR: [f32; 4] = [0.08, 0.09, 0.12, 1.0];

/// Biais de profondeur des arêtes (unités normalisées) : `kFrameBias` / `kGreyBias`.
pub const K_FRAME_BIAS: f32 = 0.0015;
pub const K_GREY_BIAS: f32 = 0.0010;

/// Direction de la lumière du pixel shader (espace vue), avant normalisation.
pub const LIGHT_DIR: [f32; 3] = [-0.35, 0.5, -1.0];
/// Composantes ambiante / diffuse de l'éclairage du shader.
pub const LIGHT_AMBIENT: f32 = 0.30;
pub const LIGHT_DIFFUSE: f32 = 0.70;

/// Taille maximale d'une image exportée (ExportImage borne à 8192).
pub const EXPORT_MAX_SIZE: u32 = 8192;

/// `TranspAlpha` : alpha des faces d'un octree transparent (`transp_pct` = 0 opaque,
/// 100 invisible).
pub fn transp_alpha(transp_pct: i32) -> f32 {
    (1.0 - transp_pct as f32 / 100.0).clamp(0.0, 1.0)
}

/// Éclairage plat d'une face (pixel shader `kShader`) ; positions en espace VUE.
/// Renvoie le facteur multiplicatif appliqué à la couleur des sommets.
pub fn face_light(v0: [f32; 3], v1: [f32; 3], v2: [f32; 3]) -> f32 {
    // n = cross(ddx(vp), ddy(vp)) du shader : pour un triangle plan, les dérivées écran de
    // la position vue engendrent le plan du triangle, donc n est parallèle à
    // cross(v1 - v0, v2 - v0). Le shader utilise abs(dot(n, L)) : le signe n'importe pas.
    let e1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
    let e2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
    let n = [
        e1[1] * e2[2] - e1[2] * e2[1],
        e1[2] * e2[0] - e1[0] * e2[2],
        e1[0] * e2[1] - e1[1] * e2[0],
    ];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if len <= 1e-30 {
        return 1.0; // shader : l = 1.0 si la normale est dégénérée
    }
    let ll = (LIGHT_DIR[0] * LIGHT_DIR[0] + LIGHT_DIR[1] * LIGHT_DIR[1] + LIGHT_DIR[2] * LIGHT_DIR[2]).sqrt();
    let dot = (n[0] * LIGHT_DIR[0] + n[1] * LIGHT_DIR[1] + n[2] * LIGHT_DIR[2]) / (len * ll);
    LIGHT_AMBIENT + LIGHT_DIFFUSE * dot.abs()
}

/// Sommet d'entrée : position monde + couleur RGB (0..1), comme `ov::Vtx` (OctreeView.h).
#[derive(Clone, Copy, Debug)]
pub struct Vtx {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub r: f32,
    pub g: f32,
    pub b: f32,
}

/// Maillage indexé générique (comme `ov::Mesh`) : sommets, indices de triangles
/// (3 par triangle) et indices d'arêtes (2 par segment). Les listes d'indices peuvent être
/// vides (ex. maillage « gris » sans triangles).
#[derive(Clone, Default, Debug)]
pub struct MeshData {
    pub verts: Vec<Vtx>,
    pub tris: Vec<u32>,
    pub edges: Vec<u32>,
}

/// Sommet projeté à l'écran (pixels, origine en haut à gauche).
#[derive(Clone, Copy, Debug)]
pub struct Proj {
    pub x: f32,
    pub y: f32,
    /// Profondeur = z en espace vue : plus grand = plus loin de la caméra. (En perspective
    /// c'est aussi le w clip ; en projection parallèle w = 1, d'où le z vue.)
    pub depth: f32,
}

/// Primitive à dessiner, en coordonnées écran, couleurs RGB(A) en 0..1.
#[derive(Clone, Copy, Debug)]
pub enum Prim {
    /// Triangle : couleur PAR SOMMET (interpolée, comme `i.c` du shader), facteur
    /// d'éclairage plat `light` (calculé en espace vue) et alpha de la couche.
    Tri {
        a: Proj,
        b: Proj,
        c: Proj,
        cols: [[f32; 3]; 3],
        light: f32,
        alpha: f32,
    },
    /// Segment (arête) : couleur unie sans éclairage, alpha 1 (mode > 0.5 du shader).
    Line {
        a: Proj,
        b: Proj,
        color: [f32; 3],
        width: f32,
    },
}

impl Prim {
    /// Profondeur moyenne (pour le tri du plus loin au plus proche).
    pub fn depth(&self) -> f32 {
        match *self {
            Prim::Tri { a, b, c, .. } => (a.depth + b.depth + c.depth) / 3.0,
            Prim::Line { a, b, .. } => (a.depth + b.depth) / 2.0,
        }
    }
}

/// Projette un point monde : `mvp` (monde -> clip) donne la position écran, `mv`
/// (monde -> vue) la profondeur. Renvoie None si le point est derrière la caméra
/// (cw <= 1e-6, comme la lambda `project` de `WriteSVG` ; le GPU clippe au plan proche
/// dans l'original). Donne le même résultat que [`SvgCam::project`] pour la même cible.
pub fn project(mv: &Mat4, mvp: &Mat4, x: f32, y: f32, z: f32, w: f32, h: f32) -> Option<Proj> {
    let (cx, cy, _cz, cw) = mvp.xform(x, y, z);
    if cw <= 1e-6 {
        return None;
    }
    let (_vx, _vy, vz, _vw) = mv.xform(x, y, z);
    Some(Proj {
        x: (cx / cw * 0.5 + 0.5) * w,
        y: (1.0 - (cy / cw * 0.5 + 0.5)) * h,
        depth: vz,
    })
}

/// Une couche à dessiner (un octree) : géométrrie + options d'affichage. Type générique,
/// indépendant des modules `octree` / `view` : c'est `main.rs` qui le remplit.
pub struct SceneLayer<'a> {
    /// Faces pleines + arêtes de cadrage (`solidVB` / `triIB` / `frameIB`) ; None si absent.
    pub solid: Option<&'a MeshData>,
    /// Noeuds gris, arêtes seules (`greyVB` / `greyIB`) ; None si absent.
    pub grey: Option<&'a MeshData>,
    /// Centre de la racine en coordonnées monde (tri des couches transparents).
    pub centre: [f32; 3],
    /// Couleur de base de l'octree (les couleurs d'arêtes en dérivent, cf. `DrawScene`).
    pub color: [f32; 3],
    pub visible: bool,
    /// Faces dessinées avec l'alpha `alpha` (niveau de transparence) si true.
    pub transparent: bool,
    /// Alpha des faces si `transparent` ([`transp_alpha`]) ; ignoré sinon.
    pub alpha: f32,
    pub show_quads: bool,
    pub show_frames: bool,
    pub show_grey: bool,
    /// Largeur des arêtes en pixels (1.0 comme les lignes Direct3D).
    pub line_width: f32,
}

/// Collecte les primitives de toutes les couches et les trie du plus loin au plus proche
/// (algorithme du peintre). `bounds` = [`scene_bounds`](crate::math3d::scene_bounds) sur
/// toutes les racines (visibles ou non, comme `MakeCam`) ; `w`, `h` = dimensions de la
/// cible en pixels.
///
/// L'ordre des couches suit `DrawScene` : opaques dans l'ordre de la liste, puis
/// transparents du plus loin au plus proche (z vue du centre, tri stable). Les couches de
/// prévisualisation (coupes) de l'original sont dessinées après coup : faire un second
/// appel et concaténer les résultats si besoin.
pub fn collect_prims(
    cam: &Camera,
    bounds: Option<([f32; 3], [f32; 3])>,
    w: f32,
    h: f32,
    layers: &[SceneLayer],
) -> Vec<Prim> {
    let mc = make_cam(cam, bounds, w, h);
    let mv = mc.world_view();
    let mvp = Mat4::mul(&mv, &mc.proj);

    // Ordre des couches (DrawScene) : opaques, puis transparents du plus loin au plus proche.
    let mut order: Vec<usize> = Vec::with_capacity(layers.len());
    for (i, l) in layers.iter().enumerate() {
        if l.visible && !l.transparent {
            order.push(i);
        }
    }
    let mut transp: Vec<(f32, usize)> = Vec::new();
    for (i, l) in layers.iter().enumerate() {
        if !l.visible || !l.transparent {
            continue;
        }
        // z de la vue du centre de la racine : grand = loin (XMVector3TransformCoord).
        let z = mv
            .transform_coord(l.centre[0], l.centre[1], l.centre[2])
            .map(|c| c[2])
            .unwrap_or(0.0);
        transp.push((z, i));
    }
    transp.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(Ordering::Equal)); // stable, décroissant
    for &(_, i) in &transp {
        order.push(i);
    }

    let mut prims: Vec<Prim> = Vec::new();
    for &li in &order {
        let l = &layers[li];
        // Couleurs des arêtes (DrawScene) : couleur de l'octree éclaircie (cadres), puis
        // assombrie (structure).
        let mut fr = [0.0f32; 3];
        let mut gr = [0.0f32; 3];
        for k in 0..3 {
            fr[k] = l.color[k] + (1.0 - l.color[k]) * 0.55;
            gr[k] = fr[k] * 0.6;
        }

        // Faces pleines (triangles indexés).
        if l.show_quads {
            if let Some(solid) = l.solid {
                let alpha = if l.transparent { l.alpha } else { 1.0 };
                if alpha > 0.0 {
                    let idx = &solid.tris;
                    let mut t = 0;
                    while t + 2 < idx.len() {
                        let (i0, i1, i2) = (idx[t] as usize, idx[t + 1] as usize, idx[t + 2] as usize);
                        t += 3;
                        let (Some(v0), Some(v1), Some(v2)) =
                            (solid.verts.get(i0), solid.verts.get(i1), solid.verts.get(i2))
                        else {
                            continue; // indices invalides : ignorés
                        };
                        // Éclairage plat en espace vue (pixel shader).
                        let p0 = mv.xform(v0.x, v0.y, v0.z);
                        let p1 = mv.xform(v1.x, v1.y, v1.z);
                        let p2 = mv.xform(v2.x, v2.y, v2.z);
                        let light = face_light(
                            [p0.0, p0.1, p0.2],
                            [p1.0, p1.1, p1.2],
                            [p2.0, p2.1, p2.2],
                        );
                        let pa = project(&mv, &mvp, v0.x, v0.y, v0.z, w, h);
                        let pb = project(&mv, &mvp, v1.x, v1.y, v1.z, w, h);
                        let pc = project(&mv, &mvp, v2.x, v2.y, v2.z, w, h);
                        if let (Some(a), Some(b), Some(c)) = (pa, pb, pc) {
                            prims.push(Prim::Tri {
                                a,
                                b,
                                c,
                                cols: [
                                    [v0.r, v0.g, v0.b],
                                    [v1.r, v1.g, v1.b],
                                    [v2.r, v2.g, v2.b],
                                ],
                                light,
                                alpha,
                            });
                        }
                    }
                }
            }
        }

        // Arêtes (lignes indexées) : couleur unie, biais de profondeur pour rester devant
        // les faces (zbias du vertex shader, approximé par un recul en z vue).
        let push_lines = |mesh: &MeshData, color: [f32; 3], bias: f32, out: &mut Vec<Prim>| {
            let idx = &mesh.edges;
            let mut e = 0;
            while e + 1 < idx.len() {
                let (ia, ib) = (idx[e] as usize, idx[e + 1] as usize);
                e += 2;
                let (Some(va), Some(vb)) = (mesh.verts.get(ia), mesh.verts.get(ib)) else {
                    continue; // indices invalides : ignorés
                };
                let pa = project(&mv, &mvp, va.x, va.y, va.z, w, h);
                let pb = project(&mv, &mvp, vb.x, vb.y, vb.z, w, h);
                if let (Some(mut a), Some(mut b)) = (pa, pb) {
                    a.depth -= bias;
                    b.depth -= bias;
                    out.push(Prim::Line {
                        a,
                        b,
                        color,
                        width: l.line_width,
                    });
                }
            }
        };
        if l.show_grey {
            if let Some(grey) = l.grey {
                push_lines(grey, gr, K_GREY_BIAS, &mut prims);
            }
        }
        if l.show_frames {
            if let Some(solid) = l.solid {
                push_lines(solid, fr, K_FRAME_BIAS, &mut prims);
            }
        }
    }

    // Algorithme du peintre : du plus loin (grand z vue) au plus proche. Tri stable : à
    // profondeur égale, l'ordre de dessin des couches est conservé.
    prims.sort_by(|a, b| b.depth().partial_cmp(&a.depth()).unwrap_or(Ordering::Equal));
    prims
}

/// Convertit un segment en 2 triangles (quad) de largeur `width`, pour les renderers qui ne
/// savent dessiner que des triangles. Couleur unie, éclairage 1, alpha 1 (arêtes).
pub fn line_to_tris(a: Proj, b: Proj, width: f32, color: [f32; 3], out: &mut Vec<Prim>) {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-6 {
        return;
    }
    let nx = -dy / len * width * 0.5;
    let ny = dx / len * width * 0.5;
    let a1 = Proj {
        x: a.x + nx,
        y: a.y + ny,
        depth: a.depth,
    };
    let a2 = Proj {
        x: a.x - nx,
        y: a.y - ny,
        depth: a.depth,
    };
    let b1 = Proj {
        x: b.x + nx,
        y: b.y + ny,
        depth: b.depth,
    };
    let b2 = Proj {
        x: b.x - nx,
        y: b.y - ny,
        depth: b.depth,
    };
    let cols = [color, color, color];
    out.push(Prim::Tri {
        a: a1,
        b: b1,
        c: b2,
        cols,
        light: 1.0,
        alpha: 1.0,
    });
    out.push(Prim::Tri {
        a: a1,
        b: b2,
        c: a2,
        cols,
        light: 1.0,
        alpha: 1.0,
    });
}

/// Aplatit les lignes en triangles (pour la rasterisation logicielle et egui).
pub fn flatten_lines(prims: &[Prim]) -> Vec<Prim> {
    let mut out = Vec::with_capacity(prims.len());
    for p in prims {
        match *p {
            Prim::Tri { .. } => out.push(*p),
            Prim::Line {
                a,
                b,
                color,
                width,
            } => line_to_tris(a, b, width, color, &mut out),
        }
    }
    out
}

/// Aplatit les primitives triées en un `egui::Mesh` (à dessiner dans l'ordre avec
/// `painter.add(egui::Shape::mesh(mesh))`). Les triangles gardent leur couleur par sommet
/// (éclairage appliqué), les arêtes sont converties en quads. Couleurs en alpha prémultiplié
/// avec `epaint::WHITE_UV`, comme l'attend egui. `origin` = coin haut-gauche de la zone de
/// rendu dans le repère egui (points).
pub fn prims_to_mesh(prims: &[Prim], origin: egui::Pos2) -> egui::Mesh {
    let mut mesh = egui::Mesh::default();
    for p in flatten_lines(prims) {
        let Prim::Tri {
            a,
            b,
            c,
            cols,
            light,
            alpha,
        } = p
        else {
            continue;
        };
        let alpha = alpha.clamp(0.0, 1.0);
        let a8 = (alpha * 255.0 + 0.5) as u8;
        let base = mesh.vertices.len() as u32;
        for (v, col) in [(a, cols[0]), (b, cols[1]), (c, cols[2])] {
            let r = (col[0] * light).clamp(0.0, 1.0);
            let g = (col[1] * light).clamp(0.0, 1.0);
            let bl = (col[2] * light).clamp(0.0, 1.0);
            let color = egui::Color32::from_rgba_premultiplied(
                (r * alpha * 255.0 + 0.5) as u8,
                (g * alpha * 255.0 + 0.5) as u8,
                (bl * alpha * 255.0 + 0.5) as u8,
                a8,
            );
            mesh.vertices.push(egui::epaint::Vertex {
                pos: egui::pos2(origin.x + v.x, origin.y + v.y),
                uv: egui::epaint::WHITE_UV,
                color,
            });
        }
        mesh.indices.extend_from_slice(&[base, base + 1, base + 2]);
    }
    mesh
}

/// Variante de [`prims_to_mesh`] qui renvoie directement une `egui::Shape`.
pub fn prims_to_shape(prims: &[Prim], origin: egui::Pos2) -> egui::Shape {
    egui::Shape::mesh(prims_to_mesh(prims, origin))
}

/// Rasterise les primitives dans un buffer RGBA8 (déjà initialisé avec le fond), dans
/// l'ordre donné (le tri du peintre est fait par [`collect_prims`]). Les lignes sont
/// aplaties en triangles. Mélange « source-over » ; l'alpha de destination reste à 255
/// (image exportée opaque, comme le blend state de l'original qui force l'alpha de la
/// cible à 1).
pub fn rasterize(prims: &[Prim], width: usize, height: usize, buf: &mut [u8]) {
    if width == 0 || height == 0 || buf.len() < width * height * 4 {
        return;
    }
    for p in prims {
        match *p {
            Prim::Tri {
                a,
                b,
                c,
                cols,
                light,
                alpha,
            } => fill_tri(buf, width, height, &a, &b, &c, &cols, light, alpha),
            Prim::Line {
                a,
                b,
                color,
                width: lw,
            } => {
                let mut tris = Vec::with_capacity(2);
                line_to_tris(a, b, lw, color, &mut tris);
                for t in &tris {
                    if let Prim::Tri {
                        a,
                        b,
                        c,
                        cols,
                        light,
                        alpha,
                    } = *t
                    {
                        fill_tri(buf, width, height, &a, &b, &c, &cols, light, alpha);
                    }
                }
            }
        }
    }
}

/// Remplit un triangle : couleurs interpolées barycentriquement puis multipliées par
/// `light` (le shader interpole `i.c` et multiplie par le `l` plat de la face).
#[allow(clippy::too_many_arguments)]
fn fill_tri(
    buf: &mut [u8],
    w: usize,
    h: usize,
    a: &Proj,
    b: &Proj,
    c: &Proj,
    cols: &[[f32; 3]; 3],
    light: f32,
    alpha: f32,
) {
    let min_x = a.x.min(b.x).min(c.x).floor().max(0.0) as i64;
    let max_x = a.x.max(b.x).max(c.x).ceil().min(w as f32 - 1.0).max(0.0) as i64;
    let min_y = a.y.min(b.y).min(c.y).floor().max(0.0) as i64;
    let max_y = a.y.max(b.y).max(c.y).ceil().min(h as f32 - 1.0).max(0.0) as i64;
    if min_x > max_x || min_y > max_y {
        return;
    }
    let d = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
    if d.abs() < 1e-12 {
        return;
    }
    let alpha = alpha.clamp(0.0, 1.0);
    for y in min_y..=max_y {
        for x in min_x..=max_x {
            let px = x as f32 + 0.5;
            let py = y as f32 + 0.5;
            let w0 = ((b.y - c.y) * (px - c.x) + (c.x - b.x) * (py - c.y)) / d;
            let w1 = ((c.y - a.y) * (px - c.x) + (a.x - c.x) * (py - c.y)) / d;
            let w2 = 1.0 - w0 - w1;
            if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                continue;
            }
            // Couleur interpolée * éclairage plat (pixel shader).
            let sr = (w0 * cols[0][0] + w1 * cols[1][0] + w2 * cols[2][0]) * light;
            let sg = (w0 * cols[0][1] + w1 * cols[1][1] + w2 * cols[2][1]) * light;
            let sb = (w0 * cols[0][2] + w1 * cols[1][2] + w2 * cols[2][2]) * light;
            let idx = ((y as usize) * w + (x as usize)) * 4;
            let dr = buf[idx] as f32 / 255.0;
            let dg = buf[idx + 1] as f32 / 255.0;
            let db = buf[idx + 2] as f32 / 255.0;
            let or = (sr * alpha + dr * (1.0 - alpha)).clamp(0.0, 1.0);
            let og = (sg * alpha + dg * (1.0 - alpha)).clamp(0.0, 1.0);
            let ob = (sb * alpha + db * (1.0 - alpha)).clamp(0.0, 1.0);
            buf[idx] = (or * 255.0 + 0.5) as u8;
            buf[idx + 1] = (og * 255.0 + 0.5) as u8;
            buf[idx + 2] = (ob * 255.0 + 0.5) as u8;
            buf[idx + 3] = 255;
        }
    }
}

/// Convertit une composante couleur 0..1 en octet (arrondi au plus proche).
fn to_byte(v: f32) -> u8 {
    (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u8
}

/// Rasterise les primitives dans un buffer RGBA8 neuf (w x h) initialisé à la couleur de
/// fond de `DrawScene` — c'est l'image que produit l'export (rendu hors écran de l'original).
pub fn render_rgba(prims: &[Prim], w: u32, h: u32) -> Vec<u8> {
    let mut buf = vec![0u8; w as usize * h as usize * 4];
    let (r, g, b) = (
        to_byte(CLEAR_COLOR[0]),
        to_byte(CLEAR_COLOR[1]),
        to_byte(CLEAR_COLOR[2]),
    );
    for px in buf.chunks_exact_mut(4) {
        px[0] = r;
        px[1] = g;
        px[2] = b;
        px[3] = 255;
    }
    rasterize(prims, w as usize, h as usize, &mut buf);
    buf
}

/// Dimensions de l'image exportée (ExportImage) : taille fenêtre x `scale` (1, 2 ou 4),
/// bornée à [1, [`EXPORT_MAX_SIZE`]].
pub fn export_size(win_w: u32, win_h: u32, scale: u32) -> (u32, u32) {
    (
        win_w.saturating_mul(scale).clamp(1, EXPORT_MAX_SIZE),
        win_h.saturating_mul(scale).clamp(1, EXPORT_MAX_SIZE),
    )
}

/// Format d'export d'image (containers WIC de l'original).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExportFormat {
    Png,
    Jpeg,
    Bmp,
}

/// Format déduit de l'extension du chemin (ExportImage) : png -> PNG, jpg/jpeg -> JPEG,
/// bmp -> BMP. None si l'extension est absente ou inconnue (l'appelant suit alors le filtre
/// choisi dans la boîte de dialogue et ajoute l'extension).
pub fn format_from_path(path: &Path) -> Option<ExportFormat> {
    let ext = path.extension()?.to_str()?.to_ascii_lowercase();
    match ext.as_str() {
        "png" => Some(ExportFormat::Png),
        "jpg" | "jpeg" => Some(ExportFormat::Jpeg),
        "bmp" => Some(ExportFormat::Bmp),
        _ => None,
    }
}

/// Export d'image (ExportImage / EncodeImage) : rasterise `prims` dans une image w x h
/// (fond et couleurs de l'original) puis l'encode en PNG, JPEG ou BMP avec la crate `image`
/// (à la place de WIC). PNG en RGBA 8 bits ; JPEG (qualité 90) et BMP en RGB 24 bits,
/// l'image étant opaque (l'original convertit aussi en 24 bits sans alpha pour JPEG).
pub fn export_image(
    path: &Path,
    fmt: ExportFormat,
    prims: &[Prim],
    w: u32,
    h: u32,
) -> Result<(), image::ImageError> {
    use image::ImageEncoder;
    let rgba = render_rgba(prims, w, h);
    let mut file = std::fs::File::create(path).map_err(image::ImageError::IoError)?;
    match fmt {
        ExportFormat::Png => image::codecs::png::PngEncoder::new(file).write_image(
            &rgba,
            w,
            h,
            image::ExtendedColorType::Rgba8,
        ),
        ExportFormat::Jpeg => {
            let rgb = rgba_to_rgb(&rgba);
            image::codecs::jpeg::JpegEncoder::new_with_quality(file, 90).write_image(
                &rgb,
                w,
                h,
                image::ExtendedColorType::Rgb8,
            )
        }
        ExportFormat::Bmp => {
            let rgb = rgba_to_rgb(&rgba);
            image::codecs::bmp::BmpEncoder::new(&mut file).write_image(
                &rgb,
                w,
                h,
                image::ExtendedColorType::Rgb8,
            )
        }
    }
}

/// RGBA -> RGB (l'alpha est déjà mélangé sur le fond opaque).
fn rgba_to_rgb(rgba: &[u8]) -> Vec<u8> {
    let mut rgb = Vec::with_capacity(rgba.len() / 4 * 3);
    for px in rgba.chunks_exact(4) {
        rgb.extend_from_slice(&px[..3]);
    }
    rgb
}

/// Caméra pour l'export SVG — port de `ov::SvgCam` (OctreeView.h) et de son initialisation
/// dans `ExportSVG` : mêmes matrices que l'écran, stockées ligne par ligne (`m[0..16]`,
/// convention DirectXMath : vecteur-ligne `v' = v * M`).
#[derive(Clone, Copy, Debug)]
pub struct SvgCam {
    /// Monde -> vue (`mv`).
    pub mv: [f32; 16],
    /// Monde -> clip (`mvp`).
    pub mvp: [f32; 16],
    /// Position de la caméra en coordonnées du monde.
    pub eye: [f32; 3],
    /// Direction unitaire du monde vers l'observateur.
    pub dir: [f32; 3],
    /// Taille de l'image SVG en pixels.
    pub width: i32,
    pub height: i32,
    /// Projection parallèle : la visibilité des faces ne dépend que de `dir`.
    pub ortho: bool,
}

impl SvgCam {
    /// Initialisation d'`ExportSVG` pour une cible `width` x `height` (l'original utilise
    /// W = 1200 et H proportionnel à la fenêtre). `bounds` = `SceneBounds` sur toutes les
    /// racines.
    pub fn new(cam: &Camera, bounds: Option<([f32; 3], [f32; 3])>, width: i32, height: i32) -> SvgCam {
        let mc = make_cam(cam, bounds, width as f32, height as f32);
        let mv = mc.world_view();
        let mvp = Mat4::mul(&mv, &mc.proj);
        SvgCam {
            mv: flatten_mat(&mv),
            mvp: flatten_mat(&mvp),
            eye: mc.eye_world(),
            dir: mc.dir_world(),
            width,
            height,
            ortho: cam.ortho,
        }
    }

    /// Lambda `project` de `WriteSVG` : projette un point monde en pixels SVG (origine en
    /// haut à gauche). Renvoie None si le point est derrière la caméra (cw <= 1e-6).
    /// Donne le même résultat que [`project`] pour la même taille de cible.
    pub fn project(&self, x: f32, y: f32, z: f32) -> Option<(f32, f32)> {
        let m = &self.mvp;
        let cx = x * m[0] + y * m[4] + z * m[8] + m[12];
        let cy = x * m[1] + y * m[5] + z * m[9] + m[13];
        let cw = x * m[3] + y * m[7] + z * m[11] + m[15];
        if cw <= 1e-6 {
            return None;
        }
        Some((
            (cx / cw * 0.5 + 0.5) * self.width as f32,
            (1.0 - (cy / cw * 0.5 + 0.5)) * self.height as f32,
        ))
    }
}

/// Matrice 4x4 -> 16 floats ligne par ligne (stockage `XMFLOAT4X4` / `SvgCam`).
fn flatten_mat(m: &Mat4) -> [f32; 16] {
    let mut out = [0.0f32; 16];
    for i in 0..4 {
        out[i * 4..(i + 1) * 4].copy_from_slice(&m.m[i]);
    }
    out
}
