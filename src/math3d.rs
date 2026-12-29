//! Matrices 4x4 et caméra — port de la partie mathématique de `main_octree.cpp` :
//! struct `Cam` / `MakeCam`, `SceneBounds`, `SetStandardView`, `ResetView`, les 6 vues
//! standard (`kStdViews`) et la gestion souris de `WndProc` (rotation, translation, zoom).
//!
//! Convention DirectXMath, identique à QuadtreeRust : vecteurs lignes (`v' = v * M`),
//! stockage `m[ligne][colonne]` ligne par ligne, profondeur NDC dans [0, 1] (Direct3D).
//!
//! Porté :
//! - `Mat4` : produit, translation, échelle, rotations X/Y, `xform` (= `mul(float4, M)` du
//!   shader), `inverse` (`XMMatrixInverse`), `transform_coord` / `transform_normal`
//!   (`XMVector3TransformCoord` / `XMVector3TransformNormal`, utilisés par l'export SVG) ;
//! - `look_at_lh`, `perspective_fov_lh`, `orthographic_lh` (projection parallèle `g_ortho`) ;
//! - `Camera` : état de vue (yaw, pitch, dist, pan, ortho) avec `reset` (`ResetView`),
//!   `set_standard_view` (`SetStandardView`, 6 vues), `rotate` / `pan` / `zoom` (WndProc) ;
//! - `scene_bounds` (`SceneBounds`) et `scene_normalization` : boîte englobante des racines
//!   ramenée à un cube centré de demi-côté 1 ;
//! - `make_cam` (`MakeCam`) : les matrices `pre`, `post`, `view`, `proj` communes à
//!   l'écran, à l'export d'image et à l'export SVG.
//!
//! Différences assumées avec le C++ :
//! - pas de trackball à quaternion (contrairement à QuadtreeViewer) : comme
//!   `main_octree.cpp`, l'orientation est deux angles `yaw` / `pitch` appliqués par
//!   `RotationY(yaw) * RotationX(pitch)` — pas de dérive numérique à corriger ;
//! - `make_cam` prend la boîte englobante en paramètre (le C++ relit les globales) et des
//!   dimensions en `f32` (l'appelant borne h >= 1, comme le `max(H, 1)` du C++).

use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI};

/// Matrice 4x4, `m[ligne][colonne]`, convention vecteurs lignes.
#[derive(Clone, Copy, Debug)]
pub struct Mat4 {
    pub m: [[f32; 4]; 4],
}

impl Mat4 {
    pub fn identity() -> Self {
        Self {
            m: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    /// `XMMatrixSet` : les 16 valeurs sont données ligne par ligne.
    pub fn from_rows(rows: [[f32; 4]; 4]) -> Self {
        Self { m: rows }
    }

    /// `XMMatrixTranslation`.
    pub fn translation(x: f32, y: f32, z: f32) -> Self {
        Self {
            m: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [x, y, z, 1.0],
            ],
        }
    }

    /// `XMMatrixScaling`.
    pub fn scaling(x: f32, y: f32, z: f32) -> Self {
        Self {
            m: [
                [x, 0.0, 0.0, 0.0],
                [0.0, y, 0.0, 0.0],
                [0.0, 0.0, z, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    /// Produit `a * b` (convention vecteurs lignes : `(v * a) * b = v * (a * b)`).
    pub fn mul(a: &Mat4, b: &Mat4) -> Mat4 {
        let mut r = [[0.0f32; 4]; 4];
        for i in 0..4 {
            for j in 0..4 {
                let mut s = 0.0;
                for k in 0..4 {
                    s += a.m[i][k] * b.m[k][j];
                }
                r[i][j] = s;
            }
        }
        Mat4 { m: r }
    }

    /// `mul(float4(x, y, z, 1), M)` du shader : renvoie (x, y, z, w) en espace clip.
    pub fn xform(&self, x: f32, y: f32, z: f32) -> (f32, f32, f32, f32) {
        let m = &self.m;
        (
            x * m[0][0] + y * m[1][0] + z * m[2][0] + m[3][0],
            x * m[0][1] + y * m[1][1] + z * m[2][1] + m[3][1],
            x * m[0][2] + y * m[1][2] + z * m[2][2] + m[3][2],
            x * m[0][3] + y * m[1][3] + z * m[2][3] + m[3][3],
        )
    }

    /// `XMMatrixRotationX`.
    pub fn rotation_x(angle: f32) -> Mat4 {
        let (s, c) = angle.sin_cos();
        Mat4 {
            m: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, c, s, 0.0],
                [0.0, -s, c, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    /// `XMMatrixRotationY`.
    pub fn rotation_y(angle: f32) -> Mat4 {
        let (s, c) = angle.sin_cos();
        Mat4 {
            m: [
                [c, 0.0, -s, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [s, 0.0, c, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    /// `XMMatrixInverse` : inverse d'une matrice 4x4 quelconque (élimination de Gauss-Jordan
    /// avec pivot partiel). Renvoie None si la matrice est singulière (le C++ renvoie une
    /// matrice nulle dans ce cas).
    pub fn inverse(&self) -> Option<Mat4> {
        // Colonne augmentée [M | I].
        let mut a = [[0.0f32; 8]; 4];
        for i in 0..4 {
            a[i][..4].copy_from_slice(&self.m[i]);
            a[i][4 + i] = 1.0;
        }
        for col in 0..4 {
            // Pivot partiel : ligne du plus grand |coefficient| dans la colonne.
            let mut piv = col;
            for r in (col + 1)..4 {
                if a[r][col].abs() > a[piv][col].abs() {
                    piv = r;
                }
            }
            if a[piv][col].abs() < 1e-20 {
                return None;
            }
            if piv != col {
                a.swap(piv, col);
            }
            let d = a[col][col];
            for j in 0..8 {
                a[col][j] /= d;
            }
            for r in 0..4 {
                if r == col {
                    continue;
                }
                let f = a[r][col];
                if f != 0.0 {
                    for j in 0..8 {
                        a[r][j] -= f * a[col][j];
                    }
                }
            }
        }
        let mut m = [[0.0f32; 4]; 4];
        for i in 0..4 {
            m[i].copy_from_slice(&a[i][4..]);
        }
        Some(Mat4 { m })
    }

    /// `XMVector3TransformCoord` : transforme un point (w = 1) puis divise par w.
    /// Renvoie None si w est nul.
    pub fn transform_coord(&self, x: f32, y: f32, z: f32) -> Option<[f32; 3]> {
        let (tx, ty, tz, tw) = self.xform(x, y, z);
        if tw.abs() <= 1e-20 {
            return None;
        }
        Some([tx / tw, ty / tw, tz / tw])
    }

    /// `XMVector3TransformNormal` : transforme un vecteur (w = 0, sans translation ni
    /// division par w).
    pub fn transform_normal(&self, x: f32, y: f32, z: f32) -> [f32; 3] {
        let m = &self.m;
        [
            x * m[0][0] + y * m[1][0] + z * m[2][0],
            x * m[0][1] + y * m[1][1] + z * m[2][1],
            x * m[0][2] + y * m[1][2] + z * m[2][2],
        ]
    }
}

/// `XMMatrixLookAtLH` : caméra en `eye` regardant `center`, `up` = direction haute.
pub fn look_at_lh(eye: [f32; 3], center: [f32; 3], up: [f32; 3]) -> Mat4 {
    // Z = normalize(center - eye)
    let (mut zx, mut zy, mut zz) = (
        center[0] - eye[0],
        center[1] - eye[1],
        center[2] - eye[2],
    );
    let zl = (zx * zx + zy * zy + zz * zz).sqrt();
    if zl > 0.0 {
        zx /= zl;
        zy /= zl;
        zz /= zl;
    } else {
        zx = 0.0;
        zy = 0.0;
        zz = 1.0;
    }
    // X = normalize(cross(up, Z))
    let (mut xx, mut xy, mut xz) = (
        up[1] * zz - up[2] * zy,
        up[2] * zx - up[0] * zz,
        up[0] * zy - up[1] * zx,
    );
    let xl = (xx * xx + xy * xy + xz * xz).sqrt();
    if xl > 0.0 {
        xx /= xl;
        xy /= xl;
        xz /= xl;
    } else {
        xx = 1.0;
        xy = 0.0;
        xz = 0.0;
    }
    // Y = cross(Z, X)
    let yx = zy * xz - zz * xy;
    let yy = zz * xx - zx * xz;
    let yz = zx * xy - zy * xx;
    Mat4 {
        m: [
            [xx, yx, zx, 0.0],
            [xy, yy, zy, 0.0],
            [xz, yz, zz, 0.0],
            [
                -(xx * eye[0] + xy * eye[1] + xz * eye[2]),
                -(yx * eye[0] + yy * eye[1] + yz * eye[2]),
                -(zx * eye[0] + zy * eye[1] + zz * eye[2]),
                1.0,
            ],
        ],
    }
}

/// `XMMatrixPerspectiveFovLH` (profondeur NDC dans [0, 1], w = z vue, convention Direct3D).
pub fn perspective_fov_lh(fov_y: f32, aspect: f32, near: f32, far: f32) -> Mat4 {
    let (sin, cos) = (0.5 * fov_y).sin_cos();
    let height = cos / sin;
    let width = height / aspect;
    let frange = far / (far - near);
    Mat4 {
        m: [
            [width, 0.0, 0.0, 0.0],
            [0.0, height, 0.0, 0.0],
            [0.0, 0.0, frange, 1.0],
            [0.0, 0.0, -frange * near, 0.0],
        ],
    }
}

/// `XMMatrixOrthographicLH` (projection parallèle `g_ortho` ; profondeur NDC dans [0, 1],
/// w = 1, convention Direct3D).
pub fn orthographic_lh(width: f32, height: f32, near: f32, far: f32) -> Mat4 {
    let frange = 1.0 / (far - near);
    Mat4 {
        m: [
            [2.0 / width, 0.0, 0.0, 0.0],
            [0.0, 2.0 / height, 0.0, 0.0],
            [0.0, 0.0, frange, 0.0],
            [0.0, 0.0, -frange * near, 1.0],
        ],
    }
}

// ----------------------------------------------------------------- Vues standard
// `kStdViews` (main_octree.cpp) : (yaw, pitch) appliqués à la scène, dans l'ordre des
// commandes ID_VIEW_FRONT .. ID_VIEW_BOTTOM. Repère main droite : x à droite, y en haut,
// z vers l'observateur en vue de face. Les vues standard passent en projection parallèle.

pub const VIEW_FRONT: usize = 0;
pub const VIEW_BACK: usize = 1;
pub const VIEW_RIGHT: usize = 2;
pub const VIEW_LEFT: usize = 3;
pub const VIEW_TOP: usize = 4;
pub const VIEW_BOTTOM: usize = 5;
pub const VIEW_COUNT: usize = 6;

/// `kStdViews` : (yaw, pitch) de chaque vue standard.
pub const STD_VIEWS: [(f32, f32); VIEW_COUNT] = [
    (0.0, 0.0),        // Face    : observateur en +z, x à droite, y en haut
    (PI, 0.0),         // Derriere: observateur en -z, x à gauche
    (FRAC_PI_2, 0.0),  // Droite  : observateur en +x, -z à droite
    (-FRAC_PI_2, 0.0), // Gauche  : observateur en -x, +z à droite
    (0.0, -FRAC_PI_2), // Dessus  : observateur en +y, x à droite, -z en haut
    (0.0, FRAC_PI_2),  // Dessous : observateur en -y, x à droite, +z en haut
];

/// État de la vue (les globales `g_yaw`, `g_pitch`, `g_dist`, `g_panX`, `g_panY`, `g_ortho`
/// de main_octree.cpp).
#[derive(Clone, Copy, Debug)]
pub struct Camera {
    pub yaw: f32,
    pub pitch: f32,
    /// Distance de la caméra à l'origine normalisée (zoom molette), bornée à [0.2, 50].
    pub dist: f32,
    pub pan_x: f32,
    pub pan_y: f32,
    /// true = projection parallèle (orthographique), false = perspective.
    pub ortho: bool,
}

impl Default for Camera {
    /// État initial de l'application (mêmes valeurs que `ResetView`).
    fn default() -> Self {
        Self {
            yaw: 0.55,
            pitch: 0.40,
            dist: 3.0,
            pan_x: 0.0,
            pan_y: 0.0,
            ortho: false,
        }
    }
}

impl Camera {
    /// `ResetView` : vue 3/4 par défaut, distance 3, recentrée, en perspective.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// `SetStandardView` : vue standard `i` (0..[`VIEW_COUNT`]), recentrée, en projection
    /// parallèle (le zoom `dist` est conservé, comme dans le C++).
    pub fn set_standard_view(&mut self, i: usize) {
        let (yaw, pitch) = STD_VIEWS[i % VIEW_COUNT];
        self.yaw = yaw;
        self.pitch = pitch;
        self.pan_x = 0.0;
        self.pan_y = 0.0;
        self.ortho = true;
    }

    /// Bascule perspective / parallèle (commande ID_PARALLEL).
    pub fn toggle_ortho(&mut self) {
        self.ortho = !self.ortho;
    }

    /// Rotation à la souris (WM_MOUSEMOVE, bouton gauche, dx/dy en pixels) :
    /// `yaw -= dx * 0.01`, `pitch -= dy * 0.01`.
    pub fn rotate(&mut self, dx: f32, dy: f32) {
        self.yaw -= dx * 0.01;
        self.pitch -= dy * 0.01;
    }

    /// Translation dans le plan de l'écran (WM_MOUSEMOVE, bouton droit ou milieu,
    /// dx/dy en pixels) : `k = 0.83 * dist / max(hauteur_vue, 1)`,
    /// `pan_x += dx * k`, `pan_y -= dy * k`.
    pub fn pan(&mut self, dx: f32, dy: f32, view_height: f32) {
        let k = 0.83 * self.dist / view_height.max(1.0);
        self.pan_x += dx * k;
        self.pan_y -= dy * k;
    }

    /// Zoom molette (WM_MOUSEWHEEL) : `steps` = delta / 120 ;
    /// `dist = clamp(dist * 0.9^steps, 0.2, 50)`.
    pub fn zoom(&mut self, steps: f32) {
        self.dist = (self.dist * 0.9f32.powf(steps)).clamp(0.2, 50.0);
    }

    /// `ndcPerUnit` de `DrawScene` : profondeur d'1 unité normalisée en coordonnées NDC
    /// autour du centre (sert au zbias des arêtes) — perspective : near / dist² ;
    /// parallèle : 1 / (far - near) = 1/6.
    pub fn ndc_per_unit(&self) -> f32 {
        if self.ortho {
            1.0 / 6.0
        } else {
            0.05 / (self.dist * self.dist)
        }
    }
}

// ----------------------------------------------------------------- Normalisation de scène

/// `SceneBounds` : boîte englobante (monde) des racines d'octree. Chaque racine est donnée
/// par `(centre, dimension, visible)` (dimension = taille pleine, comme `t.dimension[0]`).
/// `visible_only` : seulement les octrees affichés. Renvoie (min, max), ou None s'il n'y a
/// aucune racine.
pub fn scene_bounds(
    roots: impl Iterator<Item = ([f32; 3], [f32; 3], bool)>,
    visible_only: bool,
) -> Option<([f32; 3], [f32; 3])> {
    let mut mn = [1e30f32; 3];
    let mut mx = [-1e30f32; 3];
    let mut any = false;
    for (c, d, visible) in roots {
        if visible_only && !visible {
            continue;
        }
        for k in 0..3 {
            mn[k] = mn[k].min(c[k] - d[k] * 0.5);
            mx[k] = mx[k].max(c[k] + d[k] * 0.5);
        }
        any = true;
    }
    if any {
        Some((mn, mx))
    } else {
        None
    }
}

/// Centre et demi-taille de normalisation (début de `MakeCam`) : la boîte englobante est
/// ramenée à un cube centré à l'origine de demi-côté 1. Renvoie `(centre, half)` avec
/// `half = max(étendue x, y, z) / 2` (1.0 si la scène est vide ou dégénérée).
pub fn scene_normalization(bounds: Option<([f32; 3], [f32; 3])>) -> ([f32; 3], f32) {
    match bounds {
        Some((mn, mx)) => {
            let c = [
                (mn[0] + mx[0]) * 0.5,
                (mn[1] + mx[1]) * 0.5,
                (mn[2] + mx[2]) * 0.5,
            ];
            let mut half = (mx[0] - mn[0]).max(mx[1] - mn[1]).max(mx[2] - mn[2]) * 0.5;
            if half <= 0.0 {
                half = 1.0;
            }
            (c, half)
        }
        None => ([0.0, 0.0, 0.0], 1.0),
    }
}

/// Les 4 matrices de `MakeCam` (caméra commune à l'affichage, à l'export d'image et à
/// l'export SVG).
#[derive(Clone, Copy, Debug)]
pub struct CamMatrices {
    /// Normalisation : `translation(-centre) * scaling(s, s, -s)` — le z est inversé pour
    /// afficher le monde en repère main droite dans le pipeline Direct3D (main gauche).
    pub pre: Mat4,
    /// Orientation / translation écran : `RotationY(yaw) * RotationX(pitch) * translation(pan)`.
    pub post: Mat4,
    /// `LookAtLH((0, 0, -dist), origine, (0, 1, 0))`.
    pub view: Mat4,
    /// `PerspectiveFovLH(π/4, aspect, 0.05, 100)` ou `OrthographicLH` (même hauteur visible).
    pub proj: Mat4,
}

impl CamMatrices {
    /// `world = pre * post`.
    pub fn world(&self) -> Mat4 {
        Mat4::mul(&self.pre, &self.post)
    }

    /// `wv = pre * post * view` (monde -> vue ; le `mv` du `SvgCam`).
    pub fn world_view(&self) -> Mat4 {
        Mat4::mul(&self.world(), &self.view)
    }

    /// `wvp = pre * post * view * proj` (monde -> clip).
    pub fn world_view_proj(&self) -> Mat4 {
        Mat4::mul(&self.world_view(), &self.proj)
    }

    /// Position de la caméra en coordonnées du monde (ExportSVG : `inverse(mv)` appliquée à
    /// l'origine de la vue). [0, 0, 0] si la matrice n'est pas inversible.
    pub fn eye_world(&self) -> [f32; 3] {
        match self.world_view().inverse() {
            Some(inv) => inv.transform_coord(0.0, 0.0, 0.0).unwrap_or([0.0, 0.0, 0.0]),
            None => [0.0, 0.0, 0.0],
        }
    }

    /// Direction unitaire du monde vers l'observateur (ExportSVG : `inverse(mv)` appliquée à
    /// (0, 0, -1) en espace vue, puis normalisée). [0, 0, 1] si non inversible ou dégénérée.
    pub fn dir_world(&self) -> [f32; 3] {
        let fallback = [0.0, 0.0, 1.0];
        let inv = match self.world_view().inverse() {
            Some(inv) => inv,
            None => return fallback,
        };
        let d = inv.transform_normal(0.0, 0.0, -1.0);
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if len > 1e-20 {
            [d[0] / len, d[1] / len, d[2] / len]
        } else {
            fallback
        }
    }
}

/// `MakeCam` : construit les matrices de la vue courante. `bounds` = `SceneBounds(false)`
/// (toutes les racines, visibles ou non) ; `w` / `h` = dimensions de la cible en pixels
/// (l'appelant borne h >= 1, comme le `max(H, 1)` du C++).
pub fn make_cam(cam: &Camera, bounds: Option<([f32; 3], [f32; 3])>, w: f32, h: f32) -> CamMatrices {
    let (c, half) = scene_normalization(bounds);
    let s = 1.0 / half;
    // Normalisation commune : les octrees restent superposés dans le même repère.
    // z inversé : le monde est affiché en repère MAIN DROITE (x à droite, y en haut,
    // z vers l'observateur en vue de face), ce que supposent les vues standard.
    let pre = Mat4::mul(
        &Mat4::translation(-c[0], -c[1], -c[2]),
        &Mat4::scaling(s, s, -s),
    );
    let post = Mat4::mul(
        &Mat4::mul(&Mat4::rotation_y(cam.yaw), &Mat4::rotation_x(cam.pitch)),
        &Mat4::translation(cam.pan_x, cam.pan_y, 0.0),
    );
    let view = look_at_lh([0.0, 0.0, -cam.dist], [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    let aspect = w / h.max(1.0);
    let proj = if cam.ortho {
        // Même hauteur visible que la perspective (champ vertical 45 deg) à la distance
        // dist : le zoom (molette) agit pareil.
        let hgt = 2.0 * cam.dist * (FRAC_PI_4 * 0.5).tan();
        orthographic_lh(hgt * aspect, hgt, cam.dist - 3.0, cam.dist + 3.0)
    } else {
        perspective_fov_lh(FRAC_PI_4, aspect, 0.05, 100.0)
    };
    CamMatrices {
        pre,
        post,
        view,
        proj,
    }
}
