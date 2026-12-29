//! OctreeViewerRust — interface graphique egui/eframe.
//! Port de `main_octree.cpp` (fenêtre Win32 + menus + rendu Direct3D 11) vers une GUI
//! multiplateforme moderne, sur le modèle de QuadtreeRust. Le rendu 3D est reproduit par
//! projection logicielle (mêmes matrices que le shader Direct3D, cf. modules `math3d` /
//! `render`) dans un `egui::Shape`, trié du plus loin au plus proche (algorithme du peintre).
//!
//! Porté : le modèle de couches (64 max `kMaxLayers`, palette, visibilité, transparence,
//! couleur, géométrie reconstruite quand la profondeur d'affichage ou la couleur change —
//! `RebuildLayerGeometry`), les menus identiques à `BuildMenu` (Fichier / Octrees / Calcul /
//! Affichage, langue changée à chaud), la souris de `WndProc` (bouton gauche = rotation,
//! bouton droit ou milieu = déplacement, molette = zoom) et les raccourcis (Ctrl+N, Ctrl+O,
//! Ctrl+1..6 = vues standard), les dialogues (import de nuage de points avec profondeur
//! suggérée, cube / parallélépipède optimal, simplification par domaines connexes, coupes
//! X/Y/Z avec aperçu recalculé à chaque déplacement, section par demi-espaces, panneau de
//! transparence, choix de couleur), les exports (image PNG/JPEG/BMP x1/x2/x4, SVG, STL),
//! les fichiers récents (15 max `kMaxRecent`) et la persistance des réglages.
//!
//! Différences assumées par rapport à l'original Windows :
//! - les boîtes de dialogue fichier sont celles de `rfd` ; les dialogues sont des fenêtres
//!   egui **non modales** (le C++ désactive la fenêtre principale pendant ses dialogues
//!   modaux ; ici la vue 3D reste utilisable, comme pendant les coupes dans l'original) ;
//!   le sélecteur de couleur est celui d'egui et la pastille bitmap 16x16 des menus Win32
//!   n'est pas reproduite (le sélecteur affiche la couleur courante) ;
//! - les paramètres (langue, 15 fichiers récents, profondeur d'import, niveau de
//!   transparence) sont stockés dans `settings.txt` (`%APPDATA%\OctreeViewerRust\config\`,
//!   crate `directories`) au lieu du registre, sauvés après chaque modification comme le
//!   C++ ; au premier lancement la langue est celle de Windows (`i18n::detect_windows_lang`) ;
//! - rendu logiciel « peintre » + mélange alpha au lieu du z-buffer Direct3D et de sa
//!   pre-passe de transparence : un octree transparent peut paraître plus opaque que dans
//!   l'original ; les couches d'aperçu (coupes / sections) sont dessinées après la scène
//!   (second appel à `render::collect_prims` concaténé, cf. doc de `render`) ;
//! - l'export d'image passe par une rasterisation logicielle (même chaîne de projection,
//!   fond et éclairage de l'original) au lieu d'un rendu hors écran D3D + encodage WIC ;
//!   sans extension reconnue, le format PNG est choisi et l'extension ajoutée (l'original
//!   suit l'index du filtre, que `rfd` ne remonte pas) ;
//! - pas de nom de GPU dans le titre (non exposé par eframe) ; les icônes des MessageBox
//!   (MB_ICONERROR / WARNING / INFORMATION) ne sont pas distinguées ;
//! - les primitives derrière le plan proche sont ignorées au lieu d'être clippées ;
//! - si la liste des octrees change pendant qu'un dialogue de coupes / sections est ouvert
//!   (impossible dans le C++ modal), le dialogue est refermé en annulant ; de même ouvrir
//!   les coupes ferme les sections et réciproquement ;
//! - les noms de couches « Demo N », le suffixe «  triangles] » du titre et le libellé
//!   « &Octrees » sont en dur dans le C++ : ils sont conservés tels quels (passés par `tr`
//!   avec le même texte français / anglais).

// Application graphique Windows sans console en release (console conservée en debug
// pour les println de mise au point), comme l'original Win32.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::path::{Path, PathBuf};

use eframe::egui::{self, Align2, Color32, Sense, Vec2, ViewportCommand};
use octree_rust::domains::{self, CalcError, CalcParams, SimplifyError, SimplifyParams};
use octree_rust::i18n::{self, Lang};
use octree_rust::math3d::{self, Camera};
use octree_rust::octree::{ArbreOctree, MAX_PROF};
use octree_rust::render::{self, MeshData, SceneLayer};
use octree_rust::view::{self, Geometry};

// ----------------------------------------------------------------- Constantes (C++)

/// `kMaxLayers` : nombre maximum d'octrees chargés.
const K_MAX_LAYERS: usize = 64;
/// `kMaxRecent` : nombre maximum de fichiers récents mémorisés.
const K_MAX_RECENT: usize = 15;
/// `kMaxMenuDepth` = MAX_PROF : profondeur maximale proposée par le menu d'affichage.
const K_MAX_MENU_DEPTH: i32 = MAX_PROF as i32;
/// `kResultColor` : couleur des couches résultat (cube / pavé optimal).
const K_RESULT_COLOR: [f32; 3] = [1.0, 0.85, 0.10];
/// `kPalette` : couleurs attribuées aux nouvelles couches.
const K_PALETTE: [[f32; 3]; 8] = [
    [0.95, 0.35, 0.30],
    [0.30, 0.65, 0.95],
    [0.40, 0.85, 0.45],
    [0.95, 0.80, 0.25],
    [0.75, 0.45, 0.95],
    [0.25, 0.85, 0.85],
    [0.95, 0.55, 0.20],
    [0.90, 0.90, 0.90],
];
/// `LoadTranspPct` : niveau de transparence par défaut (0 = opaque, 100 = invisible).
const K_DEFAULT_TRANSP_PCT: i32 = 45;
/// `LoadImportDepth` : profondeur d'import par défaut.
const K_DEFAULT_IMPORT_DEPTH: i32 = 7;
/// `g_dispDepth` initial : niveau le plus fin affiché (racine = 0), commun à tous.
const K_DEFAULT_DISP_DEPTH: i32 = 7;
/// Noms des axes (kAxisName du C++).
const AXIS_NAME: [&str; 3] = ["X", "Y", "Z"];

// ----------------------------------------------------------------- Un octree chargé

/// Port de la `struct Layer` du C++ : arbre, nom, fichier associé, couleur, visibilité,
/// drapeau « transparent » (faces dessinées avec le niveau `transp_pct` commun), statistiques
/// et géométrie mise en cache (reconstruite quand la profondeur d'affichage ou la couleur
/// change — `RebuildLayerGeometry`).
struct Layer {
    tree: ArbreOctree,
    name: String,
    #[allow(dead_code)]
    path: Option<PathBuf>,
    color: [f32; 3],
    visible: bool,
    /// true = faces dessinées avec l'alpha `transp_alpha(transp_pct)` (`transparent` du C++).
    transparent: bool,
    /// Nombre de cellules pleines (`ov::Stats`).
    cells: usize,
    /// Profondeur réelle (`ov::Depth`).
    depth: i32,
    /// Géométrie (`ov::Geometry`) — sert aux exports SVG / STL.
    geo: Geometry,
    /// Maillage des cellules pleines (faces + arêtes) pour `render::collect_prims`.
    solid: MeshData,
    /// Maillage des noeuds gris (arêtes seules).
    grey: MeshData,
}

impl Layer {
    fn new(tree: ArbreOctree, name: String, path: Option<PathBuf>, color: [f32; 3], disp_depth: i32) -> Self {
        let (cells, _nodes) = view::stats(&tree.arbre);
        let depth = view::depth(&tree.arbre, 0);
        let geo = view::build_geometry(&tree, disp_depth, color);
        let (solid, grey) = meshes_of(&geo);
        Self {
            tree,
            name,
            path,
            color,
            visible: true,
            transparent: false,
            cells,
            depth,
            geo,
            solid,
            grey,
        }
    }

    /// `RebuildLayerGeometry` : reconstruit la géométrie (profondeur d'affichage ou
    /// couleur modifiées).
    fn rebuild_geo(&mut self, disp_depth: i32) {
        self.geo = view::build_geometry(&self.tree, disp_depth, self.color);
        let (solid, grey) = meshes_of(&self.geo);
        self.solid = solid;
        self.grey = grey;
    }
}

/// `ov::AppendBoxes` + conversion `ov::Mesh` -> `render::MeshData` (mêmes sommets /
/// indices ; les types `Vtx` des deux modules ont les mêmes champs).
fn meshes_of(geo: &Geometry) -> (MeshData, MeshData) {
    let mut sm = view::Mesh::default();
    view::append_boxes(&geo.solid, true, &mut sm);
    let mut gm = view::Mesh::default();
    view::append_boxes(&geo.grey, false, &mut gm);
    (to_mesh_data(&sm), to_mesh_data(&gm))
}

fn to_mesh_data(m: &view::Mesh) -> MeshData {
    MeshData {
        verts: m
            .v
            .iter()
            .map(|v| render::Vtx {
                x: v.x,
                y: v.y,
                z: v.z,
                r: v.r,
                g: v.g,
                b: v.b,
            })
            .collect(),
        tris: m.tri.clone(),
        edges: m.edge.clone(),
    }
}

// ----------------------------------------------------------------- Dialogues (états)

/// Action des boutons OK / Annuler d'un dialogue.
#[derive(PartialEq)]
enum DlgAction {
    None,
    Accept,
    Cancel,
}

/// Dialogue d'import de nuage de points (`ImportDlg` / `ImportDepthDialog`) : affiché après
/// la lecture du fichier, avec le résumé (points, boîte englobante, profondeur suggérée) et
/// le choix de la profondeur.
struct ImportDlg {
    path: PathBuf,
    pc: view::PointCloud,
    /// Texte d'information précalculé (format C++ « Fichier : %ls\n%llu points lus\n... »).
    info: String,
    depth_str: String,
}

/// Dialogue « Cube optimal / Parallélépipède optimal » (`CalcDlg`).
struct CalcDlg {
    pave: bool,
    layer: usize,
    dz_str: String,
    auto_z: bool,
    zc_str: String,
}

/// Dialogue « Simplification (domaines connexes) » (`SimpDlg`).
struct SimpDlg {
    layer: usize,
    max_cells_str: String,
    per_domain: bool,
    conn26: bool,
    keep_source: bool,
}

/// Dialogue « Coupes (X, Y, Z) » (`CutDlg`) : liste des octrees à couper, un curseur 0..100 %
/// par axe, case « masquer les octrees coupés » ; l'aperçu (`g_preview`) est recalculé à
/// chaque changement (`CutUpdate`).
struct CutDlg {
    /// Cases de la liste (par défaut : octrees affichés à l'ouverture).
    checked: Vec<bool>,
    /// Visibilité des octrees à l'ouverture (restaurée si Annuler).
    visible0: Vec<bool>,
    on: [bool; 3],
    pct: [i32; 3],
    hide: bool,
    /// Valeurs affichées à côté des curseurs (recalculées par `cut_update`).
    values: [String; 3],
    info: String,
}

/// Dialogue « Section (demi-espace) » (`SectionDlg`) : comme les coupes, avec en plus le
/// côté (+ / -) de chaque demi-espace ; les axes actifs sont **intersectés**.
struct SecDlg {
    checked: Vec<bool>,
    visible0: Vec<bool>,
    on: [bool; 3],
    plus: [bool; 3],
    pct: [i32; 3],
    hide: bool,
    values: [String; 3],
    info: String,
}

/// Panneau « Niveau de transparence » (`TranspPanel`, non modal) : curseur 0..100 % (niveau
/// commun `g_transpPct`) + liste des octrees à cases à cocher (octrees rendus transparents).
/// Les choix ne sont appliqués que par « Appliquer » / « OK » (`ApplyTransp`).
struct TranspDlg {
    open: bool,
    pct: i32,
    checked: Vec<bool>,
}

/// Fichier récent (`Recent` du C++) : chemin + drapeau « nuage de points » (persisté « I| » /
/// « O| » comme dans le registre de l'original).
#[derive(Clone)]
struct Recent {
    path: PathBuf,
    is_import: bool,
}

// ----------------------------------------------------------------- Application

struct App {
    layers: Vec<Layer>,
    /// Aperçu des coupes / sections (couches non insérées dans la liste, `g_preview`).
    preview: Vec<Layer>,
    color_counter: usize,
    demo_counter: usize,
    cam: Camera,
    lang: Lang,
    recent: Vec<Recent>,
    show_quads: bool,
    show_frames: bool,
    show_grey: bool,
    /// `g_transpPct` : niveau de transparence des octrees « transparents » (0..100).
    transp_pct: i32,
    /// `g_dispDepth` : niveau le plus fin affiché, commun à toutes les couches.
    disp_depth: i32,
    /// `g_dispAll` : true = toujours le niveau maximum.
    disp_all: bool,
    /// `g_exportScale` : résolution de l'image exportée = fenêtre x 1, 2 ou 4.
    export_scale: u32,
    /// `g_importDepth` : dernière profondeur choisie pour l'import.
    import_depth: i32,
    // Derniers choix des dialogues de calcul (repris à l'ouverture suivante).
    calc_layer: i32,
    calc_dz: f32,
    calc_auto_z: bool,
    calc_zc: f32,
    calc_zc_set: bool,
    simp_max_cells: i32,
    simp_per_domain: bool,
    simp_conn26: bool,
    simp_keep_source: bool,
    // Derniers choix des dialogues de coupes / sections.
    cut_on: [bool; 3],
    cut_pct: [i32; 3],
    cut_hide: bool,
    sec_on: [bool; 3],
    sec_pct: [i32; 3],
    sec_plus: [bool; 3],
    sec_hide: bool,
    // Dialogues ouverts (None = fermé).
    import_dlg: Option<ImportDlg>,
    calc_dlg: Option<CalcDlg>,
    simp_dlg: Option<SimpDlg>,
    cut_dlg: Option<CutDlg>,
    sec_dlg: Option<SecDlg>,
    transp: TranspDlg,
    /// Message modal (titre, texte) — `Error` / `MessageBox` du C++.
    msg: Option<(String, String)>,
    // Interaction souris.
    last_drag_delta: Vec2,
    /// Taille de la vue 3D en pixels device (sert aux exports), comme `g_w` / `g_h`.
    view_size_px: (u32, u32),
    last_title: String,
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        install_cjk_font(&cc.egui_ctx);
        let mut app = Self {
            layers: Vec::new(),
            preview: Vec::new(),
            color_counter: 0,
            demo_counter: 0,
            cam: Camera::default(),
            lang: i18n::detect_windows_lang(), // premier lancement : langue de Windows
            recent: Vec::new(),
            show_quads: true,
            show_frames: true,
            show_grey: false,
            transp_pct: K_DEFAULT_TRANSP_PCT,
            disp_depth: K_DEFAULT_DISP_DEPTH,
            disp_all: true,
            export_scale: 2,
            import_depth: K_DEFAULT_IMPORT_DEPTH,
            calc_layer: -1,
            calc_dz: 0.0,
            calc_auto_z: true,
            calc_zc: 0.0,
            calc_zc_set: false,
            simp_max_cells: 1,
            simp_per_domain: true,
            simp_conn26: false,
            simp_keep_source: true,
            cut_on: [false, false, true], // Z actif par défaut
            cut_pct: [50, 50, 50],
            cut_hide: true,
            sec_on: [false, false, true],
            sec_pct: [50, 50, 50],
            sec_plus: [false, false, false],
            sec_hide: true,
            import_dlg: None,
            calc_dlg: None,
            simp_dlg: None,
            cut_dlg: None,
            sec_dlg: None,
            transp: TranspDlg {
                open: false,
                pct: K_DEFAULT_TRANSP_PCT,
                checked: Vec::new(),
            },
            msg: None,
            last_drag_delta: Vec2::ZERO,
            view_size_px: (0, 0),
            last_title: String::new(),
        };
        app.load_settings();
        app.add_demo(); // un premier octree pour commencer (comme wWinMain)
        app
    }

    /// `Tr(fr, en)` du C++ dans la langue courante.
    fn tr(&self, fr: &'static str, en: &'static str) -> &'static str {
        i18n::tr(self.lang, fr, en)
    }

    fn error(&mut self, text: &str) {
        self.msg = Some(("Octree Viewer".to_string(), text.to_string()));
    }

    fn info_msg(&mut self, title: &str, text: &str) {
        self.msg = Some((title.to_string(), text.to_string()));
    }

    // ------------------------------------------------------------- paramètres (settings.txt)

    fn load_settings(&mut self) {
        let Some(path) = settings_file() else { return };
        let Ok(content) = std::fs::read_to_string(&path) else { return };
        let mut lines = content.lines();
        // Ligne 1 : langue (LoadLanguage ; invalide = langue détectée conservée).
        if let Some(lang) = lines.next() {
            self.lang = match lang.trim() {
                "FR" => Lang::Fr,
                "EN" => Lang::En,
                "DE" => Lang::De,
                "ZH" => Lang::Zh,
                _ => self.lang,
            };
        }
        // Ligne 2 : niveau de transparence (LoadTranspPct, 0..100 sinon 45).
        if let Some(l) = lines.next() {
            if let Ok(v) = l.trim().parse::<i32>() {
                if (0..=100).contains(&v) {
                    self.transp_pct = v;
                }
            }
        }
        // Ligne 3 : profondeur d'import (LoadImportDepth, 1..MAX_PROF-1 sinon 7).
        if let Some(l) = lines.next() {
            if let Ok(v) = l.trim().parse::<i32>() {
                if (1..MAX_PROF as i32).contains(&v) {
                    self.import_depth = v;
                }
            }
        }
        // Lignes suivantes : fichiers récents « O|chemin » / « I|chemin » (LoadRecent).
        self.recent = lines
            .filter(|l| !l.trim().is_empty())
            .take(K_MAX_RECENT)
            .filter_map(|l| {
                let (tag, p) = l.split_once('|')?;
                if p.is_empty() {
                    return None;
                }
                Some(Recent {
                    path: PathBuf::from(p),
                    is_import: tag == "I",
                })
            })
            .collect();
    }

    fn save_settings(&self) {
        let Some(path) = settings_file() else { return };
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let mut content = String::new();
        content.push_str(match self.lang {
            Lang::Fr => "FR\n",
            Lang::En => "EN\n",
            Lang::De => "DE\n",
            Lang::Zh => "ZH\n",
        });
        content.push_str(&format!("{}\n", self.transp_pct));
        content.push_str(&format!("{}\n", self.import_depth));
        for r in &self.recent {
            content.push_str(if r.is_import { "I|" } else { "O|" });
            content.push_str(&r.path.to_string_lossy());
            content.push('\n');
        }
        let _ = std::fs::write(&path, content);
    }

    /// `SetLanguage` : changement à chaud (les textes egui sont recalculés à chaque image,
    /// rien d'autre à reconstruire) + mémorisation (SaveLanguage).
    fn set_lang(&mut self, lang: Lang) {
        if lang == self.lang {
            return;
        }
        self.lang = lang;
        self.save_settings();
    }

    // ------------------------------------------------------------- fichiers récents

    /// `AddRecent` : place le fichier en tête de liste (sans doublon, comparaison
    /// insensible à la casse) et mémorise (SaveRecent).
    fn add_recent(&mut self, path: PathBuf, is_import: bool) {
        if path.as_os_str().is_empty() {
            return;
        }
        let key = path.to_string_lossy().to_lowercase();
        self.recent
            .retain(|r| r.path.to_string_lossy().to_lowercase() != key);
        self.recent.insert(0, Recent { path, is_import });
        self.recent.truncate(K_MAX_RECENT);
        self.save_settings();
    }

    /// `RemoveRecent` (par indice).
    fn remove_recent(&mut self, i: usize) {
        if i < self.recent.len() {
            self.recent.remove(i);
            self.save_settings();
        }
    }

    // ------------------------------------------------------------- couches

    /// `MaxDepth` : profondeur de l'octree le plus profond, bornée à [1, kMaxMenuDepth].
    fn max_depth(&self) -> i32 {
        let mut d = 1;
        for l in &self.layers {
            d = d.max(l.depth);
        }
        d.clamp(1, K_MAX_MENU_DEPTH)
    }

    /// `RebuildAllGeometry`.
    fn rebuild_all_geometry(&mut self) {
        let d = self.disp_depth;
        for l in &mut self.layers {
            l.rebuild_geo(d);
        }
    }

    /// `LayersChanged` : à appeler après tout ajout / suppression d'octree.
    fn layers_changed(&mut self) {
        let n = self.max_depth();
        self.disp_depth = if self.disp_all {
            n
        } else {
            self.disp_depth.clamp(1, n)
        };
        if self.disp_depth == n {
            self.disp_all = true;
        }
        self.rebuild_all_geometry();
        // `RebuildLayersMenu` -> `TranspFillList` : la liste du panneau de transparence
        // suit les octrees (cases relues depuis l'état courant).
        if self.transp.open {
            self.transp.checked = self.layers.iter().map(|l| l.transparent).collect();
        }
    }

    /// `AddLayer` : ajoute une couche (couleur de la palette) ; false si la liste est pleine.
    fn add_layer(&mut self, t: ArbreOctree, name: String, path: Option<PathBuf>) -> bool {
        if self.layers.len() >= K_MAX_LAYERS {
            self.error(self.tr(
                "Nombre maximum d'octrees atteint.",
                "Maximum number of octrees reached.",
            ));
            return false;
        }
        // Les dialogues de coupes / sections sont modaux dans le C++ (la liste ne peut pas
        // changer pendant) : on les referme en annulant si besoin.
        self.close_cut_if_open();
        self.close_sec_if_open();
        let pc = K_PALETTE[self.color_counter % 8];
        self.color_counter += 1;
        if self.layers.is_empty() {
            self.cam.reset(); // ResetView sur le premier octree
        }
        let layer = Layer::new(t, name, path, pc, self.disp_depth);
        self.layers.push(layer);
        true // l'appelant fait layers_changed()
    }

    /// `AddLayer` puis couleur imposée (`AddResultLayer`, couches d'aperçu insérées).
    fn add_layer_colored(
        &mut self,
        t: ArbreOctree,
        name: String,
        path: Option<PathBuf>,
        color: [f32; 3],
    ) -> bool {
        if !self.add_layer(t, name, path) {
            return false;
        }
        let d = self.disp_depth;
        if let Some(l) = self.layers.last_mut() {
            l.color = color;
            l.rebuild_geo(d);
        }
        true
    }

    /// `AddDemo` : tore + boule + petit cube, échelle variable (1.0, 0.65, 0.4).
    fn add_demo(&mut self) {
        const SCALE: [f32; 3] = [1.0, 0.65, 0.4];
        let k = SCALE[self.demo_counter % 3];
        self.demo_counter += 1;
        // « Demo N » est en dur dans le C++ (non traduit) : mêmes textes fr / en.
        let name = format!("{}{}", self.tr("Demo ", "Demo "), self.demo_counter);
        let t = view::make_demo(k);
        if self.add_layer(t, name, None) {
            self.layers_changed();
        }
    }

    /// `ClearAll`.
    fn clear_all(&mut self) {
        self.close_cut_if_open();
        self.close_sec_if_open();
        self.layers.clear();
        self.layers_changed();
    }

    /// `LayerCommand(LA_DELETE)`.
    fn layer_delete(&mut self, idx: usize) {
        if idx < self.layers.len() {
            self.close_cut_if_open();
            self.close_sec_if_open();
            self.layers.remove(idx);
            self.layers_changed();
        }
    }

    /// `LayerCommand(LA_SAVE)` : « Enregistrer sous... » (.oct).
    fn layer_save_as(&mut self, idx: usize) {
        if idx >= self.layers.len() {
            return;
        }
        let path = rfd::FileDialog::new()
            .add_filter(
                label_of(self.tr("Fichiers octree (*.oct)", "Octree files (*.oct)")),
                &["oct"],
            )
            .set_file_name(&self.layers[idx].name)
            .save_file();
        let Some(path) = path else { return };
        if !view::save(&self.layers[idx].tree, &path) {
            self.error(self.tr("Échec de l'enregistrement.", "Save failed."));
            return;
        }
        self.layers[idx].path = Some(path.clone());
        self.layers[idx].name = file_name_of(&path);
        self.add_recent(path, false);
    }

    // ------------------------------------------------------------- ouverture / import

    /// `OpenOctPath` : charge un fichier .oct ; la taille de la racine est reprise du
    /// dernier octree chargé (ou 3 x 3 x 3 centré en 0,0,0 si aucun).
    fn open_oct_path(&mut self, f: &Path) -> bool {
        let default = view::new_tree(0.0, 0.0, 0.0, 3.0, 3.0, 3.0, 7);
        let like: &ArbreOctree = match self.layers.last() {
            Some(l) => &l.tree,
            None => &default,
        };
        let Some(t) = view::load(f, like) else { return false };
        if !self.add_layer(t, file_name_of(f), Some(f.to_path_buf())) {
            return false;
        }
        self.add_recent(f.to_path_buf(), false);
        true
    }

    /// `DoOpen` : ouverture avec sélection multiple.
    fn do_open(&mut self) {
        let files = rfd::FileDialog::new()
            .add_filter(
                label_of(self.tr("Fichiers octree (*.oct)", "Octree files (*.oct)")),
                &["oct"],
            )
            .add_filter(label_of(self.tr("Tous les fichiers (*.*)", "All files (*.*)")), &["*"])
            .pick_files();
        let Some(files) = files else { return };
        let mut added = 0;
        let mut failed = 0;
        for f in &files {
            if self.open_oct_path(f) {
                added += 1;
            } else {
                failed += 1;
            }
        }
        if added > 0 {
            self.layers_changed();
        }
        if failed > 0 {
            self.error(self.tr(
                "Un ou plusieurs fichiers octree sont invalides ou illisibles.",
                "One or more octree files are invalid or unreadable.",
            ));
        }
    }

    /// `DoImport` : choisit un fichier de points puis ouvre le dialogue d'import.
    fn do_import(&mut self) {
        let path = rfd::FileDialog::new()
            .add_filter(
                label_of(self.tr("Nuage de points (*.xyz;*.txt)", "Point cloud (*.xyz;*.txt)")),
                &["xyz", "txt"],
            )
            .add_filter(label_of(self.tr("Tous les fichiers (*.*)", "All files (*.*)")), &["*"])
            .pick_file();
        let Some(path) = path else { return };
        self.begin_import(path);
    }

    /// `ImportPath` (première moitié) : lit le nuage (`ScanPoints`) et ouvre le dialogue de
    /// choix de la profondeur ; la seconde moitié est `import_accept` (validation du dialogue).
    fn begin_import(&mut self, path: PathBuf) {
        let Some(pc) = view::scan_points(&path) else {
            self.error(self.tr(
                "Impossible de lire le nuage de points (format : x y z).",
                "Unable to read the point cloud (format: x y z).",
            ));
            return;
        };
        let suggested = view::suggest_depth(&pc);
        let cell = pc.side / (1u64 << suggested) as f32; // côté de la cellule au niveau suggéré
        let info = fmt_cpp(
            self.tr(
                "Fichier : %ls\n%llu points lus\nBoîte englobante : centre (%g ; %g ; %g), côté %g  (%g x %g x %g)\nProfondeur suggérée : %d  (côté de cellule %g)",
                "File: %ls\n%llu points read\nBounding box: centre (%g ; %g ; %g), side %g  (%g x %g x %g)\nSuggested depth: %d  (cell side %g)",
            ),
            &[
                file_name_of(&path),
                pc.count().to_string(),
                fmt_g(pc.centre[0]),
                fmt_g(pc.centre[1]),
                fmt_g(pc.centre[2]),
                fmt_g(pc.side),
                fmt_g(pc.mx[0] - pc.mn[0]),
                fmt_g(pc.mx[1] - pc.mn[1]),
                fmt_g(pc.mx[2] - pc.mn[2]),
                suggested.to_string(),
                fmt_g(cell),
            ],
        );
        self.import_dlg = Some(ImportDlg {
            path,
            pc,
            info,
            depth_str: self.import_depth.to_string(),
        });
    }

    /// Validation du dialogue d'import (`ImportDlgAccept` + seconde moitié d'`ImportPath`).
    /// Renvoie false si la saisie est invalide (le dialogue reste ouvert, comme le C++).
    fn import_accept(&mut self, dlg: &ImportDlg) -> bool {
        let depth = match dlg.depth_str.trim().parse::<i32>() {
            Ok(v) if (1..MAX_PROF as i32).contains(&v) => v,
            _ => {
                let title = self.tr("Importer un nuage de points", "Import point cloud");
                self.info_msg(
                    title,
                    &fmt_cpp(
                        self.tr(
                            "La profondeur doit être un entier entre 1 et %d.",
                            "Depth must be an integer between 1 and %d.",
                        ),
                        &[(MAX_PROF as i32 - 1).to_string()],
                    ),
                );
                return false;
            }
        };
        match view::import_points(&dlg.pc, depth) {
            None => self.error(self.tr(
                "Impossible de lire le nuage de points (format : x y z).",
                "Unable to read the point cloud (format: x y z).",
            )),
            Some(t) => {
                self.import_depth = depth; // SaveImportDepth
                self.save_settings();
                if self.add_layer(t, file_name_of(&dlg.path), None) {
                    self.add_recent(dlg.path.clone(), true);
                    self.layers_changed();
                }
            }
        }
        true
    }

    /// `OpenRecent` : rouvre le i-ème fichier récent (retiré de la liste s'il n'existe plus).
    fn open_recent(&mut self, i: usize) {
        if i >= self.recent.len() {
            return;
        }
        let r = self.recent[i].clone(); // copie : la liste est modifiée par l'ouverture
        if !r.path.exists() {
            let msg = format!(
                "{}{}",
                self.tr("Fichier introuvable : ", "File not found: "),
                r.path.display()
            );
            self.error(&msg);
            self.remove_recent(i);
            return;
        }
        if r.is_import {
            self.begin_import(r.path); // le dialogue d'import s'ouvre
        } else if self.open_oct_path(&r.path) {
            self.layers_changed();
        } else {
            self.error(self.tr(
                "Fichier octree invalide ou illisible.",
                "Invalid or unreadable octree file.",
            ));
        }
    }

    // ------------------------------------------------------------- calcul : cube / pavé optimal

    /// `DefaultCalcLayer`.
    fn default_calc_layer(&self) -> usize {
        if self.calc_layer >= 0 && (self.calc_layer as usize) < self.layers.len() {
            return self.calc_layer as usize;
        }
        for (i, l) in self.layers.iter().enumerate() {
            if l.visible {
                return i;
            }
        }
        0
    }

    /// `RunCalc(pave)` : ouvre le dialogue (toujours pour le pavé, pour le cube seulement
    /// s'il y a un choix d'octree) ou lance directement le calcul.
    fn run_calc(&mut self, pave: bool) {
        if self.layers.is_empty() {
            self.error(self.tr("Aucun octree chargé.", "No octree loaded."));
            return;
        }
        let layer = self.default_calc_layer();
        let t0 = &self.layers[layer].tree;
        // Valeur proposée par défaut : dimension[0].z * 0.25 (doc de domains::CalcParams).
        let dz = if self.calc_dz > 0.0 {
            self.calc_dz
        } else {
            t0.dimension[0].z * 0.25
        };
        let auto_z = self.calc_auto_z;
        let zc = if self.calc_zc_set {
            self.calc_zc
        } else {
            t0.centre.z
        };
        if pave || self.layers.len() > 1 {
            self.calc_dlg = Some(CalcDlg {
                pave,
                layer,
                dz_str: fmt_g(dz),
                auto_z,
                zc_str: fmt_g(zc),
            });
        } else {
            self.calc_execute(layer, pave, dz, auto_z, zc);
        }
    }

    /// `CalcDlgAccept` : valide la saisie ; en cas de succès mémorise les choix (`g_calc*`),
    /// ferme le dialogue et lance le calcul. Renvoie false si invalide (dialogue maintenu).
    fn calc_accept(&mut self, dlg: &CalcDlg) -> bool {
        if dlg.layer >= self.layers.len() {
            let title = calc_title(self.lang, dlg.pave);
            self.info_msg(title, self.tr("Choisissez un octree.", "Choose an octree."));
            return false;
        }
        let (mut dz, mut zc) = (0.0f32, 0.0f32);
        if dlg.pave {
            let t = &self.layers[dlg.layer].tree;
            let h = t.dimension[0].z;
            let z0 = t.centre.z - h * 0.5;
            let z1 = t.centre.z + h * 0.5;
            let tol = 1e-5 * h;
            let title = calc_title(self.lang, true);
            match parse_float(&dlg.dz_str) {
                Some(v) if v > 0.0 => dz = v,
                _ => {
                    self.info_msg(
                        title,
                        self.tr(
                            "ΔZ doit être un nombre strictement positif.",
                            "ΔZ must be a strictly positive number.",
                        ),
                    );
                    return false;
                }
            }
            if dz > h + tol {
                self.info_msg(
                    title,
                    &fmt_cpp(
                        self.tr(
                            "ΔZ est plus grand que la hauteur de l'octree (%g).",
                            "ΔZ is larger than the octree height (%g).",
                        ),
                        &[fmt_g(h)],
                    ),
                );
                return false;
            }
            if !dlg.auto_z {
                match parse_float(&dlg.zc_str) {
                    Some(v) => zc = v,
                    None => {
                        self.info_msg(title, self.tr("Centre Z invalide.", "Invalid Z centre."));
                        return false;
                    }
                }
                if zc - dz * 0.5 < z0 - tol || zc + dz * 0.5 > z1 + tol {
                    self.info_msg(
                        title,
                        &fmt_cpp(
                            self.tr(
                                "La bande [Zc - ΔZ/2 ; Zc + ΔZ/2] doit rester dans l'octree (z de %g à %g).",
                                "The band [Zc - ΔZ/2 ; Zc + ΔZ/2] must stay inside the octree (z from %g to %g).",
                            ),
                            &[fmt_g(z0), fmt_g(z1)],
                        ),
                    );
                    return false;
                }
            }
        }
        self.calc_dlg = None; // dialogue accepté : fermé
        self.calc_execute(dlg.layer, dlg.pave, dz, dlg.auto_z, zc);
        true
    }

    /// Partie exécution de `RunCalc` : recherche via `domains::run_calc_calc`, ajout de la
    /// couche résultat (jaune), source rendue transparente, message d'information.
    fn calc_execute(&mut self, layer: usize, pave: bool, dz: f32, auto_z: bool, zc: f32) {
        // Mémorise les choix (g_calcLayer, g_calcDz, g_calcAutoZ, g_calcZc, g_calcZcSet).
        self.calc_layer = layer as i32;
        if pave {
            self.calc_dz = dz;
            self.calc_auto_z = auto_z;
            self.calc_zc = zc;
            self.calc_zc_set = !auto_z || self.calc_zc_set;
        }
        let title = calc_title(self.lang, pave);
        let src_name = self.layers[layer].name.clone();
        let params = CalcParams {
            pave,
            dz,
            auto_z,
            zc,
        };
        match domains::run_calc_calc(&self.layers[layer].tree, &params) {
            Err(CalcError::RienTrouve) => {
                let text = if pave {
                    self.tr(
                        "Aucun parallélépipède de cette épaisseur n'est inclus dans l'octree.",
                        "No box of this thickness fits inside the octree.",
                    )
                } else {
                    self.tr(
                        "Aucun cube trouvé (octree vide ?).",
                        "No cube found (empty octree?).",
                    )
                };
                self.info_msg(title, text);
            }
            Err(CalcError::PlusFinQuUneCellule) => {
                self.error(self.tr(
                    "Le résultat est plus fin qu'une cellule de l'octree.",
                    "The result is smaller than one octree cell.",
                ));
            }
            Ok(r) => {
                // `AddResultLayer` : nouvelle couche jaune ; l'original devient transparent.
                let name = format!("{} ({})", title, src_name);
                if !self.add_layer_colored(r.arbre, name, None, K_RESULT_COLOR) {
                    return; // liste pleine : pas de message (comme le C++)
                }
                self.layers[layer].transparent = true;
                self.layers_changed();

                let note = if r.sous_optimal {
                    self.tr(
                        "\n\nArbre plus profond que la grille de calcul : résultat garanti inclus, mais peut-être un peu sous-optimal.",
                        "\n\nTree deeper than the search grid: the result is guaranteed inside, but may be slightly sub-optimal.",
                    )
                } else {
                    ""
                };
                let msg = if !pave {
                    fmt_cpp(
                        self.tr(
                            "Octree : %ls\n\nPlus grand cube inclus dans l'octree :\n   centre : (%g ; %g ; %g)\n   côté : %g   (%d cellules)\n   volume : %g\n\nGrille de calcul : niveau %d.%ls",
                            "Octree: %ls\n\nLargest cube inside the octree:\n   centre: (%g ; %g ; %g)\n   side: %g   (%d cells)\n   volume: %g\n\nSearch grid: level %d.%ls",
                        ),
                        &[
                            src_name.clone(),
                            fmt_g(r.centre.x),
                            fmt_g(r.centre.y),
                            fmt_g(r.centre.z),
                            fmt_g(r.extents[0]),
                            r.n_cellules.to_string(),
                            fmt_g(r.volume),
                            r.grid_level.to_string(),
                            note.to_string(),
                        ],
                    )
                } else {
                    let pos = if auto_z {
                        self.tr("meilleure position", "best position")
                    } else {
                        self.tr("position imposée", "fixed position")
                    };
                    fmt_cpp(
                        self.tr(
                            "Octree : %ls\n\nPlus grand parallélépipède à base carrée (x, y) d'épaisseur ΔZ = %g :\n   centre : (%g ; %g ; %g)\n   base : %g x %g   (%d x %d cellules)\n   z : de %g à %g   (%ls)\n   volume : %g\n\nGrille de calcul : niveau %d.%ls",
                            "Octree: %ls\n\nLargest box with a square (x, y) base and thickness ΔZ = %g:\n   centre: (%g ; %g ; %g)\n   base: %g x %g   (%d x %d cells)\n   z: from %g to %g   (%ls)\n   volume: %g\n\nSearch grid: level %d.%ls",
                        ),
                        &[
                            src_name.clone(),
                            fmt_g(dz),
                            fmt_g(r.centre.x),
                            fmt_g(r.centre.y),
                            fmt_g(r.centre.z),
                            fmt_g(r.extents[0]),
                            fmt_g(r.extents[1]),
                            r.n_cellules.to_string(),
                            r.n_cellules.to_string(),
                            fmt_g(r.mn[2]),
                            fmt_g(r.mx[2]),
                            pos.to_string(),
                            fmt_g(r.volume),
                            r.grid_level.to_string(),
                            note.to_string(),
                        ],
                    )
                };
                let full = format!(
                    "{}{}",
                    msg,
                    self.tr(
                        "\n\nLe résultat est ajouté à la liste des octrees (en jaune) ; l'octree d'origine est rendu transparent.",
                        "\n\nThe result is added to the octree list (in yellow); the original octree is made transparent."
                    )
                );
                self.info_msg(title, &full);
            }
        }
    }

    /// Texte d'information du dialogue de calcul (`CalcDlgInfo`) : grille de calcul et
    /// plage en z de l'octree choisi.
    fn calc_info_text(&self, layer: usize) -> String {
        if layer >= self.layers.len() {
            return String::new();
        }
        let t = &self.layers[layer].tree;
        let Some(g) = domains::calc_grid_info(t) else {
            return String::new();
        };
        let deeper = if g.plus_profond {
            self.tr(
                "\nArbre plus profond que la grille : résultat garanti inclus, mais peut-être un peu sous-optimal.",
                "\nTree deeper than the grid: the result is guaranteed inside, but may be slightly sub-optimal.",
            )
        } else {
            ""
        };
        let n = g.voxels_par_axe;
        fmt_cpp(
            self.tr(
                "Grille de calcul : niveau %d (%d x %d x %d voxels), cellule %g x %g x %g.\nOctree : z de %g à %g.%ls",
                "Search grid: level %d (%d x %d x %d voxels), cell %g x %g x %g.\nOctree: z from %g to %g.%ls",
            ),
            &[
                g.niveau.to_string(),
                n.to_string(),
                n.to_string(),
                n.to_string(),
                fmt_g(g.cellule.x),
                fmt_g(g.cellule.y),
                fmt_g(g.cellule.z),
                fmt_g(g.z0),
                fmt_g(g.z1),
                deeper.to_string(),
            ],
        )
    }

    // ------------------------------------------------------------- calcul : simplification

    /// `RunSimplify` : ouvre le dialogue de simplification.
    fn run_simplify(&mut self) {
        if self.layers.is_empty() {
            self.error(self.tr("Aucun octree chargé.", "No octree loaded."));
            return;
        }
        let layer = self.default_calc_layer();
        self.simp_dlg = Some(SimpDlg {
            layer,
            max_cells_str: self.simp_max_cells.to_string(),
            per_domain: self.simp_per_domain,
            conn26: self.simp_conn26,
            keep_source: self.simp_keep_source,
        });
    }

    /// `SimpDlgAccept` : valide la saisie ; en cas de succès mémorise les choix (`g_simp*`),
    /// ferme le dialogue et lance le calcul. Renvoie false si invalide.
    fn simp_accept(&mut self, dlg: &SimpDlg) -> bool {
        let title = self.tr(
            "Simplification (domaines connexes)",
            "Simplification (connected domains)",
        );
        if dlg.layer >= self.layers.len() {
            self.info_msg(title, self.tr("Choisissez un octree.", "Choose an octree."));
            return false;
        }
        let max_cells = match parse_float(&dlg.max_cells_str) {
            Some(v) if v >= 0.0 && v == v.floor() && v <= 65536.0 => v as i32,
            _ => {
                self.info_msg(
                    title,
                    self.tr(
                        "La taille maximale doit être un nombre entier de cellules (0 = ne rien effacer).",
                        "The maximum size must be a whole number of cells (0 = remove nothing).",
                    ),
                );
                return false;
            }
        };
        // Mémorise les choix (g_calcLayer, g_simpMaxCells, g_simpPerDomain, g_simpConn26,
        // g_simpKeepSource).
        self.calc_layer = dlg.layer as i32;
        self.simp_max_cells = max_cells;
        self.simp_per_domain = dlg.per_domain;
        self.simp_conn26 = dlg.conn26;
        self.simp_keep_source = dlg.keep_source;
        self.simp_dlg = None; // dialogue accepté : fermé
        self.simp_execute(dlg.layer, max_cells, dlg.per_domain, dlg.conn26, dlg.keep_source);
        true
    }

    /// Partie exécution de `RunSimplify` : `domains::run_simplify_calc`, ajout des couches
    /// résultat, source masquée ou supprimée selon `keep_source`, message d'information.
    fn simp_execute(
        &mut self,
        layer: usize,
        max_cells: i32,
        per_domain: bool,
        conn26: bool,
        keep_source: bool,
    ) {
        let title = self.tr(
            "Simplification (domaines connexes)",
            "Simplification (connected domains)",
        );
        let src_name = self.layers[layer].name.clone();
        // freeSlots du C++ : places libres + 1 si la source sera supprimée.
        let free_slots =
            K_MAX_LAYERS.saturating_sub(self.layers.len()) + if keep_source { 0 } else { 1 };
        let params = SimplifyParams {
            max_cells,
            per_domain,
            conn26,
            max_sorties: free_slots,
        };
        match domains::run_simplify_calc(&self.layers[layer].tree, &params) {
            Err(SimplifyError::TropProfond) => {
                self.error(self.tr(
                    "Octree trop profond pour la simplification.",
                    "Octree too deep for simplification.",
                ));
            }
            Err(SimplifyError::PasDePlace) => {
                self.error(self.tr(
                    "Nombre maximum d'octrees atteint.",
                    "Maximum number of octrees reached.",
                ));
            }
            Ok(r) if r.arbres.is_empty() => {
                self.info_msg(
                    title,
                    &fmt_cpp(
                        self.tr(
                            "%zu domaine(s) connexe(s), tous formés d'un seul petit cube : rien n'a été modifié.",
                            "%zu connected domain(s), all made of a single small cube: nothing was changed.",
                        ),
                        &[r.nb_domaines.to_string()],
                    ),
                );
            }
            Ok(r) => {
                // Noms des couches résultat (doc de domains::SimplifyResult).
                let mut names: Vec<String> = Vec::with_capacity(r.arbres.len());
                if !per_domain {
                    names.push(format!(
                        "{}{}",
                        src_name,
                        self.tr(" - simplifié", " - simplified")
                    ));
                } else {
                    for i in 0..r.arbres.len() {
                        if r.regroupes && i + 1 == r.arbres.len() {
                            let k = r.conserves - (r.arbres.len() - 1);
                            names.push(format!(
                                "{}{}{})",
                                src_name,
                                self.tr(" - autres domaines (", " - other domains ("),
                                k
                            ));
                        } else {
                            names.push(format!(
                                "{}{}{}",
                                src_name,
                                self.tr(" - domaine ", " - domain "),
                                i + 1
                            ));
                        }
                    }
                }
                // Masque ou supprime la source (avant l'ajout, comme le C++).
                if keep_source {
                    self.layers[layer].visible = false;
                } else {
                    self.layers.remove(layer);
                }
                let mut created = 0usize;
                for (t, name) in r.arbres.into_iter().zip(names) {
                    if self.add_layer(t, name, None) {
                        created += 1;
                    }
                }
                self.layers_changed();

                let grouped_note = if r.regroupes {
                    self.tr(
                        "\n(trop de domaines : les plus petits sont regroupés dans un même octree)",
                        "\n(too many domains: the smallest ones are grouped in one octree)",
                    )
                } else {
                    ""
                };
                let keep_note = if keep_source {
                    self.tr(
                        "\n\nL'octree d'origine est conservé (masqué).",
                        "\n\nThe original octree is kept (hidden).",
                    )
                } else {
                    ""
                };
                let msg = fmt_cpp(
                    self.tr(
                        "Octree : %ls\n\nDomaines connexes (connexité %d) : %zu\nCubes isolés effacés (côté ≤ %d cellule(s)) : %zu\nDomaines conservés : %zu\nOctrees créés : %zu%ls%ls",
                        "Octree: %ls\n\nConnected domains (%d-connectivity): %zu\nIsolated cubes removed (side ≤ %d cell(s)): %zu\nDomains kept: %zu\nOctrees created: %zu%ls%ls",
                    ),
                    &[
                        src_name.clone(),
                        if conn26 { 26 } else { 6 }.to_string(),
                        r.nb_domaines.to_string(),
                        max_cells.to_string(),
                        r.effaces.to_string(),
                        r.conserves.to_string(),
                        created.to_string(),
                        grouped_note.to_string(),
                        keep_note.to_string(),
                    ],
                );
                self.info_msg(title, &msg);
            }
        }
    }

    /// Texte d'information du dialogue de simplification (`SimpDlgInfo`).
    fn simp_info_text(&self, dlg: &SimpDlg) -> String {
        if dlg.layer >= self.layers.len() {
            return String::new();
        }
        let l = &self.layers[dlg.layer];
        let t = &l.tree;
        let c = t.dimension[t.profondeur];
        // EditFloat du C++ : 1.0 si la saisie n'est pas un nombre.
        let cells = parse_float(&dlg.max_cells_str).unwrap_or(1.0);
        fmt_cpp(
            self.tr(
                "Profondeur %d : cellule la plus fine %g x %g x %g.\n%zu cellules pleines (feuilles).\nCubes isolés effacés : côté ≤ %g.",
                "Depth %d: finest cell %g x %g x %g.\n%zu full cells (leaves).\nIsolated cubes removed: side ≤ %g.",
            ),
            &[
                t.profondeur.to_string(),
                fmt_g(c.x),
                fmt_g(c.y),
                fmt_g(c.z),
                l.cells.to_string(),
                fmt_g(cells.max(0.0) * c.x),
            ],
        )
    }

    // ------------------------------------------------------------- coupes (X, Y, Z)

    /// `CutDialog` : ouvre le dialogue de coupes (ferme les sections éventuelles).
    fn open_cut(&mut self) {
        if self.layers.is_empty() {
            self.error(self.tr("Aucun octree chargé.", "No octree loaded."));
            return;
        }
        if self.cut_dlg.is_some() {
            return; // déjà ouvert
        }
        self.close_sec_if_open();
        let mut dlg = CutDlg {
            checked: self.layers.iter().map(|l| l.visible).collect(), // par défaut : affichés
            visible0: self.layers.iter().map(|l| l.visible).collect(),
            on: self.cut_on,
            pct: self.cut_pct,
            hide: self.cut_hide,
            values: Default::default(),
            info: String::new(),
        };
        let (values, info) = self.cut_update(&dlg); // premier aperçu (CutUpdate)
        dlg.values = values;
        dlg.info = info;
        self.cut_dlg = Some(dlg);
    }

    /// `CutUpdate` : recalcule l'aperçu — une couche par octree coché (union des coupes des
    /// axes actifs par `addition`), visibilité des sources selon « masquer », valeurs des
    /// curseurs et texte d'information. Renvoie (valeurs, info) pour le dialogue.
    fn cut_update(&mut self, dlg: &CutDlg) -> ([String; 3], String) {
        self.preview.clear();
        let hide = dlg.hide;
        let mut cells = 0usize;
        let mut nb_cut = 0usize;
        let mut first_checked: Option<usize> = None;
        for i in 0..self.layers.len() {
            let chk = dlg.checked.get(i).copied().unwrap_or(false);
            let vis0 = dlg.visible0.get(i).copied().unwrap_or(self.layers[i].visible);
            self.layers[i].visible = vis0 && !(chk && hide);
            if !chk {
                continue;
            }
            if first_checked.is_none() {
                first_checked = Some(i);
            }
            // Union des coupes des axes actifs (addition).
            let mut res: Option<ArbreOctree> = None;
            let mut label = String::new();
            for a in 0..3 {
                if !dlg.on[a] {
                    continue;
                }
                let pos = domains::cut_position(&self.layers[i].tree, a, dlg.pct[a]);
                let c = self.layers[i].tree.coupe(a, pos);
                res = match res {
                    None => Some(c),
                    Some(r) => r.addition(&c),
                };
                if res.is_none() {
                    break; // dimensions différentes (impossible ici : même racine)
                }
                if !label.is_empty() {
                    label.push_str(", ");
                }
                label.push_str(&format!("{}={}", AXIS_NAME[a], fmt_g(pos)));
            }
            let Some(tree) = res else { continue };
            let (color, name) = {
                let src = &self.layers[i];
                // Couleur éclaircie (comme le C++).
                let color = [
                    src.color[0] + (1.0 - src.color[0]) * 0.35,
                    src.color[1] + (1.0 - src.color[1]) * 0.35,
                    src.color[2] + (1.0 - src.color[2]) * 0.35,
                ];
                let name = format!("{}{} ({})", self.tr("Coupe ", "Section "), label, src.name);
                (color, name)
            };
            let layer = Layer::new(tree, name, None, color, self.disp_depth);
            cells += layer.cells;
            nb_cut += 1;
            self.preview.push(layer);
        }
        // Valeurs affichées à côté des curseurs (coordonnées du premier octree coché).
        let mut values: [String; 3] = Default::default();
        for a in 0..3 {
            values[a] = match first_checked {
                Some(i) => format!(
                    "{} %  ({} = {})",
                    dlg.pct[a],
                    AXIS_NAME[a],
                    fmt_g(domains::cut_position(&self.layers[i].tree, a, dlg.pct[a]))
                ),
                None => format!("{} %", dlg.pct[a]),
            };
        }
        let info = fmt_cpp(
            self.tr(
                "Aperçu : %zu coupe(s), %zu cellule(s). Épaisseur = plus petit cube élémentaire.\nOK insère le résultat dans la liste des octrees, Annuler n'insère rien.",
                "Preview: %zu section(s), %zu cell(s). Thickness = smallest elementary cube.\nOK inserts the result into the octree list, Cancel inserts nothing.",
            ),
            &[nb_cut.to_string(), cells.to_string()],
        );
        (values, info)
    }

    /// Ferme le dialogue de coupes : mémorise les réglages (`g_cutOn` / `g_cutPct` /
    /// `g_cutHide`) ; si accepté, insère les couches d'aperçu dans la liste (les coupes
    /// vides sont ignorées), sinon restaure la visibilité d'origine (`Annuler`).
    fn cut_close(&mut self, dlg: &CutDlg, accepted: bool) {
        self.cut_on = dlg.on;
        self.cut_pct = dlg.pct;
        self.cut_hide = dlg.hide;
        self.cut_dlg = None;
        if accepted {
            let preview = std::mem::take(&mut self.preview);
            let mut empty = 0usize;
            for p in preview {
                if p.cells == 0 {
                    empty += 1;
                    continue;
                }
                let Layer {
                    tree,
                    name,
                    color,
                    ..
                } = p;
                if !self.add_layer_colored(tree, name, None, color) {
                    break; // liste pleine (comme le C++)
                }
            }
            self.layers_changed();
            if empty > 0 {
                let title = self.tr("Coupes", "Sections");
                self.info_msg(
                    title,
                    self.tr(
                        "Certaines coupes sont vides (aucune cellule pleine) : elles n'ont pas été ajoutées.",
                        "Some sections are empty (no full cell): they were not added.",
                    ),
                );
            }
        } else {
            self.preview.clear();
            for (i, l) in self.layers.iter_mut().enumerate() {
                if let Some(&v) = dlg.visible0.get(i) {
                    l.visible = v;
                }
            }
        }
    }

    fn close_cut_if_open(&mut self) {
        if let Some(dlg) = self.cut_dlg.take() {
            self.cut_close(&dlg, false);
        }
    }

    // ------------------------------------------------------------- sections (demi-espaces)

    /// `SectionDialog` : ouvre le dialogue de sections (ferme les coupes éventuelles).
    fn open_sec(&mut self) {
        if self.layers.is_empty() {
            self.error(self.tr("Aucun octree chargé.", "No octree loaded."));
            return;
        }
        if self.sec_dlg.is_some() {
            return; // déjà ouvert
        }
        self.close_cut_if_open();
        let mut dlg = SecDlg {
            checked: self.layers.iter().map(|l| l.visible).collect(),
            visible0: self.layers.iter().map(|l| l.visible).collect(),
            on: self.sec_on,
            plus: self.sec_plus,
            pct: self.sec_pct,
            hide: self.sec_hide,
            values: Default::default(),
            info: String::new(),
        };
        let (values, info) = self.sec_update(&dlg); // premier aperçu (SectionUpdate)
        dlg.values = values;
        dlg.info = info;
        self.sec_dlg = Some(dlg);
    }

    /// `SectionUpdate` : comme `cut_update` mais chaque axe actif définit un **demi-espace**
    /// gardé (`section`) et les axes sont **intersectés** (`intersection`).
    fn sec_update(&mut self, dlg: &SecDlg) -> ([String; 3], String) {
        self.preview.clear();
        let hide = dlg.hide;
        let mut cells = 0usize;
        let mut nb_sec = 0usize;
        let mut first_checked: Option<usize> = None;
        for i in 0..self.layers.len() {
            let chk = dlg.checked.get(i).copied().unwrap_or(false);
            let vis0 = dlg.visible0.get(i).copied().unwrap_or(self.layers[i].visible);
            self.layers[i].visible = vis0 && !(chk && hide);
            if !chk {
                continue;
            }
            if first_checked.is_none() {
                first_checked = Some(i);
            }
            // Intersection des demi-espaces des axes actifs.
            let mut res: Option<ArbreOctree> = None;
            let mut label = String::new();
            for a in 0..3 {
                if !dlg.on[a] {
                    continue;
                }
                let pos = domains::cut_position(&self.layers[i].tree, a, dlg.pct[a]);
                let c = self.layers[i]
                    .tree
                    .section(a, pos, if dlg.plus[a] { 1 } else { 0 });
                res = match res {
                    None => Some(c),
                    Some(r) => r.intersection(&c),
                };
                if res.is_none() {
                    break;
                }
                if !label.is_empty() {
                    label.push_str(", ");
                }
                label.push_str(&format!(
                    "{}{}{}",
                    AXIS_NAME[a],
                    if dlg.plus[a] { ">= " } else { "<= " },
                    fmt_g(pos)
                ));
            }
            let Some(tree) = res else { continue };
            let (color, name) = {
                let src = &self.layers[i];
                let color = [
                    src.color[0] + (1.0 - src.color[0]) * 0.35,
                    src.color[1] + (1.0 - src.color[1]) * 0.35,
                    src.color[2] + (1.0 - src.color[2]) * 0.35,
                ];
                let name =
                    format!("{}{} ({})", self.tr("Section ", "Half-space "), label, src.name);
                (color, name)
            };
            let layer = Layer::new(tree, name, None, color, self.disp_depth);
            cells += layer.cells;
            nb_sec += 1;
            self.preview.push(layer);
        }
        let mut values: [String; 3] = Default::default();
        for a in 0..3 {
            values[a] = match first_checked {
                Some(i) => format!(
                    "{} %  ({} = {})",
                    dlg.pct[a],
                    AXIS_NAME[a],
                    fmt_g(domains::cut_position(&self.layers[i].tree, a, dlg.pct[a]))
                ),
                None => format!("{} %", dlg.pct[a]),
            };
        }
        let info = fmt_cpp(
            self.tr(
                "Aperçu : %zu section(s), %zu cellule(s).\nOK insère le résultat dans la liste des octrees, Annuler n'insère rien.",
                "Preview: %zu half-space(s), %zu cell(s).\nOK inserts the result into the octree list, Cancel inserts nothing.",
            ),
            &[nb_sec.to_string(), cells.to_string()],
        );
        (values, info)
    }

    /// Ferme le dialogue de sections (mémorise `g_secOn` / `g_secPct` / `g_secPlus` /
    /// `g_secHide`) ; accepté insère l'aperçu, sinon restaure la visibilité.
    fn sec_close(&mut self, dlg: &SecDlg, accepted: bool) {
        self.sec_on = dlg.on;
        self.sec_pct = dlg.pct;
        self.sec_plus = dlg.plus;
        self.sec_hide = dlg.hide;
        self.sec_dlg = None;
        if accepted {
            let preview = std::mem::take(&mut self.preview);
            let mut empty = 0usize;
            for p in preview {
                if p.cells == 0 {
                    empty += 1;
                    continue;
                }
                let Layer {
                    tree,
                    name,
                    color,
                    ..
                } = p;
                if !self.add_layer_colored(tree, name, None, color) {
                    break;
                }
            }
            self.layers_changed();
            if empty > 0 {
                let title = self.tr("Sections", "Half-spaces");
                self.info_msg(
                    title,
                    self.tr(
                        "Certaines sections sont vides (aucune cellule pleine) : elles n'ont pas été ajoutées.",
                        "Some half-spaces are empty (no full cell): they were not added.",
                    ),
                );
            }
        } else {
            self.preview.clear();
            for (i, l) in self.layers.iter_mut().enumerate() {
                if let Some(&v) = dlg.visible0.get(i) {
                    l.visible = v;
                }
            }
        }
    }

    fn close_sec_if_open(&mut self) {
        if let Some(dlg) = self.sec_dlg.take() {
            self.sec_close(&dlg, false);
        }
    }

    // ------------------------------------------------------------- panneau de transparence

    /// `ShowTranspPanel` : ouvre le panneau (ou le ramène au premier plan dans le C++).
    fn show_transp_panel(&mut self) {
        if self.transp.open {
            return;
        }
        self.transp.pct = self.transp_pct;
        self.transp.checked = self.layers.iter().map(|l| l.transparent).collect();
        self.transp.open = true;
    }

    /// `ApplyTransp` : niveau du curseur + octrees cochés -> vue 3D, puis SaveTranspPct.
    fn transp_apply(&mut self) {
        self.transp_pct = self.transp.pct.clamp(0, 100);
        for (i, l) in self.layers.iter_mut().enumerate() {
            l.transparent = self.transp.checked.get(i).copied().unwrap_or(false);
        }
        self.save_settings();
    }

    // ------------------------------------------------------------- exports

    /// Boîte englobante des racines (`SceneBounds(false)` : toutes, visibles ou non —
    /// c'est ce qu'utilise `MakeCam`).
    fn scene_bounds(&self) -> Option<([f32; 3], [f32; 3])> {
        math3d::scene_bounds(
            self.layers.iter().map(|l| {
                (
                    [l.tree.centre.x, l.tree.centre.y, l.tree.centre.z],
                    [
                        l.tree.dimension[0].x,
                        l.tree.dimension[0].y,
                        l.tree.dimension[0].z,
                    ],
                    l.visible,
                )
            }),
            false,
        )
    }

    /// `ExportImage` : image de la vue courante à la résolution fenêtre x `export_scale`,
    /// rasterisation logicielle puis encodage PNG / JPEG / BMP (`render::export_image`).
    fn export_image(&mut self) {
        if self.layers.is_empty() {
            self.error(self.tr("Aucun octree à exporter.", "No octree to export."));
            return;
        }
        let path = rfd::FileDialog::new()
            .add_filter(label_of(self.tr("Image PNG (*.png)", "PNG image (*.png)")), &["png"])
            .add_filter(
                label_of(self.tr("Image JPEG (*.jpg)", "JPEG image (*.jpg)")),
                &["jpg", "jpeg"],
            )
            .add_filter(label_of(self.tr("Image BMP (*.bmp)", "BMP image (*.bmp)")), &["bmp"])
            .set_file_name("octree.png")
            .save_file();
        let Some(mut path) = path else { return };
        // L'original suit l'index du filtre (non remonté par rfd) : on déduit le format de
        // l'extension, PNG par défaut avec extension ajoutée (différence documentée).
        let fmt = match render::format_from_path(&path) {
            Some(f) => f,
            None => {
                path.set_extension("png");
                render::ExportFormat::Png
            }
        };
        let (vw, vh) = self.view_size_px;
        if vw == 0 || vh == 0 {
            return;
        }
        let (w, h) = render::export_size(vw, vh, self.export_scale.max(1));
        let bounds = self.scene_bounds();
        // Mêmes options d'affichage que l'écran ; lignes de 1 pixel comme Direct3D.
        let sl = scene_layers(
            &self.layers,
            self.transp_pct,
            self.show_quads,
            self.show_frames,
            self.show_grey,
            1.0,
        );
        let mut prims = render::collect_prims(&self.cam, bounds, w as f32, h as f32, &sl);
        if !self.preview.is_empty() {
            let pv = scene_layers(
                &self.preview,
                self.transp_pct,
                self.show_quads,
                self.show_frames,
                self.show_grey,
                1.0,
            );
            prims.extend(render::collect_prims(&self.cam, bounds, w as f32, h as f32, &pv));
        }
        if render::export_image(&path, fmt, &prims, w, h).is_err() {
            self.error(self.tr(
                "Échec de l'export de l'image (taille trop grande ? essayez une résolution plus faible).",
                "Image export failed (too large? try a lower resolution).",
            ));
        }
    }

    /// `ExportSVG` : projection de la vue courante (même caméra, mêmes couleurs / options),
    /// géométries des octrees visibles, opacités par couche, fond true.
    fn export_svg(&mut self) {
        // `CollectGeometry` : géométries des octrees visibles au niveau d'affichage courant.
        let vis: Vec<usize> = self
            .layers
            .iter()
            .enumerate()
            .filter(|(_, l)| l.visible)
            .map(|(i, _)| i)
            .collect();
        if vis.is_empty() {
            self.error(self.tr(
                "Aucun octree visible à exporter.",
                "No visible octree to export.",
            ));
            return;
        }
        let path = rfd::FileDialog::new()
            .add_filter(
                label_of(self.tr("Dessin vectoriel SVG (*.svg)", "SVG vector drawing (*.svg)")),
                &["svg"],
            )
            .set_file_name("octree.svg")
            .save_file();
        let Some(path) = path else { return };
        // L'original utilise W = 1200 et H proportionnel à la fenêtre.
        let (vw, vh) = self.view_size_px;
        let width = 1200i32;
        let height = ((1200.0 * vh.max(1) as f32 / vw.max(1) as f32) + 0.5) as i32;
        let height = height.max(1);
        let cam = render::SvgCam::new(&self.cam, self.scene_bounds(), width, height);
        let geos: Vec<&Geometry> = vis.iter().map(|&i| &self.layers[i].geo).collect();
        let opacity: Vec<f32> = vis
            .iter()
            .map(|&i| {
                if self.layers[i].transparent {
                    render::transp_alpha(self.transp_pct)
                } else {
                    1.0
                }
            })
            .collect();
        if !view::write_svg(
            &path,
            &geos,
            &cam,
            self.show_quads,
            self.show_frames,
            self.show_grey,
            &opacity,
            true, // fond (paramètre par défaut du C++)
        ) {
            self.error(self.tr("Échec de l'export SVG.", "SVG export failed."));
        }
    }

    /// `ExportSTL` : chaque cellule pleine affichée devient un pavé aux dimensions réelles.
    fn export_stl(&mut self) {
        let vis: Vec<usize> = self
            .layers
            .iter()
            .enumerate()
            .filter(|(_, l)| l.visible)
            .map(|(i, _)| i)
            .collect();
        if vis.is_empty() {
            self.error(self.tr(
                "Aucun octree visible à exporter.",
                "No visible octree to export.",
            ));
            return;
        }
        let path = rfd::FileDialog::new()
            .add_filter(
                label_of(self.tr("Modèle 3D STL (*.stl)", "STL 3D model (*.stl)")),
                &["stl"],
            )
            .set_file_name("octree.stl")
            .save_file();
        let Some(path) = path else { return };
        let geos: Vec<&Geometry> = vis.iter().map(|&i| &self.layers[i].geo).collect();
        if view::write_stl(&path, &geos).is_none() {
            self.error(self.tr(
                "Échec de l'export STL (aucune cellule pleine ?).",
                "STL export failed (no full cell?).",
            ));
        }
    }

    // ------------------------------------------------------------- titre

    /// `UpdateTitle` (sans le nom GPU, non exposé par eframe — différence documentée).
    fn update_title(&mut self, ctx: &egui::Context) {
        let tri: usize = self
            .layers
            .iter()
            .filter(|l| l.visible)
            .map(|l| l.solid.tris.len() / 3)
            .sum();
        let mut title = format!("Octree Viewer - {} octree(s)", self.layers.len());
        title.push_str(self.tr("  [niveau ", "  [level "));
        title.push_str(&format!("{}/{}", self.disp_depth, self.max_depth()));
        title.push_str(&format!(", {}", tri));
        // «  triangles] » est en dur dans le C++ : mêmes textes fr / en.
        title.push_str(self.tr(" triangles]", " triangles]"));
        if title != self.last_title {
            ctx.send_viewport_cmd(ViewportCommand::Title(title.clone()));
            self.last_title = title;
        }
    }

    // ------------------------------------------------------------- menus

    fn menu_bar(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        egui::menu::bar(ui, |ui| {
            // ---- Fichier
            ui.menu_button(label_of(self.tr("&Fichier", "&File")), |ui| {
                if menu_button(ui, self.tr("&Ajouter une démo\tCtrl+N", "&Add demo\tCtrl+N"))
                    .clicked()
                {
                    self.add_demo();
                    ui.close_menu();
                }
                if menu_button(
                    ui,
                    self.tr("&Ouvrir des octrees...\tCtrl+O", "&Open octrees...\tCtrl+O"),
                )
                .clicked()
                {
                    self.do_open();
                    ui.close_menu();
                }
                if menu_button(
                    ui,
                    self.tr(
                        "&Importer un nuage de points (.xyz)...",
                        "&Import point cloud (.xyz)...",
                    ),
                )
                .clicked()
                {
                    self.do_import();
                    ui.close_menu();
                }
                ui.menu_button(label_of(self.tr("Fichiers &récents", "&Recent files")), |ui| {
                    self.recent_menu(ui);
                });
                ui.separator();
                ui.menu_button(label_of(self.tr("E&xporter", "E&xport")), |ui| {
                    self.export_menu(ui);
                });
                ui.separator();
                if menu_button(ui, self.tr("&Effacer tous les octrees", "&Clear all octrees"))
                    .clicked()
                {
                    self.clear_all();
                    ui.close_menu();
                }
                ui.separator();
                if menu_button(ui, self.tr("&Quitter", "&Quit")).clicked() {
                    ctx.send_viewport_cmd(ViewportCommand::Close);
                }
            });

            // ---- Octrees (libellé en dur dans le C++ : mêmes textes fr / en)
            ui.menu_button(label_of(self.tr("&Octrees", "&Octrees")), |ui| {
                self.layers_menu(ui);
            });

            // ---- Calcul
            ui.menu_button(label_of(self.tr("&Calcul", "&Compute")), |ui| {
                if menu_button(ui, self.tr("&Cube optimal...", "Optimal &cube...")).clicked() {
                    self.run_calc(false);
                    ui.close_menu();
                }
                if menu_button(
                    ui,
                    self.tr("&Parallélépipède optimal (ΔZ)...", "Optimal &box (ΔZ)..."),
                )
                .clicked()
                {
                    self.run_calc(true);
                    ui.close_menu();
                }
                ui.separator();
                if menu_button(
                    ui,
                    self.tr(
                        "&Simplification (domaines connexes)...",
                        "&Simplification (connected domains)...",
                    ),
                )
                .clicked()
                {
                    self.run_simplify();
                    ui.close_menu();
                }
            });

            // ---- Affichage
            ui.menu_button(label_of(self.tr("&Affichage", "&View")), |ui| {
                self.view_menu(ui);
            });
        });
    }

    /// Sous-menu « Fichiers récents » (`RebuildRecentMenu`).
    fn recent_menu(&mut self, ui: &mut egui::Ui) {
        if self.recent.is_empty() {
            let label = label_of(self.tr("(vide)", "(empty)"));
            ui.add_enabled(false, egui::Button::new(label));
            return;
        }
        let recent = self.recent.clone();
        for (i, r) in recent.iter().enumerate() {
            let label = format!("{} {}", i + 1, short_path(&r.path, 60));
            if ui.button(label).clicked() {
                self.open_recent(i);
                ui.close_menu();
            }
        }
        ui.separator();
        if ui
            .button(label_of(self.tr("&Effacer la liste", "&Clear list")))
            .clicked()
        {
            self.recent.clear();
            self.save_settings();
            ui.close_menu();
        }
    }

    /// Sous-menu « Exporter » (`BuildMenu`).
    fn export_menu(&mut self, ui: &mut egui::Ui) {
        if menu_button(
            ui,
            self.tr("&Image (PNG, JPEG, BMP)...", "&Image (PNG, JPEG, BMP)..."),
        )
        .clicked()
        {
            self.export_image();
            ui.close_menu();
        }
        if menu_button(ui, self.tr("&Vectoriel (SVG)...", "&Vector (SVG)...")).clicked() {
            self.export_svg();
            ui.close_menu();
        }
        if menu_button(ui, self.tr("Modèle 3D (&STL)...", "3D model (&STL)...")).clicked() {
            self.export_stl();
            ui.close_menu();
        }
        ui.separator();
        // Résolution de l'image (boutons radio x1 / x2 / x4).
        ui.menu_button(
            label_of(self.tr("&Résolution de l'image", "Image &resolution")),
            |ui| {
                let l1 = label_of(self.tr("x1 (taille de la fenêtre)", "x1 (window size)"));
                for (scale, label) in [
                    (1u32, l1),
                    (2, "x2".to_string()),
                    (4, "x4".to_string()),
                ] {
                    if ui.selectable_label(self.export_scale == scale, label).clicked() {
                        self.export_scale = scale;
                        ui.close_menu();
                    }
                }
            },
        );
    }

    /// Menu « Octrees » (`RebuildLayersMenu` + `LayerCommand`) : un sous-menu par octree.
    fn layers_menu(&mut self, ui: &mut egui::Ui) {
        if self.layers.is_empty() {
            let label = label_of(self.tr("(aucun octree chargé)", "(no octree loaded)"));
            ui.add_enabled(false, egui::Button::new(label));
            return;
        }
        // La suppression est différée après la boucle (la liste ne doit pas changer
        // pendant son parcours).
        let mut pending_delete: Option<usize> = None;
        for i in 0..self.layers.len() {
            let (name, cells, visible) = {
                let l = &self.layers[i];
                (l.name.clone(), l.cells, l.visible)
            };
            let mut label = format!(
                "{} - {}  [{} {}]",
                i + 1,
                name,
                cells,
                label_of(self.tr("cellules", "cells"))
            );
            if !visible {
                label.push_str(self.tr("  (masqué)", "  (hidden)"));
            }
            ui.menu_button(label, |ui| {
                let l_color = label_of(self.tr("Changer la &couleur...", "Change &color..."));
                let l_show = label_of(self.tr("&Afficher", "&Show"));
                let l_save = self.tr("&Enregistrer sous...", "&Save as...");
                let l_delete = self.tr("E&ffacer cet octree", "&Delete this octree");
                // Couleur : `PickColor` -> sélecteur egui, appliqué en direct puis
                // géométrie reconstruite (`RebuildLayerGeometry`, seul cet octree).
                ui.horizontal(|ui| {
                    ui.label(l_color);
                    let mut rgb = [
                        (self.layers[i].color[0] * 255.0 + 0.5) as u8,
                        (self.layers[i].color[1] * 255.0 + 0.5) as u8,
                        (self.layers[i].color[2] * 255.0 + 0.5) as u8,
                    ];
                    if ui.color_edit_button_srgb(&mut rgb).changed() {
                        self.layers[i].color = [
                            rgb[0] as f32 / 255.0,
                            rgb[1] as f32 / 255.0,
                            rgb[2] as f32 / 255.0,
                        ];
                        let d = self.disp_depth;
                        self.layers[i].rebuild_geo(d);
                    }
                });
                // Afficher / masquer (`LayerCommand(LA_VISIBLE)`).
                let mut vis = self.layers[i].visible;
                if ui.checkbox(&mut vis, l_show).changed() {
                    self.layers[i].visible = vis;
                }
                if menu_button(ui, l_save).clicked() {
                    self.layer_save_as(i);
                    ui.close_menu();
                }
                ui.separator();
                if menu_button(ui, l_delete).clicked() {
                    pending_delete = Some(i);
                    ui.close_menu();
                }
            });
            if pending_delete.is_some() {
                break;
            }
        }
        if let Some(i) = pending_delete {
            self.layer_delete(i);
        }
    }

    /// Menu « Affichage » (`BuildMenu`).
    fn view_menu(&mut self, ui: &mut egui::Ui) {
        let l_quads = label_of(self.tr(
            "Afficher les &cubes pleins (triangles)",
            "Show solid &cubes (triangles)",
        ));
        let l_frames =
            label_of(self.tr("Afficher les &arêtes des cellules", "Show cell &edges"));
        let l_grey = label_of(self.tr(
            "Afficher les nœuds &gris (structure)",
            "Show &grey nodes (structure)",
        ));
        ui.checkbox(&mut self.show_quads, l_quads);
        ui.checkbox(&mut self.show_frames, l_frames);
        ui.checkbox(&mut self.show_grey, l_grey);
        if menu_button(
            ui,
            self.tr("&Niveau de transparence...", "Transparency &level..."),
        )
        .clicked()
        {
            self.show_transp_panel();
            ui.close_menu();
        }
        if menu_button(
            ui,
            self.tr("C&oupes (X, Y, Z)...", "&Cross-sections (X, Y, Z)..."),
        )
        .clicked()
        {
            self.open_cut();
            ui.close_menu();
        }
        if menu_button(
            ui,
            self.tr("S&ection (demi-espace)...", "&Half-space (clip)..."),
        )
        .clicked()
        {
            self.open_sec();
            ui.close_menu();
        }
        // Profondeur d'affichage : niveaux 1..MaxDepth, radio (`RebuildDepthMenu`).
        ui.menu_button(
            label_of(self.tr("&Profondeur d'affichage", "Display &depth")),
            |ui| {
                let n = self.max_depth();
                let l_niveau = label_of(self.tr("Niveau", "Level"));
                for d in 1..=n {
                    // Le suffixe « (maximum) » est en dur dans le C++.
                    let label =
                        format!("{} {}{}", l_niveau, d, if d == n { " (maximum)" } else { "" });
                    if ui.selectable_label(self.disp_depth == d, label).clicked() {
                        self.disp_depth = d;
                        self.disp_all = d >= n;
                        self.rebuild_all_geometry();
                        ui.close_menu();
                    }
                }
            },
        );
        ui.separator();
        let l_ortho = label_of(self.tr("Pro&jection parallèle", "&Parallel projection"));
        ui.checkbox(&mut self.cam.ortho, l_ortho);
        // Vues standard (projection parallèle, Ctrl+1..6).
        ui.menu_button(label_of(self.tr("&Vues standard", "Standard &views")), |ui| {
            let views = [
                ("&Face\tCtrl+1", "&Front\tCtrl+1"),
                ("D&errière\tCtrl+2", "Bac&k\tCtrl+2"),
                ("&Droite\tCtrl+3", "&Right\tCtrl+3"),
                ("&Gauche\tCtrl+4", "&Left\tCtrl+4"),
                ("Dess&us\tCtrl+5", "&Top\tCtrl+5"),
                ("Dess&ous\tCtrl+6", "&Bottom\tCtrl+6"),
            ];
            for (v, (fr, en)) in views.iter().enumerate() {
                if menu_button(ui, self.tr(fr, en)).clicked() {
                    self.cam.set_standard_view(v);
                    ui.close_menu();
                }
            }
        });
        if menu_button(ui, self.tr("&Réinitialiser la vue", "&Reset view")).clicked() {
            self.cam.reset();
            ui.close_menu();
        }
        ui.separator();
        // Langue (chaque langue écrite dans sa propre langue, comme le C++).
        ui.menu_button(label_of(self.tr("&Langue", "&Language")), |ui| {
            for (l, name) in [
                (Lang::Fr, "&Français"),
                (Lang::En, "&English"),
                (Lang::De, "&Deutsch"),
                (Lang::Zh, "中文 (&C)"),
            ] {
                if ui.selectable_label(self.lang == l, label_of(name)).clicked() {
                    self.set_lang(l);
                    ui.close_menu();
                }
            }
        });
    }

    // ------------------------------------------------------------- rendu de la scène

    /// Panneau central 3D : interaction souris (`WndProc`) puis dessin logiciel
    /// (`DrawScene`) via `render::collect_prims` + `render::prims_to_shape`.
    fn render_view(&mut self, ui: &mut egui::Ui) {
        let rect = ui.max_rect();
        let response = ui.allocate_rect(rect, Sense::click_and_drag());
        let ppp = ui.ctx().pixels_per_point();
        self.view_size_px = (
            (rect.width() * ppp).max(0.0) as u32,
            (rect.height() * ppp).max(0.0) as u32,
        );

        // --- interaction souris (comme WndProc dans main_octree.cpp) ---
        if response.drag_started() {
            self.last_drag_delta = Vec2::ZERO;
        }
        if response.dragged() {
            let dd = response.drag_delta();
            // dx / dy en pixels device, comme GET_X_LPARAM dans l'original.
            let dx = (dd.x - self.last_drag_delta.x) * ppp;
            let dy = (dd.y - self.last_drag_delta.y) * ppp;
            self.last_drag_delta = dd;
            if response.dragged_by(egui::PointerButton::Primary) {
                // rotation : yaw -= dx * 0.01, pitch -= dy * 0.01
                self.cam.rotate(dx, dy);
            } else if response.dragged_by(egui::PointerButton::Secondary)
                || response.dragged_by(egui::PointerButton::Middle)
            {
                // translation dans le plan de l'écran
                self.cam.pan(dx, dy, rect.height() * ppp);
            }
        }
        if response.hovered() {
            let scroll = ui.ctx().input(|i| i.raw_scroll_delta.y);
            if scroll != 0.0 {
                // 120 points par cran, comme GET_WHEEL_DELTA_WPARAM / 120 dans l'original.
                self.cam.zoom(scroll / 120.0);
            }
        }

        // --- dessin ---
        let painter = ui.painter_at(rect);
        let cc = render::CLEAR_COLOR; // fond (0.08, 0.09, 0.12) = #14171f
        painter.rect_filled(
            rect,
            0.0,
            Color32::from_rgb(
                (cc[0] * 255.0 + 0.5) as u8,
                (cc[1] * 255.0 + 0.5) as u8,
                (cc[2] * 255.0 + 0.5) as u8,
            ),
        );
        let (w, h) = (rect.width(), rect.height());
        if w <= 0.0 || h <= 0.0 {
            return;
        }
        let bounds = self.scene_bounds();
        let line_width = 1.0 / ppp; // 1 pixel device, comme les lignes Direct3D
        let sl = scene_layers(
            &self.layers,
            self.transp_pct,
            self.show_quads,
            self.show_frames,
            self.show_grey,
            line_width,
        );
        let mut prims = render::collect_prims(&self.cam, bounds, w, h, &sl);
        // Aperçu des coupes / sections : dessiné après coup (second appel concaténé,
        // cf. doc de render::collect_prims).
        if !self.preview.is_empty() {
            let pv = scene_layers(
                &self.preview,
                self.transp_pct,
                self.show_quads,
                self.show_frames,
                self.show_grey,
                line_width,
            );
            prims.extend(render::collect_prims(&self.cam, bounds, w, h, &pv));
        }
        painter.add(render::prims_to_shape(&prims, rect.min));
    }

    // ------------------------------------------------------------- dialogues (fenêtres egui)

    fn show_dialogs(&mut self, ctx: &egui::Context) {
        self.show_import_dialog(ctx);
        self.show_calc_dialog(ctx);
        self.show_simp_dialog(ctx);
        self.show_cut_dialog(ctx);
        self.show_sec_dialog(ctx);
        self.show_transp_dialog(ctx);
        self.show_msg_dialog(ctx);
    }

    /// Dialogue d'import de nuage de points (`ImportDepthDialog`).
    fn show_import_dialog(&mut self, ctx: &egui::Context) {
        if self.import_dlg.is_none() {
            return;
        }
        let mut dlg = self.import_dlg.take().unwrap();
        let mut open = true;
        let mut action = DlgAction::None;
        let title = self.tr("Importer un nuage de points", "Import point cloud");
        egui::Window::new(title)
            .collapsible(false)
            .resizable(false)
            .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(&dlg.info);
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    let label = fmt_cpp(
                        self.tr("Profondeur de l'octree (1..%d) :", "Octree depth (1..%d):"),
                        &[(MAX_PROF as i32 - 1).to_string()],
                    );
                    ui.label(label);
                    ui.add(egui::TextEdit::singleline(&mut dlg.depth_str).desired_width(80.0));
                });
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui.button("OK").clicked() {
                        action = DlgAction::Accept;
                    }
                    if ui.button(label_of(self.tr("Annuler", "Cancel"))).clicked() {
                        action = DlgAction::Cancel;
                    }
                });
            });
        match action {
            DlgAction::Accept => {
                if !self.import_accept(&dlg) {
                    // Saisie invalide : le dialogue reste ouvert (comme le C++).
                    self.import_dlg = Some(dlg);
                }
            }
            _ => {} // Annuler / croix : rien n'est importé
        }
    }

    /// Dialogue « Cube optimal / Parallélépipède optimal » (`CalcDialog`).
    fn show_calc_dialog(&mut self, ctx: &egui::Context) {
        if self.calc_dlg.is_none() {
            return;
        }
        let mut dlg = self.calc_dlg.take().unwrap();
        let mut open = true;
        let mut action = DlgAction::None;
        let title = calc_title(self.lang, dlg.pave);
        egui::Window::new(title)
            .collapsible(false)
            .resizable(false)
            .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(label_of(self.tr("Octree :", "Octree:")));
                    let selected = if dlg.layer < self.layers.len() {
                        self.layer_text(dlg.layer)
                    } else {
                        String::new()
                    };
                    egui::ComboBox::from_id_salt("calc_layer")
                        .selected_text(selected)
                        .show_ui(ui, |ui| {
                            for i in 0..self.layers.len() {
                                if ui.selectable_label(dlg.layer == i, self.layer_text(i)).clicked()
                                {
                                    dlg.layer = i;
                                }
                            }
                        });
                });
                if dlg.pave {
                    ui.horizontal(|ui| {
                        ui.label(label_of(self.tr("Épaisseur ΔZ :", "Thickness ΔZ:")));
                        ui.add(egui::TextEdit::singleline(&mut dlg.dz_str).desired_width(120.0));
                    });
                    let l_auto = label_of(self.tr(
                        "Chercher la meilleure position en Z",
                        "Find the best Z position",
                    ));
                    ui.checkbox(&mut dlg.auto_z, l_auto);
                    ui.horizontal(|ui| {
                        // Centre Z saisissable seulement si la position est imposée
                        // (`CalcDlgSync`).
                        let l_zc = label_of(self.tr("Centre de la bande Z :", "Band centre Z:"));
                        ui.add_enabled(!dlg.auto_z, egui::Label::new(l_zc));
                        ui.add_enabled(
                            !dlg.auto_z,
                            egui::TextEdit::singleline(&mut dlg.zc_str).desired_width(120.0),
                        );
                    });
                }
                ui.add_space(4.0);
                let info = self.calc_info_text(dlg.layer);
                ui.label(info);
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui.button("OK").clicked() {
                        action = DlgAction::Accept;
                    }
                    if ui.button(label_of(self.tr("Annuler", "Cancel"))).clicked() {
                        action = DlgAction::Cancel;
                    }
                });
            });
        match action {
            DlgAction::Accept => {
                if !self.calc_accept(&dlg) {
                    // Saisie invalide : le dialogue reste ouvert.
                    self.calc_dlg = Some(dlg);
                }
            }
            DlgAction::None if open => self.calc_dlg = Some(dlg),
            _ => {} // Annuler / croix
        }
    }

    /// Dialogue « Simplification (domaines connexes) » (`SimpDialog`).
    fn show_simp_dialog(&mut self, ctx: &egui::Context) {
        if self.simp_dlg.is_none() {
            return;
        }
        let mut dlg = self.simp_dlg.take().unwrap();
        let mut open = true;
        let mut action = DlgAction::None;
        let title = self.tr(
            "Simplification (domaines connexes)",
            "Simplification (connected domains)",
        );
        egui::Window::new(title)
            .collapsible(false)
            .resizable(false)
            .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(label_of(self.tr("Octree :", "Octree:")));
                    let selected = if dlg.layer < self.layers.len() {
                        self.layer_text(dlg.layer)
                    } else {
                        String::new()
                    };
                    egui::ComboBox::from_id_salt("simp_layer")
                        .selected_text(selected)
                        .show_ui(ui, |ui| {
                            for i in 0..self.layers.len() {
                                if ui.selectable_label(dlg.layer == i, self.layer_text(i)).clicked()
                                {
                                    dlg.layer = i;
                                }
                            }
                        });
                });
                ui.horizontal(|ui| {
                    ui.label(label_of(self.tr(
                        "Effacer les cubes isolés de côté ≤ (cellules) :",
                        "Remove isolated cubes with side ≤ (cells):",
                    )));
                    ui.add(
                        egui::TextEdit::singleline(&mut dlg.max_cells_str).desired_width(80.0),
                    );
                });
                let l_per = label_of(self.tr(
                    "Créer un octree par domaine connexe",
                    "Create one octree per connected domain",
                ));
                ui.checkbox(&mut dlg.per_domain, l_per);
                let l_conn = label_of(self.tr(
                    "Connexité par les arêtes et les coins (26) - sinon par les faces (6)",
                    "Connect through edges and corners (26) - otherwise faces only (6)",
                ));
                ui.checkbox(&mut dlg.conn26, l_conn);
                let l_keep = label_of(self.tr(
                    "Conserver l'octree d'origine (masqué)",
                    "Keep the original octree (hidden)",
                ));
                ui.checkbox(&mut dlg.keep_source, l_keep);
                ui.add_space(4.0);
                let info = self.simp_info_text(&dlg);
                ui.label(info);
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui.button("OK").clicked() {
                        action = DlgAction::Accept;
                    }
                    if ui.button(label_of(self.tr("Annuler", "Cancel"))).clicked() {
                        action = DlgAction::Cancel;
                    }
                });
            });
        match action {
            DlgAction::Accept => {
                if !self.simp_accept(&dlg) {
                    self.simp_dlg = Some(dlg);
                }
            }
            DlgAction::None if open => self.simp_dlg = Some(dlg),
            _ => {}
        }
    }

    /// Dialogue « Coupes (X, Y, Z) » (`CutDialog`) : aperçu recalculé à chaque changement.
    fn show_cut_dialog(&mut self, ctx: &egui::Context) {
        if self.cut_dlg.is_none() {
            return;
        }
        let mut dlg = self.cut_dlg.take().unwrap();
        let mut open = true;
        let mut action = DlgAction::None;
        let title = self.tr("Coupes (X, Y, Z)", "Cross-sections (X, Y, Z)");
        egui::Window::new(title)
            .collapsible(false)
            .open(&mut open)
            .show(ctx, |ui| {
                let mut dirty = false;
                ui.label(label_of(self.tr("Octrees à couper :", "Octrees to cut:")));
                egui::ScrollArea::vertical()
                    .max_height(150.0)
                    .show(ui, |ui| {
                        for i in 0..self.layers.len() {
                            let mut chk = dlg.checked.get(i).copied().unwrap_or(false);
                            if ui.checkbox(&mut chk, self.layer_text(i)).changed() {
                                if i < dlg.checked.len() {
                                    dlg.checked[i] = chk;
                                }
                                dirty = true;
                            }
                        }
                    });
                for a in 0..3 {
                    ui.horizontal(|ui| {
                        let l_axis =
                            format!("{}{}", label_of(self.tr("Axe ", "Axis ")), AXIS_NAME[a]);
                        let mut on = dlg.on[a];
                        if ui.checkbox(&mut on, l_axis).changed() {
                            dlg.on[a] = on;
                            dirty = true;
                        }
                        let mut pct = dlg.pct[a];
                        if ui
                            .add_enabled(dlg.on[a], egui::Slider::new(&mut pct, 0..=100))
                            .changed()
                        {
                            dlg.pct[a] = pct;
                            dirty = true;
                        }
                        ui.label(&dlg.values[a]);
                    });
                }
                let l_hide = label_of(self.tr(
                    "Masquer les octrees coupés (sinon la coupe est cachée à l'intérieur)",
                    "Hide the cut octrees (otherwise the section is hidden inside)",
                ));
                let mut hide = dlg.hide;
                if ui.checkbox(&mut hide, l_hide).changed() {
                    dlg.hide = hide;
                    dirty = true;
                }
                ui.label(&dlg.info);
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui.button("OK").clicked() {
                        action = DlgAction::Accept;
                    }
                    if ui.button(label_of(self.tr("Annuler", "Cancel"))).clicked() {
                        action = DlgAction::Cancel;
                    }
                });
                if dirty {
                    // Curseur / case déplacé : coupe recalculée (`CutUpdate`).
                    let (values, info) = self.cut_update(&dlg);
                    dlg.values = values;
                    dlg.info = info;
                }
            });
        match action {
            DlgAction::Accept => self.cut_close(&dlg, true),
            DlgAction::Cancel => self.cut_close(&dlg, false),
            DlgAction::None if !open => self.cut_close(&dlg, false), // croix = Annuler
            DlgAction::None => self.cut_dlg = Some(dlg),
        }
    }

    /// Dialogue « Section (demi-espace) » (`SectionDialog`).
    fn show_sec_dialog(&mut self, ctx: &egui::Context) {
        if self.sec_dlg.is_none() {
            return;
        }
        let mut dlg = self.sec_dlg.take().unwrap();
        let mut open = true;
        let mut action = DlgAction::None;
        let title = self.tr("Sections (X, Y, Z)", "Half-spaces (X, Y, Z)");
        egui::Window::new(title)
            .collapsible(false)
            .open(&mut open)
            .show(ctx, |ui| {
                let mut dirty = false;
                ui.label(label_of(self.tr("Octrees à sectionner :", "Octrees to clip:")));
                egui::ScrollArea::vertical()
                    .max_height(150.0)
                    .show(ui, |ui| {
                        for i in 0..self.layers.len() {
                            let mut chk = dlg.checked.get(i).copied().unwrap_or(false);
                            if ui.checkbox(&mut chk, self.layer_text(i)).changed() {
                                if i < dlg.checked.len() {
                                    dlg.checked[i] = chk;
                                }
                                dirty = true;
                            }
                        }
                    });
                for a in 0..3 {
                    ui.horizontal(|ui| {
                        let l_axis =
                            format!("{}{}", label_of(self.tr("Axe ", "Axis ")), AXIS_NAME[a]);
                        let mut on = dlg.on[a];
                        if ui.checkbox(&mut on, l_axis).changed() {
                            dlg.on[a] = on;
                            dirty = true;
                        }
                        let l_plus = label_of(self.tr("côté +", "+ side"));
                        let mut plus = dlg.plus[a];
                        if ui
                            .add_enabled(dlg.on[a], egui::Checkbox::new(&mut plus, l_plus))
                            .changed()
                        {
                            dlg.plus[a] = plus;
                            dirty = true;
                        }
                        let mut pct = dlg.pct[a];
                        if ui
                            .add_enabled(dlg.on[a], egui::Slider::new(&mut pct, 0..=100))
                            .changed()
                        {
                            dlg.pct[a] = pct;
                            dirty = true;
                        }
                        ui.label(&dlg.values[a]);
                    });
                }
                let l_hide = label_of(self.tr(
                    "Masquer les octrees sectionnés (sinon la section est cachée à l'intérieur)",
                    "Hide the clipped octrees (otherwise the half-space is hidden inside)",
                ));
                let mut hide = dlg.hide;
                if ui.checkbox(&mut hide, l_hide).changed() {
                    dlg.hide = hide;
                    dirty = true;
                }
                ui.label(&dlg.info);
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui.button("OK").clicked() {
                        action = DlgAction::Accept;
                    }
                    if ui.button(label_of(self.tr("Annuler", "Cancel"))).clicked() {
                        action = DlgAction::Cancel;
                    }
                });
                if dirty {
                    let (values, info) = self.sec_update(&dlg);
                    dlg.values = values;
                    dlg.info = info;
                }
            });
        match action {
            DlgAction::Accept => self.sec_close(&dlg, true),
            DlgAction::Cancel => self.sec_close(&dlg, false),
            DlgAction::None if !open => self.sec_close(&dlg, false),
            DlgAction::None => self.sec_dlg = Some(dlg),
        }
    }

    /// Panneau « Niveau de transparence » (`TranspPanel`, non modal) : curseur commun +
    /// cases par octree, appliqués par « Appliquer » / « OK » (`ApplyTransp`).
    fn show_transp_dialog(&mut self, ctx: &egui::Context) {
        if !self.transp.open {
            return;
        }
        // Synchronise la liste des cases si des couches ont été ajoutées / retirées
        // pendant que le panneau est ouvert (`TranspFillList`).
        if self.transp.checked.len() != self.layers.len() {
            self.transp.checked = self.layers.iter().map(|l| l.transparent).collect();
        }
        let mut open = self.transp.open;
        let title = self.tr("Transparence", "Transparency");
        egui::Window::new(title)
            .collapsible(false)
            .open(&mut open)
            .show(ctx, |ui| {
                let label = fmt_cpp(
                    self.tr("Niveau de transparence : %d %%", "Transparency level: %d %%"),
                    &[self.transp.pct.to_string()],
                );
                ui.label(label);
                ui.add(egui::Slider::new(&mut self.transp.pct, 0..=100));
                ui.add_space(6.0);
                ui.label(label_of(self.tr("Octrees transparents :", "Transparent octrees:")));
                egui::ScrollArea::vertical()
                    .max_height(220.0)
                    .show(ui, |ui| {
                        for i in 0..self.layers.len() {
                            let mut chk = self.transp.checked.get(i).copied().unwrap_or(false);
                            if ui.checkbox(&mut chk, self.layer_text(i)).changed() {
                                if i < self.transp.checked.len() {
                                    self.transp.checked[i] = chk;
                                }
                            }
                        }
                    });
                ui.horizontal(|ui| {
                    if ui.button(label_of(self.tr("&Tous", "&All"))).clicked() {
                        for c in &mut self.transp.checked {
                            *c = true;
                        }
                    }
                    if ui.button(label_of(self.tr("Au&cun", "&None"))).clicked() {
                        for c in &mut self.transp.checked {
                            *c = false;
                        }
                    }
                });
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui.button(label_of(self.tr("&Appliquer", "&Apply"))).clicked() {
                        self.transp_apply();
                    }
                    if ui.button("OK").clicked() {
                        self.transp_apply();
                        self.transp.open = false;
                    }
                    if ui.button(label_of(self.tr("Annuler", "Cancel"))).clicked() {
                        self.transp.open = false; // ferme sans appliquer
                    }
                });
            });
        if !open {
            // Croix : ferme sans appliquer (WM_CLOSE -> DestroyWindow dans le C++).
            self.transp.open = false;
        }
    }

    /// Message modal (Error / MessageBox du C++).
    fn show_msg_dialog(&mut self, ctx: &egui::Context) {
        let Some((title, text)) = self.msg.clone() else {
            return;
        };
        let mut open = true;
        egui::Window::new(title)
            .collapsible(false)
            .resizable(false)
            .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(text);
                ui.add_space(8.0);
                if ui.button("OK").clicked() {
                    self.msg = None;
                }
            });
        if !open {
            self.msg = None;
        }
    }

    /// Texte d'une ligne de liste d'octrees : « i - nom » + « (masqué) » si caché
    /// (combo des dialogues et listes à cases du C++).
    fn layer_text(&self, i: usize) -> String {
        let l = &self.layers[i];
        format!(
            "{} - {}{}",
            i + 1,
            l.name,
            if l.visible {
                ""
            } else {
                self.tr("  (masqué)", "  (hidden)")
            }
        )
    }
}

// ----------------------------------------------------------------- eframe::App

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        // Raccourcis clavier (table d'accélérateurs du C++) : Ctrl+N / Ctrl+O,
        // Ctrl+1..6 = vues standard.
        ctx.input(|i| {
            if i.modifiers.ctrl && i.key_pressed(egui::Key::N) {
                self.add_demo();
            }
            if i.modifiers.ctrl && i.key_pressed(egui::Key::O) {
                self.do_open();
            }
            let keys = [
                egui::Key::Num1,
                egui::Key::Num2,
                egui::Key::Num3,
                egui::Key::Num4,
                egui::Key::Num5,
                egui::Key::Num6,
            ];
            for (v, k) in keys.iter().enumerate() {
                if i.modifiers.ctrl && i.key_pressed(*k) && v < math3d::VIEW_COUNT {
                    self.cam.set_standard_view(v);
                }
            }
        });

        egui::TopBottomPanel::top("menu_bar").show(ctx, |ui| {
            self.menu_bar(ui, ctx);
        });

        egui::CentralPanel::default()
            .frame(egui::Frame::none())
            .show(ctx, |ui| {
                self.render_view(ui);
            });

        self.show_dialogs(ctx);
        self.update_title(ctx);
    }
}

// ----------------------------------------------------------------- utilitaires

/// Construit les `render::SceneLayer` d'une liste de couches (options d'affichage
/// globales + opacité par couche via `transp_alpha`).
fn scene_layers<'a>(
    layers: &'a [Layer],
    transp_pct: i32,
    quads: bool,
    frames: bool,
    grey: bool,
    line_width: f32,
) -> Vec<SceneLayer<'a>> {
    layers
        .iter()
        .map(|l| SceneLayer {
            solid: Some(&l.solid),
            grey: Some(&l.grey),
            centre: [l.tree.centre.x, l.tree.centre.y, l.tree.centre.z],
            color: l.color,
            visible: l.visible,
            transparent: l.transparent,
            alpha: render::transp_alpha(transp_pct),
            show_quads: quads,
            show_frames: frames,
            show_grey: grey,
            line_width,
        })
        .collect()
}

/// Titre du dialogue de calcul (`CalcTitle`).
fn calc_title(lang: Lang, pave: bool) -> &'static str {
    if pave {
        i18n::tr(lang, "Parallélépipède optimal", "Optimal box")
    } else {
        i18n::tr(lang, "Cube optimal", "Optimal cube")
    }
}

/// Bouton de menu avec le libellé nettoyé des « & » et le raccourci affiché à droite
/// (suffixe « \tCtrl+... » du C++).
fn menu_button(ui: &mut egui::Ui, raw: &str) -> egui::Response {
    match shortcut_of(raw) {
        Some(sc) => ui.add(egui::Button::new(label_of(raw)).shortcut_text(sc)),
        None => ui.button(label_of(raw)),
    }
}

/// Libellé sans les « & » (raccourcis de menu Win32, sans objet sous egui).
fn label_of(raw: &str) -> String {
    raw.replace('&', "")
}

/// Raccourci affiché après un « \t » dans le texte C++ ("...\tCtrl+N").
fn shortcut_of(raw: &str) -> Option<&str> {
    raw.split_once('\t').map(|(_, s)| s)
}

/// `FileNameOf` : nom de fichier seul.
fn file_name_of(p: &Path) -> String {
    p.file_name()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| p.to_string_lossy().into_owned())
}

/// `ShortPath` : chemin compacté « abc...fin » (3 caractères au début, max_len - 6 à la fin).
fn short_path(p: &Path, max_len: usize) -> String {
    let s = p.to_string_lossy();
    let count = s.chars().count();
    if count <= max_len {
        return s.into_owned();
    }
    let front: String = s.chars().take(3).collect();
    let back: String = s.chars().skip(count - (max_len - 6)).collect();
    format!("{}...{}", front, back)
}

/// `EditFloat` du C++ : virgule ou point décimal, espaces admis, valeur finie requise.
fn parse_float(s: &str) -> Option<f32> {
    let s = s.trim().replace(',', ".");
    if s.is_empty() {
        return None;
    }
    s.parse::<f32>().ok().filter(|v| v.is_finite())
}

/// Formate un flottant comme le `%g` du C++ (6 chiffres significatifs, zéros superflus
/// supprimés, notation scientifique au-delà de 10^6 / en deçà de 10^-4).
fn fmt_g(v: f32) -> String {
    if v == 0.0 {
        return "0".to_string();
    }
    if !v.is_finite() {
        return format!("{}", v);
    }
    let exp = v.abs().log10().floor() as i32;
    if exp < -4 || exp >= 6 {
        let s = format!("{:.5e}", v); // ex. "1.23457e5" / "-1.23457e-5"
        let (mant, e) = s.split_once('e').unwrap_or((s.as_str(), "0"));
        let mant = mant.trim_end_matches('0').trim_end_matches('.');
        let ev: i32 = e.parse().unwrap_or(0);
        format!("{}e{}{:02}", mant, if ev < 0 { '-' } else { '+' }, ev.abs())
    } else {
        let dec = (5 - exp).max(0) as usize;
        let s = format!("{:.*}", dec, v);
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_string()
        } else {
            s
        }
    }
}

/// Remplace successivement les marqueurs de format C++ (`%d`, `%g`, `%ls`, `%llu`, `%zu`,
/// `%s`...) du texte traduit par les arguments ; `%%` donne un pourcentage littéral.
/// Permet d'utiliser tels quels les formats `Tr(fr, en)` du C++ (présents aussi dans les
/// traductions allemandes / chinoises de `i18n::TABLE`).
fn fmt_cpp(fmt: &str, args: &[String]) -> String {
    let b: Vec<char> = fmt.chars().collect();
    let mut out = String::with_capacity(fmt.len() + 16);
    let mut i = 0;
    let mut a = 0;
    while i < b.len() {
        if b[i] == '%' && i + 1 < b.len() {
            if b[i + 1] == '%' {
                out.push('%');
                i += 2;
                continue;
            }
            // Marqueur : %[flags][largeur][.précision][l | ll | z | h]conversion
            let mut j = i + 1;
            while j < b.len()
                && (b[j].is_ascii_digit()
                    || matches!(b[j], '.' | '-' | '+' | ' ' | '#' | 'l' | 'z' | 'h'))
            {
                j += 1;
            }
            if j < b.len() && b[j].is_ascii_alphabetic() {
                if a < args.len() {
                    out.push_str(&args[a]);
                    a += 1;
                }
                i = j + 1;
                continue;
            }
        }
        out.push(b[i]);
        i += 1;
    }
    out
}

fn settings_file() -> Option<PathBuf> {
    directories::ProjectDirs::from("", "", "OctreeViewerRust")
        .map(|d| d.config_dir().join("settings.txt"))
}

/// Installe une police système couvrant le chinois en fallback (la police par défaut
/// d'egui ne contient pas de glyphes CJK ; l'original Win32 utilisait la police système).
/// La première police candidate trouvée est ajoutée en fin de chaîne de fallback.
fn install_cjk_font(ctx: &egui::Context) {
    let candidates: &[&str] = &[
        #[cfg(windows)]
        "C:\\Windows\\Fonts\\msyh.ttc", // Microsoft YaHei
        #[cfg(windows)]
        "C:\\Windows\\Fonts\\simsun.ttc", // SimSun
        #[cfg(windows)]
        "C:\\Windows\\Fonts\\msjh.ttc", // Microsoft JhengHei
        #[cfg(target_os = "macos")]
        "/System/Library/Fonts/PingFang.ttc",
        #[cfg(target_os = "linux")]
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        #[cfg(target_os = "linux")]
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
    ];
    for path in candidates {
        if let Ok(bytes) = std::fs::read(path) {
            let mut fonts = egui::FontDefinitions::default();
            fonts
                .font_data
                .insert("cjk".to_string(), egui::FontData::from_owned(bytes));
            for family in [egui::FontFamily::Proportional, egui::FontFamily::Monospace] {
                if let Some(list) = fonts.families.get_mut(&family) {
                    list.push("cjk".to_string());
                }
            }
            ctx.set_fonts(fonts);
            return;
        }
    }
}

// ----------------------------------------------------------------- main

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1100.0, 750.0])
            .with_title("Octree Viewer"),
        ..Default::default()
    };
    eframe::run_native(
        "Octree Viewer",
        options,
        Box::new(|cc| Ok(Box::new(App::new(cc)))),
    )
}
