//! Octree Viewer — port Rust d'OctreeViewer (D. Chablat, LS2N).
//!
//! Modules :
//! - [`octree`] : cœur algorithmique (port de `robot_octree.h/.cpp`) ;
//! - [`view`] : géométrie, format de fichier NBG (.oct), import de points, démo,
//!   exports SVG/STL (port de `OctreeView.h`) ;
//! - [`recherche`] : plus grand cube / parallélépipède noir (port de
//!   `recherche_octree.h/.cpp`) ;
//! - [`domains`] : domaines connexes, simplification, coupes / sections
//!   (algorithmes de `main_octree.cpp`) ;
//! - [`math3d`] : matrices 4x4 convention DirectXMath (caméra, points de vue) ;
//! - [`render`] : projection 3D -> écran, primitives triées, rasterisation logicielle ;
//! - [`i18n`] : textes français / anglais / allemand / chinois (table de
//!   `main_octree.cpp` + `Traductions.h`, générée).

pub mod domains;
pub mod i18n;
pub mod math3d;
pub mod octree;
pub mod render;
pub mod recherche;
pub mod view;
