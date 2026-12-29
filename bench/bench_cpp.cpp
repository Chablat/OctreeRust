// bench_cpp.cpp — Benchmark du cœur C++ original (robot_octree + OctreeView +
// recherche_octree). Charge de travail STRICTEMENT identique au bench Rust
// (src/bin/bench.rs) :
// - LCG entier 32 bits identique (wrapping) : s = s * 1664525 + 1013904223 ;
// - coordonnées dyadiques exactes en f32 (multiplications par des puissances de 2,
//   soustractions exactes) : l'arbre produit est identique au bit près au Rust —
//   vérifiable via A_cells/A_nodes, E_cells/E_nodes et les bits de G1/G2 qui doivent
//   être égaux des deux côtés.
// Mesures : médiane de 3 passages ; mémoire pic via GetProcessMemoryInfo (psapi),
// même mesure que le bench Rust (windows-sys Win32_System_ProcessStatus).
// Compile : cl /EHsc /utf-8 /std:c++17 /O2 (voir build_bench_cpp.bat). Défaut x64 =
// SSE2 : pas de contraction FMA, opérations flottantes dans le même ordre qu'en Rust.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <chrono>
#include <vector>
#include <algorithm>
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX // sinon les macros min/max de windows.h cassent std::min/std::max
#include <windows.h>
#include <psapi.h>
#pragma comment(lib, "psapi.lib")
#include "robot_octree.h"
#include "OctreeView.h"
#include "recherche_octree.h"

static double now_ms() {
    using namespace std::chrono;
    static const auto t0 = steady_clock::now();
    return duration<double, std::milli>(steady_clock::now() - t0).count();
}

static uint32_t fbits(float f) {
    uint32_t u;
    memcpy(&u, &f, 4);
    return u;
}

static double median3(double a, double b, double c) {
    return std::max(std::min(a, b), std::min(std::max(a, b), c));
}

// Arbre A : 1 000 000 de points (700 000 sur les 6 faces du cube [-1,1]^3,
// 300 000 uniformes dans [-0,5,0,5[^3), racine 4^3 centrée en 0, profondeur 10.
// Même LCG et mêmes opérations flottantes qu'en Rust -> arbre identique au bit près.
static arbre_octree* build_tree_a_bench() {
    arbre_octree* t = new arbre_octree(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 10);
    uint32_t s = 12345u;
    for (int i = 0; i < 700000; ++i) {
        s = s * 1664525u + 1013904223u;
        uint32_t face = s % 6u;
        s = s * 1664525u + 1013904223u;
        float u = (float)(s >> 8) * (1.0f / 16777216.0f);
        s = s * 1664525u + 1013904223u;
        float v = (float)(s >> 8) * (1.0f / 16777216.0f);
        float x, y, z;
        switch (face) {
        case 0:  x = 2.0f * u - 1.0f; y = 2.0f * v - 1.0f; z = 1.0f;  break;
        case 1:  x = 2.0f * u - 1.0f; y = 2.0f * v - 1.0f; z = -1.0f; break;
        case 2:  x = 2.0f * u - 1.0f; y = 1.0f;  z = 2.0f * v - 1.0f; break;
        case 3:  x = 2.0f * u - 1.0f; y = -1.0f; z = 2.0f * v - 1.0f; break;
        case 4:  x = 1.0f;  y = 2.0f * u - 1.0f; z = 2.0f * v - 1.0f; break;
        default: x = -1.0f; y = 2.0f * u - 1.0f; z = 2.0f * v - 1.0f; break;
        }
        t->nouveau_noeud(point{x, y, z});
    }
    for (int i = 0; i < 300000; ++i) {
        s = s * 1664525u + 1013904223u;
        float x = (float)(s >> 8) * (1.0f / 16777216.0f) - 0.5f;
        s = s * 1664525u + 1013904223u;
        float y = (float)(s >> 8) * (1.0f / 16777216.0f) - 0.5f;
        s = s * 1664525u + 1013904223u;
        float z = (float)(s >> 8) * (1.0f / 16777216.0f) - 0.5f;
        t->nouveau_noeud(point{x, y, z});
    }
    return t;
}

int main() {
    // ---- Charge A : insertion de 1 000 000 de points, profondeur 10 (médiane de 3) ----
    double ta[3];
    arbre_octree* t = nullptr;
    for (int pass = 0; pass < 3; ++pass) {
        delete t;
        double t0 = now_ms();
        t = build_tree_a_bench();
        ta[pass] = now_ms() - t0;
    }
    size_t cells = 0, nodes = 0;
    ov::Stats(t->arbre, cells, nodes);
    printf("A_insert_ms=%.1f A_cells=%zu A_nodes=%zu\n",
           median3(ta[0], ta[1], ta[2]), cells, nodes);
    fflush(stdout);

    // ---- Charge C : géométrie build_geometry profondeur 8 sur l'arbre A ----
    const float color[3] = {0.95f, 0.35f, 0.30f};
    double tc[3];
    ov::Geometry G;
    for (int pass = 0; pass < 3; ++pass) {
        double t0 = now_ms();
        ov::Geometry Gtmp;
        ov::BuildGeometry(*t, 8, color, Gtmp);
        tc[pass] = now_ms() - t0;
        if (pass == 2) G = std::move(Gtmp);
    }
    printf("C_geo_ms=%.1f C_solid=%zu C_grey=%zu\n",
           median3(tc[0], tc[1], tc[2]), G.solid.size(), G.grey.size());
    fflush(stdout);

    // ---- Charge E : sauvegarde .oct + rechargement de l'arbre A (médiane de 3) ----
    // La 1re lecture d'un fichier qu'on vient d'écrire paie un penalty Windows ;
    // la médiane de 3 passages retient les lectures « à chaud » (cas réel).
    arbre_octree like(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, MAX_PROF);
    double ts[3], tl[3];
    size_t ecells = 0, enodes = 0;
    for (int pass = 0; pass < 3; ++pass) {
        double t0 = now_ms();
        ov::Save(*t, L"bench_a_cpp.oct");
        ts[pass] = now_ms() - t0;
        double t1 = now_ms();
        ov::Tree t2 = ov::Load(L"bench_a_cpp.oct", like);
        tl[pass] = now_ms() - t1;
        if (pass == 2 && t2) ov::Stats(t2->arbre, ecells, enodes);
    }
    printf("E_save_ms=%.1f E_load_ms=%.1f E_cells=%zu E_nodes=%zu\n",
           median3(ts[0], ts[1], ts[2]), median3(tl[0], tl[1], tl[2]), ecells, enodes);
    fflush(stdout);

    // ---- Charge F : export STL de la géométrie A ----
    double tf[3];
    size_t nbTri = 0;
    std::vector<const ov::Geometry*> layers{&G};
    for (int pass = 0; pass < 3; ++pass) {
        double t0 = now_ms();
        bool ok = ov::WriteSTL(L"bench_a_cpp.stl", layers, &nbTri);
        tf[pass] = now_ms() - t0;
        (void)ok;
    }
    printf("F_stl_ms=%.1f F_triangles=%zu\n", median3(tf[0], tf[1], tf[2]), nbTri);
    fflush(stdout);

    // ---- Charge G1 : plus_grand_cube_noir sur l'arbre A (grille niveau min(10, 8) = 8) ----
    double tg1[3];
    point g1c = {0.0f, 0.0f, 0.0f};
    float g1cote = 0.0f;
    int g1ok = 0;
    for (int pass = 0; pass < 3; ++pass) {
        point c = {0.0f, 0.0f, 0.0f};
        float cote = 0.0f;
        double t0 = now_ms();
        int ok = plus_grand_cube_noir(t, &c, &cote);
        tg1[pass] = now_ms() - t0;
        if (pass == 2) { g1c = c; g1cote = cote; g1ok = ok; }
    }
    printf("G1_cube_ms=%.1f G1_ok=%d G1_centre=%08x,%08x,%08x G1_cote=%08x\n",
           median3(tg1[0], tg1[1], tg1[2]), g1ok,
           fbits(g1c.x), fbits(g1c.y), fbits(g1c.z), fbits(g1cote));
    fflush(stdout);

    // ---- Charge G2 : plus_grand_cube_noir sur un arbre « boîte » [-1,1]^3 pleine ----
    // (construction de l'arbre hors mesure ; seule la recherche est chronométrée)
    double tg2[3];
    point g2c = {0.0f, 0.0f, 0.0f};
    float g2cote = 0.0f;
    int g2ok = 0;
    for (int pass = 0; pass < 3; ++pass) {
        arbre_octree tb(0.0f, 0.0f, 0.0f, 4.0f, 4.0f, 4.0f, 6);
        tb.ajouter_boite(point{-1.0f, -1.0f, -1.0f}, point{1.0f, 1.0f, 1.0f});
        point c = {0.0f, 0.0f, 0.0f};
        float cote = 0.0f;
        double t0 = now_ms();
        int ok = plus_grand_cube_noir(&tb, &c, &cote);
        tg2[pass] = now_ms() - t0;
        if (pass == 2) { g2c = c; g2cote = cote; g2ok = ok; }
    }
    printf("G2_cube_ms=%.1f G2_ok=%d G2_centre=%08x,%08x,%08x G2_cote=%08x\n",
           median3(tg2[0], tg2[1], tg2[2]), g2ok,
           fbits(g2c.x), fbits(g2c.y), fbits(g2c.z), fbits(g2cote));
    fflush(stdout);

    // ---- Charge B : démo MakeDemo(1.0) — RNG propre à chaque implémentation ----
    // (mt19937 + distributions MSVC côté C++, StdRng côté Rust : les arbres diffèrent,
    // différence documentée ; le coût du RNG est inclus dans la mesure).
    double tbd[3];
    size_t bcells = 0, bnodes = 0;
    for (int pass = 0; pass < 3; ++pass) {
        double t0 = now_ms();
        ov::Tree td = ov::MakeDemo(1.0f);
        tbd[pass] = now_ms() - t0;
        if (pass == 2) ov::Stats(td->arbre, bcells, bnodes);
    }
    printf("B_demo_ms=%.1f B_cells=%zu B_nodes=%zu\n",
           median3(tbd[0], tbd[1], tbd[2]), bcells, bnodes);
    fflush(stdout);

    // Mémoire du processus : même mesure que le bench Rust (GetProcessMemoryInfo).
    {
        PROCESS_MEMORY_COUNTERS pmc;
        pmc.cb = sizeof(pmc);
        if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, pmc.cb)) {
            printf("mem_peak_workingset_mb=%.1f mem_workingset_mb=%.1f mem_peak_commit_mb=%.1f\n",
                   pmc.PeakWorkingSetSize / 1048576.0,
                   pmc.WorkingSetSize / 1048576.0,
                   pmc.PeakPagefileUsage / 1048576.0);
        }
    }
    delete t;
    printf("done\n");
    fflush(stdout);
    return 0;
}
