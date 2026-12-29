//! Textes de l'interface (français / anglais / allemand / chinois).
//!
//! Fichier GÉNÉRÉ par `tools/gen_i18n.py` depuis les sources C++ d'OctreeViewer :
//! - les appels `Tr(L"fr", L"en")` de `src/main_octree.cpp` (paires FR/EN, voir [`TR_PAIRS`]) ;
//! - la table `tr::kTable` de `inc/Traductions.h` (allemand / chinois, voir [`TABLE`]).
//! Ne pas éditer à la main : modifier les sources C++ puis relancer `py tools/gen_i18n.py`.
//!
//! Port de la gestion des langues d'OctreeViewer (D. Chablat, LS2N) :
//! - [`Lang`] reprend l'ordre de `g_lang` du C++ (0 = FR, 1 = EN, 2 = DE, 3 = ZH) ;
//! - [`tr`] est le port de `Tr(fr, en)` : le français et l'anglais sont pris directement
//!   dans les arguments, l'allemand et le chinois sont cherchés dans [`TABLE`] avec le
//!   texte anglais comme clé, avec repli sur l'anglais si absent (comme `tr::Lookup`) ;
//! - [`detect_windows_lang`] est le port de la détection de langue de `LoadLanguage`
//!   (`GetUserDefaultUILanguage`), utilisée au premier lancement.
//!
//! Différences assumées avec le C++ :
//! - la persistance du choix de langue (registre `HKCU\Software\OctreeViewer` en C++) est
//!   confiée à `main.rs` (fichier `settings.txt`) : ce module ne lit ni n'écrit de configuration ;
//! - `SetLanguage` (reconstruction des menus à chaud) et les IDs de menu `ID_LANG_*` restent
//!   dans `main.rs` ;
//! - les textes sont des `&str` UTF-8 au lieu de `const wchar_t*` ; les échappements `\uXXXX`
//!   des sources C++ sont décodés en vraie unicode à la génération ;
//! - la recherche dans la table se fait par dichotomie sur un tableau trié par clé anglaise,
//!   au lieu d'une `std::unordered_map`.
//!
//! Les marqueurs de format `%d`, `%ls`, `%zu`, `%g`... sont conservés tels quels : le
//! formatage est assuré côté appelant avec les macros Rust (`format!`). Les `&` (raccourcis
//! de menu Win32) et les suffixes `\t` (raccourcis affichés) sont également conservés.

/// Langue de l'interface (mêmes valeurs que `g_lang` du C++ : 0 = FR, 1 = EN, 2 = DE, 3 = ZH).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Lang {
    Fr = 0,
    En = 1,
    De = 2,
    Zh = 3,
}

/// Nombre de langues (même valeur que `kLangCount` du C++).
pub const LANG_COUNT: usize = 4;

/// Entrée de la table des traductions : texte anglais (clé), allemand, chinois.
#[derive(Clone, Copy, Debug)]
pub struct Entry {
    /// Texte anglais, identique au 2e argument de `Tr(fr, en)` : clé de recherche.
    pub en: &'static str,
    /// Traduction allemande.
    pub de: &'static str,
    /// Traduction chinoise (simplifiée).
    pub zh: &'static str,
}


/// Table des traductions allemandes / chinoises, générée depuis `inc/Traductions.h`
/// (133 entrées), triée par clé anglaise pour la recherche dichotomique de [`lookup`].
/// Un texte anglais absent de cette table est affiché tel quel (repli anglais, comme le C++).
pub static TABLE: &[Entry] = &[
    Entry { en: "\n\nThe original octree is kept (hidden).", de: "\n\nDer ursprüngliche Octree bleibt erhalten (ausgeblendet).", zh: "\n\n原八叉树已保留（隐藏）。" },
    Entry { en: "\n\nThe result is added to the octree list (in yellow); the original octree is made transparent.", de: "\n\nDas Ergebnis wird der Octree-Liste hinzugefügt (gelb); der ursprüngliche Octree wird transparent dargestellt.", zh: "\n\n结果已添加到八叉树列表（黄色）；原八叉树已设为透明。" },
    Entry { en: "\n\nTree deeper than the search grid: the result is guaranteed inside, but may be slightly sub-optimal.", de: "\n\nBaum tiefer als das Suchraster: Das Ergebnis liegt sicher innerhalb, ist aber eventuell nicht ganz optimal.", zh: "\n\n八叉树深度超过计算网格：结果保证位于内部，但可能略非最优。" },
    Entry { en: "\n(too many domains: the smallest ones are grouped in one octree)", de: "\n(zu viele Bereiche: Die kleinsten sind in einem Octree zusammengefasst)", zh: "\n（连通域过多：最小的若干个合并为一个八叉树）" },
    Entry { en: "\nTree deeper than the grid: the result is guaranteed inside, but may be slightly sub-optimal.", de: "\nBaum tiefer als das Raster: Das Ergebnis liegt sicher innerhalb, ist aber eventuell nicht ganz optimal.", zh: "\n八叉树深度超过计算网格：结果保证位于内部，但可能略非最优。" },
    Entry { en: "  (hidden)", de: "  (ausgeblendet)", zh: "  (已隐藏)" },
    Entry { en: "  [level ", de: "  [Ebene ", zh: "  [层级 " },
    Entry { en: " - domain ", de: " - Bereich ", zh: " - 连通域 " },
    Entry { en: " - other domains (", de: " - weitere Bereiche (", zh: " - 其他连通域 (" },
    Entry { en: " - simplified", de: " - vereinfacht", zh: " - 已简化" },
    Entry { en: "%zu connected domain(s), all made of a single small cube: nothing was changed.", de: "%zu zusammenhängende(r) Bereich(e), alle aus einem einzigen kleinen Würfel: Es wurde nichts geändert.", zh: "%zu 个连通域，均只含一个小立方体：未做任何修改。" },
    Entry { en: "&Add demo\tCtrl+N", de: "&Demo hinzufügen\tCtrl+N", zh: "添加示例(&A)\tCtrl+N" },
    Entry { en: "&All", de: "&Alle", zh: "全选(&A)" },
    Entry { en: "&Apply", de: "&Übernehmen", zh: "应用(&A)" },
    Entry { en: "&Bottom\tCtrl+6", de: "&Unten\tCtrl+6", zh: "仰视图(&B)\tCtrl+6" },
    Entry { en: "&Clear all octrees", de: "Alle Octrees &löschen", zh: "清除所有八叉树(&C)" },
    Entry { en: "&Clear list", de: "Liste &leeren", zh: "清空列表(&C)" },
    Entry { en: "&Compute", de: "&Berechnung", zh: "计算(&C)" },
    Entry { en: "&Cross-sections (X, Y, Z)...", de: "&Schnitte (X, Y, Z)...", zh: "剖面（X, Y, Z）(&C)..." },
    Entry { en: "&Delete this octree", de: "Diesen Octree &löschen", zh: "删除此八叉树(&D)" },
    Entry { en: "&File", de: "&Datei", zh: "文件(&F)" },
    Entry { en: "&Front\tCtrl+1", de: "&Vorne\tCtrl+1", zh: "前视图(&F)\tCtrl+1" },
    Entry { en: "&Half-space (clip)...", de: "&Halbraum (Clip)...", zh: "半空间(裁剪)(&H)..." },
    Entry { en: "&Image (PNG, JPEG, BMP)...", de: "&Bild (PNG, JPEG, BMP)...", zh: "图像 (PNG, JPEG, BMP)(&I)..." },
    Entry { en: "&Import point cloud (.xyz)...", de: "Punktwolke &importieren (.xyz)...", zh: "导入点云 (.xyz)(&I)..." },
    Entry { en: "&Language", de: "&Sprache", zh: "语言(&L)" },
    Entry { en: "&Left\tCtrl+4", de: "&Links\tCtrl+4", zh: "左视图(&L)\tCtrl+4" },
    Entry { en: "&None", de: "&Keine", zh: "全不选(&N)" },
    Entry { en: "&Open octrees...\tCtrl+O", de: "Octrees ö&ffnen...\tCtrl+O", zh: "打开八叉树(&O)...\tCtrl+O" },
    Entry { en: "&Parallel projection", de: "&Parallelprojektion", zh: "平行投影(&P)" },
    Entry { en: "&Quit", de: "&Beenden", zh: "退出(&Q)" },
    Entry { en: "&Recent files", de: "&Zuletzt verwendete Dateien", zh: "最近的文件(&R)" },
    Entry { en: "&Reset view", de: "Ansicht &zurücksetzen", zh: "重置视图(&R)" },
    Entry { en: "&Right\tCtrl+3", de: "&Rechts\tCtrl+3", zh: "右视图(&R)\tCtrl+3" },
    Entry { en: "&Save as...", de: "&Speichern unter...", zh: "另存为(&S)..." },
    Entry { en: "&Show", de: "&Anzeigen", zh: "显示(&S)" },
    Entry { en: "&Simplification (connected domains)...", de: "&Vereinfachung (zusammenhängende Bereiche)...", zh: "简化（连通域）(&S)..." },
    Entry { en: "&Top\tCtrl+5", de: "&Oben\tCtrl+5", zh: "俯视图(&T)\tCtrl+5" },
    Entry { en: "&Vector (SVG)...", de: "&Vektorgrafik (SVG)...", zh: "矢量图 (SVG)(&V)..." },
    Entry { en: "&View", de: "&Ansicht", zh: "视图(&V)" },
    Entry { en: "(empty)", de: "(leer)", zh: "(空)" },
    Entry { en: "(no octree loaded)", de: "(kein Octree geladen)", zh: "(未加载八叉树)" },
    Entry { en: "+ side", de: "+ Seite", zh: "+ 侧" },
    Entry { en: "3D model (&STL)...", de: "3D-Modell (&STL)...", zh: "三维模型 (STL)(&S)..." },
    Entry { en: "All files (*.*)", de: "Alle Dateien (*.*)", zh: "所有文件 (*.*)" },
    Entry { en: "Axis ", de: "Achse ", zh: "轴 " },
    Entry { en: "BMP image (*.bmp)", de: "BMP-Bild (*.bmp)", zh: "BMP 图像 (*.bmp)" },
    Entry { en: "Bac&k\tCtrl+2", de: "&Hinten\tCtrl+2", zh: "后视图(&K)\tCtrl+2" },
    Entry { en: "Band centre Z:", de: "Bandmitte Z:", zh: "Z 区间中心：" },
    Entry { en: "Cancel", de: "Abbrechen", zh: "取消" },
    Entry { en: "Change &color...", de: "&Farbe ändern...", zh: "更改颜色(&C)..." },
    Entry { en: "Choose an octree.", de: "Wählen Sie einen Octree.", zh: "请选择一个八叉树。" },
    Entry { en: "Connect through edges and corners (26) - otherwise faces only (6)", de: "Verbindung über Kanten und Ecken (26) - sonst nur über Flächen (6)", zh: "通过棱和角连通（26）- 否则仅通过面（6）" },
    Entry { en: "Create one octree per connected domain", de: "Einen Octree pro zusammenhängendem Bereich erstellen", zh: "每个连通域生成一个八叉树" },
    Entry { en: "Cross-sections (X, Y, Z)", de: "Schnitte (X, Y, Z)", zh: "剖面（X, Y, Z）" },
    Entry { en: "Depth %d: finest cell %g x %g x %g.\n%zu full cells (leaves).\nIsolated cubes removed: side ≤ %g.", de: "Tiefe %d: feinste Zelle %g x %g x %g.\n%zu volle Zellen (Blätter).\nEntfernte isolierte Würfel: Kante ≤ %g.", zh: "深度 %d：最小单元 %g x %g x %g。\n%zu 个实心单元（叶节点）。\n删除的孤立立方体：边长 ≤ %g。" },
    Entry { en: "Depth must be an integer between 1 and %d.", de: "Die Tiefe muss eine ganze Zahl zwischen 1 und %d sein.", zh: "深度必须是 1 到 %d 之间的整数。" },
    Entry { en: "Display &depth", de: "Anzeige&tiefe", zh: "显示深度(&D)" },
    Entry { en: "E&xport", de: "E&xportieren", zh: "导出(&X)" },
    Entry { en: "File not found: ", de: "Datei nicht gefunden: ", zh: "找不到文件：" },
    Entry { en: "File: %ls\n%llu points read\nBounding box: centre (%g ; %g ; %g), side %g  (%g x %g x %g)\nSuggested depth: %d  (cell side %g)", de: "Datei: %ls\n%llu Punkte gelesen\nUmgebende Box: Zentrum (%g ; %g ; %g), Kante %g  (%g x %g x %g)\nVorgeschlagene Tiefe: %d  (Zellkante %g)", zh: "文件：%ls\n已读取 %llu 个点\n包围盒：中心 (%g ; %g ; %g)，边长 %g  (%g x %g x %g)\n建议深度：%d（单元边长 %g）" },
    Entry { en: "Find the best Z position", de: "Beste Z-Position suchen", zh: "自动寻找最佳 Z 位置" },
    Entry { en: "Half-space ", de: "Halbraum ", zh: "半空间 " },
    Entry { en: "Half-spaces", de: "Halbräume", zh: "半空间" },
    Entry { en: "Hide the clipped octrees (otherwise the half-space is hidden inside)", de: "Beschnittene Octrees ausblenden (sonst ist der Halbraum innen verdeckt)", zh: "隐藏被裁剪的八叉树（否则半空间被遮挡）" },
    Entry { en: "Hide the cut octrees (otherwise the section is hidden inside)", de: "Geschnittene Octrees ausblenden (sonst ist der Schnitt im Inneren verdeckt)", zh: "隐藏被剖切的八叉树（否则剖面被遮挡在内部）" },
    Entry { en: "Image &resolution", de: "Bild&auflösung", zh: "图像分辨率(&R)" },
    Entry { en: "Image export failed (too large? try a lower resolution).", de: "Bildexport fehlgeschlagen (zu groß? Versuchen Sie eine niedrigere Auflösung).", zh: "图像导出失败（尺寸过大？请尝试较低的分辨率）。" },
    Entry { en: "Import point cloud", de: "Punktwolke importieren", zh: "导入点云" },
    Entry { en: "Invalid Z centre.", de: "Ungültiger Z-Mittelpunkt.", zh: "Z 中心无效。" },
    Entry { en: "Invalid or unreadable octree file.", de: "Ungültige oder unlesbare Octree-Datei.", zh: "八叉树文件无效或无法读取。" },
    Entry { en: "JPEG image (*.jpg)", de: "JPEG-Bild (*.jpg)", zh: "JPEG 图像 (*.jpg)" },
    Entry { en: "Keep the original octree (hidden)", de: "Ursprünglichen Octree behalten (ausgeblendet)", zh: "保留原八叉树（隐藏）" },
    Entry { en: "Level", de: "Ebene", zh: "层级" },
    Entry { en: "Maximum number of octrees reached.", de: "Maximale Anzahl von Octrees erreicht.", zh: "已达到八叉树数量上限。" },
    Entry { en: "No box of this thickness fits inside the octree.", de: "Kein Quader dieser Dicke passt in den Octree.", zh: "八叉树内放不下该厚度的长方体。" },
    Entry { en: "No cube found (empty octree?).", de: "Kein Würfel gefunden (leerer Octree?).", zh: "未找到立方体（八叉树为空？）。" },
    Entry { en: "No octree loaded.", de: "Kein Octree geladen.", zh: "未加载八叉树。" },
    Entry { en: "No octree to export.", de: "Kein Octree zum Exportieren.", zh: "没有可导出的八叉树。" },
    Entry { en: "No visible octree to export.", de: "Kein sichtbarer Octree zum Exportieren.", zh: "没有可导出的可见八叉树。" },
    Entry { en: "Octree depth (1..%d):", de: "Octree-Tiefe (1..%d):", zh: "八叉树深度 (1..%d)：" },
    Entry { en: "Octree files (*.oct)", de: "Octree-Dateien (*.oct)", zh: "八叉树文件 (*.oct)" },
    Entry { en: "Octree too deep for simplification.", de: "Octree zu tief für die Vereinfachung.", zh: "八叉树太深，无法简化。" },
    Entry { en: "Octree:", de: "Octree:", zh: "八叉树：" },
    Entry { en: "Octree: %ls\n\nConnected domains (%d-connectivity): %zu\nIsolated cubes removed (side ≤ %d cell(s)): %zu\nDomains kept: %zu\nOctrees created: %zu%ls%ls", de: "Octree: %ls\n\nZusammenhängende Bereiche (%d-Nachbarschaft): %zu\nEntfernte isolierte Würfel (Kante ≤ %d Zelle(n)): %zu\nBehaltene Bereiche: %zu\nErstellte Octrees: %zu%ls%ls", zh: "八叉树：%ls\n\n连通域（%d 连通）：%zu\n删除的孤立立方体（边长 ≤ %d 个单元）：%zu\n保留的连通域：%zu\n生成的八叉树：%zu%ls%ls" },
    Entry { en: "Octree: %ls\n\nLargest box with a square (x, y) base and thickness ΔZ = %g:\n   centre: (%g ; %g ; %g)\n   base: %g x %g   (%d x %d cells)\n   z: from %g to %g   (%ls)\n   volume: %g\n\nSearch grid: level %d.%ls", de: "Octree: %ls\n\nGrößter Quader mit quadratischer (x, y)-Grundfläche und Dicke ΔZ = %g:\n   Mittelpunkt: (%g ; %g ; %g)\n   Grundfläche: %g x %g   (%d x %d Zellen)\n   z: von %g bis %g   (%ls)\n   Volumen: %g\n\nSuchraster: Ebene %d.%ls", zh: "八叉树：%ls\n\n底面为正方形 (x, y)、厚度 ΔZ = %g 的最大长方体：\n   中心：(%g ; %g ; %g)\n   底面：%g x %g   （%d x %d 个单元）\n   z：从 %g 到 %g   （%ls）\n   体积：%g\n\n计算网格：层级 %d。%ls" },
    Entry { en: "Octree: %ls\n\nLargest cube inside the octree:\n   centre: (%g ; %g ; %g)\n   side: %g   (%d cells)\n   volume: %g\n\nSearch grid: level %d.%ls", de: "Octree: %ls\n\nGrößter Würfel im Octree:\n   Mittelpunkt: (%g ; %g ; %g)\n   Kantenlänge: %g   (%d Zellen)\n   Volumen: %g\n\nSuchraster: Ebene %d.%ls", zh: "八叉树：%ls\n\n八叉树内最大的立方体：\n   中心：(%g ; %g ; %g)\n   边长：%g   （%d 个单元）\n   体积：%g\n\n计算网格：层级 %d。%ls" },
    Entry { en: "Octrees to clip:", de: "Octrees zum Clippen:", zh: "要裁剪的八叉树：" },
    Entry { en: "Octrees to cut:", de: "Zu schneidende Octrees:", zh: "要剖切的八叉树：" },
    Entry { en: "One or more octree files are invalid or unreadable.", de: "Eine oder mehrere Octree-Dateien sind ungültig oder unlesbar.", zh: "一个或多个八叉树文件无效或无法读取。" },
    Entry { en: "Optimal &box (ΔZ)...", de: "Optimaler &Quader (ΔZ)...", zh: "最优长方体 (ΔZ)(&B)..." },
    Entry { en: "Optimal &cube...", de: "Optimaler &Würfel...", zh: "最优立方体(&C)..." },
    Entry { en: "Optimal box", de: "Optimaler Quader", zh: "最优长方体" },
    Entry { en: "Optimal cube", de: "Optimaler Würfel", zh: "最优立方体" },
    Entry { en: "Out of memory: operation cancelled.", de: "Nicht genügend Arbeitsspeicher: Vorgang abgebrochen.", zh: "内存不足：操作已取消。" },
    Entry { en: "PNG image (*.png)", de: "PNG-Bild (*.png)", zh: "PNG 图像 (*.png)" },
    Entry { en: "Point cloud (*.xyz;*.txt)", de: "Punktwolke (*.xyz;*.txt)", zh: "点云 (*.xyz;*.txt)" },
    Entry { en: "Preview: %zu half-space(s), %zu cell(s).\nOK inserts the result into the octree list, Cancel inserts nothing.", de: "Vorschau: %zu Halbräume, %zu Zellen.\nOK fügt das Ergebnis in die Octree-Liste ein, Abbrechen fügt nichts ein.", zh: "预览：%zu 个半空间，%zu 个单元。\n确定将结果插入八叉树列表，取消不插入。" },
    Entry { en: "Preview: %zu section(s), %zu cell(s). Thickness = smallest elementary cube.\nOK inserts the result into the octree list, Cancel inserts nothing.", de: "Vorschau: %zu Schnitt(e), %zu Zelle(n). Dicke = kleinster Elementarwürfel.\nOK fügt das Ergebnis in die Octree-Liste ein, Abbrechen fügt nichts ein.", zh: "预览：%zu 个剖面，%zu 个单元。厚度 = 最小基本立方体。\n“确定”将结果加入八叉树列表，“取消”不加入任何内容。" },
    Entry { en: "Remove isolated cubes with side ≤ (cells):", de: "Isolierte Würfel löschen, Kante ≤ (Zellen):", zh: "删除边长 ≤（单元数）的孤立立方体：" },
    Entry { en: "STL 3D model (*.stl)", de: "STL-3D-Modell (*.stl)", zh: "STL 三维模型 (*.stl)" },
    Entry { en: "STL export failed (no full cell?).", de: "STL-Export fehlgeschlagen (keine volle Zelle?).", zh: "STL 导出失败（无实心单元？）。" },
    Entry { en: "SVG export failed.", de: "SVG-Export fehlgeschlagen.", zh: "SVG 导出失败。" },
    Entry { en: "SVG vector drawing (*.svg)", de: "SVG-Vektorgrafik (*.svg)", zh: "SVG 矢量图 (*.svg)" },
    Entry { en: "Save failed.", de: "Speichern fehlgeschlagen.", zh: "保存失败。" },
    Entry { en: "Search grid: level %d (%d x %d x %d voxels), cell %g x %g x %g.\nOctree: z from %g to %g.%ls", de: "Suchraster: Ebene %d (%d x %d x %d Voxel), Zelle %g x %g x %g.\nOctree: z von %g bis %g.%ls", zh: "计算网格：层级 %d（%d x %d x %d 体素），单元 %g x %g x %g。\n八叉树：z 从 %g 到 %g。%ls" },
    Entry { en: "Section ", de: "Schnitt ", zh: "剖面 " },
    Entry { en: "Sections", de: "Schnitte", zh: "剖面" },
    Entry { en: "Sections (X, Y, Z)", de: "Halbräume (X, Y, Z)", zh: "半空间 (X, Y, Z)" },
    Entry { en: "Shader compilation error.", de: "Fehler beim Kompilieren der Shader.", zh: "着色器编译错误。" },
    Entry { en: "Show &grey nodes (structure)", de: "&Graue Knoten anzeigen (Struktur)", zh: "显示灰色节点（结构）(&G)" },
    Entry { en: "Show cell &edges", de: "Zell&kanten anzeigen", zh: "显示单元棱边(&E)" },
    Entry { en: "Show solid &cubes (triangles)", de: "Volle &Würfel anzeigen (Dreiecke)", zh: "显示实心立方体（三角形）(&C)" },
    Entry { en: "Simplification (connected domains)", de: "Vereinfachung (zusammenhängende Bereiche)", zh: "简化（连通域）" },
    Entry { en: "Some half-spaces are empty (no full cell): they were not added.", de: "Einige Halbräume sind leer (keine volle Zelle): sie wurden nicht hinzugefügt.", zh: "某些半空间为空（没有完整单元）：未添加。" },
    Entry { en: "Some sections are empty (no full cell): they were not added.", de: "Einige Schnitte sind leer (keine volle Zelle): Sie wurden nicht hinzugefügt.", zh: "部分剖面为空（无实心单元），未添加。" },
    Entry { en: "Standard &views", de: "&Standardansichten", zh: "标准视图(&V)" },
    Entry { en: "The band [Zc - ΔZ/2 ; Zc + ΔZ/2] must stay inside the octree (z from %g to %g).", de: "Das Band [Zc - ΔZ/2 ; Zc + ΔZ/2] muss innerhalb des Octrees bleiben (z von %g bis %g).", zh: "区间 [Zc - ΔZ/2 ; Zc + ΔZ/2] 必须位于八叉树内（z 从 %g 到 %g）。" },
    Entry { en: "The maximum size must be a whole number of cells (0 = remove nothing).", de: "Die maximale Größe muss eine ganze Zahl von Zellen sein (0 = nichts entfernen).", zh: "最大尺寸必须是整数个单元（0 = 不删除）。" },
    Entry { en: "The result is smaller than one octree cell.", de: "Das Ergebnis ist kleiner als eine Octree-Zelle.", zh: "结果小于一个八叉树单元。" },
    Entry { en: "Thickness ΔZ:", de: "Dicke ΔZ:", zh: "厚度 ΔZ：" },
    Entry { en: "Transparency", de: "Transparenz", zh: "透明度" },
    Entry { en: "Transparency &level...", de: "&Transparenzgrad...", zh: "透明度(&L)..." },
    Entry { en: "Transparency level: %d %%", de: "Transparenzgrad: %d %%", zh: "透明度：%d %%" },
    Entry { en: "Transparent octrees:", de: "Transparente Octrees:", zh: "透明的八叉树：" },
    Entry { en: "Unable to create the Direct3D 11 device.", de: "Das Direct3D-11-Gerät konnte nicht erstellt werden.", zh: "无法创建 Direct3D 11 设备。" },
    Entry { en: "Unable to read the point cloud (format: x y z).", de: "Die Punktwolke kann nicht gelesen werden (Format: x y z).", zh: "无法读取点云（格式：x y z）。" },
    Entry { en: "best position", de: "beste Position", zh: "最佳位置" },
    Entry { en: "cells", de: "Zellen", zh: "个单元" },
    Entry { en: "fixed position", de: "vorgegebene Position", zh: "指定位置" },
    Entry { en: "x1 (window size)", de: "x1 (Fenstergröße)", zh: "x1（窗口大小）" },
    Entry { en: "ΔZ is larger than the octree height (%g).", de: "ΔZ ist größer als die Höhe des Octrees (%g).", zh: "ΔZ 大于八叉树的高度（%g）。" },
    Entry { en: "ΔZ must be a strictly positive number.", de: "ΔZ muss eine streng positive Zahl sein.", zh: "ΔZ 必须是严格正数。" },
];

/// Paires (français, anglais) de tous les appels `Tr(fr, en)` de `main_octree.cpp`
/// (133 paires uniques, ordre de première apparition, doublons supprimés).
/// Table de référence pour les appelants Rust : les échappements `\uXXXX` du C++ y sont
/// décodés. Le texte anglais sert de clé dans [`TABLE`] pour l'allemand et le chinois.
pub static TR_PAIRS: &[(&str, &str)] = &[
    ("Mémoire insuffisante : opération abandonnée.", "Out of memory: operation cancelled."),
    ("  [niveau ", "  [level "),
    ("Impossible de créer le périphérique Direct3D 11.", "Unable to create the Direct3D 11 device."),
    ("Erreur de compilation des shaders.", "Shader compilation error."),
    ("Niveau", "Level"),
    ("(vide)", "(empty)"),
    ("&Effacer la liste", "&Clear list"),
    ("(aucun octree chargé)", "(no octree loaded)"),
    ("Changer la &couleur...", "Change &color..."),
    ("&Afficher", "&Show"),
    ("&Enregistrer sous...", "&Save as..."),
    ("E&ffacer cet octree", "&Delete this octree"),
    ("cellules", "cells"),
    ("  (masqué)", "  (hidden)"),
    ("Nombre maximum d'octrees atteint.", "Maximum number of octrees reached."),
    ("Importer un nuage de points", "Import point cloud"),
    ("La profondeur doit être un entier entre 1 et %d.", "Depth must be an integer between 1 and %d."),
    ("Fichier : %ls\n%llu points lus\nBoîte englobante : centre (%g ; %g ; %g), côté %g  (%g x %g x %g)\nProfondeur suggérée : %d  (côté de cellule %g)", "File: %ls\n%llu points read\nBounding box: centre (%g ; %g ; %g), side %g  (%g x %g x %g)\nSuggested depth: %d  (cell side %g)"),
    ("Profondeur de l'octree (1..%d) :", "Octree depth (1..%d):"),
    ("Annuler", "Cancel"),
    ("Impossible de lire le nuage de points (format : x y z).", "Unable to read the point cloud (format: x y z)."),
    ("Fichiers octree (*.oct)", "Octree files (*.oct)"),
    ("Tous les fichiers (*.*)", "All files (*.*)"),
    ("Un ou plusieurs fichiers octree sont invalides ou illisibles.", "One or more octree files are invalid or unreadable."),
    ("Nuage de points (*.xyz;*.txt)", "Point cloud (*.xyz;*.txt)"),
    ("Fichier introuvable : ", "File not found: "),
    ("Fichier octree invalide ou illisible.", "Invalid or unreadable octree file."),
    ("Échec de l'enregistrement.", "Save failed."),
    ("Le résultat est plus fin qu'une cellule de l'octree.", "The result is smaller than one octree cell."),
    ("Parallélépipède optimal", "Optimal box"),
    ("Cube optimal", "Optimal cube"),
    ("\nArbre plus profond que la grille : résultat garanti inclus, mais peut-être un peu sous-optimal.", "\nTree deeper than the grid: the result is guaranteed inside, but may be slightly sub-optimal."),
    ("Grille de calcul : niveau %d (%d x %d x %d voxels), cellule %g x %g x %g.\nOctree : z de %g à %g.%ls", "Search grid: level %d (%d x %d x %d voxels), cell %g x %g x %g.\nOctree: z from %g to %g.%ls"),
    ("Choisissez un octree.", "Choose an octree."),
    ("ΔZ doit être un nombre strictement positif.", "ΔZ must be a strictly positive number."),
    ("ΔZ est plus grand que la hauteur de l'octree (%g).", "ΔZ is larger than the octree height (%g)."),
    ("Centre Z invalide.", "Invalid Z centre."),
    ("La bande [Zc - ΔZ/2 ; Zc + ΔZ/2] doit rester dans l'octree (z de %g à %g).", "The band [Zc - ΔZ/2 ; Zc + ΔZ/2] must stay inside the octree (z from %g to %g)."),
    ("Octree :", "Octree:"),
    ("Épaisseur ΔZ :", "Thickness ΔZ:"),
    ("Chercher la meilleure position en Z", "Find the best Z position"),
    ("Centre de la bande Z :", "Band centre Z:"),
    ("Aucun octree chargé.", "No octree loaded."),
    ("Aucun parallélépipède de cette épaisseur n'est inclus dans l'octree.", "No box of this thickness fits inside the octree."),
    ("Aucun cube trouvé (octree vide ?).", "No cube found (empty octree?)."),
    ("\n\nArbre plus profond que la grille de calcul : résultat garanti inclus, mais peut-être un peu sous-optimal.", "\n\nTree deeper than the search grid: the result is guaranteed inside, but may be slightly sub-optimal."),
    ("Octree : %ls\n\nPlus grand cube inclus dans l'octree :\n   centre : (%g ; %g ; %g)\n   côté : %g   (%d cellules)\n   volume : %g\n\nGrille de calcul : niveau %d.%ls", "Octree: %ls\n\nLargest cube inside the octree:\n   centre: (%g ; %g ; %g)\n   side: %g   (%d cells)\n   volume: %g\n\nSearch grid: level %d.%ls"),
    ("Octree : %ls\n\nPlus grand parallélépipède à base carrée (x, y) d'épaisseur ΔZ = %g :\n   centre : (%g ; %g ; %g)\n   base : %g x %g   (%d x %d cellules)\n   z : de %g à %g   (%ls)\n   volume : %g\n\nGrille de calcul : niveau %d.%ls", "Octree: %ls\n\nLargest box with a square (x, y) base and thickness ΔZ = %g:\n   centre: (%g ; %g ; %g)\n   base: %g x %g   (%d x %d cells)\n   z: from %g to %g   (%ls)\n   volume: %g\n\nSearch grid: level %d.%ls"),
    ("meilleure position", "best position"),
    ("position imposée", "fixed position"),
    ("\n\nLe résultat est ajouté à la liste des octrees (en jaune) ; l'octree d'origine est rendu transparent.", "\n\nThe result is added to the octree list (in yellow); the original octree is made transparent."),
    ("Niveau de transparence : %d %%", "Transparency level: %d %%"),
    ("Transparence", "Transparency"),
    ("Octrees transparents :", "Transparent octrees:"),
    ("&Tous", "&All"),
    ("Au&cun", "&None"),
    ("&Appliquer", "&Apply"),
    ("Simplification (domaines connexes)", "Simplification (connected domains)"),
    ("Profondeur %d : cellule la plus fine %g x %g x %g.\n%zu cellules pleines (feuilles).\nCubes isolés effacés : côté ≤ %g.", "Depth %d: finest cell %g x %g x %g.\n%zu full cells (leaves).\nIsolated cubes removed: side ≤ %g."),
    ("La taille maximale doit être un nombre entier de cellules (0 = ne rien effacer).", "The maximum size must be a whole number of cells (0 = remove nothing)."),
    ("Effacer les cubes isolés de côté ≤ (cellules) :", "Remove isolated cubes with side ≤ (cells):"),
    ("Créer un octree par domaine connexe", "Create one octree per connected domain"),
    ("Connexité par les arêtes et les coins (26) - sinon par les faces (6)", "Connect through edges and corners (26) - otherwise faces only (6)"),
    ("Conserver l'octree d'origine (masqué)", "Keep the original octree (hidden)"),
    ("Octree trop profond pour la simplification.", "Octree too deep for simplification."),
    ("%zu domaine(s) connexe(s), tous formés d'un seul petit cube : rien n'a été modifié.", "%zu connected domain(s), all made of a single small cube: nothing was changed."),
    (" - simplifié", " - simplified"),
    (" - domaine ", " - domain "),
    (" - autres domaines (", " - other domains ("),
    ("Octree : %ls\n\nDomaines connexes (connexité %d) : %zu\nCubes isolés effacés (côté ≤ %d cellule(s)) : %zu\nDomaines conservés : %zu\nOctrees créés : %zu%ls%ls", "Octree: %ls\n\nConnected domains (%d-connectivity): %zu\nIsolated cubes removed (side ≤ %d cell(s)): %zu\nDomains kept: %zu\nOctrees created: %zu%ls%ls"),
    ("\n(trop de domaines : les plus petits sont regroupés dans un même octree)", "\n(too many domains: the smallest ones are grouped in one octree)"),
    ("\n\nL'octree d'origine est conservé (masqué).", "\n\nThe original octree is kept (hidden)."),
    ("Coupe ", "Section "),
    ("Aperçu : %zu coupe(s), %zu cellule(s). Épaisseur = plus petit cube élémentaire.\nOK insère le résultat dans la liste des octrees, Annuler n'insère rien.", "Preview: %zu section(s), %zu cell(s). Thickness = smallest elementary cube.\nOK inserts the result into the octree list, Cancel inserts nothing."),
    ("Coupes (X, Y, Z)", "Cross-sections (X, Y, Z)"),
    ("Octrees à couper :", "Octrees to cut:"),
    ("Axe ", "Axis "),
    ("Masquer les octrees coupés (sinon la coupe est cachée à l'intérieur)", "Hide the cut octrees (otherwise the section is hidden inside)"),
    ("Certaines coupes sont vides (aucune cellule pleine) : elles n'ont pas été ajoutées.", "Some sections are empty (no full cell): they were not added."),
    ("Coupes", "Sections"),
    ("Section ", "Half-space "),
    ("Aperçu : %zu section(s), %zu cellule(s).\nOK insère le résultat dans la liste des octrees, Annuler n'insère rien.", "Preview: %zu half-space(s), %zu cell(s).\nOK inserts the result into the octree list, Cancel inserts nothing."),
    ("Sections (X, Y, Z)", "Half-spaces (X, Y, Z)"),
    ("Octrees à sectionner :", "Octrees to clip:"),
    ("côté +", "+ side"),
    ("Masquer les octrees sectionnés (sinon la section est cachée à l'intérieur)", "Hide the clipped octrees (otherwise the half-space is hidden inside)"),
    ("Certaines sections sont vides (aucune cellule pleine) : elles n'ont pas été ajoutées.", "Some half-spaces are empty (no full cell): they were not added."),
    ("Sections", "Half-spaces"),
    ("Aucun octree à exporter.", "No octree to export."),
    ("Image PNG (*.png)", "PNG image (*.png)"),
    ("Image JPEG (*.jpg)", "JPEG image (*.jpg)"),
    ("Image BMP (*.bmp)", "BMP image (*.bmp)"),
    ("Échec de l'export de l'image (taille trop grande ? essayez une résolution plus faible).", "Image export failed (too large? try a lower resolution)."),
    ("Aucun octree visible à exporter.", "No visible octree to export."),
    ("Dessin vectoriel SVG (*.svg)", "SVG vector drawing (*.svg)"),
    ("Échec de l'export SVG.", "SVG export failed."),
    ("Modèle 3D STL (*.stl)", "STL 3D model (*.stl)"),
    ("Échec de l'export STL (aucune cellule pleine ?).", "STL export failed (no full cell?)."),
    ("&Ajouter une démo\tCtrl+N", "&Add demo\tCtrl+N"),
    ("&Ouvrir des octrees...\tCtrl+O", "&Open octrees...\tCtrl+O"),
    ("&Importer un nuage de points (.xyz)...", "&Import point cloud (.xyz)..."),
    ("Fichiers &récents", "&Recent files"),
    ("&Image (PNG, JPEG, BMP)...", "&Image (PNG, JPEG, BMP)..."),
    ("&Vectoriel (SVG)...", "&Vector (SVG)..."),
    ("Modèle 3D (&STL)...", "3D model (&STL)..."),
    ("x1 (taille de la fenêtre)", "x1 (window size)"),
    ("&Résolution de l'image", "Image &resolution"),
    ("E&xporter", "E&xport"),
    ("&Effacer tous les octrees", "&Clear all octrees"),
    ("&Quitter", "&Quit"),
    ("Afficher les &cubes pleins (triangles)", "Show solid &cubes (triangles)"),
    ("Afficher les &arêtes des cellules", "Show cell &edges"),
    ("Afficher les nœuds &gris (structure)", "Show &grey nodes (structure)"),
    ("&Niveau de transparence...", "Transparency &level..."),
    ("C&oupes (X, Y, Z)...", "&Cross-sections (X, Y, Z)..."),
    ("S&ection (demi-espace)...", "&Half-space (clip)..."),
    ("&Profondeur d'affichage", "Display &depth"),
    ("Pro&jection parallèle", "&Parallel projection"),
    ("&Face\tCtrl+1", "&Front\tCtrl+1"),
    ("D&errière\tCtrl+2", "Bac&k\tCtrl+2"),
    ("&Droite\tCtrl+3", "&Right\tCtrl+3"),
    ("&Gauche\tCtrl+4", "&Left\tCtrl+4"),
    ("Dess&us\tCtrl+5", "&Top\tCtrl+5"),
    ("Dess&ous\tCtrl+6", "&Bottom\tCtrl+6"),
    ("&Vues standard", "Standard &views"),
    ("&Réinitialiser la vue", "&Reset view"),
    ("&Langue", "&Language"),
    ("&Fichier", "&File"),
    ("&Cube optimal...", "Optimal &cube..."),
    ("&Parallélépipède optimal (ΔZ)...", "Optimal &box (ΔZ)..."),
    ("&Simplification (domaines connexes)...", "&Simplification (connected domains)..."),
    ("&Calcul", "&Compute"),
    ("&Affichage", "&View"),
];

/// Cherche le texte anglais `en` dans [`TABLE`] (recherche dichotomique, table triée par clé).
/// Retourne `None` si la clé est absente : l'appelant replie alors sur l'anglais, comme le C++.
pub fn lookup(en: &str) -> Option<&'static Entry> {
    TABLE
        .binary_search_by(|e| e.en.cmp(en))
        .ok()
        .map(|i| &TABLE[i])
}

/// Texte dans la langue donnée : port de `Tr(fr, en)` du C++.
///
/// - [`Lang::Fr`] retourne `fr`, [`Lang::En`] retourne `en` ;
/// - [`Lang::De`] / [`Lang::Zh`] cherchent `en` dans [`TABLE`] et retournent la traduction,
///   avec repli sur `en` si la clé est absente (comme `tr::Lookup`).
pub fn tr<'a>(lang: Lang, fr: &'a str, en: &'a str) -> &'a str {
    match lang {
        Lang::Fr => fr,
        Lang::En => en,
        Lang::De => match lookup(en) {
            Some(e) => e.de,
            None => en,
        },
        Lang::Zh => match lookup(en) {
            Some(e) => e.zh,
            None => en,
        },
    }
}

// Constantes de winnt.h, recopiées ici car windows-sys ne les expose que via la feature
// Win32_System_SystemServices, non déclarée dans Cargo.toml. PRIMARYLANGID(lgid) = lgid & 0x3ff.
#[cfg(windows)]
const PRIMARYLANGID_MASK: u16 = 0x3ff;
#[cfg(windows)]
const LANG_ENGLISH: u16 = 0x09;
#[cfg(windows)]
const LANG_FRENCH: u16 = 0x0c;
#[cfg(windows)]
const LANG_GERMAN: u16 = 0x07;
#[cfg(windows)]
const LANG_CHINESE: u16 = 0x04;

/// Langue de l'interface Windows au premier lancement : port de la détection de
/// `LoadLanguage` du C++ (`PRIMARYLANGID(GetUserDefaultUILanguage())`) — français,
/// allemand ou chinois si c'est la langue de Windows, anglais sinon (dont LANG_ENGLISH).
///
/// La persistance du choix (registre en C++, fichier `settings.txt` en Rust) et
/// l'application à chaud (`SetLanguage`) sont gérées par `main.rs`, pas par ce module.
#[cfg(windows)]
pub fn detect_windows_lang() -> Lang {
    // SAFETY : GetUserDefaultUILanguage n'a aucun prérequis d'appel.
    let id = unsafe { windows_sys::Win32::Globalization::GetUserDefaultUILanguage() };
    match id & PRIMARYLANGID_MASK {
        LANG_FRENCH => Lang::Fr,
        LANG_GERMAN => Lang::De,
        LANG_CHINESE => Lang::Zh,
        LANG_ENGLISH => Lang::En,
        _ => Lang::En,
    }
}

/// Hors Windows : anglais par défaut (comportement de repli du C++).
#[cfg(not(windows))]
pub fn detect_windows_lang() -> Lang {
    Lang::En
}
