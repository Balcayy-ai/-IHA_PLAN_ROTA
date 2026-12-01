# [İHA Rota Planlama ve Tehdit Bölgesi Kaçınma Motoru](https://github.com/Balcayy-ai/-IHA_PLAN_ROTA)

[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)](https://en.cppreference.com/w/cpp/20)
[![CMake](https://img.shields.io/badge/CMake-3.20%2B-064F8C?logo=cmake&logoColor=white)](https://cmake.org/)
[![GoogleTest](https://img.shields.io/badge/Tests-GoogleTest%20%2F%20CTest-2ea44f)](tests/)
[![CI](https://github.com/Balcayy-ai/-IHA_PLAN_ROTA/actions/workflows/ci.yml/badge.svg)](https://github.com/Balcayy-ai/-IHA_PLAN_ROTA/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

| Teknik Özellik | Değer |
| :--- | :--- |
| **Dil & Standart** | **C++20** (`CMAKE_CXX_STANDARD 20`, sıfır harici bağımlılıklı saf STL çekirdek) |
| **Harita Çözünürlüğü** | `25x25` – **`500x500` grid** (`250.000` hücreye kadar doğrulanmış 2D taktik harita) |
| **Ortalama Rota Süresi** | **`< 22 ms`** (`500x500` A\* Octile: `21.42 ms`, Weighted A\*: `12.62 ms`) · **`< 4 ms`** (`200x200` A\* Octile: `3.29 ms`) |
| **Test Çerçevesi** | **GoogleTest (v1.15.2) + CTest** — 26 birim & sınır testi (`UBSan` + CI `ASan/UBSan`) |

> **English Summary:** A zero-dependency modern **C++20** tactical UAV mission-planning core (`uav_planner_core`) and CLI suite implementing **A\***, **Dijkstra**, and bounded-suboptimal **Weighted A\*** over 2D grids up to **500×500 (250,000 cells)** with `< 22 ms` average optimal planning time. Includes No-Fly Zones (NFZ), obstacle safety clearance inflation, superposed continuous radar/SAM threat fields (`Gaussian`, `Inverse-Square`, `Linear`), no-corner-cutting 8-way kinematics, multi-waypoint ISR routing, Supercover DDA Line-of-Sight path smoothing, **GoogleTest/CTest** verification, and pure-STL vector **SVG / JSON / ANSI** tactical rendering.

---

## Taktik Çıktı Vitrini (Motor Tarafından Üretilmiş Vektörel SVG)

### 1. Dijkstra vs A* Arama Alanı Budaması (Birebir Aynı Optimal Maliyet, Çok Daha Az Düğüm)

![Dijkstra vs A* Search Pruning](docs/assets/dijkstra_vs_astar.svg)

### 2. SAM Gauntlet — Tehdit Isı Haritası, NFZ Tamponu ve LOS Yumuşatılmış Rota

![SAM Gauntlet Optimal & Smoothed Route](docs/assets/sam_gauntlet_route.svg)

### 3. Çoklu Ara Noktalı (Multi-Waypoint) İHA Keşif (ISR) Görevi

![Multi-Waypoint ISR Sortie](docs/assets/multi_waypoint_isr.svg)

---

## Temel Yetenekler ve Gösterilen Mühendislik Becerileri

| Alan | Uygulanan Mimari & Teknikler |
| :--- | :--- |
| **C++20 STL & Performans** | `std::priority_queue` (özel strict-weak-ordering min-heap + lazy deletion), `std::unordered_map` / `std::unordered_set` (64-bit bit-paketleme + SplitMix64 `GridPosHash`), iç arama döngüsünde sıfır heap tahsisli `std::array<Neighbor, 8>` komşuluk üretici |
| **Graf Algoritmaları** | **A\*** (`Octile`, `Euclidean`, `Manhattan`), **Dijkstra** ($h(n)=0$ referans optimallik doğrulaması), **Weighted A\*** ($w$-sınırlı alt-optimal hızlı yeniden planlama) |
| **Tehdit & Görev Modelleme** | Uçuşa Yasak Bölge (NFZ dikdörtgen/daire), güvenlik tamponu şişirme (`inflate_obstacles`), 8-yönlü köşe kesme engeli (*no-corner-cutting*), süperpoze radar/SAM alanları (`Gaussian`, `InverseSquare`, `Linear`), görev profili risk ağırlığı ($\lambda$) |
| **Trajectory Post-Processing** | Supercover DDA Line-of-Sight (LOS) ışın izleme ile köşe kesmeden ve tehdit eşiğini aşmadan merdiven kırılmalarını temizleyen `PathSmoother` + çoklu ara nokta `MissionPlanner` |
| **OOP & SOLID Tasarımı** | `IPathPlanner` strateji arayüzü, `GridMap` / `CostModel` / `ThreatSource` / `MissionPlanner` ayrık sorumlulukları, sıfır üçüncü parti bağımlılıklı `uav_planner_core` statik kütüphanesi |
| **CMake & Kalite Güvencesi** | Modern target-based `CMakeLists.txt`, `CMakePresets.json` (`debug`, `release`, `sanitize` ASan/UBSan), `GoogleTest` + `CTest` (26 birim testi), `.clang-format`, GitHub Actions CI |

---

## Matematiksel Maliyet Modeli ve Optimallik Garantisi

Bir $u$ hücresinden komşu $v$ hücresine geçiş maliyeti:

$$c(u, v) = d(u, v) \cdot \Big(c_{\text{base}}(v) + \lambda \cdot R(v)\Big)$$

- $d(u, v) \in \{1, \sqrt{2}\}$: Öklidyen adım mesafesi (4-yönlü veya 8-yönlü).
- $c_{\text{base}}(v) \ge 1.0$: Temel arazi/uçuş maliyeti (`GridMap::set_base_cost` ile garanti edilir).
- $R(v) = \sum_k T_k(v) \ge 0$: Tüm radar/SAM kaynaklarının $v$ hücresindeki süperpoze tehdit yoğunluğu.
- $\lambda \ge 0$ (`risk_weight`): Görev profili katsayısı ($\lambda = 0$: en kısa yol, $\lambda \gg 1$: gizli/stealth kaçınma).

$c(u,v) \ge d(u,v) \cdot c_{\min}$ daima sağlandığı için 8-yönlü haritada **Octile** ve **Euclidean**, 4-yönlü haritada **Manhattan** sezgisel fonksiyonları kesinlikle **admissible** ve **consistent (monotonic)** kalır. Bu sayede A\*, Dijkstra ile **birebir aynı global optimal maliyeti** bulmayı matematiksel olarak garantiler.

> Ayrıntılı ispatlar ve mülakat odaklı veri yapısı karşılaştırmaları için: [docs/COMPLEXITY_AND_ALGORITHMS.md](docs/COMPLEXITY_AND_ALGORITHMS.md) ve [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

---

## Gerçek Ölçüm Sonuçları (Release `-O3`, Apple Silicon)

### 1. Risk Ağırlığı ($\lambda$) Pareto Analizi — `01_corridor_radar.scenario`

Merkezdeki `SAM-ALPHA` radarının doğrudan geçiş hattını kestiği koridorda $\lambda$ artışının mesafe ve radar maruziyeti üzerindeki etkisi:

| Risk Ağırlığı ($\lambda$) | Toplam Maliyet | Mesafe | Kümülatif Risk | Tepe Hücre Riski | Yorum |
| :---: | :---: | :---: | :---: | :---: | :--- |
| `0.00` | `33.00` | `33.00` | `46.70` | `6.00` | En kısa düz hat — radar merkezinden geçer |
| `1.00` | `42.94` | `40.21` | `2.73` | `0.39` | Radar çekirdeğinden kaçınan dengeli rota |
| `3.00` – `15.00` | `46.94` – `68.21` | `41.63` | **`1.77`** | **`0.39`** | **%96.2 daha az radar maruziyeti**, yalnızca +%26 mesafe |

### 2. Çok Ölçekli Big-O Ölçeklenme Benchmark'ı ($O(|V|\log |V|)$, 8-Yönlü Taktik Grid, Çoklu Çalıştırma Ortalaması)

| Harita Boyutu ($\|V\|$) | Dijkstra Genişletilen | Dijkstra Ort. Süre | A\* (Octile) Genişletilen | A\* Ort. Süre | Düğüm Tasarrufu | Weighted A\* ($w=1.5$) | WA\* $C/C^*$ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `25x25` (`625`) | `529` | `0.24 ms` | `228` | `0.12 ms` | **%56.9** | `160` (`0.08 ms`) | `1.036` |
| `50x50` (`2,500`) | `2,274` | `0.99 ms` | `758` | `0.36 ms` | **%66.7** | `563` (`0.25 ms`) | `1.034` |
| `100x100` (`10,000`) | `9,324` | `3.99 ms` | `2,788` | `1.06 ms` | **%70.1** | `1,633` (`0.48 ms`) | `1.033` |
| `200x200` (`40,000`) | `37,494` | `10.01 ms` | `11,069` | **`3.29 ms`** | **%70.5** | `6,147` (`1.57 ms`) | `1.024` |
| **`500x500` (`250,000`)** | `235,589` | `67.64 ms` | `62,283` | **`21.42 ms`** | **%73.6** | `37,442` (**`12.62 ms`**) | `1.046` |

---

## Kurulum ve Çalıştırma

### Ön Koşullar
- C++20 uyumlu derleyici (`Clang 15+`, `GCC 11+` veya `MSVC 19.30+`)
- `CMake 3.20+` ve `Ninja` (veya `Make`)

### Derleme ve Testler (CMake Presets ile)

```bash
# 1. Release yapılandırmasını derle ve tüm GoogleTest/CTest testlerini çalıştır
cmake --preset release
cmake --build --preset release
ctest --preset release --output-on-failure

# 2. Bellek ve Undefined Behavior doğrulaması (ASan + UBSan)
cmake --preset sanitize
cmake --build --preset sanitize
ctest --preset sanitize --output-on-failure
```

*(Ninja kurulu değilse standart CMake ile: `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build && ctest --test-dir build --output-on-failure`)*

### CLI Kullanım Örnekleri

```bash
# Varsayılan demo senaryosunu ANSI renkli terminal haritasıyla çalıştır
./build/release/uav_planner_cli --smooth

# SAM Gauntlet senaryosunda Dijkstra vs A* vs Weighted A* kıyasla ve SVG üret
./build/release/uav_planner_cli \
  --scenario scenarios/02_sam_gauntlet.scenario \
  --smooth --compare \
  --export-svg outputs/sam_gauntlet.svg \
  --export-compare-svg outputs/dijkstra_vs_astar.svg \
  --export-json outputs/sam_gauntlet.json

# Radar koridorunda risk ağırlığı Pareto taraması yap
./build/release/uav_planner_cli \
  --scenario scenarios/01_corridor_radar.scenario \
  --risk-sweep 0,1,3,6,15

# Çoklu ara noktalı (Multi-Waypoint) ISR görevini planla
./build/release/uav_planner_cli \
  --scenario scenarios/03_multi_waypoint.scenario --smooth

# 25x25 -> 500x500 Big-O performans benchmark'ını çalıştır
./build/release/uav_planner_cli --benchmark
```

---

## Proje Yapısı

```text
├── CMakeLists.txt                     # Modern target-based CMake (C++20, warnings, CTest)
├── CMakePresets.json                  # debug / release / sanitize (ASan+UBSan)
├── include/uav_planner/
│   ├── core/                          # GridPos, Cell, ThreatSource, GridMap, CostModel
│   ├── algorithms/                    # Heuristics, IPathPlanner, AStar, Dijkstra, PathSmoother, MissionPlanner
│   └── io/                            # ScenarioLoader, TerminalVisualizer, SvgExporter, JsonExporter
├── src/                               # Kütüphane implementasyonları + uav_planner_cli (main.cpp)
├── scenarios/                         # 4 adet hazır taktik görev senaryosu (.scenario)
├── tests/                             # 26 adet GoogleTest birim & sınır testi
└── docs/                              # Mimari, Big-O analizi ve üretilmiş SVG görselleri
```

---

## Lisans

Bu proje [MIT Lisansı](LICENSE) ile lisanslanmıştır.
