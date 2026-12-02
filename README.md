# [İHA Rota Planlama ve Tehdit Bölgesi Kaçınma Motoru](https://github.com/Balcayy-ai/-IHA_PLAN_ROTA)

[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)](https://en.cppreference.com/w/cpp/20)
[![CMake](https://img.shields.io/badge/CMake-3.20%2B-064F8C?logo=cmake&logoColor=white)](https://cmake.org/)
[![GoogleTest](https://img.shields.io/badge/Tests-GoogleTest%20%2F%20CTest-2ea44f)](tests/)
[![CI](https://github.com/Balcayy-ai/-IHA_PLAN_ROTA/actions/workflows/ci.yml/badge.svg)](https://github.com/Balcayy-ai/-IHA_PLAN_ROTA/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

| Teknik Özellik | Değer |
| :--- | :--- |
| **Dil & Standart** | **C++20** (`CMAKE_CXX_STANDARD 20`, sıfır harici bağımlılıklı saf STL çekirdek) |
| **Harita Çözünürlüğü** | `25x25` – **`500x500` grid** (`250.000` hücreye kadar doğrulanmış topografik 2D harita) |
| **Ortalama Rota Süresi** | **`< 22 ms`** (`500x500` A\* Octile: `21.42 ms`, Weighted A\*: `12.62 ms`) · **`< 4 ms`** (`200x200` A\* Octile: `3.29 ms`) |
| **Gerçekçi Fizik & Radar** | Topografik yükselti, yönlü rüzgar enerjisi ($k_{\text{wind}} \ge 1$), yakıt bütçesi, dağ arkası **LOS radar gölgeleme**, havada **Pop-Up SAM yeniden planlama** |
| **50-Vaka Kalibrasyon** | **5 rejim × 10 senaryo = 50 görev** (`440` C++20 koşusu), `40/40` `A* == Dijkstra` doğrulaması, ortalama **`+%78.3`** hayatta kalma artışı (`%15.4 → %93.7`) |
| **Test Çerçevesi** | **GoogleTest (v1.15.2) + CTest** — 32 birim, sınır, simülasyon & RPC testi (`UBSan` + CI `ASan/UBSan`) |
| **Masaüstü Uygulaması** | **UAV Mission Studio** (`desktop/` — Electron + React + Strict TypeScript + C++20 Sidecar IPC, `.app`/`.dmg` & Windows `.exe` paketleme) |

> **English Summary:** A zero-dependency modern **C++20** tactical UAV mission-planning core (`uav_planner_core`), CLI, and simulation script suite implementing **A\***, **Dijkstra**, and bounded-suboptimal **Weighted A\*** over topographic 2D theaters up to **500×500 (250,000 cells)** with **`< 22 ms`** average optimal runtime. Models No-Fly Zones (NFZ), elevation ridges with operational ceiling cutoffs, obstacle safety buffers, **terrain-masked radar LOS shadowing**, superposed `Gaussian`/`Inverse-Square`/`Linear` SAM fields, no-corner-cutting 8-way kinematics, multi-waypoint ISR sorties, Supercover DDA trajectory smoothing, **GoogleTest/CTest** verification, and Ground Control Station (GCS) **SVG / JSON / ANSI** rendering.

---

## Taktik Yer Kontrol İstasyonu (GCS) Çıktı Vitrini

Aşağıdaki tüm vektörel `.svg` görseller sıfır harici grafik kütüphanesiyle doğrudan C++20 motoru ve `scripts/` analiz hattı tarafından **Palantir Blueprint × Anduril Lattice × Vercel Geist** tasarım diliyle üretilmiştir ([tasarım sistemi & token sözleşmesi](docs/DESIGN_SYSTEM.md)).

### 1. Dağ Arkası Radar Gölgeleme (Terrain-Masked Stealth Sızma)

Uzun menzilli `SAM-ALPHA` ve `SAM-BRAVO` bataryalarının görüş hattı (`[LOS]`), yüksek alp sırtları tarafından kesilerek taralı **radar gölge koridorları** oluşturur. A\* planlayıcısı bu kör noktaları otomatik keşfederek iki dağ sırtı arasından güvenli S-rotası çizer:

![Terrain-Masked Stealth Infiltration](docs/assets/terrain_masked_stealth.svg)

### 2. Çoklu Görev Profili Kıyaslaması (Agresif vs Dengeli vs Gizli / Stealth)

Aynı topografik vadi üzerinde $\lambda \in \{0.0,\; 1.5,\; 8.0\}$ değerlerinin mesafe, uçuş süresi (`ETE`) ve hayatta kalma olasılığı (`P(SURVIVE): 0.7% → 100.0%`) üzerindeki etkisi:

![Multi-Profile Pareto Overlay](docs/assets/pareto_risk_profiles.svg)

### 3. Dijkstra vs A\* Arama Alanı Budaması (Birebir Aynı Optimal Maliyet $C^*$)

Topografik *SAM Gauntlet* haritasında A\* (`Octile`), Dijkstra ile **birebir aynı optimal maliyeti** (`C* = 70.16`) garantilerken arama uzayının **%40.7'sini** budar (`755` vs `1,273` düğüm):

![Dijkstra vs A* Search Pruning](docs/assets/dijkstra_vs_astar.svg)

### 4. Çoklu Ara Noktalı (Multi-Waypoint) Alp Keşif (ISR) Görevi

Üç bacaklı görevde (`S → W1 → W2 → G`) vadi içi tırmanma maliyetleri, NFZ tamponları ve maskeli SAM kubbeleri etrafında yumuşatılmış sabit kanatlı İHA yörüngesi:

![Multi-Waypoint Alpine ISR Sortie](docs/assets/multi_waypoint_isr.svg)

### 5. Kapalı Döngü Dinamik Pop-Up SAM Pususu ve Anlık Yeniden Planlama

Uçuşun `%30`'unda rota üstünde aniden açılan mobil `SA-15-MOBILE` bataryası, `12 m/s` yan rüzgar altında tespit edilir edilmez yerleşik A\* motoru **nedensel (causal) canlı kaçınma rotası** üretir (`Blind P(survive): %0.4 → Replanned: %100.0`, kalan yakıt `%74.4`):

![Closed-Loop Dynamic Pop-Up Replanning](docs/assets/dynamic_popup_replan.svg)

### 6. 50-Senaryo Monte Carlo Simülasyon Eğitimi ve Politika Kalibrasyonu

5 farklı operasyonel rejimde (*Alpine Radar Shadow*, *Dense SAM Gauntlet*, *High-Wind Transit*, *Multi-Waypoint ISR*, *Dynamic Pop-Up Ambush*) toplam **50 benzersiz görev** ve **440 C++20 değerlendirmesi** koşturularak rejim bazlı optimal $(\lambda^*, w^*)$ politikaları öğrenildi ([detaylı 50-vaka raporu](docs/CALIBRATION_50_CASES.md)):

![50-Case Simulation and Calibration Dashboard](docs/assets/simulation_50_cases_dashboard.svg)

### 7. Ampirik Pareto Hayatta Kalma Eğrisi ve `25x25 → 500x500` Big-O Performans Analizi

![Empirical Telemetry and Big-O Analytics](docs/assets/performance_and_pareto_chart.svg)

---

## Temel Yetenekler ve Gösterilen Mühendislik Becerileri

| Alan | Uygulanan Mimari & Teknikler |
| :--- | :--- |
| **C++20 STL & Performans** | `std::priority_queue` (strict-weak-ordering min-heap + lazy deletion), `std::unordered_map` / `std::unordered_set` (64-bit bit-paketleme + SplitMix64 `GridPosHash`), iç arama döngüsünde sıfır heap tahsisli `std::array<Neighbor, 8>` komşuluk üretici |
| **Graf Algoritmaları** | **A\*** (`Octile`, `Euclidean`, `Manhattan`), **Dijkstra** ($h(n)=0$ referans optimallik doğrulaması), **Weighted A\*** ($w$-sınırlı alt-optimal hızlı yeniden planlama) |
| **Gerçekçi Dünya & Tehdit Modeli** | Topografik dağ sırtları (`elevation_ridge`) & tepeler (`elevation_hill`), operasyonel irtifa tavanı NFZ'si, **DDA görüş hattı radar gölgeleme (`terrain_masked`)**, süperpoze `Gaussian`/`InverseSquare`/`Linear` radar alanları, köşe kesme engeli, fiziksel telemetri (`km`, `ETE`, $P_{\text{survive}}$) |
| **Trajectory Post-Processing** | Supercover DDA Line-of-Sight ışın izleme ile merdiven kırılmalarını gideren `PathSmoother`, Quadratic Bezier dönüş yumuşatmalı GCS yörünge çizimi ve çoklu ara nokta `MissionPlanner` |
| **Eğitilmiş C++20 Politika Modeli** | 150 çok-rejimli senaryo ve **2.250 yerel C++20 simülasyonu** üzerinde 5-kat çapraz doğrulamalı Ridge Regresyon ile eğitilip `tactical_policy_model.hpp` içine gömülen (`< 0.05 ms` çıkarım) adaptif $(\lambda, w)$ karar modeli ([Model Eğitim Raporu](docs/MODEL_TRAINING_REPORT.md)) — 12 yerleşik senaryoda ortalama hayatta kalma **`%88.8`** (statik `%81.8`'e karşı) |
| **CMake, Testler & Otomasyon** | Modern target-based `CMakeLists.txt`, `CMakePresets.json` (`debug`, `release`, `sanitize`), **GoogleTest + CTest** (32 birim testi), 12 taktik senaryo (`01`–`12`, 7'si canlı pop-up pusulu), `scripts/` eğitim/prosedürel/doğrulama betikleri ve GitHub Actions CI |

---

## Matematiksel Maliyet Modeli ve Optimallik Garantisi

Bir $u$ hücresinden komşu $v$ hücresine geçiş maliyeti:

$$c(u, v) = d(u, v) \cdot \Big(c_{\text{base}}(v) + \lambda \cdot R_{\text{LOS}}(v)\Big), \qquad P_{\text{survive}} = \exp\!\left(-\alpha \sum_{(u,v)\in \pi} d(u,v)\,R_{\text{LOS}}(v)\right)$$

- $d(u, v) \in \{1, \sqrt{2}\}$: Öklidyen adım mesafesi (4-yönlü veya 8-yönlü).
- $c_{\text{base}}(v) \ge 1.0$: Temel uçuş + topografik tırmanma maliyeti (`GridMap` tarafından garanti edilir).
- $R_{\text{LOS}}(v) = \sum_k \mathbb{I}_{\text{LOS}}(k, v)\, T_k(v) \ge 0$: Yalnızca dağ sırtları tarafından engellenmemiş tehdit kaynaklarının süperpoze yoğunluğu.
- $\lambda \ge 0$ (`risk_weight`): Görev profili katsayısı ($\lambda = 0$: agresif en kısa yol, $\lambda \gg 1$: gizli/stealth kaçınma).

$c(u,v) \ge d(u,v) \cdot c_{\min}$ daima korunduğu için 8-yönlü haritada **Octile** ve **Euclidean**, 4-yönlü haritada **Manhattan** sezgisel fonksiyonları kesinlikle **admissible** ve **consistent** kalır; A\* global optimal maliyeti matematiksel olarak garantiler.

> Detaylı Big-O ispatları ve mülakat veri yapısı notları: [docs/COMPLEXITY_AND_ALGORITHMS.md](docs/COMPLEXITY_AND_ALGORITHMS.md) · [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)

---

## Gerçek Ölçüm Sonuçları (Release `-O3`, Apple Silicon)

### Çok Ölçekli Big-O Ölçeklenme Benchmark'ı ($O(|V|\log |V|)$, 8-Yönlü Taktik Grid, Çoklu Çalıştırma Ortalaması)

| Harita Boyutu ($\|V\|$) | Dijkstra Genişletilen | Dijkstra Ort. Süre | A\* (Octile) Genişletilen | A\* Ort. Süre | Düğüm Tasarrufu | Weighted A\* ($w=1.5$) | WA\* $C/C^*$ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `25x25` (`625`) | `529` | `0.24 ms` | `228` | `0.12 ms` | **%56.9** | `160` (`0.08 ms`) | `1.036` |
| `50x50` (`2,500`) | `2,274` | `0.99 ms` | `758` | `0.36 ms` | **%66.7** | `563` (`0.25 ms`) | `1.034` |
| `100x100` (`10,000`) | `9,324` | `3.99 ms` | `2,788` | `1.06 ms` | **%70.1** | `1,633` (`0.48 ms`) | `1.033` |
| `200x200` (`40,000`) | `37,494` | `10.01 ms` | `11,069` | **`3.29 ms`** | **%70.5** | `6,147` (`1.57 ms`) | `1.024` |
| **`500x500` (`250,000`)** | `235,589` | `67.64 ms` | `62,283` | **`21.42 ms`** | **%73.6** | `37,442` (**`12.62 ms`**) | `1.046` |

---

## Kurulum, CLI ve Otomasyon Betikleri

### Derleme ve Testler (CMake Presets ile)

```bash
cmake --preset release
cmake --build --preset release
ctest --preset release --output-on-failure
```

### Masaüstü Uygulaması (`UAV Mission Studio` — `.app` / `.dmg` / `.exe`)

`desktop/` klasörü, doğrudan derlenmiş **C++20** motorunu (`uav_planner_cli --engine-rpc` kalıcı NDJSON yan süreci) kullanarak milisaniye altı canlı rota planlama, fareyle radar/NFZ/waypoint düzenleme, rüzgar ve $\lambda$/$w$ ayarı, canlı İHA uçuş oynatma ve tek tıkla vektörel SVG dışa aktarım sunan kurulabilir masaüstü uygulamasını içerir:

```bash
# 1. Yerel C++20 motorunu Release modda derle
cmake --preset release && cmake --build --preset release

# 2. Masaüstü uygulamasını başlat
cd desktop
npm install
npm start

# 3. Kurulabilir paket üret (macOS .dmg/.app · Windows .exe NSIS/Portable · Linux .AppImage)
npm run package:mac    # macOS (.dmg + .zip)
npm run package:win    # Windows (.exe kurulum + portable .exe)
npm run package:linux  # Linux (.AppImage)
```

*(Ayrıca `.github/workflows/desktop-release.yml` iş akışı `v*` etiketi veya manuel tetikleme ile Windows `.exe`, macOS `.dmg` ve Linux `.AppImage` kurulum dosyalarını otomatik üretir.)*

### Otomasyon ve Simülasyon Betikleri (`scripts/`)

| Betik | Görev |
| :--- | :--- |
| `scripts/render_mission_showcase.sh` | Release motorunu derler, tüm taktik GCS `.svg` haritalarını, 50-vaka panosunu ve Pareto/Big-O grafiğini üretip XML doğrular |
| `scripts/train_and_calibrate_50_cases.py` | 5 operasyonel rejimde **50 taktik senaryo** koşturur, A\*==Dijkstra denkliğini doğrular, optimal $(\lambda^*, w^*)$ politikalarını kalibre eder ve pano/rapor üretir |
| `scripts/generate_realistic_scenarios.py` | Verilen tohum (`--seed`), boyut, dağ sırtı ve maskeli radar sayısıyla prosedürel gerçekçi `.scenario` haritaları üretir |
| `scripts/analyze_mission_telemetry.py` | C++ motorundan JSON telemetri & benchmark verisi toplayarak `performance_and_pareto_chart.svg` grafiğini oluşturur |
| `scripts/run_full_verification.sh` | `Release`, `Debug` ve `UBSan + -Werror` derlemeleri + tüm 30 CTest testi + tüm senaryo smoke testlerini tek komutta koşturur |

### Örnek Komutlar

```bash
# 1. Tüm taktik SVG vitrin görsellerini ve Pareto/Big-O grafiğini tek komutla yenile
./scripts/render_mission_showcase.sh

# 2. Yeni bir prosedürel dağlık senaryo üret ve GCS SVG haritasını çıkar
python3 scripts/generate_realistic_scenarios.py \
  --seed 77 --width 64 --height 36 --ridges 3 --threats 5 --waypoints 1 \
  --name "Anatolian Ridge ISR Mission" --output outputs/custom_mission.scenario

./build/release/uav_planner_cli \
  --scenario outputs/custom_mission.scenario --smooth \
  --export-svg outputs/custom_mission.svg --export-json outputs/custom_mission.json

# 3. Çoklu risk profili (Fast / Balanced / Stealth) Pareto katman SVG'si üret
./build/release/uav_planner_cli \
  --scenario scenarios/01_corridor_radar.scenario \
  --risk-sweep 0.0,1.5,8.0 --export-pareto-svg outputs/pareto_overlay.svg

# 4. 25x25 -> 500x500 Big-O performans benchmark'ı
./build/release/uav_planner_cli --benchmark

# 5. Tam kalite kapısı (Release + Debug + UBSan + -Werror + senaryo smoke testleri)
./scripts/run_full_verification.sh
```

---

## Proje Yapısı

```text
├── CMakeLists.txt                     # Modern target-based CMake (C++20, warnings, CTest)
├── CMakePresets.json                  # debug / release / sanitize (ASan+UBSan)
├── include/uav_planner/
│   ├── core/                          # GridPos, Cell, ThreatSource, GridMap, CostModel, FlightTelemetry
│   ├── algorithms/                    # Heuristics, IPathPlanner, AStar, Dijkstra, PathSmoother, MissionPlanner
│   ├── sim/                           # DynamicMissionSimulator (closed-loop wind/fuel/pop-up replanning)
│   ├── app/                           # EngineRpcServer (kalıcı stdin/stdout NDJSON GUI köprüsü)
│   └── io/                            # MiniJson, ScenarioLoader, TerminalVisualizer, SvgExporter, JsonExporter
├── src/                               # Kütüphane implementasyonları + uav_planner_cli (main.cpp)
├── desktop/                           # Kurulabilir Electron + React + TypeScript masaüstü uygulaması (.app/.exe)
├── scenarios/                         # 6 adet gerçekçi taktik görev senaryosu (.scenario)
├── scripts/                           # Prosedürel senaryo, 50-vaka kalibrasyon, GCS SVG vitrin & doğrulama betikleri
├── tests/                             # 32 adet GoogleTest birim, sınır, simülasyon & RPC testi
└── docs/                              # Mimari, Big-O, Design System, 50-vaka kalibrasyon raporu & SVG görselleri
```

---

## Lisans

Bu proje [MIT Lisansı](LICENSE) ile lisanslanmıştır.
