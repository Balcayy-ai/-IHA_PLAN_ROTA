# Sistem Mimarisi ve OOP Tasarım Kararları

Bu doküman, **İHA Rota Planlama ve Tehdit Bölgesi Kaçınma Motoru**nun katmanlı mimarisini, sınıf sorumluluklarını ve savunma/havacılık görev yazılımlarına uygun tasarım kararlarını özetler.

---

## 1. Katmanlı Mimari ve Bağımlılık Kuralları

```mermaid
flowchart TB
    CLI["uav_planner_cli (src/main.cpp)"] --> IO["io/ (ScenarioLoader, TerminalVisualizer, SvgExporter, JsonExporter)"]
    CLI --> ALGO["algorithms/ (MissionPlanner, AStarPlanner, DijkstraPlanner, PathSmoother)"]
    IO --> ALGO
    IO --> CORE["core/ (GridMap, ThreatSource, CostModel, Cell, GridPos)"]
    ALGO --> CORE
    TESTS["uav_planner_tests (GoogleTest)"] --> IO
    TESTS --> ALGO
    TESTS --> CORE
```

### Temel Mimari İlkeler
1. **Sıfır Harici Bağımlılıklı Çekirdek (`uav_planner_core`):** Çekirdek statik kütüphane yalnızca C++20 standart kütüphanesine bağlıdır. Bu sayede çapraz derleme (cross-compilation), gömülü görev bilgisayarı (mission computer) entegrasyonu ve uzun dönem bakım maliyeti en aza indirilir.
2. **Ayrık Sorumluluklar (SOLID - SRP):**
   - `GridMap`: 2D uzaysal veri yapısı, NFZ yönetimi, güvenlik tamponu şişirme (`inflate_obstacles`), radar alan süperpozisyonu ve komşuluk üretimi.
   - `CostModel`: Geometrik mesafe ile tehdit yoğunluğunu tek bir skaler kenar maliyetinde birleştirir ve `base_cost >= 1.0` değişmezini korur.
   - `BestFirstPlanner` / `AStarPlanner` / `DijkstraPlanner`: Graf arama stratejileri.
   - `PathSmoother`: Izgara kırılmalarını gideren bağımsız post-process katmanı.
   - `MissionPlanner`: Çoklu ara noktalı görev orkestrasyonu, algoritma kıyası ve risk taraması.
   - `io/*`: Senaryo ayrıştırma, ANSI terminal haritası, vektörel SVG ve JSON telemetri çıktısı.
3. **Strategy & Template Method Kalıbı:**
   - `IPathPlanner` arayüzü tüm planlayıcılar için tek tip sözleşme (`plan(...) -> PlanResult`) tanımlar.
   - `BestFirstPlanner`, ortak öncelik kuyruğu ve lazy deletion motorunu kapsüller; `AStarPlanner` ve `DijkstraPlanner` kod tekrarı olmadan bu motoru özelleştirir.

---

## 2. Sınıf Diyagramı

```mermaid
classDiagram
    class GridPos {
        +int x
        +int y
    }
    class ThreatSource {
        +string id
        +GridPos center
        +double radius
        +double peak_intensity
        +ThreatFalloff falloff
        +evaluate_at(GridPos) double
    }
    class GridMap {
        +is_in_bounds(GridPos) bool
        +is_passable(GridPos) bool
        +threat_at(GridPos) double
        +inflate_obstacles(int) void
        +add_threat(ThreatSource) void
        +fill_neighbors(...) size_t
    }
    class CostModel {
        +step_cost(GridMap, GridPos, GridPos, double) double
        +step_risk(GridMap, GridPos, double) double
        +min_unit_cost(GridMap) double
    }
    class IPathPlanner {
        <<interface>>
        +name() string_view
        +plan(GridMap, GridPos, GridPos, PlanConfig) PlanResult
    }
    class BestFirstPlanner
    class AStarPlanner
    class DijkstraPlanner
    class PathSmoother {
        +has_safe_line_of_sight(GridMap, GridPos, GridPos, double) bool
        +smooth_line_of_sight(GridMap, vector~GridPos~, double) vector~GridPos~
    }
    class MissionPlanner {
        +plan_mission(...) MissionResult
        +compare_algorithms(...) vector~PlanResult~
        +sweep_risk_weights(...) vector~pair~
    }

    GridMap *-- ThreatSource
    IPathPlanner <|.. BestFirstPlanner
    BestFirstPlanner <|-- AStarPlanner
    BestFirstPlanner <|-- DijkstraPlanner
    BestFirstPlanner ..> GridMap
    BestFirstPlanner ..> CostModel
    MissionPlanner ..> IPathPlanner
    MissionPlanner ..> PathSmoother
```

---

## 3. Kritik Güvenlik ve Kinematik Ayrıntılar

### 3.1. Köşe Kesme Engeli (No-Corner-Cutting)
8-yönlü ızgaralarda $(x, y) \to (x+1, y+1)$ çapraz hareketi, yalnızca $(x+1, y)$ **ve** $(x, y+1)$ hücrelerinin her ikisi de geçilebilir olduğunda üretilir. Bu sayede İHA, iki uçuşa yasak bölgenin köşe temas noktasından fiziksel olarak geçersiz bir koridor açamaz.

### 3.2. Kademesiz Engel Şişirme (Non-Cascading Obstacle Inflation)
`GridMap::inflate_obstacles(r)` önce mevcut `CellType::NoFlyZone` hücrelerinin anlık görüntüsünü (snapshot) alır, ardından bu hücrelere Öklidyen mesafesi $\le r$ olan `Free` hücreleri `CellType::SafetyBuffer` olarak işaretler. Bu yöntem iki avantaj sağlar:
- Tampon hücreleri zincirleme olarak birbirini şişirmez.
- Görselleştirme katmanı gerçek yasak bölge (`#`) ile güvenlik payını (`=`) ayırt edebilir.

### 3.3. Supercover DDA Line-of-Sight Yumuşatma
`PathSmoother`, klasik Bresenham yerine **Amanatides-Woo Supercover DDA** kullanır. Işın bir hücre köşesinden tam geçtiğinde (`|t_max_x - t_max_y| <= eps`) köşeyi çevreleyen **her iki yan hücreyi de** kontrol eder. Ayrıca her kısaltma adayı yalnızca yerel alt-rotanın tepe tehdit yoğunluğunu (`local_peak_threat * risk_tolerance_ratio`) aşmıyorsa kabul edilir; böylece yumuşatma işlemi İHA'yı asla radar çekirdeğine sokmaz.
