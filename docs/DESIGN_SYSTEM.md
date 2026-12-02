# Görsel Tasarım Sistemi (Design Contract — Blueprint × Lattice × Geist)

Bu doküman, projedeki tüm vektörel taktik harita (`src/io/svg_exporter.cpp`) ve analitik grafik (`scripts/analyze_mission_telemetry.py`, `scripts/train_and_calibrate_50_cases.py`) çıktılarının tutarlı, yüksek kontrastlı ve yapay zeka şablonlarından (*AI slop*) arındırılmış tasarım dilini tanımlar.

---

## 1. Referans Tasarım İlkeleri

| Referans Sistem | Alınan Somut Desen | Bu Projeye Uyarlaması |
| :--- | :--- | :--- |
| **Palantir Blueprint** | Yüksek yoğunluklu karanlık operasyon arayüzü, `2px–3px` keskin köşe yarıçapları, semantik niyet (intent) renkleri | Tüm harita panelleri, `2px` radar etiketleri, sıkı 1px `#27272A` yapısal çerçeveler |
| **Anduril Lattice OS** | Monokrom nötr harita zemininde net vektör izler, yüksek öncelikli BLUFOR / OPFOR ayrımı | 240-ışınlı pürüzsüz vektörel `[LOS]` radar görüş poligonları, keskin dağ gölge sınırları, köşe hizalama çizgileri (fiducials) |
| **Vercel Geist / Linear / 21st.dev** | Nötr Zinc/Obsidian yüzeyler (`#09090B` / `#111113`), `tabular-nums` monospaced veri hizalaması, içi boş veri noktaları, tek şeritli ince ayraçlı telemetri | Üst telemetri şeridi, kesikli `#27272A` grafik kılavuzları, sade alan solması (area fade), sıfır gökkuşağı kart |

---

## 2. Renk ve Yüzey Tokenları

| Token | Hex Değeri | Kullanım Rolü |
| :--- | :--- | :--- |
| `--surface-canvas` | `#09090B` | Ana arka plan (nötr Obsidian/Zinc-950) |
| `--surface-panel` | `#111113` | Telemetri şeridi, analitik panel ve tablo yüzeyleri |
| `--border-subtle` | `#27272A` | 1px yapısal çerçeveler, dikey telemetri ayraçları, grafik kılavuzları |
| `--border-strong` | `#3F3F46` | Cetvel çentikleri, köşe hizalama işaretleri (fiducials) |
| `--text-primary` | `#FAFAFA` | Başlıklar, birincil metrik değerler, ana İHA uçuş hattı |
| `--text-secondary` | `#A1A1AA` | Alt başlıklar, ikincil tablo sütunları, radar etiketleri |
| `--text-muted` | `#71717A` | Eksen birimleri (`km`, `%`), küçük büyük-harf alan başlıkları |
| `--intent-primary` | `#3B82F6` | Blueprint Blue — A\* ızgara izi, keşfedilen düğüm alanı, hedef (`G`) |
| `--intent-hostile` | `#EF4444` | Signal Vermilion — SAM radar kubbeleri, NFZ taraması, kör uçuş riski |
| `--intent-alert` | `#F59E0B` | Precision Amber — EW/Jammer, pop-up tespit/yeniden planlama uyarısı |
| `--intent-safe` | `#10B981` | Restrained Emerald — Stealth rota, kalibre hayatta kalma artışı, başlangıç (`S`) |

---

## 3. Tipografi ve Geometri Kuralları

- **Başlık & Gövde:** `Inter, -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif` (`font-weight: 600`, `letter-spacing: -0.2px`)
- **Telemetri & Koordinatlar:** `'Geist Mono', 'JetBrains Mono', ui-monospace, monospace` (hizalı sayısal okunabilirlik)
- **Köşe Yarıçapları:** Dış paneller `3px`, harita içi rozetler/pusula `2px`, çubuk grafikler `1.5px`.

---

## 4. Yasaklı "AI Slop" Varsayılanları

Bu projede aşağıdaki kalıplar bilinçli olarak yasaklanmıştır:
- Koyu lacivert/gece-mavisi arka plan gradyanları (`#020617 → #071124`)
- Çizgilerde, çubuklarda veya ikonlarda `feGaussianBlur` neon lazer parlamaları
- Her metrik kutusunda farklı neon sol şerit (`left-accent-bar`) kullanan renkli KPI kartları
- Radar alanları için pikselli/bloklu `<rect>` mozaik çizimi (yerine 240-ışınlı vektörel `<polygon>` + `<radialGradient>` kullanılır)
- Süslü pazarlama üst başlıkları (yerine sade teknik başlık + sağa hizalı bağlam metni kullanılır)
