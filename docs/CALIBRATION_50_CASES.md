# 50-Case Monte Carlo Simülasyon Eğitimi ve Politika Kalibrasyon Raporu

Bu rapor, C++20 rota planlama ve kapalı döngü uçuş simülatörü (`uav_planner_cli`) üzerinde **5 farklı operasyonel rejimde 50 benzersiz taktik görev senaryosu** çalıştırılarak elde edilen ampirik politika kalibrasyonu ($\lambda^*, w^*$) ve matematiksel doğrulama sonuçlarını sunar.

![50-Case Simulation Dashboard](assets/simulation_50_cases_dashboard.svg)

## 1. Genel Doğrulama Özeti

| Metrik | Ölçülen Sonuç |
| :--- | :--- |
| **Toplam Simüle Edilen Görev** | `50 / 50` (%100 başarı) |
| **Toplam C++20 Politika Değerlendirmesi** | `440` koşu |
| **A\* == Dijkstra Optimallik Doğrulaması** | **`%100.0`** (40/40 statik vaka) |
| **Ortalama Düğüm Budama (A\* vs Dijkstra)** | **`-%50.2`** |
| **Ortalama Hayatta Kalma Artışı (Kalibrasyon Sonrası)** | **`%15.4` → `%93.7` (`+%78.3`)** |
| **Ortalama Hesaplama / Yeniden Planlama Süresi** | **`0.10 ms`** |

## 2. Rejim Bazlı Öğrenilen Optimal Politikalar ($\lambda^*, w^*$)

Her rejimde aday $(\lambda, w)$ politikaları aşağıdaki çok amaçlı görev uygunluk fonksiyonuna göre kalibre edilmiştir:

$$J(\lambda, w) = 0.62 \cdot P_{\text{survive}} + 0.23 \cdot \text{FuelRem} + 0.15 \cdot \text{SpeedScore}$$

| Operasyonel Rejim | Vaka | Optimal $\lambda^*$ | Optimal $w^*$ | Baz $P_{\text{survive}}$ | Kalibre $P_{\text{survive}}$ | Ort. Kalan Yakıt | Ort. Süre | Skor $J$ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Alpine Radar Shadow** | `10/10` | `8.0` | `1.50` | `11.8%` | **`89.5%`** | `88.8%` | `0.07 ms` | `0.899` |
| **Dense SAM Gauntlet** | `10/10` | `12.0` | `1.00` | `0.7%` | **`84.2%`** | `87.1%` | `0.18 ms` | `0.856` |
| **High-Wind Transit** | `10/10` | `8.0` | `1.50` | `20.8%` | **`100.0%`** | `85.7%` | `0.14 ms` | `0.967` |
| **Multi-Waypoint ISR** | `10/10` | `8.0` | `1.50` | `42.9%` | **`99.3%`** | `86.2%` | `0.03 ms` | `0.964` |
| **Dynamic Pop-Up Ambush** | `10/10` | `8.0` | `1.50` | `1.0%` | **`95.5%`** | `87.0%` | `0.07 ms` | `0.938` |

## 3. Tüm 50 Senaryonun Kalibre Edilmiş Görev Sonuçları

| # | Rejim | Seed | Mesafe (km) | ETE | Kalan Yakıt | Baz $P_{\text{surv}}$ | Kalibre $P_{\text{surv}}$ | Süre (ms) | Durum |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `01` | Alpine Radar Shadow | `1000` | `13.07` | `04:44` | `88.1%` | `100.0%` | **`100.0%`** | `0.03` | `PASS` |
| `02` | Alpine Radar Shadow | `1007` | `11.27` | `04:05` | `89.8%` | `2.4%` | **`66.9%`** | `0.13` | `PASS` |
| `03` | Alpine Radar Shadow | `1014` | `11.15` | `04:02` | `89.9%` | `0.5%` | **`74.0%`** | `0.12` | `PASS` |
| `04` | Alpine Radar Shadow | `1021` | `12.22` | `04:26` | `88.9%` | `2.9%` | **`95.7%`** | `0.09` | `PASS` |
| `05` | Alpine Radar Shadow | `1028` | `13.83` | `05:01` | `87.4%` | `0.5%` | **`100.0%`** | `0.03` | `PASS` |
| `06` | Alpine Radar Shadow | `1035` | `13.48` | `04:53` | `87.7%` | `5.1%` | **`100.0%`** | `0.03` | `PASS` |
| `07` | Alpine Radar Shadow | `1042` | `11.98` | `04:20` | `89.1%` | `1.1%` | **`89.8%`** | `0.10` | `PASS` |
| `08` | Alpine Radar Shadow | `1049` | `13.80` | `05:00` | `87.5%` | `1.8%` | **`100.0%`** | `0.04` | `PASS` |
| `09` | Alpine Radar Shadow | `1056` | `10.72` | `03:53` | `90.3%` | `0.8%` | **`71.3%`** | `0.12` | `PASS` |
| `10` | Alpine Radar Shadow | `1063` | `11.73` | `04:15` | `89.3%` | `3.2%` | **`97.8%`** | `0.07` | `PASS` |
| `11` | Dense SAM Gauntlet | `1100` | `13.14` | `04:46` | `88.1%` | `0.1%` | **`62.2%`** | `0.20` | `PASS` |
| `12` | Dense SAM Gauntlet | `1107` | `13.53` | `04:54` | `87.7%` | `0.1%` | **`88.6%`** | `0.20` | `PASS` |
| `13` | Dense SAM Gauntlet | `1114` | `16.77` | `06:05` | `84.8%` | `0.0%` | **`100.0%`** | `0.21` | `PASS` |
| `14` | Dense SAM Gauntlet | `1121` | `19.35` | `07:01` | `82.4%` | `0.2%` | **`97.3%`** | `0.22` | `PASS` |
| `15` | Dense SAM Gauntlet | `1128` | `13.12` | `04:45` | `88.1%` | `1.7%` | **`100.0%`** | `0.11` | `PASS` |
| `16` | Dense SAM Gauntlet | `1135` | `15.17` | `05:30` | `86.2%` | `0.1%` | **`55.6%`** | `0.21` | `PASS` |
| `17` | Dense SAM Gauntlet | `1142` | `12.54` | `04:33` | `88.6%` | `0.1%` | **`98.1%`** | `0.17` | `PASS` |
| `18` | Dense SAM Gauntlet | `1149` | `13.51` | `04:54` | `87.7%` | `1.2%` | **`77.6%`** | `0.24` | `PASS` |
| `19` | Dense SAM Gauntlet | `1156` | `14.06` | `05:06` | `87.2%` | `0.5%` | **`98.0%`** | `0.12` | `PASS` |
| `20` | Dense SAM Gauntlet | `1163` | `10.63` | `03:51` | `90.3%` | `2.9%` | **`64.8%`** | `0.15` | `PASS` |
| `21` | High-Wind Transit | `1200` | `13.13` | `06:34` | `83.5%` | `16.2%` | **`100.0%`** | `0.20` | `PASS` |
| `22` | High-Wind Transit | `1207` | `11.58` | `05:46` | `85.5%` | `6.2%` | **`100.0%`** | `0.18` | `PASS` |
| `23` | High-Wind Transit | `1214` | `12.67` | `05:55` | `85.2%` | `74.3%` | **`100.0%`** | `0.12` | `PASS` |
| `24` | High-Wind Transit | `1221` | `10.46` | `04:57` | `87.6%` | `69.4%` | **`100.0%`** | `0.09` | `PASS` |
| `25` | High-Wind Transit | `1228` | `12.35` | `05:41` | `85.7%` | `3.3%` | **`100.0%`** | `0.19` | `PASS` |
| `26` | High-Wind Transit | `1235` | `14.34` | `06:15` | `84.3%` | `10.1%` | **`100.0%`** | `0.12` | `PASS` |
| `27` | High-Wind Transit | `1242` | `12.10` | `05:29` | `86.2%` | `8.3%` | **`100.0%`** | `0.18` | `PASS` |
| `28` | High-Wind Transit | `1249` | `11.82` | `05:40` | `85.8%` | `2.5%` | **`100.0%`** | `0.20` | `PASS` |
| `29` | High-Wind Transit | `1256` | `10.88` | `04:57` | `87.6%` | `6.3%` | **`100.0%`** | `0.07` | `PASS` |
| `30` | High-Wind Transit | `1263` | `12.68` | `05:47` | `85.5%` | `11.5%` | **`100.0%`** | `0.12` | `PASS` |
| `31` | Multi-Waypoint ISR | `1300` | `17.09` | `06:11` | `84.5%` | `5.9%` | **`100.0%`** | `0.03` | `PASS` |
| `32` | Multi-Waypoint ISR | `1307` | `15.16` | `05:30` | `86.2%` | `90.0%` | **`100.0%`** | `0.03` | `PASS` |
| `33` | Multi-Waypoint ISR | `1314` | `15.12` | `05:29` | `86.3%` | `54.4%` | **`97.5%`** | `0.03` | `PASS` |
| `34` | Multi-Waypoint ISR | `1321` | `16.10` | `05:50` | `85.4%` | `100.0%` | **`100.0%`** | `0.03` | `PASS` |
| `35` | Multi-Waypoint ISR | `1328` | `15.03` | `05:27` | `86.3%` | `90.0%` | **`100.0%`** | `0.03` | `PASS` |
| `36` | Multi-Waypoint ISR | `1335` | `14.47` | `05:14` | `86.8%` | `19.8%` | **`100.0%`** | `0.03` | `PASS` |
| `37` | Multi-Waypoint ISR | `1342` | `14.66` | `05:19` | `86.7%` | `1.2%` | **`100.0%`** | `0.03` | `PASS` |
| `38` | Multi-Waypoint ISR | `1349` | `14.05` | `05:05` | `87.2%` | `63.1%` | **`100.0%`** | `0.03` | `PASS` |
| `39` | Multi-Waypoint ISR | `1356` | `15.14` | `05:29` | `86.2%` | `1.8%` | **`97.5%`** | `0.04` | `PASS` |
| `40` | Multi-Waypoint ISR | `1363` | `14.90` | `05:24` | `86.5%` | `2.9%` | **`97.5%`** | `0.04` | `PASS` |
| `41` | Dynamic Pop-Up Ambush | `1400` | `12.95` | `05:20` | `86.6%` | `0.9%` | **`100.0%`** | `0.05` | `PASS` |
| `42` | Dynamic Pop-Up Ambush | `1407` | `11.76` | `04:56` | `87.6%` | `0.4%` | **`100.0%`** | `0.05` | `PASS` |
| `43` | Dynamic Pop-Up Ambush | `1414` | `11.61` | `05:07` | `87.2%` | `1.4%` | **`100.0%`** | `0.09` | `PASS` |
| `44` | Dynamic Pop-Up Ambush | `1421` | `11.41` | `04:30` | `88.7%` | `1.0%` | **`100.0%`** | `0.06` | `PASS` |
| `45` | Dynamic Pop-Up Ambush | `1428` | `12.71` | `05:36` | `86.0%` | `0.3%` | **`94.5%`** | `0.08` | `PASS` |
| `46` | Dynamic Pop-Up Ambush | `1435` | `13.04` | `05:19` | `86.7%` | `0.6%` | **`100.0%`** | `0.05` | `PASS` |
| `47` | Dynamic Pop-Up Ambush | `1442` | `12.36` | `05:13` | `86.9%` | `0.4%` | **`76.5%`** | `0.10` | `PASS` |
| `48` | Dynamic Pop-Up Ambush | `1449` | `10.98` | `04:21` | `89.1%` | `0.9%` | **`100.0%`** | `0.06` | `PASS` |
| `49` | Dynamic Pop-Up Ambush | `1456` | `13.52` | `05:58` | `85.0%` | `0.7%` | **`100.0%`** | `0.07` | `PASS` |
| `50` | Dynamic Pop-Up Ambush | `1463` | `14.02` | `05:36` | `86.0%` | `3.3%` | **`84.1%`** | `0.10` | `PASS` |
