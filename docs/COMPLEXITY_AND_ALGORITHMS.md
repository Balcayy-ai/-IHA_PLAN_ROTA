# Algoritmik Karmaşıklık (Big-O), Optimallik İspatı ve STL Tasarım Notları

Bu doküman, projedeki graf arama algoritmalarının matematiksel temellerini, asimptotik karmaşıklığını ve teknik mülakatlarda sıkça sorulan veri yapısı ödünleşimlerini (trade-off) açıklar.

---

## 1. Graf Modellemesi ve Boyut İlişkileri

$W \times H$ boyutlu bir 2D taktik haritada:
- Düğüm sayısı: $|V| = W \cdot H$
- Kenar sayısı:
  - 4-yönlü harekette: $|E| \le 4|V|$
  - 8-yönlü harekette: $|E| \le 8|V|$

Dolayısıyla harita grafı **seyrek (sparse)** bir graftır: $|E| = \Theta(|V|)$.

---

## 2. Zaman ve Alan Karmaşıklığı (Big-O)

Çekirdek motor (`BestFirstPlanner`), C++ STL `std::priority_queue` (ikili yığın / binary heap) + **lazy deletion** ve `std::unordered_map` / `std::unordered_set` kullanır.

| İşlem / Bileşen | Karmaşıklık | Açıklama |
| :--- | :--- | :--- |
| `open_set.push()` | $O(\log |V|)$ | Her gevşetilen (relaxed) kenar için en fazla 1 kez eklenir |
| `open_set.pop()` | $O(\log |V|)$ | En fazla $|E|$ toplam kayıt (stale kayıtlar dahil) |
| `g_score` / `came_from` / `closed_set` erişimi | $O(1)$ ortalama | `GridPosHash` (64-bit paketleme + SplitMix64) ile çarpışmasız dağılım |
| Komşuluk üretimi (`fill_neighbors`) | $O(1)$ | Sabit boyutlu `std::array<Neighbor, 8>`, sıfır heap tahsisi |
| **Toplam Zaman Karmaşıklığı (En Kötü Durum)** | **$O((|V| + |E|)\log |V|) = O(|V|\log |V|)$** | Izgarada $|E| \le 8|V|$ olduğu için $O(W H \log(W H))$ |
| **Toplam Alan Karmaşıklığı** | **$O(|V|)$** | `g_score`, `came_from`, `closed_set` ve kuyruk ($O(|E|) = O(|V|)$) |
| Radar alanı ekleme (`add_threat`) | $O(r^2)$ | Tüm harita yerine yalnızca $[c_x \pm \lceil r \rceil] \times [c_y \pm \lceil r \rceil]$ sınırlayıcı kutusu taranır |
| LOS Yol Yumuşatma (`smooth_line_of_sight`) | $O(L^2 \cdot D_{\max})$ en kötü, pratikte $\approx O(L)$ | $L$: yol hücre sayısı; greedy tarama ile çok az segment üretilir |

---

## 3. Admissibility ve Consistency (Monotonicity) İspatı

Bir sezgisel fonksiyon $h(u)$, hedefe gerçek en düşük maliyet $h^*(u)$ olmak üzere:
- **Admissible (Kabul Edilebilir):** $\forall u,\; 0 \le h(u) \le h^*(u)$
- **Consistent (Tutarlı / Monoton):** Her $(u, v)$ kenarı için $h(u) \le c(u, v) + h(v)$ ve $h(g) = 0$

### Teorem
Projemizdeki geçiş maliyeti:
$$c(u, v) = d(u, v) \cdot \big(c_{\text{base}}(v) + \lambda \cdot R(v)\big)$$
`GridMap::set_base_cost` tüm hücrelerde $c_{\text{base}}(v) \ge c_{\min} \ge 1.0$ olmasını, `CostModel` ve `ThreatSource` ise $\lambda \ge 0$ ve $R(v) \ge 0$ olmasını garanti eder. Dolayısıyla:
$$c(u, v) \ge c_{\min} \cdot d(u, v)$$

Her geçerli 8-yönlü $u \leadsto g$ yolu boyunca toplam geometrik uzunluk en az **Octile mesafesi** $d_{\text{oct}}(u, g)$ kadardır:
$$d_{\text{oct}}(u, g) = (\Delta x + \Delta y) + (\sqrt{2} - 2)\min(\Delta x, \Delta y)$$
Öklidyen mesafe $d_{\text{euc}}(u, g) \le d_{\text{oct}}(u, g)$ olduğundan, $h(u) = c_{\min} \cdot d_{\text{oct}}(u, g)$ ve $h(u) = c_{\min} \cdot d_{\text{euc}}(u, g)$ için:
1. $h(u) \le c_{\min} \cdot d_{\text{oct}}(u, g) \le h^*(u)$ (**Admissible**).
2. 8-yönlü herhangi bir tek adımda $|d_{\text{oct}}(u, g) - d_{\text{oct}}(v, g)| \le d(u, v)$ sağlanır; dolayısıyla $h(u) - h(v) \le c_{\min} \cdot d(u, v) \le c(u, v)$ (**Consistent**).

### Sonuçlar
- **Global Optimallik:** A\* hedefi `open_set`'ten ilk kez çektiğinde $g(\text{goal}) = C^*$ kesinlikle global optimaldir (`A* maliyeti == Dijkstra maliyeti`).
- **Tek Seferde Kapatma (No Re-opening):** Tutarlılık sayesinde `closed_set`'e giren bir düğüm için daha ucuz bir yol sonradan bulunamaz; bu nedenle lazy deletion güvenle $O(1)$ sürede uygulanabilir.
- **Neden Manhattan 8-Yönlü Haritada Admissible Değildir?** Çapraz hareket $\Delta x = 1, \Delta y = 1$ için gerçek adım maliyeti $\sqrt{2} \approx 1.414$ iken Manhattan $1 + 1 = 2 > \sqrt{2}$ tahmin ederek maliyeti abartır (`is_admissible_for(Manhattan, EightWay) == false`).

---

## 4. Weighted A* ($w$-Bounded Suboptimality)

Gerçek zamanlı görev bilgisayarı yeniden planlamasında (örneğin uçuş sırasında yeni bir mobil SAM radarı tespit edildiğinde) hız için $f(n) = g(n) + w \cdot h(n)$ ($w > 1.0$) kullanılır:
- Tutarlı bir $h$ ile bulunan rota maliyetinin $C \le w \cdot C^*$ sınırını aşmayacağı matematiksel olarak garantilidir.
- `200x200` benchmark sonuçlarımızda $w = 1.5$ kullanıldığında genişletilen düğüm sayısı Dijkstra'ya göre **%83.6**, standart A\*'a göre **%44.5** azalırken maliyet artışı yalnızca **%2.4** ($C/C^* = 1.024$) seviyesinde kalmıştır.

---

## 5. Mülakat İçin Kritik STL ve Tasarım Soruları

### S1: `std::priority_queue` `decrease_key` desteklemiyor; neden lazy deletion tercih edildi?
- İkili yığında `decrease_key` yapmak için indeks takip tablosu (indexed binary heap) gerekir.
- Lazy deletion yaklaşımında daha düşük `g` bulunduğunda yeni kayıt `push` edilir; eski kayıt pop edildiğinde `closed_set.contains(pos)` veya `current.g > g_score[pos]` kontrolüyle atlanır.
- Izgarada $|E| \le 8|V|$ olduğu için $\log |E| \le \log |V| + 3$: asimptotik karmaşıklık $O(|V|\log |V|)$ olarak **değişmez**, üstelik `std::vector` destekli `std::priority_queue` bellek ardışıklığı (cache locality) açısından Fibonacci Heap'e göre pratikte çok daha hızlıdır.
- Motorumuz `SearchMetrics::stale_pops` ile tam olarak kaç adet bayat kaydın atlandığını da ölçer.

### S2: Neden `std::unordered_map<GridPos, ...>` ve özel `GridPosHash`?
- `std::unordered_map`, yalnızca **ziyaret edilen** düğümler için bellek ayırır; büyük veya seyrek koordinat uzaylarında (veya dinamik alt-sektörlerde) tüm haritayı sıfırdan tahsis etme zorunluluğunu ortadan kaldırır.
- `GridPosHash`, `(x, y)` tamsayılarını 64-bit tek anahtarda paketleyip **SplitMix64** karıştırmasından geçirerek 2D ızgara koordinatlarındaki lineer hash kümelenmesini önler.
- **Ödünleşim (Trade-off):** Çok büyük yoğun haritalarda (`>1000x1000`) sabit boyutlu düz `std::vector<double>` (generation counter ile sıfırlanan) daha yüksek L1/L2 önbellek isabeti sunabilir; ancak `unordered_map` sınırsız/negatif koordinat esnekliği ve seyrek bellek kullanımı açısından güçlü bir genel amaçlı tasarımdır.

### S3: Eşit `f_score` durumunda tie-breaking nasıl çalışır?
- `OpenEntryGreater` karşılaştırıcısı, tam eşit `f` değerlerinde **daha yüksek `g_score`** (yani hedefe daha küçük `h` ile daha yakın) olan düğümü önce çeker.
- Bu kural **strict weak ordering** şartını bozmadan (epsilon kullanmadan tam karşılaştırma + koordinat bağ-bozucu) aynı toplam maliyetteki açık düzlüklerde (plateau) arama derinliğini hedefe odaklar.
