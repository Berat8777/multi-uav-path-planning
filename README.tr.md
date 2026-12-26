# Çoklu İHA için 3 boyutlu rota planlama

🇬🇧 [Read in English](README.md)

[![CI](https://github.com/Berat8777/multi-uav-path-planning/actions/workflows/ci.yml/badge.svg)](https://github.com/Berat8777/multi-uav-path-planning/actions/workflows/ci.yml)

Yasak bölge, bina ve arazi içeren 3 boyutlu bir haritada birden fazla İHA'ya çarpışmasız rota
planlayan bir simülasyon. A* ve RRT* sıfırdan yazıldı ve aynı koşullarda karşılaştırıldı.

![Üç İHA engellerin arasından arama noktalarına uçuyor](docs/arama_kurtarma.gif)

*Arama kurtarma senaryosu. Gri kutular bina, kırmızı alanlar uçuşa yasak bölge, yeşil tepeler
arazi. Soldaki 3 boyutlu görünümde yollar engellerin önüne çizilir; gerçek geçiş yerleri için
sağdaki üstten görünüme bakın.*

**Öne çıkan sonuçlar**

- A*, 120 rastgele senaryonun hepsini çözdü. 3000 iterasyonlu RRT*, 600 koşunun 599'unu çözdü.
- Yumuşatmadan önce RRT* daha kısa yol verir, yumuşatmadan sonra A*. [Karşılaştırma](#karşılaştırma)
- Üç İHA'nın harita ortasında kesiştiği 120 görevin 91'inde, birbirinden habersiz planlanan İHA'lar
  30 metrelik ayrımı bozuyor. Zaman-uzay rezervasyonuyla, altı öncelik sırasının hepsinde herkes
  hedefine varıyor ve mesafe 30 metrenin altına inmiyor.
- Yöntemin başarısız olduğu durum da depoda: [sıraya bağlılık](#bilinen-zayıflık-sıraya-bağlılık).

## Kurulum ve çalıştırma

Python 3.11 veya üstü gerekir. Komutlar Windows PowerShell içindir.
Linux ve macOS'ta `.venv\Scripts\python` yerine `.venv/bin/python` yazın.

```powershell
git clone https://github.com/Berat8777/multi-uav-path-planning.git
cd multi-uav-path-planning
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
```

Yukarıdaki animasyonu üretmek için:

```powershell
.venv\Scripts\python -m uav_planner scenarios/arama_kurtarma.yaml --gif outputs/demo.gif
```

Testler ve karşılaştırma ölçümleri (ölçümler birkaç dakika sürer, bilgisayar boşken çalıştırın):

```powershell
.venv\Scripts\python -m pytest
.venv\Scripts\python benchmarks/run_benchmark.py
```

## Problem ve senaryo

Üç İHA bir arama kurtarma görevinde farklı arama noktalarına gider. Her birinin rotası:

- binalardan, uçuşa yasak bölgelerden ve araziden en az 10 m uzak durmalı,
- en düşük ve en yüksek irtifa arasında kalmalı,
- diğer İHA'larla arasında her an en az 30 m bırakmalı,
- kısa olmalı ve gereksiz tırmanmamalı.

| Senaryo | Ne gösterir? |
|---|---|
| [arama_kurtarma.yaml](scenarios/arama_kurtarma.yaml) | Arazi, bina ve yasak bölge arasında üç farklı görev |
| [ortak_gecit.yaml](scenarios/ortak_gecit.yaml) | Üç İHA'nın tek bir açıklıkta karşılaşması |
| [dar_koridor.yaml](scenarios/dar_koridor.yaml) | Öncelikli planlamanın başarısız olabildiği durum |

## Karşılaştırma

120 rastgele senaryo, üç zorluk seviyesi, her senaryoda bir görev. RRT* her senaryoda 5 tohumla
çalıştırıldı; parantez içindeki sayı iterasyondur, ± tohumlar arası standart sapmadır.

| Ölçü (az / orta / çok engel) | A* | RRT* (500) | RRT* (3000) |
|---|---|---|---|
| Başarı oranı | %100,0 / %100,0 / %100,0 | %100,0 / %99,5 / %93,5 | %100,0 / %100,0 / %99,5 |
| Ortalama yol uzunluğu (m) | 865 / 857 / 869 | 852 ± 17 / 847 ± 26 / 894 ± 47 | 833 ± 7 / 821 ± 8 / 841 ± 12 |
| Yumuşatma sonrası uzunluk (m) | 814 / 803 / 819 | 829 ± 10 / 825 ± 16 / 865 ± 33 | 818 ± 3 / 808 ± 5 / 828 ± 10 |
| Toplam dönüş açısı (°) | 624 / 618 / 535 | 100 ± 30 / 107 ± 33 / 146 ± 57 | 109 ± 33 / 115 ± 35 / 126 ± 37 |
| Yumuşatma sonrası dönüş (°) | 26 / 39 / 68 | 36 ± 11 / 55 ± 18 / 98 ± 36 | 28 ± 6 / 43 ± 11 / 70 ± 19 |
| Ortalama süre (s) | 0,13 / 0,13 / 0,13 | 0,05 / 0,05 / 0,05 | 0,34 / 0,36 / 0,37 |
| En kötü süre (s) | 0,29 / 0,39 / 0,47 | 0,05 / 0,06 / 0,06 | 0,37 / 0,42 / 0,44 |

Uzunluk ve dönüş, yalnızca bütün koşuların çözdüğü senaryolarda (40 / 39 / 31) karşılaştırılır.
Süreler Intel Core i5-13500H üzerinde, saf Python koduyla, üç ölçümün medyanıdır. Ayrıntılı
tablolar ve ham veri: [docs/benchmark](docs/benchmark/sonuclar.md).

**Hangisini ne zaman seçerim?**

- **A\*:** Harita biliniyorsa ve ızgara makul boyuttaysa ilk tercihim. 120 senaryonun hepsini çözdü,
  aynı girdiye hep aynı yolu verir ve yumuşatmadan sonra ortalama en kısa yolu o verir. Ham yolu uzun ve
  basamaklıdır, yumuşatmadan kullanılmamalıdır.
- **RRT\* (500 iterasyon):** Çabuk bir ilk yol gerektiğinde. En hızlısıdır, ama çok engelde
  koşuların bir kısmı yol bulamadı ve yolları daha uzundur.
- **RRT\* (3000 iterasyon):** Geniş dönüş isteyen sabit kanatlı için. Bu testte ortalamada A*'dan
  yavaştır. Izgarası olmadığı için çok büyük haritalarda da avantajlı olması beklenir, ama bu
  burada ölçülmedi.

RRT*'ın süresini iterasyon sayısı belirler, yani süre karşılaştırması bu seçime bağlıdır.

### Izgara çözünürlüğü

![Izgara aralığı küçüldükçe A* süresi artar](docs/benchmark/cozunurluk.png)

Aralığı 20 metreden 10 metreye indirmek düğüm sayısını 7,3 katına, ortalama süreyi yaklaşık 6 katına
çıkarıyor, yolun maliyetini ise yalnızca %1 kadar azaltıyor (911 -> 904).

### Çoklu İHA sonuçları

Üç İHA'nın harita ortasında aynı anda kesiştiği görevler, altı öncelik sırasının hepsiyle:

| Ölçü | Az engel | Orta | Çok engel |
|---|---|---|---|
| Habersiz planlansa ayrımı bozan senaryo | 32/40 | 31/40 | 28/40 |
| Habersizken en küçük mesafe | 0,0 m | 0,0 m | 0,0 m |
| Başarı, varsayılan sıra | 40/40 (%100,0) | 40/40 (%100,0) | 40/40 (%100,0) |
| Başarı, altı sıranın hepsi | 240/240 (%100,0) | 240/240 (%100,0) | 240/240 (%100,0) |
| Gerçekleşen en küçük mesafe | 30,0 m | 30,0 m | 30,0 m |
| Sırayla başarısı değişen senaryo | 0/40 | 0/40 | 0/40 |
| Sırayla varış süresi değişen senaryo | 21/40 | 25/40 | 24/40 |

Rastgele görevlerde İHA'lar nadiren karşılaştığı için bu görevler ayrıca üretildi. Sıra, varış
süresini senaryoların yarısından fazlasında değiştirdi, başarıyı ise hiç değiştirmedi: açık alanda
kaçacak yer var. Başarının değiştiği durum için [dar koridor örneğine](#bilinen-zayıflık-sıraya-bağlılık) bakın.

## Nasıl çalışıyor?

### Dünya modeli

| Öğe | Gösterim | Güvenlik payı |
|---|---|---|
| Bina | Eksenlere paralel kutu | Her yönde |
| Uçuşa yasak bölge | Dik silindir, üst sınırı isteğe bağlı | Yarıçapta ve yükseklikte |
| Arazi | Yükseklik haritası, çift doğrusal enterpolasyon | Dikey (yerden en az yükseklik) |

Bütün planlayıcılar çarpışmayı aynı iki fonksiyonla sorar:

```python
from uav_planner.scenario import load_scenario, random_scenario

scenario = load_scenario("scenarios/arama_kurtarma.yaml")
world, mission = scenario.world, scenario.missions[0]

world.is_free(mission.start)  # True
world.is_segment_free(mission.start, mission.goal)  # False: düz çizgi engele çarpıyor

random_scenario(seed=7, difficulty="hard")  # aynı tohum, aynı senaryo
```

`is_segment_free` doğru parçasını örneklemez, kesişimi analitik çözer. Belirli aralıklarla
nokta sınamak, aralıktan ince bir engeli kaçırabilir. Burada her engel için parçanın engelin
içinde kaldığı `t` aralığı hesaplanır ve `[0, 1]` ile kesişip kesişmediğine bakılır.

Kesin hesaptan önce, parçayı çevreleyen kutuya değmeyen engeller ucuz bir testle elenir. Bu
eleme sonucu değiştirmez ve bütün planlayıcılara aynı hızı kazandırır.

### A*

```python
from uav_planner.astar import plan_astar
from uav_planner.planning import CostModel

result = plan_astar(world, mission.start, mission.goal, CostModel(climb_weight=1.0))
result.path  # (n, 3) boyutlu dizi, metre
```

Her ızgara düğümünün 26 komşusu vardır. Başlangıç ve hedef ızgaraya yuvarlanmaz, bulundukları
hücrenin köşelerine düz parçalarla bağlanır. İki düğümün serbest olması yetmez, aralarındaki
adım da `is_segment_free` ile sınanır.

**Maliyet:** `a` noktasından `b` noktasına düz uçuşun maliyeti

```text
c(a, b) = |b - a| + w * max(0, b_z - a_z)
```

Tırmanmak enerji harcadığı için ek maliyet getirir, alçalmak getirmez. `w = 1` iken tırmanılan
her metre, fazladan bir metre düz uçuş sayılır. Bu bir seçimdir, uçak verisinden ölçülmemiştir.

**Sezgisel fonksiyon:** `h(n) = c(n, hedef)`, yani engel yokmuş gibi düz uçuşun maliyeti. Gerçek
maliyeti iki nedenle aşamaz:

1. Hiçbir yol, iki nokta arasındaki düz çizgiden kısa değildir.
2. Hiçbir yolun toplam tırmanışı, başlangıç ile hedef arasındaki net yükseklik farkından az değildir.

Aynı iki neden her ara düğüm için de geçerlidir: `h(n) <= c(n, m) + h(m)`. Fonksiyon bu yüzden
tutarlıdır ve kapatılan bir düğümü yeniden açmak gerekmez. Izgara adımlarını sayan "octile"
uzaklık daha isabetli bir tahmin verirdi, ama hedef ızgara düğümü olmak zorunda olmadığı için
son parçada gerçek maliyeti aşabilirdi.

Testler, bulunan maliyeti sezgisel kullanmayan ayrı bir Dijkstra uygulamasıyla karşılaştırır.

### RRT*

```python
from uav_planner.rrt_star import RRTStarConfig, plan_rrt_star

config = RRTStarConfig(max_iterations=3000, step_size=250, goal_bias=0.05)
result = plan_rrt_star(world, mission.start, mission.goal, config=config, seed=0)
```

A* ile aynı çarpışma kontrolünü, maliyeti ve sonuç tipini kullanır, ama ızgarası yoktur. Her
iterasyonda:

1. **Örnekle:** Uçuş hacminden rastgele bir nokta seç. Hedefe ulaşılana kadar `goal_bias`
   olasılıkla hedefin kendisini seç.
2. **Adım at:** Ağacın en yakın düğümünden o noktaya en fazla `step_size` kadar ilerle.
3. **Ebeveyn seç:** Yeni düğümü, yakınındaki düğümlerden kendisini en ucuza getirene bağla.
4. **Yeniden bağla (rewire):** Yeni düğüm üzerinden daha ucuza gelen komşuları ona taşı.

RRT'de 3. ve 4. adım yoktur, bu yüzden bulunan ilk yol sonradan iyileşmez. RRT*'ta iterasyon
arttıkça maliyet en iyiye yaklaşır (asimptotik en iyilik). Bunun için yakınlık yarıçapı
`min(gamma * (ln n / n)^(1/3), step_size)` ile küçülür. `gamma`, Karaman ve Frazzoli'nin verdiği
alt sınırdan hesaplanır.

En yakın düğüm bütün düğümlere bakılarak bulunur. Zor bir senaryoda bu arama sürenin %9'unu
(3000 iterasyon) ve %12'sini (10.000 iterasyon) aldı. KD-ağacı en fazla bu payı
kazandırabileceği için eklenmedi.

### Yol yumuşatma

```python
from uav_planner.smoothing import coordinated_turn_radius, smooth_path

radius = coordinated_turn_radius(speed=20, bank_angle=30)  # 70.6 m
smooth = smooth_path(world, result.path, radius)
smooth.min_turn_radius, smooth.max_climb_angle
```

1. **Kestirme:** Yolun noktaları arasından en ucuz çarpışmasız yolu veren alt küme dinamik
   programlamayla seçilir. A*'ın basamakları burada kaybolur.
2. **Yuvarlama:** Kalan her köşe, iki parçaya teğet bir çember yayıyla değiştirilir.
3. **Yeniden kontrol:** Yay köşenin iç tarafından geçer, orada bir engel olabilir. Çarpıyorsa
   yarıçap %20 küçültülüp yeniden denenir. 1 metreye kadar hiçbir yay sığmazsa köşe keskin
   kalır ve yarıçapı 0 olarak bildirilir.

Yay kullanılmasının nedeni, yarıçapının doğrudan İHA'nın dönüş yarıçapı olmasıdır.

**Sabit kanatlı bir İHA bu yolu uçabilir mi?** Döner kanatlı bir İHA yerinde dönebilir, sabit
kanatlı ise `v^2 / (g * tan(yatış))` yarıçapından dar dönemez. 20 m/s hız ve 30 derece yatış için
sınır 70,6 metredir. 120 rastgele senaryoda (tohum 2000-2039) ölçülen sonuç:

| Bulunan yollarda (az / orta / çok engel) | A* | RRT* (3000) |
|---|---|---|
| Bütün dönüşler en az 70,6 m | %87,5 / %87,5 / %65,0 | %97,0 / %95,5 / %81,4 |
| Ayrıca tırmanış en çok 15° | %87,5 / %82,5 / %55,0 | %95,5 / %92,5 / %66,3 |

Yani cevap "çoğu zaman, ama her zaman değil", engel arttıkça da zorlaşıyor. 15 derecelik tırmanış
sınırı bir varsayımdır.

### Çoklu İHA

```python
from uav_planner.multi_uav import FleetConfig, FleetPlanner

planner = FleetPlanner(world, FleetConfig(speed=20, min_separation=30))
fleet = planner.plan(scenario.missions, order=(0, 1, 2))
fleet.success, fleet.min_separation
[(p.name, p.decision.value, p.log) for p in fleet.plans]
```

**Öncelikli planlama:** İHA'lar sırayla planlanır. Planlanan her İHA'nın konumu zamanla birlikte
ayrılır ve sonrakiler için hareketli bir engele dönüşür.

**Zaman-uzay A\*:** Durum artık yalnızca konum değil, (düğüm, zaman) ikilisidir. 26 komşuya ek
olarak yerinde beklemek de bir hamledir. Sezgisel fonksiyon, diğer İHA'lar yokmuş gibi hedeften
geriye doğru hesaplanan gerçek maliyettir. Diğer İHA'lar yolu ancak uzatabileceği için bu değer
gerçek maliyeti aşmaz.

**Ayrım kontrolü:** İki İHA'nın bağıl konumu hamle boyunca doğrusal değişir, en yakın oldukları an
formülle bulunur. Yalnızca adım başlarına bakmak yetmezdi: yer değiştiren iki İHA adım başlarında
uzaktır ama yolda çarpışır.

**Kurallar:** Rota bulunamazsa nedenine göre bir kural uygulanır ve yeniden denenir. Her karar
nedeniyle birlikte kaydedilir.

| Neden | Kural |
|---|---|
| Kalkış noktası dolu | Boşalana kadar yerde bekle |
| Rota yok | Diğerleri varana kadar yerde bekle, yine yoksa hedef irtifasını değiştir |
| Hedefte başka bir İHA asılı | Hedef irtifasını değiştir (beklemek işe yaramaz) |
| Engeller hedefi kapatıyor veya seçenek kalmadı | Geri dön: görev iptal, üste kal |

`scenarios/ortak_gecit.yaml` içinde üç İHA tek bir açıklıktan geçmek zorundadır. Birbirinden
habersiz planlandıklarında en küçük mesafe 0 m, yani çarpışırlar. Rezervasyonla, altı öncelik
sırasının hepsinde üçü de hedefine varır ve mesafe 30 metrenin altına inmez.

![Habersiz ve rezervasyonlu planın karşılaştırması](docs/once_sonra.png)

#### Bilinen zayıflık: sıraya bağlılık

Öncelikli planlama, çözüm varken onu bulamayabilir. `scenarios/dar_koridor.yaml` bunu gösterir.
IHA-1'in hedefi dar bir koridorun içindedir, IHA-2 ise aynı koridordan geçmek zorundadır.

| Sıra | IHA-1 | IHA-2 |
|---|---|---|
| Önce IHA-1 | Hedefine varır | Koridor kapandığı için geri döner |
| Önce IHA-2 | Hedefine varır | Hedefine varır |

Önce planlanan İHA sonrakini düşünmez ve planı bir daha değişmez. CBS (Conflict-Based Search) gibi
yöntemler çatışmaları birlikte ele alır ve bu sorunu yaşamaz, ama daha pahalıdır.

## Depo yapısı

```text
src/uav_planner/
  world.py         harita, engeller, arazi ve çarpışma kontrolü
  scenario.py      YAML okuma ve rastgele senaryo üretimi
  planning.py      ortak maliyet modeli ve sonuç tipi
  astar.py         26 komşulu A*
  rrt_star.py      RRT*
  smoothing.py     kestirme ve köşe yuvarlama
  multi_uav.py     zaman-uzay rezervasyonu ve kural katmanı
  metrics.py       yol uzunluğu ve dönüş açısı
  visualize.py     animasyon ve karşılaştırma görseli
scenarios/         YAML senaryolar
benchmarks/        karşılaştırma betiği
docs/              görseller, sonuç tabloları ve ham veri
tests/             testler
```

## Sınırlamalar

- Engeller sabittir ve önceden bilinir. Rüzgar ve uçuş dinamiği yoktur.
- Kutular yalnızca eksenlere paralel olabilir.
- Kutunun köşelerinde güvenlik payı gereğinden biraz fazla yer kapatır.
- Arazide pay dikey ölçülür. Dik yamaçta araziye olan gerçek uzaklık paydan küçük olabilir.
- Rastgele senaryolarda başlangıç ve hedef serbesttir, ama aralarında yol olduğu garanti değildir.

- A* yolu yalnızca ızgara üzerinde en iyidir. Hareket 26 yönle sınırlı olduğu için boş alanda bile
  yol, düz çizgiden en çok yaklaşık %13 uzun olabilir.
- A*, içine ızgara düğümü düşmeyen dar bir geçidi göremez. Çözünürlüğü artırmak gerekir.
- RRT*'ın `yol bulunamadı` sonucu yolun olmadığını kanıtlamaz, yalnızca verilen iterasyonda
  bulunamadığını söyler. Kapalı bir hedefte bütün iterasyonları harcar.
- RRT* ayarları 1000 x 1000 metrelik haritaya göre seçildi. Başka ölçekte yeniden ayarlanmalıdır.
- Yumuşatma dönüş yarıçapını garanti etmez, sığan en büyük yarıçapı arar ve sonucu bildirir.
  Sabit kanatlı için kesin çözüm, kısıtı planlamanın içine katmaktır (örneğin Dubins eğrileri).
- Yaya girerken eğrilik bir anda değişir. Gerçek uçak yatışa geçmek için zamana ihtiyaç duyar.
- Çoklu İHA döner kanatlı kabul edilir: havada asılı bekleyebilir ve dikey uçabilir.
- Çoklu İHA rotaları yumuşatılmaz. Yumuşatma zamanlamayı değiştirir, ayrımın yeniden sınanması gerekir.
- Bütün planlar kalkıştan önce yapılır. Uçuş sırasında yeniden planlama yoktur.

## Sonraki adımlar

- Sıraya bağlılığı gidermek için CBS veya farklı sıraları deneyen bir üst katman
- Dönüş ve tırmanış sınırlarını planlamanın içine katmak (sabit kanatlı için Dubins eğrileri)
- Çoklu İHA rotalarını, ayrımı yeniden sınayarak yumuşatmak
- Uçuş sırasında yeniden planlama (örneğin D* Lite) ve hareketli engeller
- Lider-takipçi ile V dizilimi

## Kaynaklar

- A*: P. E. Hart, N. J. Nilsson, B. Raphael, "A Formal Basis for the Heuristic Determination of
  Minimum Cost Paths", IEEE Transactions on Systems Science and Cybernetics, 1968.
- RRT*: S. Karaman, E. Frazzoli, "Sampling-based Algorithms for Optimal Motion Planning",
  The International Journal of Robotics Research, 2011.
- Öncelikli planlama ve zaman-uzay A*: D. Silver, "Cooperative Pathfinding", AIIDE, 2005.
- CBS: G. Sharon, R. Stern, A. Felner, N. R. Sturtevant, "Conflict-Based Search for Optimal
  Multi-Agent Pathfinding", Artificial Intelligence, 2015.
- Kutu kesişimi (slab yöntemi): T. L. Kay, J. T. Kajiya, "Ray Tracing Complex Scenes", SIGGRAPH 1986.
- Kütüphaneler: NumPy, Matplotlib, PyYAML, pytest, Ruff.

## Lisans

[MIT](LICENSE)
