# Çoklu İHA için 3 boyutlu rota planlama

Yasak bölge, bina ve arazi içeren 3 boyutlu bir haritada birden fazla İHA'ya çarpışmasız
rota planlayan bir simülasyon. Amaç, sıfırdan yazılmış A* ve RRT* algoritmalarını aynı
koşullarda karşılaştırmak.

**Senaryo:** Arama kurtarma. Üç İHA, uçuşa yasak bölgelere girmeden ve birbirine
yaklaşmadan farklı arama noktalarına gider.

## Durum

Proje geliştirme aşamasında. İki planlayıcı da çalışıyor, sistemli karşılaştırma henüz yapılmadı.

- [x] Dünya modeli, çarpışma kontrolü ve senaryolar
- [x] A*
- [x] RRT*
- [ ] Yol yumuşatma
- [ ] Çoklu İHA
- [ ] Karşılaştırma

## Kurulum

Python 3.11 veya üstü gerekir. Komutlar Windows PowerShell içindir.

```powershell
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
.venv\Scripts\python -m pytest
```

## Dünya modeli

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

## A*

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

## RRT*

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

## Kaynaklar

- A*: P. E. Hart, N. J. Nilsson, B. Raphael, "A Formal Basis for the Heuristic Determination of
  Minimum Cost Paths", IEEE Transactions on Systems Science and Cybernetics, 1968.
- RRT*: S. Karaman, E. Frazzoli, "Sampling-based Algorithms for Optimal Motion Planning",
  The International Journal of Robotics Research, 2011.
- Kutu kesişimi (slab yöntemi): T. L. Kay, J. T. Kajiya, "Ray Tracing Complex Scenes", SIGGRAPH 1986.
- Kütüphaneler: NumPy, PyYAML, pytest, Ruff.

## Lisans

[MIT](LICENSE)
