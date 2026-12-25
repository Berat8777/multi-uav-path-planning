# Çoklu İHA için 3 boyutlu rota planlama

Yasak bölge, bina ve arazi içeren 3 boyutlu bir haritada birden fazla İHA'ya çarpışmasız
rota planlayan bir simülasyon. Amaç, sıfırdan yazılmış A* ve RRT* algoritmalarını aynı
koşullarda karşılaştırmak.

**Senaryo:** Arama kurtarma. Üç İHA, uçuşa yasak bölgelere girmeden ve birbirine
yaklaşmadan farklı arama noktalarına gider.

## Durum

Proje geliştirme aşamasında. Henüz rota planlayıcı yok, bu yüzden karşılaştırma sonucu da yok.

- [x] Dünya modeli, çarpışma kontrolü ve senaryolar
- [ ] A*
- [ ] RRT*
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

world.is_free(mission.start)                        # True
world.is_segment_free(mission.start, mission.goal)  # False: düz çizgi engele çarpıyor

random_scenario(seed=7, difficulty="hard")          # aynı tohum, aynı senaryo
```

`is_segment_free` doğru parçasını örneklemez, kesişimi analitik çözer. Belirli aralıklarla
nokta sınamak, aralıktan ince bir engeli kaçırabilir. Burada her engel için parçanın engelin
içinde kaldığı `t` aralığı hesaplanır ve `[0, 1]` ile kesişip kesişmediğine bakılır.

## Sınırlamalar

- Engeller sabittir ve önceden bilinir. Rüzgar ve uçuş dinamiği yoktur.
- Kutular yalnızca eksenlere paralel olabilir.
- Kutunun köşelerinde güvenlik payı gereğinden biraz fazla yer kapatır.
- Arazide pay dikey ölçülür. Dik yamaçta araziye olan gerçek uzaklık paydan küçük olabilir.
- Rastgele senaryolarda başlangıç ve hedef serbesttir, ama aralarında yol olduğu garanti değildir.

## Kaynaklar

- Kutu kesişimi (slab yöntemi): T. L. Kay, J. T. Kajiya, "Ray Tracing Complex Scenes", SIGGRAPH 1986.
- Kütüphaneler: NumPy, PyYAML, pytest, Ruff.

## Lisans

[MIT](LICENSE)
