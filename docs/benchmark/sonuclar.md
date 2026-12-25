# Karşılaştırma sonuçları

Bu dosyayı `benchmarks/run_benchmark.py` üretir. Ham veriler yanındaki CSV dosyalarındadır.

- Senaryo tohumları: 2000-2039, her zorlukta 40 senaryo
- RRT*: parantez içinde iterasyon sayısı, senaryo başına 5 tohum; ± tohumlar arası
  standart sapmanın senaryo ortalamasıdır
- Süreler: tek süreçte, her koşunun 3 ölçümünün medyanı (RRT* için tohum 0)
- Dönüş yarıçapı ve tırmanış, yumuşatılmış yolda ve bulunan bütün yollar üzerinden sayılır
- Ortam: Intel Core i5-13500H, Windows 10.0.26300,
  Python 3.11.9, NumPy 2.4.6

## A* ve RRT*

**Az engel** (40 senaryo, uzunluk ve dönüş 40 ortak çözülen senaryoda)

| Ölçü | A* | RRT* (500) | RRT* (3000) |
|---|---|---|---|
| Başarı | 40/40 (%100,0) | 200/200 (%100,0) | 200/200 (%100,0) |
| Ortalama yol uzunluğu | 865 m | 852 ± 17 m | 833 ± 7 m |
| Yumuşatma sonrası uzunluk | 814 m | 829 ± 10 m | 818 ± 3 m |
| Toplam dönüş açısı | 624° | 100 ± 30° | 109 ± 33° |
| Yumuşatma sonrası dönüş | 26° | 36 ± 11° | 28 ± 6° |
| Dönüşleri en az 70,6 m olan yol | 35/40 (%87,5) | 192/200 (%96,0) | 194/200 (%97,0) |
| Ayrıca tırmanışı en çok 15° olan | 35/40 (%87,5) | 185/200 (%92,5) | 191/200 (%95,5) |
| Ortalama süre | 0,13 s | 0,05 s | 0,34 s |
| En kötü süre | 0,29 s | 0,05 s | 0,37 s |

**Orta** (40 senaryo, uzunluk ve dönüş 39 ortak çözülen senaryoda)

| Ölçü | A* | RRT* (500) | RRT* (3000) |
|---|---|---|---|
| Başarı | 40/40 (%100,0) | 199/200 (%99,5) | 200/200 (%100,0) |
| Ortalama yol uzunluğu | 857 m | 847 ± 26 m | 821 ± 8 m |
| Yumuşatma sonrası uzunluk | 803 m | 825 ± 16 m | 808 ± 5 m |
| Toplam dönüş açısı | 618° | 107 ± 33° | 115 ± 35° |
| Yumuşatma sonrası dönüş | 39° | 55 ± 18° | 43 ± 11° |
| Dönüşleri en az 70,6 m olan yol | 35/40 (%87,5) | 190/199 (%95,5) | 191/200 (%95,5) |
| Ayrıca tırmanışı en çok 15° olan | 33/40 (%82,5) | 176/199 (%88,4) | 185/200 (%92,5) |
| Ortalama süre | 0,13 s | 0,05 s | 0,36 s |
| En kötü süre | 0,39 s | 0,06 s | 0,42 s |

**Çok engel** (40 senaryo, uzunluk ve dönüş 31 ortak çözülen senaryoda)

| Ölçü | A* | RRT* (500) | RRT* (3000) |
|---|---|---|---|
| Başarı | 40/40 (%100,0) | 187/200 (%93,5) | 199/200 (%99,5) |
| Ortalama yol uzunluğu | 869 m | 894 ± 47 m | 841 ± 12 m |
| Yumuşatma sonrası uzunluk | 819 m | 865 ± 33 m | 828 ± 10 m |
| Toplam dönüş açısı | 535° | 146 ± 57° | 126 ± 37° |
| Yumuşatma sonrası dönüş | 68° | 98 ± 36° | 70 ± 19° |
| Dönüşleri en az 70,6 m olan yol | 26/40 (%65,0) | 149/187 (%79,7) | 162/199 (%81,4) |
| Ayrıca tırmanışı en çok 15° olan | 22/40 (%55,0) | 105/187 (%56,1) | 132/199 (%66,3) |
| Ortalama süre | 0,13 s | 0,05 s | 0,37 s |
| En kötü süre | 0,47 s | 0,06 s | 0,44 s |

## Izgara çözünürlüğü (orta zorluk, 10 senaryo)

| Aralık | Düğüm sayısı | Başarı | Ortalama süre | En kötü süre | Ortalama maliyet |
|---|---|---|---|---|---|
| 40 m | 2704 | 10/10 (%100,0) | 0,03 s | 0,05 s | 927 |
| 30 m | 5780 | 10/10 (%100,0) | 0,05 s | 0,08 s | 918 |
| 20 m | 18207 | 10/10 (%100,0) | 0,13 s | 0,22 s | 911 |
| 15 m | 40401 | 10/10 (%100,0) | 0,26 s | 0,48 s | 907 |
| 10 m | 132613 | 10/10 (%100,0) | 0,75 s | 1,43 s | 904 |

## Çoklu İHA (3 İHA, 6 öncelik sırası, en küçük ayrım 30 m)

Rastgele görevler:

| Ölçü | Az engel | Orta | Çok engel |
|---|---|---|---|
| Habersiz planlansa ayrımı bozan senaryo | 5/40 | 6/40 | 6/40 |
| Habersizken en küçük mesafe | 20,0 m | 0,0 m | 14,1 m |
| Başarı, varsayılan sıra | 40/40 (%100,0) | 40/40 (%100,0) | 40/40 (%100,0) |
| Başarı, altı sıranın hepsi | 240/240 (%100,0) | 240/240 (%100,0) | 240/240 (%100,0) |
| Gerçekleşen en küçük mesafe | 30,6 m | 31,4 m | 31,0 m |
| Sırayla başarısı değişen senaryo | 0/40 | 0/40 | 0/40 |
| Sırayla varış süresi değişen senaryo | 0/40 | 1/40 | 3/40 |

Harita ortasında kesişen görevler:

| Ölçü | Az engel | Orta | Çok engel |
|---|---|---|---|
| Habersiz planlansa ayrımı bozan senaryo | 32/40 | 31/40 | 28/40 |
| Habersizken en küçük mesafe | 0,0 m | 0,0 m | 0,0 m |
| Başarı, varsayılan sıra | 40/40 (%100,0) | 40/40 (%100,0) | 40/40 (%100,0) |
| Başarı, altı sıranın hepsi | 240/240 (%100,0) | 240/240 (%100,0) | 240/240 (%100,0) |
| Gerçekleşen en küçük mesafe | 30,0 m | 30,0 m | 30,0 m |
| Sırayla başarısı değişen senaryo | 0/40 | 0/40 | 0/40 |
| Sırayla varış süresi değişen senaryo | 21/40 | 25/40 | 24/40 |
