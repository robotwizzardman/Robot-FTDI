# Kryteria oceny układów linek szyi

Opis reguł z `plot_neck_cables_selected.m`.

## Model

- Sześć linek biegnie od punktów podstawy $A_i$ do punktów głowy $B_{m(i)}$, gdzie $m$ to przypisanie linek do punktów głowy w danym modelu.
- Szyja ma dwa przeguby:
  - **J1** (dół) w początku układu: roll (oś X) i pitch (oś Y); yaw jest zablokowany;
  - **J2** (góra) na wysokości $h$: roll, pitch i yaw (osie X, Y, Z).
- Razem to 5 stopni swobody: $\omega = [\omega_{1x}, \omega_{1y}, \omega_{2x}, \omega_{2y}, \omega_{2z}]$.
- Rozważane są tylko małe obroty wokół pozycji zerowej.

## Macierz zmian długości $J$ (6 × 5)

$d_i = (B_{m(i)} - A_i)/\lVert B_{m(i)} - A_i \rVert$ to wektor jednostkowy linki $i$, skierowany od podstawy do głowy.

Mały obrót $\omega$ wokół osi przechodzącej przez punkt $p$ przesuwa punkt $b$ o $\omega \times (b - p)$. Długość linki zmienia się wtedy o

$$\Delta l_i = d_i \cdot \big(\omega \times (b - p)\big) = \omega \cdot \big((b - p) \times d_i\big).$$

Wiersz $i$ macierzy $J$:

$$J_i = \big[\,(b \times d_i)_x,\ (b \times d_i)_y,\ \big((b - [0,0,h]) \times d_i\big)_{x,y,z}\,\big]$$

$J$ jest w mm/rad, a wyniki są przeliczane na **mm/°** (mnożnik $\pi/180$).

Dodatnie $\Delta l_i$ oznacza, że linka musiałaby się wydłużyć. Napięta linka nie da się wydłużyć, więc **blokuje** taki ruch. Ujemne $\Delta l_i$ to luzowanie linki, które niczego nie blokuje.

## Badane kierunki ruchu $u$

Każdy kierunek ma normę $\lVert u \rVert = 1$, czyli łączny obrót 1°.

| Ruch | $u$ (przed normalizacją) | Składowe po normalizacji |
|---|---|---|
| J1: roll / X | $[1,0,0,0,0]$ | 1 |
| J1: pitch / Y | $[0,1,0,0,0]$ | 1 |
| J2: roll / X | $[0,0,1,0,0]$ | 1 |
| J2: pitch / Y | $[0,0,0,1,0]$ | 1 |
| J2: yaw / Z | $[0,0,0,0,1]$ | 1 |
| Roll / X: J1 − J2 | $[1,0,-1,0,0]$ | po $1/\sqrt{2}$ |
| Pitch / Y: J1 − J2 | $[0,1,0,-1,0]$ | po $1/\sqrt{2}$ |
| (Roll X + pitch Y): J1 − J2 | $[1,1,-1,-1,0]$ | po $1/2$ |

Trzy ostatnie to ruchy kompensujące: dolny przegub obraca się w jedną stronę, a górny w przeciwną, więc głowa przesuwa się prawie bez zmiany orientacji. To najtrudniejsze ruchy do zablokowania linkami.

Tych osiem kierunków to wybrane przypadki testowe, a **nie** osiem osobnych minimów globalnych.

Dla każdego kierunku liczony jest wektor zmian długości $c = J u$ (mm/°), po jednej wartości na linkę.

## Kryterium MAX

$$\text{MAX}(u) = \min\Big(\max_i c_i,\ \max_i (-c_i)\Big)$$

- Dla każdego z dwóch zwrotów ruchu ($+u$ i $-u$) brane jest **największe wydłużenie jednej linki**, czyli linki, która najmocniej blokuje ten zwrot.
- Wynikiem jest słabszy z dwóch zwrotów.
- Większa wartość oznacza mocniejsze zablokowanie.
- **Wynik ≤ 0:** w jednym ze zwrotów żadna linka się nie wydłuża. Ten ruch nie jest blokowany, bo wszystkie linki tylko się luzują.

## Kryterium SUMA

$$\text{SUMA}(u) = \min\Big(\sum_i \max(c_i, 0),\ \sum_i \max(-c_i, 0)\Big)$$

- Dla każdego zwrotu sumowane są **tylko wydłużenia** wszystkich wydłużanych linek. Linki skracające się nie odejmują wyniku.
- Wynikiem jest słabszy zwrot, wybierany niezależnie od MAX.
- SUMA to suma wydłużeń w mm/°, a **nie suma sił**: nie uwzględnia sztywności ani napięcia linek.

## Globalne $\rho$

$\rho$ to minimum kryterium MAX po **wszystkich** kierunkach ruchu:

$$\rho = \min_{\lVert u \rVert = 1} \max_i J_i u$$

Jest liczone tylko wtedy, gdy układ jest zamknięty siłowo:

1. $\operatorname{rank} J = 5$;
2. istnieją dodatnie napięcia $t_i > 0$, przy których linki się równoważą: $J^\top t = 0$, $\sum t_i = 1$. Geometrycznie: zero leży wewnątrz simpleksu rozpiętego przez 6 wierszy $J$ w przestrzeni 5-wymiarowej.

Wtedy $\rho$ to odległość zera od najbliższej ściany tego simpleksu. Dla każdej piątki wierszy (pomijając po kolei jedną linkę) rozwiązywane jest $J_{\text{5}}\, n = \mathbf{1}$, a $\rho = \min 1/\lVert n \rVert$, przeliczone na mm/°.

Jeśli któryś warunek nie jest spełniony, wynik to **NaN**: dodatniego globalnego $\rho$ nie ma, więc istnieje ruch, którego linki nie blokują.

## Jak czytać wyniki

- Wszystkie wartości są w mm/°: ile milimetrów zmienia się długość linki na stopień obrotu.
- Im większe MAX, SUMA i $\rho$, tym mocniej linki trzymają szyję.
- $\rho$ mówi o najgorszym możliwym kierunku. MAX i SUMA dla ośmiu kierunków pokazują, które konkretne ruchy są słabo blokowane.
