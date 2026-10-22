# Protokol bezpieczenstwa — zaimplementowana strona PC

Wymaga odpowiadajacego firmware ESP. Nie uruchamiac sterowania ze starym firmware:
nie interpretuje ono zadan STOP/RESET/SYNC. Nie zmieniono paddingu ani rozmiaru ramek (88 B).

## Bajty

PC TX requests: zadania (probe=1, reset=2, relay off=4, TLC off=8, sync=16).
requests_check = requests XOR 0x7f. Oba bity 7 musza byc zerowe.
sequence: indeks PC, zsynchronizowany z indeksem ESP (nie kopiowany).

ESP RX flags_out[0]: zatrzasniete bledy; flags_out[1] = flags_out[0] XOR 0x7f.
flags_out[2]: wlasny indeks ESP. Po starcie FF, odliczanie do 00, potem petla 7F..00
(nie do FF). Wartosc >= 0x80 po pierwszym przebiegu oznacza restart ESP.
PC liczy rownolegle: w kazdej wymianie wysyla indeks, ktory ESP wysyla w tej samej
wymianie. Przed synchronizacja PC wysyla FF; po odebraniu FF obie strony ida FE, FD...
ESP po nieoczekiwanym restarcie (FF) dostaje biegnacy indeks PC i wie, ze nie byl to
swiadomy reset. Swiadomy reset: PC wysyla RESET i wraca do FF.
flags_out[3..4]: CRC-16 odpowiedzi; flags_out[5]: potwierdzenie ZERO (maska osi);
flags_out[6]: ostrzezenia chwilowe ESP (bit 0: odrzucona ramka PC ze zlym CRC,
bit 1: ze zla para zadan), flags_out[7] = flags_out[6] XOR 0x7f.
Bajt 40: przyczyna biezacego startu ESP (esp_reset_reason_t). Bajt 41: przyczyna ostatniego
startu, ktory nie byl RESET z PC (pamiec RTC_NOINIT, kasowana dopiero utrata zasilania).
CRC odpowiedzi obejmuje bajty 0-2, 5-7 i 8-41. Bajty 42-87 (padding) nieuzywane.

Bledy chwilowe i zatrzasniete: ramka ze zlym CRC lub zla para (w obie strony)
jest odrzucana w calosci i zglaszana jako ostrzezenie (kontrolka zolta przez 1 s).
Bledem zatrzasnietym jest dopiero brak poprawnej ramki przez 500 ms (timeout,
po obu stronach), niezgodny indeks, NaN/Inf, zakres/skok polecenia, odczyt pozycji,
blad sprzetowy. ESP sprawdza to samo co PC (limity w board_config.h).

Bledy ESP bit 0: zatrzymany na zadanie PC (RELAY_OFF / TLC_OFF); 1: synchronizacja/indeks/timeout;
2: NaN/Inf polecenia; 3: zakres/skok polecenia; 4: odczyt pozycji;
5: blad PCA / I2C, wylaczenie przekaznika NIEPOTWIERDZONE (PC wylacza wtedy
przekaznik drugiego ESP, styczniki sa szeregowo); 6: anomalia PCA wykryta i usunieta,
przekaznik potwierdzony wylaczony (przekaznik zalaczony przy starcie, latch up wykryty
okresowa kontrola rejestrow MODE1/MODE2/PRE_SCALE i nieuzywanego kanalu, powtarzajacy
sie blad I2C). Bit 7 zawsze zero.

## Inicjalizacja i reset

PC wysyla RESET (indeks FF) jednokrotnie; odpowiedz z tej samej wymiany jest
ignorowana, bo ESP przygotowal ja przed restartem. Dalej PC wysyla SYNC/FF, az
odbierze od ESP indeks >= 0x80 (wystepuje tylko w pierwszym przebiegu, czyli swiezy
start; sama ramka FF moze zginac). Wtedy zatrzaskuje synchronizacje i w kolejnych
wymianach wysyla SYNC z nastepnym indeksem, sprawdzajac, ze ESP odsyla ten sam. Bit 1 bledow (synchronizacja) moze byc ustawiony, dopoki ESP
nie odbierze zgodnego indeksu; gotowosc = zgodny indeks i status zero.
Sam SYNC nie wlacza relay. W normalnej pracy kazda odpowiedz musi miec indeks
rowny wyslanemu w tej samej wymianie.

PC czeka do 5 s na kazda faze (stala handshakeTimeout w esp_safety.hpp).
Wydluzony czas uwzglednia pelny restart i inicjalizacje sprzetu ESP.
Gotowy partner jest nadal odpytywany przez PROBE (z biezacym indeksem, napedy
zatrzymane) podczas restartu drugiej plytki, aby nie wywolac jego timeoutu.
Ruch pozostaje zablokowany do gotowosci obu.
Niepoprawna poczatkowa odpowiedz podczas rozruchu jest ignorowana do tego terminu;
podczas normalnej pracy powoduje natychmiastowe zatrzasniecie bledu.
Reset przyciskiem dotyczy wybranego ESP; drugi jest zatrzymywany, a jesli byl
sprawny, rowniez dostaje RESET (zsynchronizowac mozna tylko ESP po restarcie).
Jego niezalezny blad wymaga osobnego resetu.

## Blad i zatrzymanie

PC blokuje dalsze polecenia ruchu, przerywa procedure i wysyla do obu ESP
PROBE|RELAY_OFF|TLC_OFF. W stanie bledu kontynuuje tylko odpytywanie diagnostyczne
oraz obsluge IMU. Poprawna odpowiedz nie kasuje lokalnego bledu.
ESP musi honorowac poprawnie zakodowane zadania zatrzymania takze przy bledzie indeksu.
Te zadania nie stosuja zawartych w ramce pozycji/serw/LED.
Reset i synchronizacja rowniez nie stosuja tych wartosci.

PC waliduje komendy przed wyslaniem i caly zestaw odczytow danego ESP przed
przekazaniem ich do MotionControl. NaN/Inf, zakresy i skoki zatrzaskuja blad.
Skok: 3 * max_speed z config.csv * czas miedzy probkami. JOG ma limit PWM 4095,
z uwzglednieniem dodawanego w dotychczasowym ESP offsetu 90 stopni dla szczeki.
ZERO wylacza porownanie skoku wskazanej osi do potwierdzenia nowego zera;
zakres absolutny nadal jest sprawdzany. Pozostale osie zachowuja historie.

Przed pierwszym potwierdzonym odczytem nie ma porownania roznicy, ale jest
walidacja liczb i zakresow. Powrot z JOG do pozycji nie porownuje PWM z mm.
Nieaktywne kanaly 6 i 7 plytki eye nie sa traktowane jako osie pomiarowe.

Szary status oznacza brak poprawnej odpowiedzi, czerwony poprawna odpowiedz
z bledem lub niezakończona synchronizacje, zielony zakonczona synchronizacje
bez bledu. Dymek zachowuje lokalny powod bledu nawet przy szarej kontrolce.

Implementacja firmware znajduje sie w projekcie Robot-Software-ESP32;
opis jej uruchomienia i progow zapisano w BEZPIECZENSTWO.md. Timeout ESP to 500 ms.
Testy PC uzywaja symulowanych odpowiedzi i nie potwierdzaja dzialania sprzetu.
