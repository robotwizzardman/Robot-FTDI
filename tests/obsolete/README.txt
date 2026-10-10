Nieaktualne testy (przeniesione 2026-10-10, nie usuniete).

Testowaly protokol bezpieczenstwa w wersji Codexa (echo indeksu w flags[2],
echo zadan w flags[3], firmware z safety.cpp) albo MotionControl ze starym
symulatorem ESP, ktory nie zna pary statusu, CRC, potwierdzenia ZERO ani
przywracania pozycji. Z obecnym kodem nie przechodza / nie kompiluja sie.

Aktualny test protokolu PC: tests/esp_protocol_test.cpp
