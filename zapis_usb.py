#!/usr/bin/env python3
"""Zapis strumienia próbek z hamulca (program 1.3H) przez USB do pliku CSV.

Użycie (Windows):   python zapis_usb.py COM5 pomiar.csv
Użycie (Linux/Mac): python3 zapis_usb.py /dev/ttyACM0 pomiar.csv

Wymaga biblioteki pyserial:  pip install pyserial
Numer portu COM widać w Arduino IDE (Narzędzia -> Port) albo w Menedżerze urządzeń.
Przed uruchomieniem zamknij Monitor portu szeregowego w Arduino IDE (port może mieć
otwarty tylko jeden program). Zatrzymanie zapisu: Ctrl+C.

Program wysyła do urządzenia komendę STREAM 1, a urządzenie odsyła każdą próbkę HX711
jako wiersz "S;czas;surowy;siła;pozycja;wypełnienie;tryb;stan;znacznik;siła hamowania".
Do pliku trafiają tylko te wiersze, z przecinkiem dziesiętnym (dla Excela z polskimi
ustawieniami). Pozostałe komunikaty urządzenia (zdarzenia) są wypisywane na ekranie.
Na koniec program wysyła STREAM 0.
"""
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("Brak biblioteki pyserial. Zainstaluj ją poleceniem:  pip install pyserial")

NAGLOWEK = "czas_ms;surowy;sila_N;pozycja_imp;pwm_proc;tryb;stan;znacznik;sila_hamowania_N"
POLA = 9


def wiersz_csv(linia):
    """Zamienia linię 'S;...' z urządzenia na wiersz CSV; dla innych linii zwraca None."""
    if not linia.startswith("S;"):
        return None
    pola = linia[2:].strip().split(";")
    if len(pola) != POLA:
        return None
    if pola[8].startswith("-1"):          # brak charakterystyki hamulca lub zera pokrętła
        pola[8] = ""
    return ";".join(p.replace(".", ",") for p in pola)


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    port, plik = sys.argv[1], sys.argv[2]
    with serial.Serial(port, 115200, timeout=0.5) as s, open(plik, "w", encoding="utf-8-sig", newline="") as f:
        time.sleep(2.0)                   # przy otwarciu portu płytka może się zrestartować
        s.reset_input_buffer()
        s.write(b"STREAM 1\n")
        f.write(NAGLOWEK + "\n")
        n = 0
        print("Zapis do", plik, "- zatrzymanie: Ctrl+C")
        try:
            while True:
                linia = s.readline().decode("utf-8", "replace")
                w = wiersz_csv(linia)
                if w:
                    f.write(w + "\n")
                    n += 1
                    if n % 80 == 0:
                        print(f"\rpróbek: {n}", end="", flush=True)
                elif linia.strip():
                    print("\n" + linia.strip())
        except KeyboardInterrupt:
            pass
        finally:
            s.write(b"STREAM 0\n")
            print(f"\nZapisano próbek: {n} (plik {plik})")


if __name__ == "__main__":
    main()
