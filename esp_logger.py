#!/usr/bin/env python3
"""Logger USB dla hamulca – program mikrokontrolera 1.8H (STREAM 1).
Użycie:  pip install pyserial
         python esp_logger.py COM5            (Windows)   /  /dev/ttyACM0  (Linux/Mac)
         python esp_logger.py COM5 --test kalibracja_5kg
Program 1.8H wysyła każdą próbkę HX711 jako wiersz "S;czas;surowy;siła;pozycja;wypełnienie;
tryb;stan;znacznik;siła hamowania". Przedrostek "S;" jest usuwany, reszta trafia do pliku CSV.
Tryb --mode 2 (numerowane próbki) działał tylko z dodatkiem firmware_STREAM2 do programu 1.4H.
W trakcie pracy wpisuj komendy i Enter, np.:  TGT 20   AUTO   MAN   MK 1   MK 0   TARE
Specjalne:  !m <opis>  -> znacznik w pliku (kolumna host_note), !q -> koniec.
Wynik: <data>_<test>.csv (wszystkie wiersze strumienia + czas PC),
       <data>_<test>_events.csv (zdarzenia #EV i inne linie), <data>_<test>_meta.json (CFG/INFO).
"""
import argparse, datetime as dt, json, queue, sys, threading, time
import serial

OLD_HDR = "t_ms;raw;force_N;pos;duty;mode;reg;marker;drag_N"   # STREAM 1 (9 pól)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port"); ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--test", default="test"); ap.add_argument("--mode", type=int, default=1)
    a = ap.parse_args()
    if a.mode != 1:
        print("Uwaga: program 1.8H ma tylko STREAM 1 – zapis w trybie 1."); a.mode = 1
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    base = f"{stamp}_{a.test}"
    ser = serial.Serial(a.port, a.baud, timeout=0.2)
    time.sleep(0.5); ser.reset_input_buffer()

    meta = {"test": a.test, "start_pc": dt.datetime.now().isoformat(), "port": a.port, "cfg": None, "info": [], "commands": []}
    def send(cmd):
        ser.write((cmd.strip() + "\n").encode()); meta["commands"].append([time.time(), cmd.strip()])

    send("STREAM 0"); time.sleep(0.3); ser.reset_input_buffer()
    time.sleep(1.2)   # program 1.8H nie ma komendy INFO; raz na sekundę wypisuje wiersz stanu
    for ln in ser.read_all().decode(errors="replace").splitlines():
        ln = ln.strip()
        if ln.startswith("{"):
            try: meta["cfg"] = json.loads(ln)
            except ValueError: meta["info"].append(ln)
        elif ln: meta["info"].append(ln)

    fcsv = open(base + ".csv", "w", newline="", encoding="utf-8")
    fev = open(base + "_events.csv", "w", newline="", encoding="utf-8")
    fev.write("pc_time;line\n")
    send(f"STREAM {a.mode}")
    header_written = False
    if a.mode == 1:
        fcsv.write("pc_time;" + OLD_HDR + ";host_note\n"); header_written = True

    cmds, note = queue.Queue(), [""]
    def kb():
        for line in sys.stdin:
            cmds.put(line.rstrip("\n"))
    threading.Thread(target=kb, daemon=True).start()

    n = gaps = 0; last_seq = None; t0 = time.time(); buf = b""
    print(f"Zapis do {base}.csv  (wpisz komendę + Enter, !q = koniec)")
    try:
        while True:
            while not cmds.empty():
                c = cmds.get()
                if c == "!q": raise KeyboardInterrupt
                if c.startswith("!m"): note[0] = c[2:].strip().replace(";", ",")
                else: send(c)
                fev.write(f"{time.time():.3f};>> {c}\n")
            buf += ser.read(ser.in_waiting or 1)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                ln = raw.decode(errors="replace").strip()
                if not ln: continue
                pc = time.time()
                if ln.startswith("seq;"):
                    if not header_written: fcsv.write("pc_time;" + ln + ";host_note\n"); header_written = True
                    continue
                if ln.startswith("S;"):
                    ln = ln[2:]                            # 1.8H: przedrostek wiersza strumienia
                if ln[0].isdigit() or ln[0] == "-":
                    if a.mode == 2:
                        seq = int(ln.split(";", 1)[0])
                        if last_seq is not None and seq != last_seq + 1:
                            gaps += 1; fev.write(f"{pc:.3f};GAP {last_seq}->{seq}\n")
                        last_seq = seq
                    fcsv.write(f"{pc:.3f};{ln};{note[0]}\n"); note[0] = ""; n += 1
                    if n % 400 == 0:
                        print(f"\r{n} wierszy, {n/(pc-t0):.1f}/s, luki: {gaps}   ", end="", flush=True)
                else:
                    fev.write(f"{pc:.3f};{ln}\n")
    except KeyboardInterrupt:
        pass
    finally:
        try: send("STREAM 0")
        except Exception: pass
        meta.update(end_pc=dt.datetime.now().isoformat(), rows=n, seq_gaps=gaps)
        json.dump(meta, open(base + "_meta.json", "w", encoding="utf-8"), indent=1, ensure_ascii=False)
        fcsv.close(); fev.close(); ser.close()
        print(f"\nKoniec: {n} wierszy, luk w numeracji: {gaps}. Pliki: {base}.*")

if __name__ == "__main__":
    main()
