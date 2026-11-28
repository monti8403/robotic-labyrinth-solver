# Misura ritmo della rampa sulla scheda: servi SPENTI. Log di (t_pc, riga).
import serial, time, sys
p = serial.Serial(sys.argv[1], 115200, timeout=0)
buf = b""; log = []; t0 = time.monotonic()
def leggi(dur, invia=None, seq0=None):
    global buf
    fine = time.monotonic() + dur; prox = 0; seq = seq0
    while time.monotonic() < fine:
        ora = time.monotonic()
        if invia and ora >= prox:
            p.write((invia + (f" {seq}" if seq is not None else "") + "\n").encode())
            if seq is not None: seq += 1
            prox = ora + 0.05
        buf += p.read(p.in_waiting or 1)
        while b"\n" in buf:
            r, buf = buf.split(b"\n", 1)
            log.append((time.monotonic() - t0, r.decode(errors="replace").strip()))
        time.sleep(0.002)
leggi(3.0)                      # reset + READY/CFG
p.write(b"A\n"); leggi(0.3)
leggi(2.5, "S 2000 1500", seq0=1)
p.write(b"P\n"); leggi(0.3); p.close()
for t, r in log:
    if r.startswith(("TEL", "ACK", "OK", "ERR", "WD", "READY")):
        print(f"{t:7.3f} {r[:90]}")
