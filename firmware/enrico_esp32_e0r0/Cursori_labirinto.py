"""Cursori_labirinto.py - due cursori per comandare la ESP32 del labirinto (Labirinto_ESP32).

  python Cursori_labirinto.py [PORTA]         finestra (default COM3)
  python Cursori_labirinto.py --autotest      controlli senza hardware
  python Cursori_labirinto.py --prova PORTA   prova di protocollo sulla scheda (servi SPENTI)

Solo stdlib + pyserial. Protocollo: Design_firmware_e0r0.md, sezione 5.
"""
import sys
import time
from collections import deque

try:
    import serial
except ImportError:          # l'autotest non ne ha bisogno
    serial = None

PORTA_DEFAULT = "COM3"
BAUD = 115200
TAGS = ("CFG", "TEL", "OK", "ERR", "ACK", "WD", "READY", "IK")
MSG_NO_CFG = "Nessun CFG: caricare Labirinto_ESP32"
PERIODO_INVIO = 0.05         # s, "battito" che tiene vivo il watchdog


# ---------------------------------------------------------------- funzioni pure

def parse_line(raw):
    """Una riga seriale -> (tag, dict) oppure None (vuota, sconosciuta, rumore del bootloader)."""
    if isinstance(raw, (bytes, bytearray)):
        raw = bytes(raw).decode("utf-8", errors="replace")
    tok = raw.strip().split()
    if not tok or tok[0] not in TAGS:
        return None
    if tok[0] in ("CFG", "TEL"):
        return tok[0], dict(t.split("=", 1) for t in tok[1:] if "=" in t)
    return tok[0], {"args": tok[1:]}


def coppia(s):
    """'a,b' -> (float, float). ValueError se il formato e' diverso."""
    a, b = s.split(",")
    return float(a), float(b)


def cmd_servo(us0, us1, seq=None):
    return f"S {int(us0)} {int(us1)}" + ("" if seq is None else f" {int(seq)}") + "\n"


def cmd_tilt(roll, pitch, seq=None):
    # + 0.0 evita "-0.00"; f-string: sempre il punto decimale
    return f"T {roll + 0.0:.2f} {pitch + 0.0:.2f}" + ("" if seq is None else f" {int(seq)}") + "\n"


def config_da_cfg(campi):
    """Campi 'chiave=valore' di CFG -> dict tipizzato. ValueError se manca un campo o e' malformato."""
    try:
        return {
            "neutro": tuple(int(round(x)) for x in coppia(campi["neutro"])),
            "min": tuple(int(round(x)) for x in coppia(campi["min"])),
            "max": tuple(int(round(x)) for x in coppia(campi["max"])),
            "tilt_max": float(campi["tilt_max"]),
            "tarato": campi["tarato"] == "1",
            "ik_ok": campi["ik_ok"] == "1",
        }
    except KeyError as e:
        raise ValueError(f"campo CFG mancante: {e.args[0]}")


def inclinazione_ok(cfg):
    """La modalita' Inclinazione e' usabile solo con taratura misurata e IK verificata."""
    return cfg["tarato"] and cfg["ik_ok"]


def fase_cfg(trascorso, cfg_ok, t_query):
    """Attesa del CFG dopo l'apertura: 3 s, poi '?' e altri 1 s, poi 'assente'.
    -> 'ok' | 'attesa' | 'chiedi' (inviare '?' e registrare t_query) | 'assente'."""
    if cfg_ok:
        return "ok"
    if t_query is None:
        return "attesa" if trascorso < 3.0 else "chiedi"
    return "attesa" if trascorso - t_query < 1.0 else "assente"


def estrai_righe(buf):
    """Toglie da `buf` (bytearray) le righe complete e le ritorna. Scarta il rumore senza a-capo."""
    righe = []
    while True:
        i = buf.find(b"\n")
        if i < 0:
            break
        righe.append(bytes(buf[:i]))
        del buf[:i + 1]
    if len(buf) > 1024:      # nessun a-capo da troppo: byte spazzatura
        buf.clear()
    return righe


# ---------------------------------------------------------------- autotest

def autotest():
    assert cmd_servo(1500, 1480) == "S 1500 1480\n"
    assert cmd_servo(1500, 1480, 7) == "S 1500 1480 7\n"
    assert cmd_tilt(3, -2.5) == "T 3.00 -2.50\n"
    assert cmd_tilt(-0.0, 0.1 + 0.2, 4) == "T 0.00 0.30 4\n"
    t, c = parse_line(b"CFG ver=e0r0 gpio=25,26 neutro=1500,1500 min=1000,1000 max=2000,2000 uspg=10.00,10.00 verso=1,1 tilt_max=6.00 rampa=10 wd_ms=500 tarato=0 ik_ok=1\r\n")
    cfg = config_da_cfg(c)
    assert t == "CFG" and cfg["neutro"] == (1500, 1500) and cfg["tarato"] is False
    assert cfg["min"] == (1000, 1000) and cfg["max"] == (2000, 2000)
    assert cfg["ik_ok"] is True and cfg["tilt_max"] == 6.0
    assert parse_line(b"TEL arm=1 modo=T rich=3.00,0.00 us=1500,1810 th=-0.10,31.00 clip_us=0 clip_tilt=0 irr=0 wd=0")[1]["th"] == "-0.10,31.00"
    assert parse_line(b"\xff\xfe ets Jun  8 2016 00:22:57\r\n") is None      # Review Focus 1
    assert parse_line("rst:0x1 (POWERON_RESET),boot:0x13") is None
    assert parse_line(b"") is None and parse_line("\r\n") is None
    assert parse_line("ERR NOCAL") == ("ERR", {"args": ["NOCAL"]})
    assert parse_line("OK A") == ("OK", {"args": ["A"]})
    assert parse_line("ACK 7 12345") == ("ACK", {"args": ["7", "12345"]})
    assert parse_line("READY Labirinto_ESP32 e0r0")[0] == "READY"
    assert parse_line("IK FAIL 3.0,2.0 servo=0 atteso=1.0 ottenuto=2.0")[1]["args"][0] == "FAIL"
    assert coppia("1500,-2.5") == (1500.0, -2.5)
    for brutta in ("1,2,3", "1", "a,b"):
        try:
            coppia(brutta)
            assert False
        except ValueError:
            pass
    try:
        config_da_cfg({"ver": "e0r0"})
        assert False
    except ValueError:
        pass                                                                # Review Focus 2
    # flusso a pezzi: rumore del bootloader + righe vere spezzate a meta'
    buf = bytearray(b"\xff\xfe rst:0x1 boot\r\nREADY Labirinto_ESP32 e0r0\r\nIK o")
    assert [parse_line(r) for r in estrai_righe(buf)] == [None, ("READY", {"args": ["Labirinto_ESP32", "e0r0"]})]
    buf += b"k\r\n"
    assert [parse_line(r) for r in estrai_righe(buf)] == [("IK", {"args": ["ok"]})] and not buf
    buf = bytearray(b"x" * 2000)
    assert estrai_righe(buf) == [] and not buf                              # rumore senza a-capo
    # CFG assente (scheda con un altro firmware): Review Focus 2
    assert fase_cfg(1.0, False, None) == "attesa"
    assert fase_cfg(3.1, False, None) == "chiedi"
    assert fase_cfg(3.5, False, 3.1) == "attesa"
    assert fase_cfg(4.2, False, 3.1) == "assente"
    assert fase_cfg(0.5, True, None) == "ok"
    assert "Nessun CFG" in MSG_NO_CFG
    # Inclinazione disattivata con tarato=0 o ik_ok=0: Review Focus 5
    assert inclinazione_ok(cfg) is False
    assert inclinazione_ok(dict(cfg, tarato=True)) is True
    assert inclinazione_ok(dict(cfg, tarato=True, ik_ok=False)) is False
    print("autotest OK")


# ---------------------------------------------------------------- finestra

class App:
    def __init__(self, root, porta):
        import tkinter as tk
        self.root = root
        self.ser = None
        self.cfg = None
        self.abil = False
        self.modo = "S"
        self.buf = bytearray()
        self.log = deque(maxlen=6)
        self.t0 = 0.0
        self.t_query = None
        self.prossimo = 0.0

        root.title("Cursori labirinto")
        top = tk.Frame(root)
        top.pack(padx=8, pady=4, anchor="w")
        self.porta = tk.StringVar(value=porta)
        tk.Label(top, text="Porta").pack(side="left")
        tk.Entry(top, textvariable=self.porta, width=8).pack(side="left", padx=4)
        tk.Button(top, text="Connetti", command=self.connetti).pack(side="left", padx=2)
        self.b_abil = tk.Button(top, text="Abilita", command=self.abilita)
        self.b_stop = tk.Button(top, text="Stop", command=self.stop, bg="#d33", fg="white")
        self.b_centro = tk.Button(top, text="Centro", command=self.centra)
        for b in (self.b_abil, self.b_stop, self.b_centro):
            b.pack(side="left", padx=2)

        self.modo_var = tk.StringVar(value="S")
        mod = tk.Frame(root)
        mod.pack(padx=8, anchor="w")
        self.r_servo = tk.Radiobutton(mod, text="Servo (us)", value="S", variable=self.modo_var, command=self.cambia_modo)
        self.r_tilt = tk.Radiobutton(mod, text="Inclinazione (gradi)", value="T", variable=self.modo_var, command=self.cambia_modo)
        self.r_servo.pack(side="left")
        self.r_tilt.pack(side="left")

        self.sc = [tk.Scale(root, orient="horizontal", length=460) for _ in range(2)]
        for s in self.sc:
            s.pack(padx=8, fill="x")

        self.stato = tk.StringVar(value="Non connesso")
        tk.Label(root, textvariable=self.stato, anchor="w", fg="#036").pack(padx=8, fill="x")
        self.tel = tk.StringVar(value="-")
        tk.Label(root, textvariable=self.tel, anchor="w", justify="left", font=("Courier", 9)).pack(padx=8, fill="x")
        self.logvar = tk.StringVar(value="")
        tk.Label(root, textvariable=self.logvar, anchor="w", justify="left", font=("Courier", 9), height=6).pack(padx=8, pady=4, fill="x")

        root.bind("<space>", lambda e: self.stop())
        root.bind("<Escape>", lambda e: self.stop())
        root.protocol("WM_DELETE_WINDOW", self.chiudi)
        self.attiva(False)
        root.after(25, self.tick)

    # --- stato dei widget
    def attiva(self, si):
        st = "normal" if si else "disabled"
        for w in (self.b_abil, self.b_stop, self.b_centro, self.r_servo, *self.sc):
            w.config(state=st)
        self.r_tilt.config(state="normal" if si and inclinazione_ok(self.cfg) else "disabled")

    def configura_cursori(self):
        for i, s in enumerate(self.sc):
            if self.modo == "S":
                s.config(from_=self.cfg["min"][i], to=self.cfg["max"][i], resolution=1,
                         label=f"servo {i} (us)")
            else:
                s.config(from_=-10, to=10, resolution=0.1, label=("roll (gradi)", "pitch (gradi)")[i])
        self.centra()

    def centra(self):
        for i, s in enumerate(self.sc):
            s.set(self.cfg["neutro"][i] if self.modo == "S" else 0)

    def cambia_modo(self):
        self.modo = self.modo_var.get()
        self.configura_cursori()      # i cursori tornano al centro della nuova modalita'

    def scrivi_log(self, testo):
        self.log.append(testo)
        self.logvar.set("\n".join(self.log))

    # --- porta
    def connetti(self):
        self.scollega()
        self.root.focus_set()
        if serial is None:
            self.stato.set("pyserial mancante: python -m pip install pyserial")
            return
        try:
            self.ser = serial.Serial(self.porta.get().strip(), BAUD, timeout=0)
        except (OSError, ValueError) as e:
            self.stato.set(f"Porta non apribile: {e}")
            return
        self.buf.clear()
        self.t0 = time.monotonic()
        self.t_query = None
        self.stato.set("Connessione: attendo il riavvio della scheda e il CFG...")

    def scollega(self, testo=None):
        self.abil = False
        if self.ser:
            try:
                self.ser.close()
            except OSError:
                pass
        self.ser = None
        self.cfg = None
        self.attiva(False)
        self.stato.set(testo or "Non connesso")

    def scrivi(self, testo):
        self.ser.write(testo.encode("ascii"))

    # --- comandi
    def abilita(self):
        if not (self.ser and self.cfg):
            return
        self.root.focus_set()          # cosi' Spazio non preme di nuovo il tasto
        self.centra()                  # si parte sempre dal centro (neutro)
        self.scrivi("A\n")             # abil diventa vero solo con la risposta OK A

    def stop(self):
        self.abil = False              # prima falso, poi P: nessun S dopo P
        self.root.focus_set()
        if self.ser and self.cfg:
            try:
                self.scrivi("P\n")
            except OSError as e:
                self.scollega(f"Porta persa: {e}")

    def chiudi(self):
        self.stop()
        if self.ser:
            try:
                self.ser.flush()
            except OSError:
                pass
        self.scollega()
        self.root.destroy()

    # --- ciclo (after, nessun thread)
    def tick(self):
        try:
            self.ciclo()
        except OSError as e:
            self.scollega(f"Porta persa: {e}")
        self.root.after(25, self.tick)

    def ciclo(self):
        if not self.ser:
            return
        n = self.ser.in_waiting
        if n:
            self.buf += self.ser.read(n)
        for riga in estrai_righe(self.buf):
            p = parse_line(riga)
            if p and self.ser:
                self.gestisci(*p)
        if not self.ser:
            return
        if self.cfg is None:
            f = fase_cfg(time.monotonic() - self.t0, False, self.t_query)
            if f == "chiedi":
                self.t_query = time.monotonic() - self.t0
                self.scrivi("?\n")
            elif f == "assente":
                self.scollega(MSG_NO_CFG)
        elif self.abil and time.monotonic() >= self.prossimo:
            a, b = (s.get() for s in self.sc)
            self.scrivi(cmd_servo(round(a), round(b)) if self.modo == "S" else cmd_tilt(a, b))
            self.prossimo = time.monotonic() + PERIODO_INVIO

    def gestisci(self, tag, d):
        a = d.get("args", [])
        if tag == "CFG":
            if self.cfg is None:
                try:
                    self.cfg = config_da_cfg(d)
                except ValueError as e:
                    self.scollega(f"CFG non valido: {e}")
                    return
                self.modo = "S"
                self.modo_var.set("S")
                self.attiva(True)
                self.configura_cursori()
                self.stato.set(f"Connesso, firmware {d.get('ver', '?')}"
                               + ("" if inclinazione_ok(self.cfg) else " - Inclinazione disattivata (taratura non misurata o IK fallita)"))
        elif tag == "TEL":
            self.tel.set(f"modo={d.get('modo')} rich={d.get('rich')} us={d.get('us')} th={d.get('th')}\n"
                         f"clip_us={d.get('clip_us')} clip_tilt={d.get('clip_tilt')} irr={d.get('irr')} wd={d.get('wd')}")
        elif tag == "OK":
            if a[:1] == ["A"]:
                self.abil = True
                self.prossimo = 0.0
            elif a[:1] == ["P"]:
                self.abil = False
            self.scrivi_log("OK " + " ".join(a))
        elif tag == "ERR":
            if a[:1] in (["FERMO"], ["LEDC"]):
                self.abil = False
            self.scrivi_log("ERR " + " ".join(a))
        elif tag in ("WD", "READY", "IK"):
            self.scrivi_log(tag + " " + " ".join(a))


def gui(porta):
    import tkinter as tk
    root = tk.Tk()
    App(root, porta)
    root.mainloop()


# ---------------------------------------------------------------- prova di protocollo (Task 3, su scheda)

def raccogli(ser, buf, durata, invia=None, fino_a=None):
    """Legge per `durata` s (o finche' fino_a(tag, dict) e' vero). Se `invia` (bytes) e' dato,
    lo riscrive ogni 50 ms. Righe non di protocollo ignorate. -> [(t, tag, dict)]."""
    out = []
    t0 = time.monotonic()
    prox = t0
    while time.monotonic() - t0 < durata:
        ora = time.monotonic()
        if invia and ora >= prox:
            ser.write(invia)
            prox = ora + PERIODO_INVIO
        n = ser.in_waiting
        if n:
            buf += ser.read(n)
        trovato = False
        for riga in estrai_righe(buf):
            p = parse_line(riga)
            if p:
                out.append((time.monotonic(), p[0], p[1]))
                trovato = trovato or bool(fino_a and fino_a(*p))
        if trovato:
            break
        time.sleep(0.005)
    return out


def di(r, tag):
    return [(t, d) for t, g, d in r if g == tag]


def errori(r):
    return [d["args"][0] if d["args"] else "" for _, d in di(r, "ERR")]


def vista(r):
    """Riassunto breve di cio' che e' arrivato, per i messaggi FAIL."""
    return " | ".join(g + (" " + " ".join(d["args"]) if "args" in d else "") for _, g, d in r[-8:]) or "(niente)"


def prova(porta):
    """Prova di protocollo sulla scheda. Servi SPENTI. Exit code 0 solo se tutti i passi sono PASS."""
    if serial is None:
        print("pyserial mancante: python -m pip install pyserial")
        return 2
    print("PROVA: servi SPENTI (SW1 aperto)?  (si procede)")
    falliti = []

    def passo(n, nome, ok, motivo=""):
        print(f"[{n}] {nome}: " + ("PASS" if ok else f"FAIL {motivo}"))
        if not ok:
            falliti.append(n)
        return ok

    ser = serial.Serial(porta, BAUD, timeout=0)
    buf = bytearray()
    es_cfg = lambda tag, d: tag == "CFG"
    es_err = lambda tag, d: tag == "ERR"
    es_ok = lambda tag, d: tag == "OK"
    es_tel = lambda tag, d: tag == "TEL"
    S_RIF = b"S 2500 1500\n"
    try:
        # 1. apertura (reset della scheda) -> READY, IK ok, CFG con ik_ok=1 e tarato=0
        ser.reset_input_buffer()
        r = raccogli(ser, buf, 3.0, fino_a=es_cfg)
        if not di(r, "CFG"):
            ser.write(b"?\n")
            r += raccogli(ser, buf, 1.0, fino_a=es_cfg)
        problemi = []
        cfg = None
        if not di(r, "CFG"):
            problemi.append("nessun CFG (altro firmware o scheda non risponde?) ricevuto: " + vista(r))
        else:
            try:
                cfg = config_da_cfg(di(r, "CFG")[0][1])
            except ValueError as e:
                problemi.append(f"CFG non valido: {e}")
        if cfg:
            if not cfg["ik_ok"]:
                problemi.append("ik_ok=0")
            if cfg["tarato"]:
                problemi.append("tarato=1 (atteso 0 prima della taratura)")
        if any(d["args"][:1] == ["FAIL"] for _, d in di(r, "IK")):
            problemi.append("IK FAIL")
        if cfg and not (di(r, "READY") and any(d["args"][:1] == ["ok"] for _, d in di(r, "IK"))):
            print("    nota: READY/IK ok non visti (la scheda non si e' resettata all'apertura); CFG presente")
        if not passo(1, "apertura, READY/IK/CFG", not problemi, "; ".join(problemi)):
            return 1

        # 2. S da fermo -> ERR FERMO
        ser.write(b"S 1500 1500\n")
        r = raccogli(ser, buf, 0.5, fino_a=es_err)
        passo(2, "S da fermo -> ERR FERMO", errori(r) == ["FERMO"], "ricevuto: " + vista(r))

        # 3. A -> OK A, poi TEL con us=1500,1500 e modo=N
        ser.write(b"A\n")
        r = raccogli(ser, buf, 1.0, fino_a=es_ok)
        r += raccogli(ser, buf, 1.0, fino_a=es_tel)
        problemi = []
        if not any(d["args"] == ["A"] for _, d in di(r, "OK")):
            problemi.append("niente OK A: " + vista(r))
        tel = di(r, "TEL")
        if not tel:
            problemi.append("nessun TEL")
        else:
            try:
                if tel[0][1].get("modo") != "N" or coppia(tel[0][1]["us"]) != (1500.0, 1500.0):
                    problemi.append(f"primo TEL: modo={tel[0][1].get('modo')} us={tel[0][1].get('us')}")
            except (KeyError, ValueError):
                problemi.append(f"TEL illeggibile: {tel[0][1]}")
        if not passo(3, "A -> OK A, TEL neutro modo=N", not problemi, "; ".join(problemi)):
            return 1

        # 4. S 2500 1500 7 ogni 50 ms per 1,5 s: ACK 7, rampa, fine us=2000,1500 e clip_us=1
        r = raccogli(ser, buf, 1.5, invia=b"S 2500 1500 7\n")
        problemi = []
        acks = [d["args"] for _, d in di(r, "ACK") if d["args"][:1] == ["7"] and len(d["args"]) == 2]
        if not acks:
            problemi.append("nessun ACK 7 <t>")
        tel = di(r, "TEL")
        if len(tel) < 3:
            problemi.append(f"solo {len(tel)} TEL in 1,5 s")
        try:
            us0 = [coppia(d["us"])[0] for _, d in tel]
            # I TEL escono ogni 100 ms di tempo scheda; l'orario di arrivo sul PC e' impreciso
            # (granularita' Windows, latenza USB-UART, righe nello stesso chunk), quindi:
            # (b) tetto fisso per coppia: 5 passi da 10 us + 20 di margine = 70 (un salto istantaneo e' 500)
            for i in range(1, len(tel)):
                if abs(us0[i] - us0[i - 1]) > 70:
                    problemi.append(f"salto {us0[i - 1]:.0f}->{us0[i]:.0f} tra due TEL (max 70)")
            # (a) velocita' media dal primo TEL in movimento: <= 500 us/s (+60 = un TEL di margine)
            mov = [i for i in range(len(tel)) if us0[i] > 1500.5]
            if mov:
                k = mov[0]
                for i in range(k + 1, len(tel)):
                    t_el = tel[i][0] - tel[k][0]
                    if us0[i] - us0[k] > 500 * t_el + 60:
                        problemi.append(f"troppo veloce: {us0[k]:.0f}->{us0[i]:.0f} in {t_el * 1000:.0f} ms (max 500 us/s)")
                        break
                # (c) non istantanea: a ~0,4 s dal primo TEL in movimento us0 e' ancora < 2000
                # (a 500 us/s servirebbero 1 s da 1500; un taglio immediato darebbe 2000 subito)
                dopo = [u for (t, _), u in zip(tel, us0) if t - tel[k][0] >= 0.4]
                if dopo and dopo[0] >= 2000.0:
                    problemi.append(f"rampa assente: us0={dopo[0]:.0f} a 0,4 s dal primo TEL in movimento")
            else:
                problemi.append("us0 non e' mai salito oltre 1500")
            if tel and (coppia(tel[-1][1]["us"]) != (2000.0, 1500.0) or tel[-1][1].get("clip_us") != "1"):
                problemi.append(f"ultimo TEL us={tel[-1][1].get('us')} clip_us={tel[-1][1].get('clip_us')}, atteso 2000,1500 e 1")
        except (KeyError, ValueError):
            problemi.append("TEL illeggibile")
        passo(4, "ACK 7, rampa, taglio a 2000", not problemi, "; ".join(problemi))

        # 5. T 3 3 -> ERR NOCAL (si continua a rinfrescare il watchdog con S)
        ser.write(b"T 3 3\n")
        r5 = raccogli(ser, buf, 0.5, invia=S_RIF, fino_a=es_err)
        passo(5, "T con tarato=0 -> ERR NOCAL", errori(r5) == ["NOCAL"], "ricevuto: " + vista(r5))

        # 6. righe malformate -> ERR SINTASSI x4 e ERR LUNGA; il bersaglio non cambia
        casi = [("S 3,5 1500", "SINTASSI"), ("S nan 1500", "SINTASSI"), ("S 1500", "SINTASSI"),
                ("S 1500 1500 7 8", "SINTASSI"), ("S 1500 1500 " + "9" * 48, "LUNGA")]
        problemi = []
        tutti = list(r5)
        for riga, atteso in casi:
            ser.write(riga.encode("ascii") + b"\n")
            r = raccogli(ser, buf, 0.3, invia=S_RIF)
            tutti += r
            if errori(r) != [atteso]:
                problemi.append(f"'{riga[:20]}' ({len(riga)} car.): atteso ERR {atteso}, ricevuto {errori(r)}")
        tutti += raccogli(ser, buf, 0.5, invia=S_RIF)
        tel = di(tutti, "TEL")
        if not tel:
            problemi.append("nessun TEL")
        for _, d in tel:
            try:
                if coppia(d["rich"]) != (2500.0, 1500.0):
                    problemi.append(f"bersaglio cambiato: rich={d['rich']}")
                    break
            except (KeyError, ValueError):
                problemi.append("TEL illeggibile")
                break
        passo(6, "righe malformate/lunga scartate, bersaglio invariato", not problemi, "; ".join(problemi))

        # 7. nessun invio per 0,8 s -> WD, TEL con wd=1, us0 che scende
        r = raccogli(ser, buf, 0.8)
        problemi = []
        if not di(r, "WD"):
            problemi.append("nessun WD")
        wd = [d for _, d in di(r, "TEL") if d.get("wd") == "1"]
        if not wd:
            problemi.append("nessun TEL con wd=1")
        else:
            try:
                u = coppia(wd[-1]["us"])[0]
                if not 1500.0 <= u < 2000.0:
                    problemi.append(f"us0 non in discesa verso 1500: {u:.0f}")
            except (KeyError, ValueError):
                problemi.append("TEL illeggibile")
        passo(7, "watchdog: WD, wd=1, us0 scende", not problemi, "; ".join(problemi))

        # 8. P -> OK P, nessun TEL nei 0,3 s successivi
        ser.write(b"P\n")
        r = raccogli(ser, buf, 0.5, fino_a=es_ok)
        okp = any(d["args"] == ["P"] for _, d in di(r, "OK"))
        dopo = di(raccogli(ser, buf, 0.3), "TEL")
        passo(8, "P -> OK P, poi silenzio", okp and not dopo,
              ("niente OK P: " + vista(r)) if not okp else f"{len(dopo)} TEL dopo OK P")
    finally:
        try:
            ser.write(b"P\n")       # in ogni caso, anche su errore o Ctrl-C
            ser.flush()
        except OSError:
            pass
        ser.close()
    if falliti:
        print(f"PROVA FALLITA: passi {falliti}")
        return 1
    print("PROVA OK: tutti i passi PASS")
    return 0


def main(argv):
    args = argv[1:]
    if "--autotest" in args:
        autotest()
        return 0
    if "--prova" in args:
        i = args.index("--prova")
        if i + 1 >= len(args):
            print("uso: python Cursori_labirinto.py --prova PORTA")
            return 2
        return prova(args[i + 1])
    gui(args[0] if args else PORTA_DEFAULT)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
