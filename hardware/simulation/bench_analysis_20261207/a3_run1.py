from common import *
from recon import *
import sys
nm=sys.argv[1] if len(sys.argv)>1 else "R1"
path,P=(R1,P1) if nm=="R1" else (R2,P2)
d=load(path); n=len(d['t_s']); i0,i1=pwm_window(d)
o=recon(d,P)
t=d['t_s']; dtm=d['dt_ms']
print(f"== {nm}: N={n}, durata totale {t[-1]-t[0]:.1f} s; PWM attivo righe {i0}-{i1} t={t[i0]:.2f}-{t[i1]:.2f} s ({t[i1]-t[i0]:.1f} s); PWM spento dopo: {t[-1]-t[i1]:.1f} s")
f=d['ball_found']==1
print(f"ball_found totale {f.mean()*100:.1f}% ({int(f.sum())}/{n}); nella finestra PWM {f[i0:i1+1].mean()*100:.1f}% ({int(f[i0:i1+1].sum())}/{i1-i0+1})")
# dalla prima acquisizione nella finestra
first=i0+int(np.argmax(f[i0:i1+1])); print(f" prima palla trovata nella finestra: riga {first} t={t[first]:.2f}; found% da li' al termine finestra: {f[first:i1+1].mean()*100:.1f}%")
# dropout runs nella finestra [first, i1]
runs=[];s=None
for i in range(first,i1+1):
    if not f[i] and s is None: s=i
    if f[i] and s is not None: runs.append((s,i-1)); s=None
if s is not None: runs.append((s,i1))
L=np.array([b-a+1 for a,b in runs]); Lms=np.array([dtm[a:b+2].sum()-dtm[a] for a,b in runs]) if runs else np.array([])
# durata del buco: dal frame ultimo trovato al primo ritrovato = sum dt dei frame a..b+1
Lms=np.array([dtm[a:b+2].sum() for a,b in runs])
print(f" dropout (buchi) nella finestra: {len(runs)} ; frames: med={np.median(L):.0f} mean={L.mean():.2f} p90={np.percentile(L,90):.0f} p95={np.percentile(L,95):.0f} max={L.max()}")
print(f"   durata ms (somma dt dall'ultimo frame trovato al primo ritrovato): med={np.median(Lms):.0f} mean={Lms.mean():.0f} p90={np.percentile(Lms,90):.0f} p95={np.percentile(Lms,95):.0f} max={Lms.max():.0f}")
vals,c=np.unique(L,return_counts=True); print("   istogramma lunghezza (frame:conteggio):",dict(zip(vals.tolist(),c.tolist())))
print("   buchi >=11 frame (~>500ms):",[(a,b,round(t[a],2),b-a+1) for a,b in runs if b-a+1>=10])
print(f"   frame persi totali nella finestra: {int((~f[first:i1+1]).sum())} di {i1-first+1}")
# failsafe episodes
fs=d['failsafe']==1
eps=[];s=None
for i in range(i0,i1+1):
    if fs[i] and s is None: s=i
    if (not fs[i]) and s is not None: eps.append((s,i-1)); s=None
if s is not None: eps.append((s,i1))
print(" episodi failsafe nella finestra:",[(a,b,round(t[a],2),round(t[b],2),'palla trovata' if f[a:b+1].mean()>0.5 else 'palla persa') for a,b in eps])
print(" righe failsafe nella finestra:",int(fs[i0:i1+1].sum()))
# saturazione
for ch in ("roll_cmd_deg","pitch_cmd_deg"):
    x=d[ch][i0:i1+1]; print(f" {ch} nella finestra: |x|>=5.99: {(np.abs(x)>=5.99).mean()*100:.1f}%")
