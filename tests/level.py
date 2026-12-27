"""Even out the patches: measure loudness (tests/probe.c level) and write each row's output trim.
   python tests/level.py            report the spread
   python tests/level.py write      set the trims so every patch sits at the same loudness"""
import math,os,re,subprocess,sys,statistics as st
R=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); SRC=os.path.join(R,'src','dsp','jx-move.c'); IMG=os.environ.get('JX_GCC','gcc:13-bookworm')
sh='''cd /r && gcc -O2 -ffast-math -std=gnu11 -w -DSRC='"../src/dsp/jx-move.c"' tests/probe.c -lm -o /tmp/p && for i in 0 20 40 60 80; do /tmp/p level $i $((i+20)) > /tmp/$i & done; wait; cat /tmp/0 /tmp/20 /tmp/40 /tmp/60 /tmp/80'''
o=subprocess.run(['docker','run','--rm','--entrypoint','sh','-v',R+':/r',IMG,'-c',sh],capture_output=True,text=True,env=dict(os.environ,MSYS_NO_PATHCONV='1')); 
if o.returncode: sys.exit(o.stderr)
P=[]
for l in o.stdout.split('\n'):
    v=l.split('|')
    if len(v)==13: P.append((v[1],float(v[2]),[float(x) for x in v[3::2]],[float(x) for x in v[4::2]]))
med=[-22.3,-20.9,-19.8,-15.5,-14.7]                                             # target LKFS of each way of playing: median of the set on 2026-12-27, less 1.5 dB
W=[.1,.2,.3,.25,.15]      # how much each way of playing counts
def off(p):                                                                       # dB above the target; the loudest way of playing may not stick out
    d=[a-m for a,m in zip(p[2],med)]; return max(sum(w*x for w,x in zip(W,d)), max(d)-4)
D=[off(p) for p in P]; S=sorted(D); print('%d patches, target %s LKFS; spread %.1f dB, 5-95%% %.1f dB, sd %.1f'%(len(P),' '.join('%.1f'%m for m in med),S[-1]-S[0],S[int(.95*len(S))]-S[int(.05*len(S))],st.pstdev(D)))
T={}
for p,d in zip(P,D):
    t=p[1]-d; pk=max(p[3]); t=min(t,p[1]+20*math.log10(.98/max(pk,1e-4)),18); T[p[0]]=t      # never boost into the limiter
    if abs(d)>1.5 or 'all' in sys.argv: print('%-20s %+5.1f dB  peak %.2f  trim %+5.1f -> %+5.1f   per play %s'%(p[0],d,pk,p[1],t,' '.join('%+.0f'%(a-m) for a,m in zip(p[2],med))))
if 'write' in sys.argv:
    s=open(SRC,encoding='utf-8',newline='').read(); n=0
    def f(m):
        global n
        if m.group(2) not in T: return m.group(0)
        n+=1; return m.group(1)+', %.1ff}'%T[m.group(2)]
    s=re.sub(r'( \{"([^"]+)",[^\n}]*?POLY_\w+)(?:, *[-\d.]+f)?\}',f,s); open(SRC,'w',encoding='utf-8',newline='').write(s); print('wrote',n)
if 'check' in sys.argv and (S[-1]>2 or S[0]<-3 or len(P)<97): sys.exit('FAILED: patches are not level')
