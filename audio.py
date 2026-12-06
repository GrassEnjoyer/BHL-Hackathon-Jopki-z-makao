import numpy as np, wave
SR=44100; DUR=32.0; N=int(SR*DUR)
rng=np.random.default_rng(3)
L=np.zeros(N); R=np.zeros(N)
def t_(n): return np.arange(n)/SR
def add(sig,t0,pan=0.0,gain=1.0):
    i=int(t0*SR); 
    if i>=N: return
    s=sig[:N-i]*gain
    L[i:i+len(s)]+=s*(1-max(0,pan)); R[i:i+len(s)]+=s*(1+min(0,pan))
def env(n,a,r,curve=2.0):
    x=np.ones(n); na=max(1,int(a*SR)); x[:na]=np.linspace(0,1,na)**1.5
    nr=min(n,int(r*SR)); x[n-nr:]*=np.linspace(1,0,nr)**curve; return x
def lp(x,fc):
    a=np.exp(-2*np.pi*fc/SR); y=np.zeros_like(x); s=0.0
    for i in range(len(x)): s=(1-a)*x[i]+a*s; y[i]=s
    return y
def lpf_fft(x,fc):  # fast brickwall-ish smooth lowpass
    X=np.fft.rfft(x); f=np.fft.rfftfreq(len(x),1/SR); X*=1/(1+(f/fc)**4); return np.fft.irfft(X,len(x))
def hpf_fft(x,fc):
    X=np.fft.rfft(x); f=np.fft.rfftfreq(len(x),1/SR); X*=(f/fc)**4/(1+(f/fc)**4); return np.fft.irfft(X,len(x))
def sine(f,d,ph=0): t=t_(int(d*SR)); return np.sin(2*np.pi*f*t+ph)
def chirp(f0,f1,d):
    t=t_(int(d*SR)); k=(f1-f0)/d; return np.sin(2*np.pi*(f0*t+0.5*k*t*t))
def boom(d=2.2,f0=70,f1=32):
    t=t_(int(d*SR)); f=f1+(f0-f1)*np.exp(-t*4); ph=2*np.pi*np.cumsum(f)/SR
    return np.sin(ph)*np.exp(-t*2.2)
def noise(d): return rng.standard_normal(int(d*SR))
def thump(f=58):
    d=0.4; t=t_(int(d*SR)); fr=f*(0.6+0.4*np.exp(-t*30)); ph=2*np.pi*np.cumsum(fr)/SR
    return np.sin(ph)*np.exp(-t*11)
# ---- drone under the eye (0..5.6) + ambient pad
t=t_(N)
drone=(np.sin(2*np.pi*55*t)+0.5*np.sin(2*np.pi*110.3*t)+0.3*np.sin(2*np.pi*82.4*t+1))*0.18
dvol=np.interp(t,[0,1,5.5,5.6,6.5,11.5,12.5,32],[0,0.5,1.0,0.2,0.45,0.45,0.35,0.2])
drone*=dvol
L+=drone; R+=drone*0.98
# heartbeat: lub-dub
for b in [1.0,1.9,2.7,3.35,3.95,4.45]:
    add(thump(60),b,0,0.9); add(thump(70),b+0.2,0,0.6)
# blink tick
add(noise(0.05)*np.exp(-t_(int(0.05*SR))*90),2.15,0,0.15)
# riser 3.2..5.6
d=2.4; n=int(d*SR); tt=t_(n)
r=chirp(180,3200,d)*(tt/d)**2*0.35
nz=hpf_fft(noise(d),400)*(tt/d)**3*0.25
add(r+nz,3.2,0.0,1.0)
# impact at 5.6
add(boom(2.8,80,30),5.6,0,1.1)
nb=hpf_fft(noise(1.8),200)*np.exp(-t_(int(1.8*SR))*2.6)*0.5; add(nb,5.6,0,0.9)
# star shimmer after the cut
for k in range(14):
    f=rng.choice([1318,1568,1760,2093,2637,3136]); add(sine(f,0.7)*np.exp(-t_(int(0.7*SR))*5)*0.05,6.0+k*0.38+rng.random()*0.1,rng.uniform(-.8,.8),1)
# pad chords (A minor add9 flowing)
def pad(freqs,t0,d,g):
    n=int(d*SR); tt=t_(n); s=sum(np.sin(2*np.pi*f*tt+rng.random()*6)*(0.6+0.4*np.sin(2*np.pi*(0.1+0.03*i)*tt)) for i,f in enumerate(freqs))
    s=s*env(n,1.6,2.0,1.0)*g/len(freqs); add(s,t0,0,1)
pad([110,164.8,220,261.6,329.6],5.6,6.4,0.5)
pad([87.3,130.8,174.6,220,261.6],11.8,7.4,0.45)
pad([98,146.8,196,246.9,293.7],19.0,7.4,0.4)
# LoRa chirps from tag in the sky (emissions at 5.6+1.4+1.3k)
for k,e in enumerate([7.0,8.3,9.6,10.9]):
    c=chirp(500,3600,0.42)*env(int(0.42*SR),0.03,0.18)*0.22
    add(c,e,0.3,1); add(c,e+0.2,0.3,0.4); add(c,e+0.4,0.3,0.2)
# whip 11.4..12.0
d=0.7; n=int(d*SR); tt=t_(n); w=hpf_fft(noise(d),500)*np.sin(np.pi*tt/d)**2*0.5; add(w,11.35,0,1)
add(chirp(3000,300,0.6)*env(int(0.6*SR),0.02,0.3)*0.15,11.4)
# mesh: node pings
for i,tn in enumerate([11.9,12.2,12.5,12.8,13.0,13.2,13.4]):
    f=[880,988,1175,1319,988,1175,1568][i]; add(sine(f,0.5)*np.exp(-t_(int(0.5*SR))*8)*0.1,tn,rng.uniform(-.6,.6))
# SOS alarm at c=2.2 -> 13.8: triple down-chirp
for k in range(3):
    c=chirp(2400,700,0.28)*env(int(0.28*SR),0.01,0.12)*0.28; add(c,13.8+k*0.33,-0.2)
add(boom(1.2,110,50)*0.5,13.8)
# hops: red packets
for h in [14.2,14.9,15.6]:
    add(chirp(1200,2000,0.18)*env(int(0.18*SR),0.01,0.08)*0.22,h,0.2)
    add(chirp(1200,2000,0.18)*env(int(0.18*SR),0.01,0.08)*0.08,h+0.15,0.2)
# arrival at rescuer c=4.6 -> 16.2 : alert chord
for i,f in enumerate([523.3,659.3,784]):
    add(sine(f,1.4)*np.exp(-t_(int(1.4*SR))*2.2)*0.16,16.2+i*0.07,0)
add(thump(80)*0.9,16.2)
# ack pings (green)
for i,h in enumerate([17.2,17.65,18.1]):
    f=[784,988,1319][i]; add(sine(f,0.6)*np.exp(-t_(int(0.6*SR))*5)*0.17,h,0.1)
# ACK arrival chime at 18.5
for i,f in enumerate([659.3,830.6,987.8,1318.5]):
    add(sine(f,1.5)*np.exp(-t_(int(1.5*SR))*2.0)*0.12,18.5+i*0.06,0)
# dive 18.7..19.4 riser + flash hit
d=0.8; n=int(d*SR); tt=t_(n); add((chirp(200,2800,d)*(tt/d)**2*0.3+hpf_fft(noise(d),800)*(tt/d)**2*0.2),18.6,0)
add(boom(2.0,90,34)*0.9,19.4); add(hpf_fft(noise(1.2),300)*np.exp(-t_(int(1.2*SR))*3.5)*0.4,19.4)
# phone rise swoosh
d=0.8; n=int(d*SR); tt=t_(n); add(hpf_fft(noise(d),700)*np.sin(np.pi*tt/d)**2*0.25,19.5,0)
# UI ticks (rows appear 0.9..1.5 + 2.0 SOS slide)
for tk in [20.3,20.5,20.7,20.9]:
    add(sine(1800,0.05)*np.exp(-t_(int(0.05*SR))*60)*0.2,tk,-0.3)
for k in range(3): add(chirp(2200,900,0.18)*env(int(0.18*SR),0.01,0.08)*0.25,21.4+k*0.26,0)
# stat count-up ticks
for base,cnt in [(22.8,3),(23.2,12),(23.6,20)]:
    for k in range(cnt): add(sine(2400+k*40,0.03)*np.exp(-t_(int(0.03*SR))*100)*0.1,base+k*0.05,0.4)
for tt0 in [22.8,23.2,23.6]: add(sine(1568,0.6)*np.exp(-t_(int(0.6*SR))*5)*0.12,tt0+0.9,0.2)
# transition to title 25.0..26.0
d=1.0; n=int(d*SR); tt=t_(n); add(chirp(150,3800,d)*(tt/d)**2*0.28+hpf_fft(noise(d),500)*(tt/d)**3*0.35,25.0,0)
add(boom(3.5,95,30)*1.1,26.0); add(hpf_fft(noise(2.2),200)*np.exp(-t_(int(2.2*SR))*2)*0.55,26.0)
# title letters ticks 26.1..
for i in range(13): add(sine(1000+i*60,0.04)*np.exp(-t_(int(0.04*SR))*70)*0.12,26.1+0.7*0+ (0.7+i*0.045)*0.0+0.045*i+0.7-0.7+0.0, rng.uniform(-.5,.5))
# final swell chord 26.0..32
pad([110,164.8,220,329.6,440,493.9],26.0,6.0,0.7)
for i,f in enumerate([659.3,880,987.8,1318.5]): add(sine(f,3.2)*np.exp(-t_(int(3.2*SR))*0.9)*0.1,27.4+i*0.18,0.2*(-1)**i)
# ---- reverb (stereo, synthetic)
def reverb(x,seed):
    r=np.random.default_rng(seed); n=int(1.9*SR); ir=r.standard_normal(n)*np.exp(-np.arange(n)/SR*3.2); ir=lpf_fft(ir,5000); ir[:int(0.012*SR)]*=np.linspace(0,1,int(0.012*SR))
    m=1<<int(np.ceil(np.log2(len(x)+n))); y=np.fft.irfft(np.fft.rfft(x,m)*np.fft.rfft(ir,m),m)[:len(x)]; return y/np.abs(ir).sum()*8
wl=reverb(L,1); wr=reverb(R,2)
L2=L*0.8+wl*0.55; R2=R*0.8+wr*0.55
# fades
f=np.ones(N); f[:int(0.3*SR)]=np.linspace(0,1,int(0.3*SR)); f[-int(1.1*SR):]=np.linspace(1,0,int(1.1*SR))
L2*=f; R2*=f
m=max(np.abs(L2).max(),np.abs(R2).max()); L2=L2/m*0.88; R2=R2/m*0.88
# soft limiter
L2=np.tanh(L2*1.2)/np.tanh(1.2); R2=np.tanh(R2*1.2)/np.tanh(1.2)
st=np.stack([L2,R2],1); pcm=(st*32767).astype('<i2')
with wave.open('audio.wav','wb') as w: w.setnchannels(2); w.setsampwidth(2); w.setframerate(SR); w.writeframes(pcm.tobytes())
print('ok',N/SR)
