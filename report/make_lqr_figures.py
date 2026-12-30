"""Recreate the seven LQR figures in Appendix D and check the simulated data.

From the repository root, run:
    python report/make_lqr_figures.py
    python report/make_lqr_figures.py report/figures

The first command uses a separate lqr_plots directory. The second replaces
the seven figure PDFs in the report. Both read report/tables directly.
Tested with Python 3.12, NumPy 2.3.5, SciPy 1.17.0 and Matplotlib 3.10.8.
The script uses the shared design except in the weight sensitivity plot.
"""
import argparse
import csv
from functools import lru_cache
from pathlib import Path

import matplotlib as mpl
import numpy as np
from scipy.linalg import expm, solve_discrete_are

mpl.use("Agg")
import matplotlib.pyplot as plt

if not __debug__:
    raise SystemExit("Run without -O so the numerical checks are enabled.")

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("output", nargs="?", type=Path, default=Path("lqr_plots"),
                    help="Directory for the seven PDFs (default: lqr_plots)")
root = Path(__file__).resolve().parent
out = parser.parse_args().output
out.mkdir(parents=True, exist_ok=True)


def rows(table):
    with (root/'tables'/f'{table}.csv').open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))
dt=.001; Ts=.01; seed=20261220
# State order, constants and limits from params.m and build_plant.m at 22809ea.


@lru_cache(None)
def plant(m):
    A=np.array([[0,1,0,-1],[-20000/m,-2000/m,0,2000/m],[0,0,0,1],[400,40,-5000,-40.]])
    B=np.array([0,1/m,0,-.02])
    D=expm(Ts*np.vstack([np.c_[A,B],np.zeros(5)]))
    return A,B,D[:4,:4],D[:4,4:]
A,B,ad,bd=plant(400)
C=np.r_[A[1],B[1]]
W=np.diag([.65/.005**2,0,.05*(250000/(.15*4414.5))**2,0,.1/2000**2])+.20*np.outer(C,C)
np.testing.assert_allclose(W,np.loadtxt(root/'tables/baseline_cost.csv',delimiter=','),rtol=1e-10,atol=1e-14)
Q,N,R=Ts*W[:4,:4],Ts*W[:4,4:],Ts*W[4:,4:]
P=solve_discrete_are(ad,bd,Q,R,s=N)
K=np.linalg.solve(R+bd.T@P@bd,bd.T@P@ad+N.T).ravel()
np.testing.assert_allclose(K,[float(rows('baseline_design')[0][f'K{i}']) for i in range(1,5)],rtol=1e-8)
print('Shared LQR gain at 400 kg:',K)
for m in [320,400,520]:
    _,_,a,b=plant(m)
    poles=np.linalg.eigvals(a-b@K[None,:])
    target=[complex(float(z['Real']),float(z['Imag'])) for z in rows('linear_poles')
            if z['Controller']=='lqr' and int(z['Mass_kg'])==m]
    assert len(target)==4 and max(min(abs(z-poles)) for z in target)<1e-8
    upper = sorted((z for z in poles if z.imag > 0), key=abs, reverse=True)
    print(f"{m} kg, Table 32:", *(f"{z.real:.4f} ± {z.imag:.4f}i" for z in upper),
          f"max |pole| = {max(abs(poles)):.4f}")


@lru_cache(None)
def rough(T):
    # Same frequency grid and phases as make_random_road.m. Inverse FFT
    # sums the cosines. Global scaling cancels during RMS normalisation.
    n=T*1000; t=np.arange(n+1)*dt
    f=np.arange(int(.5*T),20*T+1)/T
    phase=np.random.RandomState(seed).rand(len(f))*2*np.pi
    S=np.zeros(n//2+1,complex); S[np.rint(f*T).astype(int)]=np.exp(1j*phase)/f
    s=np.fft.irfft(S,n); d=np.fft.irfft(S*(2j*np.pi*np.arange(len(S))/T),n)
    s=np.r_[s,s[0]]; d=np.r_[d,d[0]]
    w=.5*(1-np.cos(np.pi*np.minimum(1,t))); dw=np.where(t<1,.5*np.pi*np.sin(np.pi*t),0)
    k=.01/np.mean(s[1000:]**2)**.5
    return t,k*w*s,k*(dw*s+w*d)


@lru_cache(None)
def road(name):
    if name=='random':return rough(30)
    course=name.startswith('course')
    if course:
        v=int(name[6:]); t=np.arange(480000//v+1)*dt
        events=[(25,12,.05),(105,4,.035),(111,4,.035),(185,5,-.04)]
    else:
        v=1; t=np.arange(10001)*dt
        events=[(1,.25,{'bump':.05,'mild':.01,'stress':.10}[name])]
    x=t*v; z=np.zeros_like(t); d=np.zeros_like(t)
    for start,length,height in events:
        ix=(x>=start)&(x<=start+length); phi=2*np.pi*(x[ix]-start)/length
        z[ix]=height*.5*(1-np.cos(phi)); d[ix]=height*np.pi/length*np.sin(phi)
    if course:
        ts,rs,ds=rough(24)
        for a,scale in [(240,.3),(360,1)]:
            ix=(x>=a)&(x<=a+120); s=x[ix]
            phi=np.pi*np.minimum(1,np.minimum(s-a,a+120-s)/10)
            w=.5*(1-np.cos(phi)); dw=np.pi/20*np.sin(phi)*np.sign(a+60-s)
            rough_z=np.interp(s/20,ts,rs)
            z[ix]=scale*w*rough_z
            d[ix]=scale*(dw*rough_z+w*np.interp(s/20,ts,ds)/20)
    return t,z,v*d


def simulate(m,d,gain):
    """Return travel (mm), body acceleration (m/s²), tyre load and both forces (N)."""
    # For the linear plant, evaluate the RK4 map once on the basis
    # [x1,x2,x3,x4,force,road velocity(i),road velocity(i+1)].
    A,B,_,_=plant(m); I=np.eye(7); X=I[:4]
    def f(x,w):
        return dt*(A@x+np.outer(B,I[4])-np.outer(I[2,:4],(1-w)*I[5]+w*I[6]))
    a=f(X,0); b=f(X+a/2,.5); c=f(X+b/2,.5); e=f(X+c,1)
    M=X+(a+2*b+2*c+e)/6
    stack=np.zeros(7); x=stack[:4]; y=np.empty((len(d),5))
    for i in range(len(d)):
        if i%10==0:
            req=-gain@x; stack[4]=max(-2000,min(2000,req))
        u=stack[4]
        y[i]=x[0]*1000,A[1]@x+B[1]*u,(m+50)*9.81-250000*x[2],req,u
        if i+1<len(d):
            stack[5:]=d[i:i+2]; x[:]=M@stack
    return y


T=rows('comparison'); series={}
summary=[]; total=0; maxdiff=0
for m in [320,400,520]:
    for controller,gain in [('passive',np.zeros(4)),('lqr',K)]:
        cases=[r for r in T if r['Design']=='shared' and r['Controller']==controller and int(r['Mass_kg'])==m]
        for name in sorted(set(r['Road'] for r in cases)):
            t,z,d=road(name); Y=simulate(m,d,gain)
            if m==400 and name in ('course20','bump'):
                series[controller,name]=Y
            for r in [r for r in cases if r['Road']==name]:
                i=int(np.ceil(float(r['Start_s'])/dt-1e-8)); j=int(np.floor(float(r['End_s'])/dt+1e-8))
                tr,acc,load,req,u=Y[i:j+1].T
                def avg(q):return np.trapezoid(q)/(j-i)
                metrics=dict(max_travel=np.max(abs(tr))/1000,rms_accel=np.sqrt(avg(acc**2)),
                    peak_accel=np.max(abs(acc)),min_total_load=load.min(),peak_force=np.max(abs(u)),
                    rms_force=np.sqrt(avg(u**2)),saturation_fraction=avg((abs(u)>=2000*(1-1e-6)).astype(float)))
                for k,val in metrics.items():
                    target=float(r[k]); err=abs(val-target)
                    assert err<1e-8*abs(target)+1e-9, (name,controller,m,k,val,target)
                    if abs(target)>1e-8: maxdiff=max(maxdiff,err/abs(target))
                assert int(load.min()<=0)==int(r['contact_flag'])
                if r['Window']=='full': summary.append((name,m,controller,max(abs(tr)),int(load.min()<=0)))
                total+=1
                if name=='course20' and m==400:
                    q=np.argmax(abs(tr));print(controller,r['Window'],'peak (mm), distance (m), RMS (m/s2):',round(tr[q],6),round(t[i+q]*20,3),round(metrics['rms_accel'],6))
print('Verified rows including section windows:',total,'maximum relative difference for nonzero results:',maxdiff)
assert len(summary)==38 and total==128
for mode in ('passive','lqr'):
    subset=[r for r in summary if r[2]==mode]
    print(mode,len(subset),'runs, largest travel (mm)',max(r[3] for r in subset),'contact flags',sum(r[4] for r in subset))
tb=road('bump')[0]; pb=series['passive','bump']; lb=series['lqr','bump']
t,z,_=road('course20'); x=t*20; p=series['passive','course20']; l=series['lqr','course20']
print('Peak request on nominal bump, time and force',tb[np.argmax(abs(lb[:,3]))],lb[np.argmax(abs(lb[:,3]))])
for case,xx,aa,bb in [('hump',x[:4001],p[:4001],l[:4001]),('paired',x[4000:8001],p[4000:8001],l[4000:8001]),('full',x,p,l)]:
    print(case,'travel reduction (%)',100*(1-max(abs(bb[:,0]))/max(abs(aa[:,0]))))

# Print-ready figures. Use the same grey and blue as make_figures.m.
blue='#0859b0'; grey='#404F63'; dark='#1e2e3b'; grid='#c9d1da'; pale='#edf3f8'
mpl.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.spines.right':False,
  'axes.spines.top':False,'axes.linewidth':.65,'axes.edgecolor':dark,'axes.labelcolor':dark,
  'text.color':dark,'xtick.color':dark,'ytick.color':dark,'xtick.major.size':2.5,
  'ytick.major.size':2.5,'axes.titlesize':9.6,'axes.titleweight':'bold',
  'legend.frameon':False,'pdf.fonttype':42,'path.simplify':False})


def style(a):
    a.set_axisbelow(True); a.grid(True,c=grid,lw=.42)
    a.axhline(0,color='#889bad',lw=.6,zorder=1)


def compare(a,xx,yy,zz,lw=1.25):
    a.plot(xx,yy,lw=lw+.12,color=grey,ls=(0,(3.2,1.55)),label='Passive')
    a.plot(xx,zz,lw=lw,color=blue,label='LQR')


def save(f,name):
    f.savefig(out/(name+'.pdf'),metadata={'Creator':'Independent reproduction of the quarter-car project data','CreationDate':None})
    plt.close(f)


def label_peak(ax,xx,yy,c,delta,txt=None):
    q=np.argmax(abs(yy)); px,py=xx[q],yy[q]
    ax.scatter(px,py,c=c,s=22,edgecolor='white',lw=.7,zorder=6)
    ax.annotate(txt if txt else f'{py:.1f} mm'.replace('-','−'),(px,py),xytext=delta,
       textcoords='offset points',ha='left',va='center',fontsize=8.3,color=c,fontweight='bold',
       arrowprops={'arrowstyle':'-','color':c,'lw':.65,'shrinkB':3.6},zorder=5)


# Nominal bump. A step trace preserves the actual 10 ms hold.
f,aa=plt.subplots(1,2,figsize=(6.95,2.16))
f.subplots_adjust(left=.094,bottom=.225,right=.981,top=.797,wspace=.36)
for a in aa: style(a)
a,b=aa
a.set(xlim=(1,1.8),ylim=(-45,45),xticks=[1,1.2,1.4,1.6,1.8],yticks=[-40,-20,0,20,40],ylabel='Travel (mm)',xlabel='Time (s)')
ix=(tb>=1)&(tb<=1.8)
compare(a,tb[ix],pb[ix,0],lb[ix,0])
a.legend(loc='lower center',ncol=2,bbox_to_anchor=(.5,1.005),borderaxespad=.15,columnspacing=1.3)
ix=(tb>=1.12)&(tb<=1.32)
b.set(xlim=(1.12,1.32),ylim=(-2.8,1.8),xticks=[1.12,1.17,1.22,1.27,1.32],yticks=[-2,-1,0,1],ylabel='Force (kN)',xlabel='Time (s)')
b.axvspan(1.18,1.24,color=pale,zorder=0)
b.step(tb[ix],lb[ix,4]/1000,where='post',c=blue,lw=2.45,label='Applied')
b.step(tb[ix],lb[ix,3]/1000,where='post',c=dark,ls=(0,(3,2)),lw=1.25,label='Requested')
b.legend(loc='lower center',bbox_to_anchor=(.5,1.005),ncol=2,borderaxespad=.15,columnspacing=1.3)
save(f,'fig_lqr_bump')
# Simplify only this dense plot for the PDF. Keep full resolution for metrics.
mpl.rcParams.update({"path.simplify": True, "path.simplify_threshold": 0.05})
# Full shared evaluation route. Each millisecond of the 24 s run is included.
f,axes=plt.subplots(4,1,figsize=(7.05,4.57),sharex=True,gridspec_kw=dict(height_ratios=[.85,1.22,1,.9]))
f.subplots_adjust(left=.147,right=.974,bottom=.112,top=.913,hspace=.20)
edges=[0,80,160,240,360,480]
for a in axes:
    a.set_xlim(0,480); a.set_xticks([0,40,80,120,160,200,240,300,360,420,480])
    for j in range(0,5,2):a.axvspan(edges[j],edges[j+1],fc=pale,zorder=-2)
    style(a)
for j,name in enumerate(['Hump','Paired bumps','Pothole','Smooth road','Rough road']):
    axes[0].text((edges[j]+edges[j+1])/2,1.14,name,transform=axes[0].get_xaxis_transform(),ha='center',fontsize=8.3,fontweight='bold')
axes[0].plot(x,z*1000,c=dark,lw=1.00)
axes[0].set(ylim=(-51,56),yticks=[-40,0,40],ylabel='Road height\n(mm)')
compare(axes[1],x,p[:,0],l[:,0],.96)
axes[1].set(ylim=(-45,46),yticks=[-40,-20,0,20,40],ylabel='Travel\n(mm)')
compare(axes[2],x,p[:,1],l[:,1],.82)
axes[2].set(ylim=(-9,9),yticks=[-8,0,8],ylabel='Body accel.\n(m/s²)')
axes[3].step(x,l[:,4]/1000,where='post',c=blue,lw=.89)
axes[3].set(ylim=(-2.25,2.25),yticks=[-2,0,2],ylabel='Force\n(kN)',xlabel='Distance (m)')
for a in axes:a.yaxis.set_label_coords(-.111,.50)
axes[1].legend(loc='upper right',bbox_to_anchor=(.738,1.11),fontsize=8.25,ncol=2,handlelength=2.45,columnspacing=1.3,handletextpad=.45)
save(f,'fig_lqr_course')
mpl.rcParams['path.simplify'] = False
# Two aligned zooms identify the signed extremes. The same y limits apply to both.
f,aa=plt.subplots(1,2,figsize=(7.05,2.24),sharey=True)
f.subplots_adjust(left=.108,right=.977,bottom=.213,top=.811,wspace=.116)
for a,lo,hi,heading in zip(aa,[20,100],[60,140],['Long hump','Paired bumps']):
    style(a);ix=(x>=lo)&(x<=hi);a.set(xlim=(lo,hi),xticks=np.arange(lo,hi+1,10),ylim=(-46,51),yticks=[-40,-20,0,20,40],xlabel='Distance (m)')
    a.set_title(heading,pad=7)
    compare(a,x[ix],p[ix,0],l[ix,0],1.25)
    if lo==100:a.legend(loc="upper right",ncol=2,columnspacing=1.05,handlelength=2.4,handletextpad=.45,borderaxespad=.12,fontsize=8.2)
    if lo==20:
        a.set_ylabel('Travel (mm)')
        label_peak(a,x[ix],p[ix,0],grey,(22,-2))
        label_peak(a,x[ix],l[ix,0],blue,(25,-1))
    else:
        label_peak(a,x[ix],p[ix,0],grey,(16,-12))
        label_peak(a,x[ix],l[ix,0],blue,(30,1))
save(f,'fig_lqr_travel')

# The factor of two is the separate team tuning experiment in Section 4.4.
# All other plots use the shared design.
assert np.linalg.matrix_rank(np.column_stack([np.linalg.matrix_power(ad,i)@bd for i in range(4)]))==4
W2=W+.2*np.outer(C,C)
q2,n2,r2=Ts*W2[:4,:4],Ts*W2[:4,4:],Ts*W2[4:,4:]
P2=solve_discrete_are(ad,bd,q2,r2,s=n2)
K2=np.linalg.solve(r2+bd.T@P2@bd,bd.T@P2@ad+n2.T).ravel()
tuned=simulate(400,road('bump')[2],K2)
def bump_result(y):
 return max(abs(y[:,0])),np.sqrt(np.trapezoid(y[:,1]**2,tb)/10),min(y[:,2]),max(abs(y[:,3])),max(abs(y[:,4]))
print('Separate 2x design:',K2,'bump metrics:',bump_result(tuned))
expected=next(float(row['BumpRMS_m_s2']) for row in rows('tuning_sweep') if row['Controller']=='lqr' and float(row['ComfortMultiplier'])==2)
assert abs(bump_result(tuned)[1]-expected)<1e-8
orange='#BC4E10'; teal='#007363'
f,axes=plt.subplots(3,1,figsize=(7.05,3.73),sharex=True)
f.subplots_adjust(left=.138,right=.983,top=.885,bottom=.133,hspace=.17)
sel=(tb>=.95)&(tb<=1.85)
for i,ax in enumerate(axes):
    style(ax);ax.set_xlim(.95,1.85);ax.axvspan(1,1.25,fc=pale,zorder=-1)
    ax.set_ylabel(['Force\n(kN)','Travel\n(mm)','Body accel.\n(m/s²)'][i])
    ax.yaxis.set_label_coords(-.112,.5)
    if i==0:
        ax.step(tb[sel],lb[sel,4]/1000,where='post',color=blue,lw=2.3,label='Applied (shared)')
        ax.step(tb[sel],tuned[sel,4]/1000,where='post',color=orange,lw=1.25,ls='--',label='Double acceleration weight')
        ax.step(tb[sel],lb[sel,3]/1000,where='post',color=dark,lw=1.05,ls=':',label='Requested (shared)')
        ax.set(ylim=(-2.85,2.1),yticks=[-2,0,2])
        ax.legend(loc='lower center',bbox_to_anchor=(.485,1.06),ncol=3,fontsize=8.6,columnspacing=1.25,handletextpad=.42,borderaxespad=0)
    else:
        ax.plot(tb[sel],lb[sel,i-1],color=blue,lw=1.55)
        ax.plot(tb[sel],tuned[sel,i-1],color=orange,lw=1.29,ls='--')
axes[-1].set_xlabel('Time (s)')
save(f,'fig_lqr_sensitivity')
f,(ax,zoom)=plt.subplots(1,2,figsize=(7.05,2.57),gridspec_kw={'width_ratios':[.94,1.32]})
f.subplots_adjust(left=.095,right=.975,top=.86,bottom=.20,wspace=.25)
for a in [ax,zoom]:
    style(a);a.set_xlabel('Real part')
ax.set_ylabel('Imaginary part')
ax.set(xlim=(-1.08,1.08),ylim=(-1.08,1.08),aspect='equal',xticks=[-1,0,1],yticks=[-1,0,1])
ax.add_patch(plt.Circle((0,0),1,fc=pale,ec=grey,lw=1,zorder=.1))
ax.add_patch(plt.Rectangle((.585,.05),.43,.55,fc='none',ec=dark,ls='--',lw=.85))
zoom.set(xlim=(.585,1.015),ylim=(.05,.60),xticks=[.6,.7,.8,.9,1])
z=np.linspace(.05,.60,201); zoom.plot(np.sqrt(1-z*z),z,c=grey,lw=1)
zoom.fill_betweenx(z,.585,np.sqrt(1-z*z),color=pale,zorder=.1)
ax.set_title('Nominal poles at 400 kg');zoom.set_title('Upper poles at all three masses')
for m,c,mk in zip([320,400,520],[orange,blue,teal],['o','x','^']):
    _,_,aa,bb=plant(m); z=np.linalg.eigvals(aa-bb@K[None,:])
    if m==400:ax.plot(z.real,z.imag,'x',ms=6.8,mew=1.7,c=blue)
    z=z[z.imag>0];zoom.plot(z.real,z.imag,marker=mk,ls='none',mfc='none',ms=6,mew=1.4,color=c,label=f'{m} kg')
zoom.legend(loc='center left',frameon=False,handletextpad=.1,fontsize=8.4)
save(f,'fig_lqr_discrete_poles')
f,ax=plt.subplots(figsize=(7.05,2.18))
f.subplots_adjust(left=.121,right=.984,top=.84,bottom=.235)
style(ax);sel=(tb>=1.12)&(tb<=1.42)
ax.axhspan(-.65,0,fc='#faebe5',zorder=0)
for m,c,ls in zip([320,400,520],[orange,blue,teal],['--','-',':']):
    yy=simulate(m,road('bump')[2],K)
    print('50 mm bump at',m,'kg',bump_result(yy))
    ax.plot(tb[sel],yy[sel,2]/1000,ls=ls,color=c,lw=1.65,label=f'{m} kg')
    j=yy[:,2].argmin()
    ax.scatter(tb[j],yy[j,2]/1000,color=c,s=18,zorder=5)
ax.set(xlim=(1.12,1.42),ylim=(-.68,8.8),xlabel='Time (s)',ylabel='Tyre load (kN)',yticks=[0,2,4,6,8])
ax.legend(ncol=3,loc='lower center',bbox_to_anchor=(.5,1),borderaxespad=.04)
save(f,'fig_lqr_load')
pairs=[]
for q in T:
    if q['Design']=='shared' and q['Window']=='full' and q['Controller']=='lqr' and q['ok']=='1':
        ps=next(u for u in T if u['Controller']=='passive' and all(q[key]==u[key] for key in ['Design','Road','Window','Mass_kg']))
        assert ps['ok']=='1'
        pairs.append((q['Road'],int(q['Mass_kg']),100*(1-float(q['max_travel'])/float(ps['max_travel'])),100*(float(q['rms_accel'])/float(ps['rms_accel'])-1)))
assert len(pairs)==14 and all(min(u[2:])>0 for u in pairs)
f,ax=plt.subplots(figsize=(6.87,2.94))
f.subplots_adjust(left=.126,bottom=.18,right=.97,top=.84)
style(ax)
ax.set(xlim=(8,50),ylim=(20,132),xticks=np.arange(10,51,5),yticks=np.arange(20,131,20),xlabel='Reduction in peak travel (%)',ylabel='Increase in RMS\nbody acceleration (%)')
for m,c,mk in zip([320,400,520],[orange,blue,teal],['o','s','^']):
    qq=[u for u in pairs if u[1]==m]
    ax.scatter([u[2] for u in qq],[u[3] for u in qq],s=44,c=c,marker=mk,label=f'{m} kg',zorder=5,edgecolor='white',linewidth=.6)
ax.legend(loc='lower center',ncol=3,bbox_to_anchor=(.5,1.015),borderaxespad=.04,handletextpad=.2)
for group,m,dx,dy,title in [('bump',520,14,-2,'50 mm bump'),('bump',400,15,-16,'50 mm bump'),('mild',400,16,3,'10 mm bump'),('random',520,-12,-17,'Irregular road'),('course20',520,-20,11,'Course at 20 m/s')]:
    _,_,px,py=next(u for u in pairs if u[:2]==(group,m))
    ax.annotate(title,(px,py),xytext=(dx,dy),textcoords='offset points',ha='left' if dx>0 else 'right',va='center',fontsize=8.3,arrowprops={'arrowstyle':'-','lw':.6,'color':grey,'shrinkB':4})
save(f,'fig_lqr_tradeoff')
for m in [320,400,520]:
    q=np.array([u[2:] for u in pairs if u[1]==m]);print('Both in bounds',m,len(q),q.min(axis=0),q.max(axis=0))
