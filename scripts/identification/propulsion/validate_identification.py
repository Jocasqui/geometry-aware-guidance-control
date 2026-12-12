"""Synthetic independent Python reference; no experiment or repo writes."""
from pathlib import Path
import json
import numpy as np
from scipy.sparse import csr_matrix
from scipy.optimize import least_squares, nnls
from scipy.signal import lfilter
from scipy.spatial.transform import Rotation
from validate_reference import estimate, segments, Rbody, G, M, RV, RO, LEVER, D, Q, WIND, K, TAU
P=Path(__file__).resolve().parent

def response(t,u,tau):
    z=np.empty_like(u); z[0]=u[0]
    if np.max(np.abs(np.diff(t)-np.median(np.diff(t))))<1e-10:
        a=np.exp(-np.median(np.diff(t))/tau)
        for j in range(u.shape[1]):
            z[1:,j]=lfilter([1-a[j]],[1,-a[j]],u[:-1,j],zi=[a[j]*u[0,j]])[0]
    else:
        for k,dt in enumerate(np.diff(t)):
            a=np.exp(-dt/tau); z[k+1]=a*z[k]+(1-a)*u[k]
    return z

def integrate(t,f):
    dt=np.diff(t)[:,None]
    v=np.vstack([np.zeros((1,3)),np.cumsum(dt*(f[:-1]+f[1:])/2,axis=0)])
    return np.vstack([np.zeros((1,3)),np.cumsum(dt*v[:-1]+dt**2*(f[:-1]/3+f[1:]/6),axis=0)])

def synth(kind):
    rng=np.random.default_rng(20261213 if kind=='rich' else 20261214)
    t=np.arange(0,14.00001,.005); n=len(t); R=Rbody(t); axis=R[:,:,2]
    base=.48+.045*np.sin(2*np.pi*.7*t)
    if kind=='rich':
        u=np.column_stack([base+.095*rng.choice([-1.,1.],size=200)[np.floor(t/(.075+.013*j)).astype(int)]+.045*np.sin(2*np.pi*(2.2+.65*j)*t+.7*j) for j in range(4)])
        tau=TAU.copy()
    else:
        u=np.tile((base+.105*rng.choice([-1.,1.],size=150)[np.floor(t/.11).astype(int)]+.04*np.sin(2*np.pi*3.1*t))[:,None],(1,4)); tau=np.repeat(.060,4)
    T=response(t,u,tau)@K
    p=np.zeros((n,3)); v=p.copy(); a=p.copy(); fa=p.copy(); p[0]=[0,0,3]; v[0]=[1,0,0]
    def forces(k,vv):
        vb=R[k].T@(vv-WIND); f=R[k]@(-D*vb-Q*np.abs(vb)*vb)
        return G+(axis[k]*T[k]+f)/M,f
    a[0],fa[0]=forces(0,v[0]); dt=.005
    for k in range(n-1):
        vn=v[k]+a[k]*dt
        for _ in range(4):
            an,fn=forces(k+1,vn); vn=v[k]+dt*(a[k]+an)/2
        v[k+1]=vn; a[k+1],fa[k+1]=forces(k+1,vn)
        p[k+1]=p[k]+v[k]*dt+dt**2*(a[k]/3+a[k+1]/6)
    rawp=(p-np.einsum('nij,j->ni',R,LEVER))@RV*1000
    rawR=RV.T@R@RO.T
    q=Rotation.from_matrix(rawR).as_quat()[:,[3,0,1,2]]
    pn=rawp+rng.normal(0,.30,rawp.shape)
    qn=Rotation.from_matrix(rawR@Rotation.from_rotvec(rng.normal(0,np.deg2rad(.10),(n,3))).as_matrix()).as_quat()[:,[3,0,1,2]]
    qn[::17]*=-1
    header=['t_s']+[f'p_clean_{j}_mm' for j in 'xyz']+[f'q_clean_{j}' for j in 'wxyz']+[f'p_noisy_{j}_mm' for j in 'xyz']+[f'q_noisy_{j}' for j in 'wxyz']+[f'Fa_{j}_N' for j in 'xyz']+[f'u{j}' for j in range(1,5)]+['T_true_N']
    np.savetxt(P/f'identification_{kind}.csv',np.column_stack([t,rawp,q,pn,qn,fa,u,T]),delimiter=',',header=','.join(header),comments='',fmt='%.12g')
    return t,rawp,q,pn,qn,fa,u,T,tau

def build(t,out,u,fa,win=.16,mode='aware',split=.65,tau_max=.20):
    n=len(t); axis=out['R'][:,:,2]; dt=np.median(np.diff(t)); h=win/2
    ss=segments(t,np.isfinite(axis).all(1)&np.isfinite(u).all(1)&np.isfinite(fa).all(1),2.5*dt)
    rows=[]; cols=[]; vals=[]; eligible=np.zeros(n,bool)
    tol=32*np.spacing(max(1,np.max(np.abs(t))))
    for l,r in ss:
        for i in range(l,r):
            if not out['valid'][i] or t[i]-t[l]<6*tau_max+h-tol or t[r-1]-t[i]<h-tol: continue
            j=max(l,np.searchsorted(t,t[i]-h-tol)); k=min(r,np.searchsorted(t,t[i]+h+tol,side='right'))
            if k-j<9: continue
            A=np.vander((t[j:k]-t[i])/h,5,increasing=True)
            if np.linalg.cond(A)>1e8: continue
            w=2*np.linalg.pinv(A)[2]/h**2
            rows.extend([i]*(k-j));cols.extend(range(j,k));vals.extend(w);eligible[i]=True
    L=csr_matrix((vals,(rows,cols)),shape=(n,n))
    def obs(f):
        if mode=='naive':return np.einsum('ij,ij->i',f,axis)
        p=np.zeros((n,3))
        for l,r in ss:p[l:r]=integrate(t[l:r],f[l:r])
        return np.einsum('ij,ij->i',L@p,axis)
    cut=t[0]+split*(t[-1]-t[0]); train=eligible&(t<cut-h-.03); test=eligible&(t>cut+h+.03)
    assert train.sum()>50 and test.sum()>50
    y=out['T']-obs(fa)
    def basis(U,tau):
        x=np.zeros_like(U)
        for l,r in ss:x[l:r]=response(t[l:r],U[l:r],tau)
        return np.column_stack([obs(axis*x[:,j,None]) for j in range(U.shape[1])])
    return basis,y,train,test

def fit(t,out,u,fa,model='collective',mode='aware',win=.16):
    basis,y,tr,te=build(t,out,u,fa,win,mode)
    U=u.mean(1,keepdims=True) if model=='collective' else u
    centered=U[tr]-U[tr].mean(0); sv=np.linalg.svd(centered,compute_uv=False); excitation=float(sv[-1]/sv[0]) if sv[0]>0 else 0.
    if excitation<.02 or np.min(np.std(U[tr],axis=0))<.005:
        return {'status':'REJECT_EXCITATION','input_smin_smax':excitation}
    q=U.shape[1]
    def residual(logtau,full=False):
        B=basis(U,np.exp(logtau)); kk=nnls(B[tr],y[tr])[0]; pred=B@kk
        return (B,kk,pred) if full else pred[tr]-y[tr]
    starts=[np.full(q,.035),np.full(q,.08),np.linspace(.045,.085,q)]
    fits=[least_squares(residual,np.log(s),bounds=(np.log(.015),np.log(.20)),max_nfev=100,ftol=1e-10,xtol=1e-9,gtol=1e-9) for s in starts]
    sol=min(fits,key=lambda r:r.cost); tau=np.exp(sol.x); B,kk,pred=residual(sol.x,True)
    jac=[B[tr,j]*kk[j] for j in range(q)]; d=1e-4
    for j in range(q):
        x=sol.x.copy();x[j]+=d; xp=basis(U,np.exp(x))@kk;x[j]-=2*d; xm=basis(U,np.exp(x))@kk
        jac.append((xp[tr]-xm[tr])/(2*d))
    J=np.column_stack(jac); sv=np.linalg.svd(J,compute_uv=False); ratio=float(sv[-1]/sv[0]); rmse=lambda x:float(np.sqrt(np.mean(x*x)))
    boundary=np.any((tau<=.0151)|(tau>=.1999)) or np.any(kk<1e-6)
    status='CANDIDATE' if ratio>=1e-3 and not boundary and sol.success else 'REJECT_CONDITION_OR_BOUNDARY'
    return {'status':status,'K_N':kk.tolist(),'tau_s':tau.tolist(),'K_sum_N':float(kk.sum()),'input_smin_smax':excitation,'sensitivity_smin_smax':ratio,'train_rmse_N':rmse((pred-y)[tr]),'test_rmse_N':rmse((pred-y)[te]),'train_n':int(tr.sum()),'test_n':int(te.sum()),'optimizer_success':bool(sol.success),'mode':mode,'model':model,'win_s':win}

def main():
    report={'scope':'synthetic only; independent Python/SciPy numerical reference; MATLAB not executed','true_rich':{'K_N':K.tolist(),'tau_s':TAU.tolist()},'true_common':{'K_sum_N':float(K.sum()),'tau_s':.060},'cases':{}}
    c=report['cases']
    t,p,q,pn,qn,fa,u,T,tau=synth('rich')
    clean=estimate(t,p,q,win=.16,fa=fa); noisy=estimate(t,pn,qn,win=.16,fa=fa)
    c['rich_clean_individual']=fit(t,clean,u,fa,'individual')
    c['rich_noisy_individual']=fit(t,noisy,u,fa,'individual')
    c['rich_noisy_collective']=fit(t,noisy,u,fa)
    c['rich_noisy_individual_naive']=fit(t,noisy,u,fa,'individual','naive')
    c['rich_noisy_individual_no_aero']=fit(t,noisy,u,np.zeros_like(fa),'individual')
    delayed=np.vstack([np.full((3,4),np.nan),u[:-3]])
    c['rich_noisy_individual_clock_plus15ms']=fit(t,noisy,delayed,fa,'individual')
    t,p,q,pn,qn,fa,u,T,tau=synth('common'); o=estimate(t,pn,qn,win=.16,fa=fa)
    c['common_noisy_collective']=fit(t,o,u,fa)
    c['common_noisy_individual']=fit(t,o,u,fa,'individual')
    assert c['common_noisy_individual']['status']=='REJECT_EXCITATION'
    assert c['rich_clean_individual']['status']=='CANDIDATE'
    assert np.max(np.abs(np.array(c['rich_clean_individual']['K_N'])/K-1))<.025
    assert np.max(np.abs(np.array(c['rich_clean_individual']['tau_s'])/TAU-1))<.05
    assert abs(c['common_noisy_collective']['K_sum_N']/K.sum()-1)<.03
    assert abs(c['common_noisy_collective']['tau_s'][0]/.06-1)<.15
    report['reference_status']='PASS'; (P/'identification_results.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
if __name__=='__main__':main()
