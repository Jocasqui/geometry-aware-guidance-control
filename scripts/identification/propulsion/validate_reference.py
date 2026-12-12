"""Independent numerical reference and common synthetic fixtures (NumPy/SciPy).
No MATLAB runtime or experimental Vicon data is used. Run in this directory.
"""
from pathlib import Path
import json
import numpy as np
from scipy.spatial.transform import Rotation

HERE=Path(__file__).resolve().parent
G=np.array([0.,0.,-9.80665]); M=.8
RV=Rotation.from_euler('ZX',[.37,-.20]).as_matrix()
RO=Rotation.from_euler('ZX',[-.42,.30]).as_matrix()
LEVER=np.array([.041,-.027,.023]); AX=np.array([0.,0.,1.])
D=np.array([.10,.12,.15]); Q=np.array([.03,.04,.025]); WIND=np.array([.25,-.15,.05])
K=np.array([5.2,5.1,5.3,5.0]); TAU=np.array([.055,.060,.065,.060])

def Rbody(t):
    t=np.asarray(t)
    roll=.43*np.sin(2*np.pi*.52*t)+.13*np.sin(2*np.pi*.92*t)
    pitch=.56*np.sin(2*np.pi*.27*t)+.24*np.cos(2*np.pi*.46*t)
    yaw=.65*t+.38*np.sin(2*np.pi*.29*t)
    return Rotation.from_euler('xyz',np.stack([roll,pitch,yaw],axis=-1)).as_matrix()

def synth():
    t=np.linspace(0,10,2001); dt=t[1]-t[0]; n=len(t)
    R=Rbody(t); Rm=Rbody(t[:-1]+dt/2)
    u=.48+.11*np.sin(2*np.pi*.73*t[:,None]+np.array([0,.4,.8,1.2]))+.045*np.cos(2*np.pi*1.25*t[:,None]+np.array([.2,.7,1.1,1.4]))
    T=np.zeros_like(u); T[0]=K*u[0]; em=np.exp(-dt/TAU)
    for i in range(n-1): T[i+1]=em*T[i]+(1-em)*K*u[i]
    T=T.sum(axis=1)
    def forces(v,r,th):
        vb=r.T@(v-WIND); fb=-D*vb-Q*np.abs(vb)*vb; fw=r@fb
        return G+(th*r[:,2]+fw)/M,fw
    p=np.zeros((n,3)); v=p.copy(); a=p.copy(); fa=p.copy(); p[0]=[0,0,3]; v[0]=[2,0,0]
    for i in range(n-1):
        a[i],fa[i]=forces(v[i],R[i],T[i]); tm=(T[i]+T[i+1])/2
        k1=a[i]; k2=forces(v[i]+dt*k1/2,Rm[i],tm)[0]; k3=forces(v[i]+dt*k2/2,Rm[i],tm)[0]; k4=forces(v[i]+dt*k3,R[i+1],T[i+1])[0]
        v[i+1]=v[i]+dt*(k1+2*k2+2*k3+k4)/6
        p[i+1]=p[i]+dt*(v[i]+v[i+1])/2
    a[-1],fa[-1]=forces(v[-1],R[-1],T[-1])
    # p is COM; Vicon tracks object origin in V-frame and orientation O->V.
    rawp=(p-np.einsum('nij,j->ni',R,LEVER))@RV*1000
    rawR=RV.T@R@RO.T
    def wxyz(r): return Rotation.from_matrix(r).as_quat()[:,[3,0,1,2]]
    q=wxyz(rawR); rng=np.random.default_rng(20261212)
    pn=rawp+rng.normal(0,.30,rawp.shape) # mm, per axis
    qn=wxyz(rawR@Rotation.from_rotvec(rng.normal(0,np.deg2rad(.10),(n,3))).as_matrix())
    # Deliberately change quaternion signs; physical orientation unchanged.
    qn[::17]*=-1
    truth_eff=T+np.einsum('ni,ni->n',fa,R[:,:,2]); rawF=M*(a-G); fperp=rawF-truth_eff[:,None]*R[:,:,2]
    keys=['t_s']+[f'p_clean_{j}_mm' for j in 'xyz']+[f'q_clean_{j}' for j in 'wxyz']+[f'p_noisy_{j}_mm' for j in 'xyz']+[f'q_noisy_{j}' for j in 'wxyz']+[f'p_com_{j}_m' for j in 'xyz']+[f'v_true_{j}_mps' for j in 'xyz']+[f'a_true_{j}_mps2' for j in 'xyz']+[f'Fa_true_{j}_N' for j in 'xyz']+['T_true_N','T_eff_true_N']+[f'Fperp_true_{j}_N' for j in 'xyz']+[f'u{i}' for i in range(1,5)]
    np.savetxt(HERE/'synthetic_racing.csv',np.column_stack([t,rawp,q,pn,qn,p,v,a,fa,T,truth_eff,fperp,u]),delimiter=',',header=','.join(keys),comments='',fmt='%.12g')
    meta={'description':'SYNTHETIC ONLY; not a measured flight','massKg':M,'gW':G.tolist(),'R_WV':RV.tolist(),'R_OB':RO.tolist(),'r_OC_B':LEVER.tolist(),'thrustAxisB':AX.tolist(),'positionScale':.001,'sampleRateHz':200,'noisePositionStd_mm':.30,'noiseAttitudeRotvecStd_deg':.10,'seed':20261212,'K_N':K.tolist(),'tau_s':TAU.tolist(),'dragLinear_kg_s':D.tolist(),'dragQuadratic_kg_m':Q.tolist(),'windW_mps':WIND.tolist()}
    (HERE/'synthetic_config.json').write_text(json.dumps(meta,indent=2)+'\n')
    return t,rawp,q,pn,qn,a,fa,T,truth_eff,fperp,v

def segments(t,valid,gap):
    start=np.flatnonzero(valid & np.r_[True,~valid[:-1]|(np.diff(t)>gap)])
    end=np.flatnonzero(valid & np.r_[~valid[1:]|(np.diff(t)>gap),True])+1
    return list(zip(start,end))

def poly(t,y,segs,win,d,minpts):
    out=np.full((3,len(t),y.shape[1]),np.nan); h=win/2
    tol=32*np.spacing(max(1,np.max(np.abs(t))))
    for l,r in segs:
        for i in range(l,r):
            if t[i]-t[l]<h-tol or t[r-1]-t[i]<h-tol: continue
            j=max(l,np.searchsorted(t,t[i]-h-tol)); k=min(r,np.searchsorted(t,t[i]+h+tol,side='right'))
            if k-j<minpts: continue
            x=(t[j:k]-t[i])/h; A=np.vander(x,d+1,increasing=True)
            if np.linalg.cond(A)>1e8: continue
            C=np.linalg.lstsq(A,y[j:k]-y[i],rcond=None)[0]; out[0,i]=C[0]+y[i]
            if d>=1: out[1,i]=C[1]/h
            if d>=2: out[2,i]=2*C[2]/h**2
    return out

def estimate(t,p,q,win=.16,aw=.06,rv=RV,ro=RO,lever=LEVER,b=AX,scale=.001,fa=None):
    q=q.copy(); norms=np.linalg.norm(q,axis=1); valid=np.isfinite(p).all(axis=1)&np.isfinite(q).all(axis=1)&(norms>1e-10)
    q[valid]/=norms[valid,None]; q[~valid]=np.nan; gap=2.5*np.median(np.diff(t)); ss=segments(t,valid,gap)
    for l,r in ss:
        for i in range(l+1,r):
            if q[i]@q[i-1]<0:q[i]*=-1
    if aw:q=poly(t,q,ss,aw,2,5)[0]
    valid &= np.isfinite(q).all(axis=1)&(np.linalg.norm(q,axis=1)>1e-10)
    R=np.full((len(t),3,3),np.nan); R[valid]=rv@Rotation.from_quat(q[valid][:,[1,2,3,0]]).as_matrix()@ro
    pc=p*scale@rv.T+np.einsum('nij,j->ni',R,lever); pc[~valid]=np.nan
    _,v,a=poly(t,pc,segments(t,valid,gap),win,4,9)
    axis=np.einsum('nij,j->ni',R,b); F=M*(a-G); T=np.einsum('ni,ni->n',F,axis); perp=F-T[:,None]*axis
    valid=np.isfinite(T)&np.isfinite(v).all(axis=1); tc=np.full(len(t),np.nan) if fa is None else np.einsum('ni,ni->n',F-fa,axis)
    return dict(valid=valid,v=v,a=a,R=R,T=T,Tcorr=tc,perp=perp,F=F)

def rmse(e):return float(np.sqrt(np.mean(e**2)))
def metrics(o,a,T,te,fp):
    s=o['valid']; e=o['T'][s]-te[s]; ec=o['Tcorr'][s]-T[s]
    return {'valid_n':int(s.sum()),'a_rmse_per_component_mps2':rmse(o['a'][s]-a[s]),'eff_rmse_N':rmse(e),'eff_bias_N':float(e.mean()),'eff_abs_error_p95_N':float(np.quantile(np.abs(e),.95)),'uncorrected_vs_rotor_rmse_N':rmse(o['T'][s]-T[s]),'uncorrected_vs_rotor_bias_N':float(np.mean(o['T'][s]-T[s])),'corrected_rmse_N':rmse(ec),'corrected_abs_error_p95_N':float(np.quantile(np.abs(ec),.95)),'transverse_vector_rmse_N':float(np.sqrt(np.mean(np.sum((o['perp'][s]-fp[s])**2,axis=1)))),'est_peak_eff_N':float(np.max(o['T'][s])),'true_peak_rotor_on_valid_N':float(np.max(T[s]))}

def main():
    t,p,q,pn,qn,a,fa,T,te,fp,v=synth(); result={}; ref={}
    for name,pi,qi,win in [('clean',p,q,.16),('noisy_0p08',pn,qn,.08),('noisy_0p12',pn,qn,.12),('noisy_0p16',pn,qn,.16),('noisy_0p24',pn,qn,.24)]:
        o=estimate(t,pi,qi,win=win,fa=fa); result[name]=metrics(o,a,T,te,fp)
        if name=='noisy_0p16':ref=o
    assert result['clean']['eff_rmse_N']<.02 and result['clean']['corrected_rmse_N']<.02
    assert result['noisy_0p16']['eff_rmse_N']<.6 and result['noisy_0p16']['corrected_rmse_N']<.6
    # Constant acceleration test with irregular sampling, world transforms, FRD and gravity.
    ti=np.cumsum(np.r_[0.,.005+.0008*np.sin(np.arange(600)*.73)]); ii=np.eye(3); zr=np.zeros(3); qi=np.tile([1.,0,0,0],(len(ti),1)); ph=np.zeros((len(ti),3)); ph[:,2]=2.
    hover=estimate(ti,ph,qi,rv=ii,ro=ii,lever=zr,scale=1,aw=0)
    hover_err=np.nanmax(np.abs(hover['T']-M*9.80665)); assert hover_err<1e-8
    fall=ph+ti[:,None]**2*G/2; ff=estimate(ti,fall,qi,rv=ii,ro=ii,lever=zr,scale=1,aw=0)
    fall_err=np.nanmax(np.abs(ff['T'])); assert fall_err<1e-8
    qf=np.tile([0.,1,0,0],(len(ti),1)); frd=estimate(ti,ph,qf,rv=ii,ro=ii,lever=zr,b=-AX,scale=1,aw=0)
    frd_err=np.nanmax(np.abs(frd['T']-M*9.80665)); assert frd_err<1e-8
    pg=pn.copy(); pg[(t>=4.5-1e-10)&(t<=4.6+1e-10)]=np.nan
    og=estimate(t,pg,qn,fa=fa); near=(t>=4.39)&(t<=4.71)
    assert not og['valid'][near].any() and og['valid'][(t>4.8)&(t<5)].all()
    keep=~((t>=6.-1e-10)&(t<=6.1+1e-10)); ot=estimate(t[keep],pn[keep],qn[keep]); tt=t[keep]; assert not ot['valid'][(tt>=5.89)&(tt<=6.21)].any()
    nolev=estimate(t,p,q,lever=np.zeros(3),fa=fa); le=metrics(nolev,a,T,te,fp)
    # Lateral-only drag fit, independent held-out time block, known synthetic wind.
    o=ref; va=np.einsum('nji,nj->ni',o['R'],o['v']-WIND); fb=np.einsum('nji,nj->ni',o['R'],o['F']); fits=[]
    for j in range(2):
        x=va[:,j]; A=-np.column_stack([x,np.abs(x)*x]); tr=o['valid']&(t<5); tst=o['valid']&(t>5.3)
        B=A[tr]; coef=np.linalg.lstsq(B,fb[tr,j],rcond=None)[0]; condition=np.linalg.cond(B/np.linalg.norm(B,axis=0)); fits.append({'axis':'xy'[j],'estimated':coef.tolist(),'true':[D[j],Q[j]],'condition_scaled':float(condition),'test_rmse_N':rmse(A[tst]@coef-fb[tst,j])})
    assert all(f['test_rmse_N']<.6 for f in fits)
    freq_response={}
    for win in [.08,.12,.16,.24]:
        h=win/2; x=np.arange(-round(h/.005),round(h/.005)+1)*.005/h
        w=2*np.linalg.pinv(np.vander(x,5,increasing=True))[2]/h**2
        freq_response[str(win)]={str(f):float(abs(w@np.exp(2j*np.pi*f*x*h))/(2*np.pi*f)**2) for f in [1,3,5,8,10,15]}
    report={'differentiator_amplitude_ratio':freq_response,'scope':'Independent Python numerical reference; MATLAB code not executed','synthetic_truth':{'T_rotor_min_N':float(T.min()),'T_rotor_max_N':float(T.max()),'T_eff_peak_N':float(te.max()),'max_speed_mps':float(np.max(np.linalg.norm(v,axis=1))),'axial_aero_rms_N':rmse(te-T),'nominal_sum_K_N':float(K.sum())},'metrics':result,'diagnostics':{'hover_max_error_N':float(hover_err),'free_fall_max_error_N':float(fall_err),'FRD_hover_max_error_N':float(frd_err),'NaN_gap_PASS':True,'timestamp_gap_PASS':True,'clean_ignored_lever_arm_eff_rmse_N':le['eff_rmse_N'],'lateral_drag_fit':fits},'reference_status':'PASS'}
    (HERE/'validation_results.json').write_text(json.dumps(report,indent=2)+'\n')
    np.savetxt(HERE/'reference_noisy_0p16.csv',np.column_stack([t,ref['valid'].astype(int),ref['T'],ref['Tcorr'],ref['perp']]),delimiter=',',header='t_s,valid,T_eff_N,T_corr_N,FperpX_N,FperpY_N,FperpZ_N',comments='',fmt='%.12g')
    print(json.dumps(report,indent=2))

if __name__=='__main__': main()
