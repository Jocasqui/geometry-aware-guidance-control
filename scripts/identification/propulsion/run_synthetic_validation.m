function report = run_synthetic_validation(doPlot)
% Validate MATLAB implementation against common synthetic truth and Python reference.
% This harness was authored but not executed in the authoring environment.
% Run in MATLAB R2019b or newer; base MATLAB only.
if nargin<1, doPlot=true; end
root=fileparts(mfilename('fullpath'));
D=readtable(fullfile(root,'synthetic_racing.csv'));
ref=readtable(fullfile(root,'reference_noisy_0p16.csv'));
C=jsondecode(fileread(fullfile(root,'synthetic_config.json')));
C.attitudeFormat='quat_wxyz'; C.aeroForceW=D{:,{'Fa_true_x_N','Fa_true_y_N','Fa_true_z_N'}};
t=D.t_s; aTrue=D{:,{'a_true_x_mps2','a_true_y_mps2','a_true_z_mps2'}};
P=D{:,{'p_clean_x_mm','p_clean_y_mm','p_clean_z_mm'}};
Q=D{:,{'q_clean_w','q_clean_x','q_clean_y','q_clean_z'}};
Pn=D{:,{'p_noisy_x_mm','p_noisy_y_mm','p_noisy_z_mm'}};
Qn=D{:,{'q_noisy_w','q_noisy_x','q_noisy_y','q_noisy_z'}};
FperpTrue=D{:,{'Fperp_true_x_N','Fperp_true_y_N','Fperp_true_z_N'}};
report=struct(); report.clean=metrics(estimate_collective_thrust(t,P,Q,C));
assert(report.clean.rmseEff_N<.02&&report.clean.rmseCorrected_N<.02,'Clean reconstruction FAIL');
windows=[.08 .12 .16 .24]; R=cell(numel(windows),1);
for k=1:numel(windows)
    C.positionWindowS=windows(k); R{k}=estimate_collective_thrust(t,Pn,Qn,C);
    mk=metrics(R{k}); mk.windowS=windows(k); report.noisy(k)=mk;
end
C.positionWindowS=.16; o=R{3}; s=o.valid;
assert(report.noisy(3).rmseEff_N<.6&&report.noisy(3).rmseCorrected_N<.6,'Noisy reconstruction FAIL');
assert(isequal(s,logical(ref.valid)),'Validity mask differs from independent reference');
assert(max(abs(t-ref.t_s))<1e-10,'Reference timestamps disagree');
report.referenceMaxEffDifference_N=max(abs(o.T_eff_N(s)-ref.T_eff_N(s)));
report.referenceMaxCorrDifference_N=max(abs(o.T_corr_N(s)-ref.T_corr_N(s)));
Fref=ref{:,{'FperpX_N','FperpY_N','FperpZ_N'}};
report.referenceMaxPerpDifference_N=max(abs(o.transverseW_N(s,:)-Fref(s,:)),[],'all');
assert(max([report.referenceMaxEffDifference_N,report.referenceMaxCorrDifference_N,report.referenceMaxPerpDifference_N])<1e-5,'Cross-language parity FAIL');
% Analytic hover, free fall and frame conventions (irregular sampling).
A=struct('massKg',C.massKg,'positionScale',1,'attitudeFormat','quat_wxyz','R_WV',eye(3),'R_OB',eye(3), ...
 'r_OC_B',[0;0;0],'thrustAxisB',[0;0;1],'attitudeWindowS',0,'gW',C.gW);
ti=cumsum([0; .005+.0008*sin((0:599)'*.73)]); n=numel(ti);
ph=repmat([0 0 2],n,1); qh=repmat([1 0 0 0],n,1);
h=estimate_collective_thrust(ti,ph,qh,A); ff=estimate_collective_thrust(ti,ph+.5*ti.^2*A.gW(:).',qh,A);
report.hoverMaxError_N=max(abs(h.T_eff_N(h.valid)-A.massKg*norm(A.gW)));
report.freeFallMaxError_N=max(abs(ff.T_eff_N(ff.valid)));
assert(report.hoverMaxError_N<1e-8&&report.freeFallMaxError_N<1e-8,'Gravity test FAIL');
A.thrustAxisB=[0;0;-1]; hf=estimate_collective_thrust(ti,ph,repmat([0 1 0 0],n,1),A);
report.FRDMaxError_N=max(abs(hf.T_eff_N(hf.valid)-A.massKg*norm(A.gW))); assert(report.FRDMaxError_N<1e-8,'FRD FAIL');
A.attitudeFormat='euler_zyx_deg'; he=estimate_collective_thrust(ti,ph,repmat([180 0 0],n,1),A);
assert(max(abs(he.T_eff_N(he.valid)-A.massKg*norm(A.gW)))<1e-8,'Euler FAIL');
A.attitudeFormat='rotvec_rad'; hr=estimate_collective_thrust(ti,ph,repmat([pi 0 0],n,1),A);
assert(max(abs(hr.T_eff_N(hr.valid)-A.massKg*norm(A.gW)))<1e-8,'Rotation-vector FAIL');
% No gaps bridged, and no contact-invalid sample used.
pg=Pn; pg(t>=4.5-1e-10&t<=4.6+1e-10,:)=NaN; og=estimate_collective_thrust(t,pg,Qn,C);
assert(~any(og.valid(t>=4.39&t<=4.71))&&all(og.valid(t>4.8&t<5)),'NaN gap FAIL');
keep=~(t>=6-1e-10&t<=6.1+1e-10); Ct=rmfield(C,'aeroForceW'); ot=estimate_collective_thrust(t(keep),Pn(keep,:),Qn(keep,:),Ct);
tt=t(keep); assert(~any(ot.valid(tt>=5.89&tt<=6.21)),'Timestamp gap FAIL');
Cm=C; Cm.sampleValid=true(size(t)); Cm.sampleValid(t>=4.5-1e-10&t<=4.6+1e-10)=false;
om=estimate_collective_thrust(t,Pn,Qn,Cm); assert(isequal(og.valid,om.valid),'Quality mask FAIL');
report.gapsPass=true;
% Frame alignment must preserve unmatched rows as NaNs.
[ta,pa,qa,fr]=vicon_align_frames([1;2;4],[1 2 3;4 5 6;7 8 9],[1;3;4],repmat([1 0 0 0],3,1),100);
assert(isequal(fr,(1:4)')&&abs(ta(end)-.03)<1e-12&&all(isnan(pa(3,:)))&&all(isnan(qa(2,:))),'Frame alignment FAIL');
report.frameAlignmentPass=true;
C0=C; C0.r_OC_B=[0;0;0]; report.noLever=metrics(estimate_collective_thrust(t,P,Q,C0));
assert(report.noLever.rmseEff_N>report.clean.rmseEff_N,'Lever-arm diagnostic FAIL');
% Train/test blocks have a 300 ms guard interval to prevent filter leakage.
report.lateral=fit_lateral_drag(o,C.windW_mps(:).',t<5,t>5.3,'linear_quadratic');
assert(all([report.lateral.axis.rank]==2)&&all([report.lateral.axis.rmseTest_N]<.6),'Lateral fit FAIL');
report.status='PASS'; disp(report.clean); disp(struct2table(report.noisy)); disp(report.status);
if doPlot
    figure('Name','Synthetic data only — collective thrust','Color','w');
    tiledlayout(3,1);
    nexttile; plot(t,D.T_eff_true_N,'k',t,o.T_eff_N); grid on; ylabel('N'); legend('Effective truth','Vicon estimate');
    title('SYNTHETIC ONLY: effective collective thrust');
    nexttile; plot(t,D.T_true_N,'k',t,o.T_eff_N,t,o.T_corr_N); grid on; ylabel('N'); legend('Rotor truth','Uncorrected','Oracle aero correction');
    nexttile; plot(t,o.transverseNorm_N,t,sqrt(sum(FperpTrue.^2,2)),'k--'); grid on; ylabel('N'); xlabel('Time [s]'); legend('Transverse estimate','Transverse truth');
    figure('Name','Window sensitivity — synthetic only','Color','w');
    plot(t,D.T_eff_true_N,'k','LineWidth',1.5); hold on;
    for k=1:numel(windows), plot(t,R{k}.T_eff_N); end
    grid on; xlabel('Time [s]'); ylabel('N'); legend('Truth','80 ms','120 ms','160 ms','240 ms');
end
    function m=metrics(z)
        ii=z.valid; assert(any(ii),'No valid samples.');
        e=z.T_eff_N(ii)-D.T_eff_true_N(ii); ec=z.T_corr_N(ii)-D.T_true_N(ii);
        aa=z.aW_mps2(ii,:)-aTrue(ii,:); er=z.T_eff_N(ii)-D.T_true_N(ii);
        ep=z.transverseW_N(ii,:)-FperpTrue(ii,:);
        m=struct('nValid',sum(ii),'rmseAccelComponent_mps2',sqrt(mean(aa(:).^2)), ...
         'rmseEff_N',sqrt(mean(e.^2)),'biasEff_N',mean(e),'rmseUncorrectedVsRotor_N',sqrt(mean(er.^2)), ...
         'rmseCorrected_N',sqrt(mean(ec.^2)),'rmsePerpVector_N',sqrt(mean(sum(ep.^2,2))));
    end
end
