function report = run_identification_validation(doPlot)
% Synthetic verification of v0.2; requires base MATLAB R2019b+.
% MATLAB runtime unavailable when this harness was authored. No physical data.
if nargin<1, doPlot=true; end
root=fileparts(mfilename('fullpath'));
C=jsondecode(fileread(fullfile(root,'synthetic_config.json')));
C.attitudeFormat='quat_wxyz'; C.positionWindowS=.16;
ref=jsondecode(fileread(fullfile(root,'identification_results.json')));
R=readtable(fullfile(root,'identification_rich.csv')); X=readtable(fullfile(root,'identification_common.csv'));
[t,U,Fa,clean,noisy]=readcase(R);
individual=struct('model','individual','aeroLabel','known synthetic oracle force');
collective=individual; collective.model='collective';
report.richClean=identify_propulsion(clean,U,Fa,individual);
report.richNoisy=identify_propulsion(noisy,U,Fa,individual);
report.richCollective=identify_propulsion(noisy,U,Fa,collective);
naive=individual; naive.observation='naive'; report.naive=identify_propulsion(noisy,U,Fa,naive);
noAero=individual; noAero.aeroLabel='zero external aero hypothesis';
report.noAero=identify_propulsion(noisy,U,zeros(size(Fa)),noAero);
Ud=[nan(3,4);U(1:end-3,:)]; report.clockPlus15ms=identify_propulsion(noisy,Ud,Fa,individual);
[~,Ux,Fax,~,ox]=readcase(X);
report.common=identify_propulsion(ox,Ux,Fax,collective);
report.commonIndividual=identify_propulsion(ox,Ux,Fax,individual);
assert(strcmp(report.richClean.status,'CANDIDATE')&&strcmp(report.richNoisy.status,'CANDIDATE'),'Rich identification FAIL');
assert(max(abs(report.richClean.K_N./C.K_N(:)-1))<.025,'Clean K FAIL');
assert(max(abs(report.richClean.tau_s./C.tau_s(:)-1))<.05,'Clean tau FAIL');
assert(strcmp(report.common.status,'CANDIDATE')&&strcmp(report.commonIndividual.status,'REJECT_EXCITATION'),'Common identifiability FAIL');
assert(abs(report.common.K_sum_N/sum(C.K_N)-1)<.03&&abs(report.common.tau_s/.060-1)<.15,'Common collective FAIL');
% Independent reference: tolerate small solver differences; not a bitwise test.
audit(report.richNoisy,ref.cases.rich_noisy_individual);
audit(report.richCollective,ref.cases.rich_noisy_collective);
audit(report.common,ref.cases.common_noisy_collective);
assert(report.noAero.testRMSE_N>report.richNoisy.testRMSE_N,'Aerodynamic sensitivity FAIL');
assert(report.clockPlus15ms.testRMSE_N>report.richNoisy.testRMSE_N,'Clock sensitivity FAIL');
% Frozen baseline comparison in this synthetic case only: known truth.
bl=individual; bl.baselineK_N=C.K_N; bl.baselineTau_s=C.tau_s;
f=identify_propulsion(noisy,U,Fa,bl); assert(isfinite(f.baselineTestRMSE_N),'Baseline evaluation FAIL');
report.syntheticBaselineTestRMSE_N=f.baselineTestRMSE_N;
% ZOH, explicit clock offset, invalid pre/post samples and old sample rejection.
[A,I]=align_esc_commands([-.1;0;.05;.15;.25;.4;.5],[0;.1;.4],repmat([.2;.4;.8],1,4),1,0,.12);
assert(all(isnan(A(1,:)))&&all(A(2,:)==.2)&&all(A(3,:)==.2)&&all(A(4,:)==.4)&&all(isnan(A(5,:)))&&all(A(6,:)==.8)&&all(isnan(A(7,:)))&&I.valid(6),'Clock/ZOH FAIL');
[B,~]=align_esc_commands([.05;.15;.25],[0;.1;.4],repmat([.2;.4;.8],1,4),1,.1,.12);
assert(all(isnan(B(1,:)))&&all(B(2,:)==.2)&&all(B(3,:)==.4),'Clock offset sign FAIL');
% No model residual on a command gap or within post-gap burn-in.
Ug=U; Ug(t>=4&t<=4.1,:)=NaN; fg=identify_propulsion(noisy,Ug,Fa,collective);
assert(~any(fg.trainMask(t>=4-.08&t<4.1+1.2+.08)),'Command gap / burn-in FAIL');
report.status='PASS'; disp(report.richNoisy.K_N.'); disp(report.richNoisy.tau_s.'*1000); disp(report.status);
if doPlot
    figure('Name','Identification v0.2 — synthetic only','Color','w');
    tiledlayout(2,1); nexttile;
    plot(t,noisy.T_eff_N,'Color',[.6 .6 .6]); hold on; plot(t,report.richNoisy.predictedEff_N,'LineWidth',1.2); grid on; ylabel('N'); legend('Reconstructed','Identified observation');
    title('SYNTHETIC ONLY: collective effective force');
    nexttile; plot(t,report.richNoisy.residual_N); grid on; xlabel('Time [s]'); ylabel('Residual [N]');
end
    function [t,u,fa,oc,on]=readcase(D)
        t=D.t_s; u=D{:,{'u1','u2','u3','u4'}}; fa=D{:,{'Fa_x_N','Fa_y_N','Fa_z_N'}};
        pc=D{:,{'p_clean_x_mm','p_clean_y_mm','p_clean_z_mm'}};
        qc=D{:,{'q_clean_w','q_clean_x','q_clean_y','q_clean_z'}};
        pn=D{:,{'p_noisy_x_mm','p_noisy_y_mm','p_noisy_z_mm'}};
        qn=D{:,{'q_noisy_w','q_noisy_x','q_noisy_y','q_noisy_z'}};
        oc=estimate_collective_thrust(t,pc,qc,C); on=estimate_collective_thrust(t,pn,qn,C);
    end
end
function audit(f,r)
assert(strcmp(f.status,'CANDIDATE'),'Reference status FAIL');
assert(max(abs(f.K_N./r.K_N(:)-1))<.025,'Independent K parity FAIL');
assert(max(abs(f.tau_s./r.tau_s(:)-1))<.08,'Independent tau parity FAIL');
assert(abs(f.testRMSE_N-r.test_rmse_N)<.025,'Independent RMSE parity FAIL');
end
