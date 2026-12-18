function selftest_IAPR()
% Constructed LP tests, then a physical single-slot check. Requires CVX.
root=fileparts(mfilename('fullpath'));
addpath(root);addpath(fullfile(root,'functions'));
cfg=iapr_defaults();
iapr_core('test_pair_reuse',cfg,[]);
scene=iapr_make_scene(cfg,1,cfg.K,cfg.J,cfg.M);
q0=[120 850;260 180;430 620];
[rate,diag,violation,~,tx,leakL,leakU]=iapr_core('slot',cfg,scene,q0,12345+100000+1000+1);
GL=10^((cfg.GammaLic_dBm-30)/10);GU=10^((cfg.GammaUn_dBm-30)/10);
assert(rate>0 && isfinite(rate));
assert(~violation && all(leakL<=GL*(1+1e-6)) && all(leakU<=GU*(1+1e-6)));
for u=1:cfg.U
    assert(sum(tx(u).pLic)<=cfg.Pmax_lic*(1+1e-6));
    assert(sum(tx(u).pUn)<=cfg.Pmax_un*(1+1e-6));
end
st=diag.caseStats;A=st.reuseAudit;
assert(st.powerScaSolves<=cfg.IAPR_POWER_SCA_ITERS+1);
fprintf('Block 6 CVX calls (accepted inner AO sweep): %d\n',st.powerScaSolves);
assert(all(A(:,2)~=A(:,3)) && all(A(:,9)>0));
assert(all(abs(A(:,8)-A(:,7)-A(:,9))<=1e-8));
assert(all(abs(A(:,5)-A(:,6)-A(:,9)-A(:,10))<=1e-8));
assert(all(A(:,14)>=A(:,12)-1e-7));
mutual=A(:,16)>0;assert(all(A(mutual,13)>=A(mutual,11)-1e-7));
assert(abs(sum(A(:,9))-st.transferWatts)<=1e-8);
assert(st.sumRateGainOverReductionMbps>=-1e-7);
if st.licensedHigh || st.unlicensedHigh
    assert(st.discardedPower_W<=st.reductionOnlyDiscarded_W+1e-7);
end
fprintf('V5.1 physical slot self-test passed: rate %.6f Mbps, violation %d.\n',rate/1e6,violation);
fprintf('Eligible case pairs %d | accepted directed transfers %d | mutual pairs %d\n',st.opportunitiesFound,st.transferCount,st.mutualPairCount);
fprintf('Reused %.9g W | discarded %.9g W | reduction-only discarded %.9g W | rate gain %.6f Mbps\n',...
    st.transferWatts,st.discardedPower_W,st.reductionOnlyDiscarded_W,st.sumRateGainOverReductionMbps);
if isempty(A),fprintf('No admissible positive transfer in this slot (valid outcome).\n');end
disp(A);
end
