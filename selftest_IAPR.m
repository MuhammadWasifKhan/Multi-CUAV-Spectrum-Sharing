function selftest_IAPR()
% A single-slot numerical test, run in MATLAB before the full paper sweeps.
root=fileparts(mfilename('fullpath'));
addpath(root);addpath(fullfile(root,'functions'));
cfg=iapr_defaults();
iapr_core('test_donor_lp',cfg,[]);
scene=iapr_make_scene(cfg,1,cfg.K,cfg.J,cfg.M);
q0=[120 850;260 180;430 620];
[rate,diag,violation,~,tx,leakL,leakU]=iapr_core('slot',cfg,scene,q0,12345+100000+1000+1);
GL=10^((cfg.GammaLic_dBm-30)/10);
GU=10^((cfg.GammaUn_dBm-30)/10);
assert(rate>0 && isfinite(rate), ...
    'IAPR self-test: nonpositive/nonfinite achieved rate; inspect Step 6.');
assert(isfield(diag,'caseStats') && ...
    isfield(diag.caseStats,'powerScaSolves') && ...
    diag.caseStats.powerScaSolves>=1, ...
    'IAPR self-test: no accepted SCA power-optimization diagnostics.');
assert(~isfield(diag.caseStats,'powerScaFailures') || ...
    diag.caseStats.powerScaFailures==0, ...
    'IAPR self-test: SCA failures detected; do not publish this result.');
assert(~violation && all(leakL<=GL*(1+1e-6)) && all(leakU<=GU*(1+1e-6)));
for u=1:cfg.U
    assert(sum(tx(u).pLic)<=cfg.Pmax_lic*(1+1e-6));
    assert(sum(tx(u).pUn)<=cfg.Pmax_un*(1+1e-6));
end
st=diag.caseStats;
assert(isfield(st,'donorAudit'),'Missing donor-transfer audit.');
A=st.donorAudit;
assert(all(A(:,2)~=A(:,3)) && all(A(:,4)~=A(:,5)));
assert(all(abs((A(:,12)-A(:,11))-(A(:,8)-A(:,9)))<=1e-8));
assert(all(A(:,15)>=max(A(:,13),A(:,14))-1e-8));
assert(abs(sum(A(:,6))-st.transferWatts)<=1e-8);
if isempty(A)
    fprintf('No admissible positive transfer in this physical slot (valid outcome).\n');
end
fprintf('IAPR 7-block single-slot self-test passed. Achieved rate=%.6f Mbps.\n',rate/1e6);
if isfield(diag,'caseStats')
    disp(diag.caseStats);
end
end
