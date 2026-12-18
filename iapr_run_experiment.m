function Results=iapr_run_experiment(id,varargin)
% Full-paper IAPR simulation driver. Figures are computed, never hardcoded.
% Usage: iapr_run_experiment('01')  (full MC=20, NDrops=10)
%        iapr_run_experiment('01','smoke') (tiny functional trial)
%        iapr_run_experiment('01',cfgOverrideStruct)
% For every experiment the seven AO steps are identical in iapr_core.m.
root=fileparts(mfilename('fullpath'));
addpath(fullfile(root,'functions'));
cfg=iapr_defaults();
for z=1:numel(varargin)
    a=varargin{z};
    if ischar(a) || isstring(a)
        if strcmpi(char(a),'smoke'),cfg.smoke=true;end
    elseif isstruct(a)
        fs=fieldnames(a);
        for j=1:numel(fs),cfg.(fs{j})=a.(fs{j});end
    end
end
if cfg.smoke
    % Explicitly requested diagnostic smoke mode only, not paper settings.
    cfg.MC=1;cfg.NDrops=1;cfg.AO_traj_iter=1;
end
if exist('cvx_begin','file')~=2
    error('Install CVX 2.2, run cvx_setup, then run the IAPR project.');
end
if exist('mosekopt','file')==0
    mosekToolbox='C:\Program Files\Mosek\11.2\toolbox\R2019b';
    if exist(mosekToolbox,'dir')==7,addpath(mosekToolbox);end
end
if exist('mosekopt','file')==0,error('MOSEK 11.2.8 is required for this project.');end
fprintf('Using the previously saved CVX solver preference (MOSEK 11.2.8).\n');
if exist('cvx_clear','file')==2,cvx_clear;end
[x,varName,xlab,tag,studyType]=iapr_experiment_spec(id);
if cfg.smoke && ~ismember(studyType,{'convergence','trajectory'})
    x=x(1);
end
if strcmp(studyType,'convergence'),x=0:cfg.AO_traj_iter;end
if strcmp(studyType,'trajectory'),x=1;end
resDir=fullfile(root,'results','IAPR_CASE_GUIDED_MRT');
if exist(resDir,'dir')~=7,mkdir(resDir);end
nX=numel(x); ND=cfg.NDrops;
if strcmp(studyType,'trajectory'),ND=1;end
R=nan(ND,nX);Viol=nan(ND,nX);Cases=nan(ND,nX,4);
Opp=nan(ND,nX);Reallocated=nan(ND,nX);Accepted=nan(ND,nX);
Transfers=nan(ND,nX); DonorLoss=nan(ND,nX); Recovered=nan(ND,nX);
Discarded=nan(ND,nX); ReferenceDiscarded=nan(ND,nX); Gain=nan(ND,nX); Mutual=nan(ND,nX);
traceRates=nan(ND,numel(x)); savedQ=[]; savedScene=[];
if cfg.smoke,checkpointSuffix='_IAPR_CASE_GUIDED_MRT_SMOKE_CHECKPOINT.mat';
else,checkpointSuffix='_IAPR_CASE_GUIDED_MRT_CHECKPOINT.mat';end
checkpoint=fullfile(resDir,[tag checkpointSuffix]);
signatureCfg=rmfield(cfg,'resume');
signature=struct('id',id,'version',cfg.version,'cfg',signatureCfg,'x',x,'ND',ND);
if cfg.resume && isfile(checkpoint)
    C=load(checkpoint);
    if isfield(C,'signature') && isequaln(C.signature,signature)
        R=C.R; Viol=C.Viol; Cases=C.Cases; Opp=C.Opp;
        Reallocated=C.Reallocated; Accepted=C.Accepted;
        Transfers=C.Transfers; DonorLoss=C.DonorLoss; Recovered=C.Recovered;
        Discarded=C.Discarded; ReferenceDiscarded=C.ReferenceDiscarded; Gain=C.Gain; Mutual=C.Mutual;
        if isfield(C,'traceRates'),traceRates=C.traceRates;end
        if isfield(C,'savedQ'),savedQ=C.savedQ;end
        if isfield(C,'savedScene'),savedScene=C.savedScene;end
        fprintf('%s: checkpoint restored (%d of %d cases).\n',tag,nnz(isfinite(R)),numel(R));
    else
        error(['Checkpoint settings/algorithm mismatch for %s. ',...
          'Delete the old checkpoint or use a new results folder.'],tag);
    end
end
maxK=cfg.K;maxJ=cfg.J;maxM=cfg.M;
if strcmp(varName,'J'),maxJ=max(maxJ,max(x));end
if strcmp(varName,'M'),maxM=max(maxM,max(x));end
fprintf('\n[%s] %s | x=%s | MC=%d | drops=%d | T=%d s\n',...
    id,tag,mat2str(x),cfg.MC,ND,cfg.T_flight);
if strcmp(studyType,'convergence')
    % Rate trace of a SINGLE complete AO run per drop. X=0..5 follows the
    % locked user AO_traj_iter=5, not a fabricated 25-iteration curve.
    for drop=1:ND
        if isfinite(R(drop,1)),continue;end
        scene=iapr_make_scene(cfg,drop,maxK,maxJ,maxM);
        N=round(cfg.T_flight/cfg.dt_fixed)+1;
        [~,history]=iapr_core('trajectory',cfg,scene,N,drop);
        assert(numel(history)==nX,'AO trace dimension changed.');
        R(drop,:)=history(:)'/1e6;
        traceRates(drop,:)=R(drop,:);
        fprintf('Drop %d/%d | AO trace (Mbps)=%s\n',drop,ND,mat2str(R(drop,:),5));
        save(checkpoint,'signature','R','Viol','Cases','Opp',...
            'Reallocated','Accepted','Transfers','DonorLoss','Recovered','Discarded','ReferenceDiscarded','Gain','Mutual','traceRates','savedQ','savedScene');
    end
elseif strcmp(studyType,'trajectory')
    if ~isfinite(R(1,1))
        scene=iapr_make_scene(cfg,1,maxK,maxJ,maxM);
        N=round(cfg.T_flight/cfg.dt_fixed)+1;
        [Q,trace,Q0]=iapr_core('trajectory',cfg,scene,N,1);
        savedQ=Q;savedScene=scene;
        R(1,1)=trace(end)/1e6;
        trajectoryInitial=Q0; %#ok<NASGU>
        save(fullfile(resDir,[tag '_waypoints.mat']),...
             'Q','Q0','scene','cfg','trace','trajectoryInitial');
        fprintf('Optimized trajectory saved; AO model rate=%.5f Mbps.\n',R(1,1));
        save(checkpoint,'signature','R','Viol','Cases','Opp',...
            'Reallocated','Accepted','Transfers','DonorLoss','Recovered','Discarded','ReferenceDiscarded','Gain','Mutual','traceRates','savedQ','savedScene');
    end
else
    for drop=1:ND
        sceneMaster=iapr_make_scene(cfg,drop,maxK,maxJ,maxM);
        for xi=1:nX
            if isfinite(R(drop,xi)),continue;end
            v=x(xi);studyCfg=cfg;
            if strcmp(varName,'U'),studyCfg.U=v;
            elseif strcmp(varName,'M'),studyCfg.M=v;
            elseif strcmp(varName,'J'),studyCfg.J=v;
            elseif strcmp(varName,'Pmax_un'),studyCfg.Pmax_un=v;
            elseif strcmp(varName,'P_PBS'),studyCfg.P_PBS=v;
            elseif strcmp(varName,'H'),studyCfg.H=v;
            elseif strcmp(varName,'GammaUn_dBm'),studyCfg.GammaUn_dBm=v;
            elseif strcmp(varName,'T_flight'),studyCfg.T_flight=v;
            elseif strcmp(varName,'csi_psi'),studyCfg.csi_psi=v;
            else,error('Unrecognized sweep field: %s',varName);
            end
            scene=iapr_select_scene(sceneMaster,studyCfg.K,studyCfg.J,studyCfg.M);
            N=round(studyCfg.T_flight/studyCfg.dt_fixed)+1;
            assert(N>=2 && abs(studyCfg.T_flight/studyCfg.dt_fixed-(N-1))<1e-10,...
                'Flight time must be a multiple of dt_fixed.');
            % Full joint trajectory AO for EACH sweep value and drop.
            % Diagnostic wall-clock timing for PBS sweep only; NO algorithm changes.
            if strcmp(id,'03'), iaprTimeTrajectory=tic; end
            [Q,~]=iapr_core('trajectory',studyCfg,scene,N,drop);
            if strcmp(id,'03')
                iaprTrajectorySeconds=toc(iaprTimeTrajectory);
                iaprTimeEvaluation=tic;
            end
            sumHz=0;countV=0;sumOpp=0;sumP=0;sumAccept=0;
            caseCounts=zeros(1,4); sumTransfers=0; sumDonorLoss=0; sumRecovered=0;
            sumDiscarded=0; sumRefDiscarded=0; sumGain=0; sumMutual=0;
            for mc=1:studyCfg.MC
                for n=1:N
                    seed=12345+100000*drop+1000*mc+n;
                    try
                        [rate,diag,violation]=iapr_core('slot',studyCfg,scene,...
                            squeeze(Q(:,n,:)),seed);
                    catch ME
                        fprintf(2,'Slot failure: drop=%d, %s=%g, MC=%d, slot=%d, seed=%d\n',...
                            drop,varName,v,mc,n,seed);
                        rethrow(ME);
                    end
                    sumHz=sumHz+rate;
                    countV=countV+double(violation);
                    if isfield(diag,'caseStats')
                        st=diag.caseStats;
                        if isfield(st,'caseId') && st.caseId>=1 && st.caseId<=4
                            caseCounts(st.caseId)=caseCounts(st.caseId)+1;
                        end
                        if isfield(st,'opportunitiesFound')
                            sumOpp=sumOpp+st.opportunitiesFound;
                        end
                        if isfield(st,'transferWatts')
                            sumP=sumP+st.transferWatts;
                        end
                        if isfield(st,'reuseAudit')
                            sumTransfers=sumTransfers+st.transferCount;
                            sumDonorLoss=sumDonorLoss+st.donorLossMbps;
                            sumRecovered=sumRecovered+st.recoveredRateMbps;
                            sumDiscarded=sumDiscarded+st.discardedPower_W;
                            sumRefDiscarded=sumRefDiscarded+st.reductionOnlyDiscarded_W;
                            sumGain=sumGain+st.sumRateGainOverReductionMbps;
                            sumMutual=sumMutual+st.mutualPairCount;
                        end
                        if isfield(st,'powerScaAccepted')
                            sumAccept=sumAccept+st.powerScaAccepted;
                        end
                    end
                end
            end
            denom=studyCfg.MC*N;
            R(drop,xi)=sumHz/(denom*1e6);
            Viol(drop,xi)=countV/denom;
            Cases(drop,xi,:)=caseCounts/denom;
            Opp(drop,xi)=sumOpp/denom;
            Reallocated(drop,xi)=sumP/denom;
            Accepted(drop,xi)=sumAccept/denom;
            Transfers(drop,xi)=sumTransfers/denom;
            DonorLoss(drop,xi)=sumDonorLoss/denom;
            Recovered(drop,xi)=sumRecovered/denom;
            Discarded(drop,xi)=sumDiscarded/denom;
            ReferenceDiscarded(drop,xi)=sumRefDiscarded/denom;
            Gain(drop,xi)=sumGain/denom; Mutual(drop,xi)=sumMutual/denom;
            if strcmp(id,'03')
                iaprEvaluationSeconds=toc(iaprTimeEvaluation);
                fprintf('PBS timing | P_PBS=%g W | trajectory AO=%.2f s | MC/slot evaluation=%.2f s | total=%.2f s | slot evaluations=%d\n', ...
                    v,iaprTrajectorySeconds,iaprEvaluationSeconds, ...
                    iaprTrajectorySeconds+iaprEvaluationSeconds,studyCfg.MC*N);
            end
            fprintf('Drop %d/%d | %s=%g | IAPR=%.6f Mbps | violation fraction=%.5f | pair patterns=%.4f/slot | accepted transfers=%.4f/slot\n',...
                drop,ND,varName,v,R(drop,xi),Viol(drop,xi),Opp(drop,xi),Transfers(drop,xi));
            save(checkpoint,'signature','R','Viol','Cases','Opp',...
                'Reallocated','Accepted','Transfers','DonorLoss','Recovered','Discarded','ReferenceDiscarded','Gain','Mutual','traceRates','savedQ','savedScene');
        end
    end
end
assert(all(isfinite(R(:))),'Unfinished simulation. Complete before publishing.');
Mean=mean(R,1)';
if ND>1,STD=std(R,0,1)';SE=STD/sqrt(ND);
else,STD=nan(nX,1);SE=nan(nX,1);end
X=x(:);
if strcmp(studyType,'trajectory')
    Results=table(X,Mean,'VariableNames',{'TrajectoryExperiment','AO_ModelRate_Mbps'});
else
    ViolationFraction=mean(Viol,1,'omitnan')';
    PairPatterns_perSlot=mean(Opp,1,'omitnan')';
    Reallocated_W_perSlot=mean(Reallocated,1,'omitnan')';
    PowerSCA_Accepted_perSlot=mean(Accepted,1,'omitnan')';
    Case1_LicHigh=mean(Cases(:,:,1),1,'omitnan')';
    Case2_UnHigh=mean(Cases(:,:,2),1,'omitnan')';
    Case3_BothHigh=mean(Cases(:,:,3),1,'omitnan')';
    Case4_NeitherHigh=mean(Cases(:,:,4),1,'omitnan')';
    AcceptedTransfers_perSlot=mean(Transfers,1,'omitnan')';
    SourceRawRateLoss_Mbps_perSlot=mean(DonorLoss,1,'omitnan')';
    RecoveredRate_Mbps_perSlot=mean(Recovered,1,'omitnan')';
    DiscardedPower_W_perSlot=mean(Discarded,1,'omitnan')';
    ReductionOnlyDiscarded_W_perSlot=mean(ReferenceDiscarded,1,'omitnan')';
    GainOverReduction_Mbps_perSlot=mean(Gain,1,'omitnan')';
    MutualPairs_perSlot=mean(Mutual,1,'omitnan')';
    Results=table(X,Mean,STD,SE,ViolationFraction,...
        PairPatterns_perSlot,Reallocated_W_perSlot,...
        PowerSCA_Accepted_perSlot,AcceptedTransfers_perSlot,...
        SourceRawRateLoss_Mbps_perSlot,RecoveredRate_Mbps_perSlot,...
        DiscardedPower_W_perSlot,ReductionOnlyDiscarded_W_perSlot,...
        GainOverReduction_Mbps_perSlot,MutualPairs_perSlot,...
        Case1_LicHigh,Case2_UnHigh,...
        Case3_BothHigh,Case4_NeitherHigh);
    Results.Properties.VariableNames(1)=cellstr(varName);
    Results.Properties.VariableNames(2)={'IAPR_Mbps'};
    Results.Properties.VariableNames(3)={'AcrossDropSTD_Mbps'};
    Results.Properties.VariableNames(4)={'AcrossDropSE_Mbps'};
end
writetable(Results,fullfile(resDir,[tag '.csv']));
save(fullfile(resDir,[tag '.mat']),'Results','R','Viol','Cases',...
    'Opp','Reallocated','Accepted','Transfers','DonorLoss','Recovered','Discarded','ReferenceDiscarded','Gain','Mutual','cfg','x','signature','savedQ','savedScene');
if strcmp(studyType,'trajectory')
    iapr_plot(tag,[],[],[],[],resDir,savedScene,savedQ,struct('saveFigure',true));
else
    iapr_plot(tag,x,Mean,'Average sum rate (Mbps)',xlab,resDir,[],[],struct('saveFigure',true));
end
fprintf('Saved %s in %s (plots in its figures subfolder).\n',tag,resDir);
disp(Results);
end

function [x,varName,xlab,tag,studyType]=iapr_experiment_spec(id)
studyType='sweep';
switch char(id)
    case '01'
        x=2:8;varName='M';xlab='Number of unlicensed users';tag='01_Number_WUs';
    case '02'
        x=1:7;varName='Pmax_un';xlab='Maximum unlicensed transmit power (W)';tag='02_Unlicensed_Power';
    case '03'
        x=0.5:1:6.5;varName='P_PBS';xlab='PBS transmit power (W)';tag='03_PBS_Power';
    case '04'
        x=-110:10:-50;varName='GammaUn_dBm';xlab='Unlicensed interference leakage tolerance (dBm)';tag='04_Unlicensed_Leakage';
    case '05'
        x=200:50:500;varName='T_flight';xlab='Flight period (s)';tag='05_Flight_Time';
    case '06'
        x=2:8;varName='U';xlab='Number of C-UAVs';tag='06_Number_UAVs';
    case '07'
        x=0:5;varName='ao';xlab='Trajectory AO iteration';tag='07_AO_Convergence';studyType='convergence';
    case '08'
        x=1;varName='traj';xlab='x (m)';tag='08_Trajectories';studyType='trajectory';
    case '09'
        x=0:0.1:0.5;varName='csi_psi';xlab='CSI uncertainty level, \psi';tag='09_Imperfect_CSI';
    case '10'
        x=2:8;varName='J';xlab='Number of primary users';tag='10_Number_PUs';
    case '11'
        x=60:20:200;varName='H';xlab='C-UAV altitude (m)';tag='11_UAV_Altitude';
    otherwise
        error('Unknown experiment id %s. Use 01..11.',id);
end
end
